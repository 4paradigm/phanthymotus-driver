// One bounded read of the vendor's StatusData stream. No command types,
// controller instances or application-level writers. Discovery and partition
// selection follow the read-only approach in driver PR #448 (7098dfaf).
#include <dds/dds.h>
#include "Robot_status.h"

#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
enum Failure { DDS_ERROR = 1, NO_SOURCE, MULTIPLE_SOURCES, SOURCE_CHANGED, NO_DATA, INVALID_DATA };
constexpr const char* errors[] = {"", "DDS_ERROR", "NO_SOURCE", "MULTIPLE_SOURCES",
                                  "SOURCE_CHANGED", "NO_DATA", "INVALID_DATA"};

int checked(int result) {
    if (result < 0) throw DDS_ERROR;
    return result;
}

struct Batch {
    dds_entity_t reader;
    void* data[64]{};
    dds_sample_info_t info[64]{};
    int count;

    explicit Batch(dds_entity_t r) : reader(r), count(checked(dds_take(r, data, info, 64, 64))) {}
    ~Batch() { if (count) dds_return_loan(reader, data, count); }
};

struct Source {
    std::string topic;
    dds_guid_t guid{};
    dds_ownership_kind_t ownership = DDS_OWNERSHIP_SHARED;
    std::unique_ptr<dds_qos_t, decltype(&dds_delete_qos)> partitions{dds_create_qos(), dds_delete_qos};

    void poll(dds_entity_t discovery) {
        Batch batch(discovery);
        for (int i = 0; i < batch.count; ++i) {
            auto* ep = static_cast<dds_builtintopic_endpoint_t*>(batch.data[i]);
            const bool same = !topic.empty() && !std::memcmp(&guid, &ep->key, sizeof guid);
            if (!batch.info[i].valid_data || batch.info[i].instance_state != DDS_ALIVE_INSTANCE_STATE) {
                if (same) throw SOURCE_CHANGED;
                continue;
            }
            if (!ep->type_name || std::strcmp(ep->type_name, RobotStatus_StatusData_desc.m_typename)) continue;
            if (!ep->topic_name || !*ep->topic_name || !ep->qos) throw DDS_ERROR;
            if (!topic.empty() && !same) throw MULTIPLE_SOURCES;
            if (same) continue;
            guid = ep->key;
            topic = ep->topic_name;
            dds_qget_ownership(ep->qos, &ownership);
            uint32_t n = 0;
            char** names = nullptr;
            if (dds_qget_partition(ep->qos, &n, &names) && n) {
                std::vector<const char*> parts(names, names + n);
                dds_qset_partition(partitions.get(), n, parts.data());
                for (uint32_t j = 0; j < n; ++j) dds_free(names[j]);
                dds_free(names);
            }
        }
    }
};

std::string publication_id(const dds_guid_t& guid) {
    const dds_guid_t unknown{};
    if (!std::memcmp(&guid, &unknown, sizeof guid)) throw INVALID_DATA;
    std::ostringstream id;
    id << std::hex << std::setfill('0');
    for (auto byte : guid.v) id << std::setw(2) << static_cast<unsigned>(byte);
    return id.str();
}

void append_frame(std::ostream& out, const RobotStatus_StatusData& frame,
                  const std::string& writer_id) {
    const auto& motors = frame.motorstatearray.motorstates;
    if (motors._length != 21 || !motors._buffer) throw INVALID_DATA;
    bool seen[21]{};
    for (unsigned i = 0; i < 21; ++i) {
        const auto id = motors._buffer[i].motor_id;
        if (id >= 21 || seen[id]) throw INVALID_DATA;
        seen[id] = true;
    }
    out << "{\"writer_id\":\"" << writer_id << "\",\"stamp\":" << frame.motorstatearray.timestamp
        << ",\"t_ns\":" << std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch()).count() << ",\"mode\":" << frame.workmode;
    auto array = [&](const char* name, unsigned size, auto at) {
        out << ",\"" << name << "\":[";
        for (unsigned i = 0; i < size; ++i) {
            auto value = at(i);
            if (!std::isfinite(value)) throw INVALID_DATA;
            if (i) out << ',';
            out << value;
        }
        out << ']';
    };
    array("ids", 21, [&](auto i) { return motors._buffer[i].motor_id; });
    array("q", 21, [&](auto i) { return motors._buffer[i].pos; });
    array("dq", 21, [&](auto i) { return motors._buffer[i].vel; });
    array("errors", 21, [&](auto i) { return motors._buffer[i].error; });
    array("ori", 4, [&](auto i) { return frame.imudata.ori[i]; });
    array("gyro", 3, [&](auto i) { return frame.imudata.angular_vel[i]; });
    array("acc", 3, [&](auto i) { return frame.imudata.linear_acc[i]; });
    out << "}\n";
}

void capture(dds_entity_t participant, std::ostream& out) {
    auto discovery = checked(dds_create_reader(participant, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr));
    Source source;
    auto deadline = Clock::now() + 2s;
    while (Clock::now() < deadline) {
        source.poll(discovery);
        std::this_thread::sleep_for(5ms);
    }
    if (source.topic.empty()) throw NO_SOURCE;
    // Publication handles are local to this reader. Only the matched endpoint
    // GUID can identify the same writer across separate captures.
    const auto writer_id = publication_id(source.guid);
    auto topic = checked(dds_create_topic(participant, &RobotStatus_StatusData_desc,
                                          source.topic.c_str(), nullptr, nullptr));
    auto sub = checked(dds_create_subscriber(participant, source.partitions.get(), nullptr));
    std::unique_ptr<dds_qos_t, decltype(&dds_delete_qos)> qos(dds_create_qos(), dds_delete_qos);
    dds_qset_reliability(qos.get(), DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_durability(qos.get(), DDS_DURABILITY_VOLATILE);
    dds_qset_history(qos.get(), DDS_HISTORY_KEEP_LAST, 64);
    dds_qset_ownership(qos.get(), source.ownership);
    auto reader = checked(dds_create_reader(sub, topic, qos.get(), nullptr));

    dds_instance_handle_t writer = DDS_HANDLE_NIL;
    int frames = 0;
    deadline = Clock::now() + 1s;
    while (Clock::now() < deadline && frames < 1200) {
        source.poll(discovery); // Includes other topics and partitions, even after matching.
        dds_instance_handle_t current = DDS_HANDLE_NIL;
        int matched = checked(dds_get_matched_publications(reader, &current, 1));
        if (matched > 1) throw MULTIPLE_SOURCES;
        if (writer != DDS_HANDLE_NIL && current != writer) throw SOURCE_CHANGED;
        if (matched && writer == DDS_HANDLE_NIL) {
            if (current == DDS_HANDLE_NIL) throw SOURCE_CHANGED;
            auto* ep = dds_get_matched_publication_data(reader, current);
            if (!ep) throw SOURCE_CHANGED;
            bool same = !std::memcmp(&ep->key, &source.guid, sizeof source.guid);
            dds_builtintopic_free_endpoint(ep);
            if (!same) throw SOURCE_CHANGED;
            writer = current;
        }
        if (matched) {
            Batch batch(reader);
            for (int i = 0; i < batch.count && frames < 1200; ++i) {
                const auto& info = batch.info[i];
                if (!info.valid_data || info.instance_state != DDS_ALIVE_INSTANCE_STATE ||
                    info.publication_handle != writer) throw SOURCE_CHANGED;
                if (!frames) deadline = Clock::now() + 1s;
                append_frame(out, *static_cast<RobotStatus_StatusData*>(batch.data[i]), writer_id);
                ++frames;
            }
        }
        std::this_thread::sleep_for(1ms);
    }
    source.poll(discovery);
    if (!frames) throw NO_DATA;
}
} // namespace

int main() {
    const auto participant = dds_create_participant(0, nullptr, nullptr);
    Failure failure = DDS_ERROR;
    try {
        checked(participant);
        std::ostringstream output;
        output << std::setprecision(17);
        capture(participant, output);
        checked(dds_delete(participant));
        // Do not release partial captures when a second writer or invalid frame appears.
        std::cout << output.str() << std::flush;
        return std::cout ? 0 : DDS_ERROR;
    } catch (Failure error) {
        failure = error;
    } catch (...) {}
    if (participant > 0) dds_delete(participant);
    std::cerr << errors[failure] << '\n';
    return failure;
}
