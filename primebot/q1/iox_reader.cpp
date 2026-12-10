// Read-only AimRT iceoryx subscriber. Emits framed serialized samples to stdout.
extern "C" {
#include "iceoryx_binding_c/runtime.h"
#include "iceoryx_binding_c/subscriber.h"
}
#include "iceoryx_posh/mepoo/chunk_header.hpp"
#include <unistd.h>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <string>

static bool write_all(const void* data, size_t size) {
  auto p = static_cast<const char*>(data);
  while (size) { auto n = write(1, p, size); if (n <= 0) return false; p += n; size -= n; }
  return true;
}

int main(int argc, char** argv) {
  std::string name = "primebot_q1_telemetry_" + std::to_string(getpid());
  iox_runtime_init(name.c_str());
  iox_sub_storage_t storage[2];
  iox_sub_options_t options;
  iox_sub_options_init(&options);
  options.queueCapacity = 1;
  // Defaults match the stock Q1; the driver passes the deployment's own
  // Q1_JOINT_TOPIC / Q1_IMU_TOPIC, percent-encoded as AimRT names them.
  const char* topics[] = {"/%2Faima%2Fhal%2Fjoint%2Fstate", "/%2Faima%2Fhal%2Fimu%2Fstate"};
  if (argc > 1) topics[0] = argv[1];
  if (argc > 2) topics[1] = argv[2];
  const char* types[] = {"/ros2%3Aaimdk_msgs%2Fmsg%2FJointStateArray", "/ros2%3Asensor_msgs%2Fmsg%2FImu"};
  iox_sub_t subscribers[2];
  for (int i=0; i<2; ++i) subscribers[i] = iox_sub_init(&storage[i], "/channel", topics[i], types[i], &options);
  for (;;) {
    for (uint8_t i=0; i<2; ++i) {
      const void* payload = nullptr;
      if (iox_sub_take_chunk(subscribers[i], &payload) == ChunkReceiveResult_SUCCESS) {
        // This device's AimRT build prefixes native little-endian packet size.
        // The declared length must fit inside the actual iceoryx chunk; never
        // trust it blindly or a malformed sample reads past shared memory.
        const auto* header = iox::mepoo::ChunkHeader::fromUserPayload(payload);
        const uint64_t capacity = header ? header->userPayloadSize() : 0U;
        auto p = static_cast<const uint8_t*>(payload);
        uint32_t size = 0;
        if (capacity >= 4 && capacity <= 65536) memcpy(&size,p,4);
        if (size >= 6 && size <= capacity && size <= 65536) {
          if (!write_all("PYQ1",4) || !write_all(&i,1) || !write_all(&size,4) || !write_all(payload,size)) return 0;
        }
        iox_sub_release_chunk(subscribers[i], payload);
      }
    }
    usleep(50000);
  }
}
