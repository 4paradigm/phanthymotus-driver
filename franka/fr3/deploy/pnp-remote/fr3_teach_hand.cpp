#include "fr3_teach_hand.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>

#include "spdlog/spdlog.h"
#include "yaml-cpp/yaml.h"
#include "polymetis/utils.h"
#include "polymetis.grpc.pb.h"
#include <grpcpp/grpcpp.h>
#include <grpc/grpc.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>
#include <franka/exception.h>

namespace {
constexpr int kHz = 30;
constexpr auto kPeriod = std::chrono::nanoseconds(1000000000 / kHz);
std::atomic<bool> stopping{false};

void stop(int) { stopping.store(true); }

void check_rpc(const grpc::Status& status) {
  if (!status.ok()) {
    throw std::runtime_error("Polymetis Hand RPC failed: " + status.error_message());
  }
}
}

Fr3TeachHand::Fr3TeachHand(const std::string& robot_ip, const std::string& controller)
    : gripper_(robot_ip),
      stub_(GripperServer::NewStub(grpc::CreateChannel(controller, grpc::InsecureChannelCredentials()))) {
  if (!gripper_.homing()) {
    throw std::runtime_error("FR3 Hand homing failed");
  }
  max_width_ = gripper_.readOnce().max_width;
  if (!std::isfinite(max_width_) || max_width_ <= 0.) {
    throw std::runtime_error("FR3 Hand reported invalid calibrated maximum width");
  }
  GripperMetadata metadata;
  metadata.set_hz(kHz);
  metadata.set_max_width(max_width_);
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + std::chrono::seconds(2));
  Empty empty;
  check_rpc(stub_->InitRobotClient(&context, metadata, &empty));
}

void Fr3TeachHand::execute(GripperCommand command) {
  const double width = std::isfinite(command.width())
      ? std::fmin(max_width_, std::fmax(0., command.width())) : 0.;
  const double speed = std::isfinite(command.speed()) && command.speed() > 0.
      ? std::fmin(.1, command.speed()) : .1;
  const double force = std::isfinite(command.force()) && command.force() > 0.
      ? std::fmin(70., std::fmax(1., command.force())) : 30.;
  const double eps_inner = std::isfinite(command.epsilon_inner()) && command.epsilon_inner() > 0.
      ? command.epsilon_inner() : .08;
  const double eps_outer = std::isfinite(command.epsilon_outer()) && command.epsilon_outer() > 0.
      ? command.epsilon_outer() : .08;
  try {
    command_success_.store(command.grasp()
        ? gripper_.grasp(width, speed, force, eps_inner, eps_outer)
        : gripper_.move(width, speed));
  } catch (const franka::CommandException& error) {
    spdlog::warn("FR3 Hand command failed: {}", error.what());
    command_success_.store(false);
  }

  // NetworkException is rethrown by pending_.get() and ends this client.
}

void Fr3TeachHand::update(const std::atomic<bool>& stopped) {
  if (pending_.valid() && pending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    pending_.get();
    previous_success_ = command_success_.load();
  }
  const auto measured = gripper_.readOnce();
  setTimestampToNow(gripper_state_.mutable_timestamp());
  gripper_state_.set_width(measured.width);
  gripper_state_.set_is_grasped(measured.is_grasped);
  gripper_state_.set_is_moving(pending_.valid());
  gripper_state_.set_prev_command_successful(previous_success_);
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + std::chrono::milliseconds(500));
  gripper_cmd_.Clear();
  check_rpc(stub_->ControlUpdate(&context, gripper_state_, &gripper_cmd_));
  const auto& stamp = gripper_cmd_.timestamp();
  const auto& latest_stamp = latest_command_.timestamp();
  if (gripper_cmd_.has_timestamp() && stamp.seconds() > 0 && stamp.seconds() <= 253402300799LL &&
      stamp.nanos() >= 0 && stamp.nanos() < 1000000000 &&
      (stamp.seconds() > latest_stamp.seconds() ||
       (stamp.seconds() == latest_stamp.seconds() && stamp.nanos() > latest_stamp.nanos()))) {
    latest_command_ = gripper_cmd_;
    has_latest_ = true;
  }
  if (!pending_.valid() && has_latest_ && !stopped.load()) {
    has_latest_ = false;
    pending_ = std::async(std::launch::async, [this, command = latest_command_]() {
      execute(command);
    });
  }
}

void Fr3TeachHand::run(const std::atomic<bool>& stopped) {
  while (!stopped.load()) {
    const auto end = std::chrono::steady_clock::now() + kPeriod;
    update(stopped);
    std::this_thread::sleep_until(end);
  }
  if (pending_.valid()) {
    pending_.get();
  }
}

int main(int argc, char** argv) {
  if (argc != 2) {
    spdlog::error("Usage: fr3_teach_hand <yaml-config>");
    return 2;
  }
  try {
    const auto config = YAML::LoadFile(argv[1]);
    const auto robot_ip = config["robot_ip"].as<std::string>();
    const auto host = config["control_ip"].as<std::string>();
    const auto port = config["control_port"].as<std::string>();
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    Fr3TeachHand hand(robot_ip, host + ":" + port);
    hand.run(stopping);
  } catch (const std::exception& error) {
    spdlog::error("FR3 Hand client failed: {}", error.what());
    return 1;
  }
  return 0;
}
