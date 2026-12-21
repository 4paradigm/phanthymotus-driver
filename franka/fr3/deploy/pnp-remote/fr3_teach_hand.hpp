#pragma once

#include <atomic>
#include <future>
#include <memory>
#include <string>

#include <franka/gripper.h>
#include <grpcpp/grpcpp.h>
#include "polymetis.grpc.pb.h"

class Fr3TeachHand {
 public:
  Fr3TeachHand(const std::string& robot_ip, const std::string& controller);
  void run(const std::atomic<bool>& stopping);

 private:
  void execute(GripperCommand command);
  void update(const std::atomic<bool>& stopping);

  // A pending future must be destroyed (and joined) before gripper_.
  franka::Gripper gripper_;
  std::unique_ptr<GripperServer::Stub> stub_;
  GripperState gripper_state_;
  GripperCommand gripper_cmd_;
  double max_width_ = 0.;
  std::atomic<bool> command_success_{true};
  bool previous_success_ = true;
  bool has_latest_ = false;
  GripperCommand latest_command_;
  std::future<void> pending_;
};
