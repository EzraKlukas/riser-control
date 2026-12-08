#pragma once

#include "cycle_profile.hpp"

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace riser_hardware {
class PlotTelemetry {
public:
  void configure(rclcpp::Node &node, uint32_t servo_decimation,
                 uint32_t wrench_decimation, int publisher_cpu,
                 const std::vector<StateBinding> &servo_states,
                 const std::vector<StateBinding> &wrench_states);
  void reset();
  bool begin_cycle();
  bool wrench_due() const { return wrench_due_; }
  void publish(const rclcpp::Time &stamp, bool wrench_updated);

private:
  using DynamicState = control_msgs::msg::DynamicJointState;
  using JointState = sensor_msgs::msg::JointState;

  struct DynamicStream {
    struct Field {
      size_t group, index;
      const double *value;
    };
    std::vector<Field> fields;
    std::unique_ptr<realtime_tools::RealtimePublisher<DynamicState>> publisher;

    void configure(rclcpp::Node &node, const std::string &topic, int cpu,
                   const char *thread_name,
                   const std::vector<StateBinding> &bindings);
    void publish(const rclcpp::Time &stamp);
  };
  struct Joint {
    const double *position = nullptr;
    const double *velocity = nullptr;
    const double *effort = nullptr;
  };
  DynamicStream servos_, wrenches_;
  std::unique_ptr<realtime_tools::RealtimePublisher<JointState>> joints_;
  std::vector<Joint> joint_fields_;
  uint32_t servo_decimation_ = 0, wrench_decimation_ = 0;
  uint32_t servo_remaining_ = 0, wrench_remaining_ = 0;
  bool servo_due_ = false, wrench_due_ = false;
};
} // namespace riser_hardware
