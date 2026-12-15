#include "plot_telemetry.hpp"

#include <algorithm>
#include <pthread.h>
#include <sched.h>

namespace riser_hardware {
namespace {
void configure_thread(std::thread &worker, int cpu, const char *name,
                      const rclcpp::Logger &log) {
  const auto handle = worker.native_handle();
  pthread_setname_np(handle, name);
  sched_param normal{};
  const int priority_result =
      pthread_setschedparam(handle, SCHED_OTHER, &normal);
  if (priority_result)
    RCLCPP_WARN(log, "Cannot set plot publishing to SCHED_OTHER (%d)",
                priority_result);
  if (cpu < 0)
    return;
  cpu_set_t cpus;
  CPU_ZERO(&cpus);
  CPU_SET(cpu, &cpus);
  const int affinity_result =
      pthread_setaffinity_np(handle, sizeof(cpus), &cpus);
  if (affinity_result)
    RCLCPP_WARN(log, "Cannot pin plot publisher to CPU %d (%d)", cpu,
                affinity_result);
}

bool sample_due(uint32_t decimation, uint32_t &remaining) {
  if (!decimation)
    return false;
  if (remaining) {
    --remaining;
    return false;
  }
  remaining = decimation - 1;
  return true;
}
} // namespace

void PlotTelemetry::DynamicStream::configure(
    rclcpp::Node &node, const std::string &topic, int cpu,
    const char *thread_name, const std::vector<StateBinding> &bindings) {
  DynamicState msg;
  for (const auto &binding : bindings) {
    const auto group = std::find(msg.joint_names.begin(), msg.joint_names.end(),
                                 binding.group);
    const auto group_index =
        static_cast<size_t>(group - msg.joint_names.begin());
    if (group == msg.joint_names.end()) {
      msg.joint_names.push_back(binding.group);
      msg.interface_values.emplace_back();
    }
    auto &interfaces = msg.interface_values[group_index];
    fields.push_back({group_index, interfaces.values.size(), binding.value});
    interfaces.interface_names.push_back(binding.field);
    interfaces.values.push_back(NAN);
  }
  publisher = std::make_unique<realtime_tools::RealtimePublisher<DynamicState>>(
      node.create_publisher<DynamicState>(topic, rclcpp::QoS(1)));
  configure_thread(publisher->get_thread(), cpu, thread_name,
                   node.get_logger());
  publisher->lock();
  publisher->msg_ = std::move(msg);
  publisher->unlock();
}

void PlotTelemetry::DynamicStream::publish(const rclcpp::Time &stamp) {
  if (!publisher->trylock())
    return;
  auto &msg = publisher->msg_;
  msg.header.stamp = stamp;
  for (const auto &field : fields)
    msg.interface_values[field.group].values[field.index] = *field.value;
  publisher->unlockAndPublish();
}

void PlotTelemetry::configure(rclcpp::Node &node, uint32_t servo_decimation,
                              uint32_t wrench_decimation, int cpu,
                              const std::vector<StateBinding> &servo_states,
                              const std::vector<StateBinding> &wrench_states) {
  servo_decimation_ = servo_decimation;
  wrench_decimation_ = wrench_decimation;
  if (servo_decimation_) {
    servos_.configure(node, "/g5_plot/dynamic_joint_states", cpu,
                      "riser_servo_pub", servo_states);
    joints_ = std::make_unique<realtime_tools::RealtimePublisher<JointState>>(
        node.create_publisher<JointState>("/g5_plot/joint_states",
                                          rclcpp::QoS(1)));
    configure_thread(joints_->get_thread(), cpu, "riser_joint_pub",
                     node.get_logger());

    // Match joint_state_broadcaster's position, velocity and effort projection.
    JointState message;
    for (const auto &state : servo_states) {
      if (state.field != "position" && state.field != "velocity" &&
          state.field != "effort")
        continue;
      const auto joint =
          std::find(message.name.begin(), message.name.end(), state.group);
      const auto index = static_cast<size_t>(joint - message.name.begin());
      if (joint == message.name.end()) {
        message.name.push_back(state.group);
        joint_fields_.emplace_back();
      }
      auto &fields = joint_fields_[index];
      if (state.field == "position")
        fields.position = state.value;
      else if (state.field == "velocity")
        fields.velocity = state.value;
      else
        fields.effort = state.value;
    }
    message.position.resize(joint_fields_.size());
    message.velocity.resize(joint_fields_.size());
    message.effort.resize(joint_fields_.size());
    joints_->lock();
    joints_->msg_ = std::move(message);
    joints_->unlock();
  }
  if (wrench_decimation_)
    wrenches_.configure(node,
                        "/ankle_wrench_plot_broadcaster/dynamic_joint_states",
                        cpu, "riser_wrenchpub", wrench_states);
}

void PlotTelemetry::reset() { *this = {}; }

bool PlotTelemetry::begin_cycle() {
  servo_due_ = sample_due(servo_decimation_, servo_remaining_);
  wrench_due_ = sample_due(wrench_decimation_, wrench_remaining_);
  return servo_due_ || wrench_due_;
}

void PlotTelemetry::publish(const rclcpp::Time &stamp, bool wrench_updated) {
  if (servo_due_) {
    servos_.publish(stamp);
    if (joints_->trylock()) {
      auto &msg = joints_->msg_;
      msg.header.stamp = stamp;
      const auto value = [](const double *field) {
        return field ? *field : NAN;
      };
      for (size_t i = 0; i < joint_fields_.size(); ++i) {
        msg.position[i] = value(joint_fields_[i].position);
        msg.velocity[i] = value(joint_fields_[i].velocity);
        msg.effort[i] = value(joint_fields_[i].effort);
      }
      joints_->unlockAndPublish();
    }
  }
  if (wrench_due_ && wrench_updated)
    wrenches_.publish(stamp);
}
} // namespace riser_hardware
