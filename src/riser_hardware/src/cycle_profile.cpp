#include "cycle_profile.hpp"

#include <algorithm>
#include <cerrno>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <dirent.h>
#include <filesystem>
#include <format>
#include <fstream>
#include <future>
#include <limits>
#include <pthread.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sys/file.h>
#include <system_error>

namespace riser_hardware {
namespace {
constexpr char kTopic[] = "/riser/ethercat_cycle";
constexpr char kLog[] = "riser_cycle_profile";

int64_t ns(CycleProfile::Clock::duration duration) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
}

void open_capture(rosbag2_cpp::Writer &bag,
                  rosbag2_storage::StorageOptions &options,
                  const std::filesystem::path &directory,
                  std::chrono::sys_seconds started) {
  const auto local =
      std::chrono::locate_zone("America/Vancouver")->to_local(started);
  const auto name = std::format("ethercat_{:%Y%m%dT%H%M%S}", local);
  std::filesystem::create_directories(directory);

  // Keep name selection and rosbag2's directory creation together across writers.
  const auto close_directory = [](DIR *handle) { closedir(handle); };
  const std::unique_ptr<DIR, decltype(close_directory)> lock(
      opendir(directory.c_str()), close_directory);
  if (!lock || flock(dirfd(lock.get()), LOCK_EX) == -1)
    throw std::filesystem::filesystem_error(
        "Cannot lock EtherCAT capture directory", directory,
        std::error_code(errno, std::generic_category()));

  auto path = directory / name;
  for (unsigned suffix = 2;
       std::filesystem::exists(std::filesystem::symlink_status(path)) ||
       std::filesystem::exists(
           std::filesystem::symlink_status(path.string() + ".npz"));
       ++suffix)
    path = directory / (name + "_" + std::to_string(suffix));

  options.uri = path.string();
  bag.open(options);
}
} // namespace

std::string CycleProfile::start(const std::string &directory,
                         std::vector<StateBinding> bindings, uint32_t cycle_ns,
                         bool inhibited) {
  static_assert(std::atomic<uint64_t>::is_always_lock_free);
  if (bindings.size() > std::numeric_limits<size_t>::max() / kCapacity / sizeof(double))
    throw std::length_error("EtherCAT capture ring size overflows");

  bindings_ = std::move(bindings);
  for (auto &fields : phase_fields_)
    fields.clear();
  for (size_t i = 0; i < bindings_.size(); ++i)
    phase_fields_[static_cast<size_t>(bindings_[i].phase)].push_back(i);
  const auto started = std::chrono::floor<std::chrono::seconds>(
      std::chrono::system_clock::now());
  head_ = tail_ = 0;
  stopping_ = failed_ = false;
  dropped_ = 0;
  sample_ = {};
  std::promise<void> opened;
  auto ready = opened.get_future();

  try {
    // Allocate and touch the full ring before the cyclic producer starts.
    ring_ = std::make_unique<Ring>();
    ring_values_ = std::make_unique<double[]>(kCapacity * bindings_.size());
    sample_values_.assign(bindings_.size(), NAN);
    writer_ = std::thread([this, directory = std::filesystem::absolute(directory),
                           started, cycle_ns, inhibited, &opened] {
      bool reported_open = false;
      try {
        // Configuration may run on the FIFO control thread. Keep storage at
        // normal priority.
        sched_param normal{};
        if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal))
          throw std::runtime_error("Cannot set cycle writer to SCHED_OTHER");

        using control_msgs::msg::DynamicJointState;
        DynamicJointState message;
        message.joint_names = {"cycle"};
        message.interface_values.resize(1);
        message.interface_values[0].interface_names = {
            "sequence",    "queue_dropped",   "read_entry_monotonic_ns",
            "interval_ns", "read_ns",         "update_ns",
            "write_ns",    "read_to_send_ns", "write_error_mask",
            "command_after_acquisition_ns"};
        message.interface_values[0].values.resize(
            message.interface_values[0].interface_names.size());
        std::vector<std::pair<size_t, size_t>> locations;
        std::vector<double> values(bindings_.size());
        for (const auto &binding : bindings_) {
          auto found = std::find(message.joint_names.begin(),
                                 message.joint_names.end(), binding.group);
          const auto index =
              static_cast<size_t>(found - message.joint_names.begin());
          if (found == message.joint_names.end()) {
            message.joint_names.push_back(binding.group);
            message.interface_values.emplace_back();
          }
          auto &group = message.interface_values[index];
          locations.emplace_back(index, group.values.size());
          group.interface_names.push_back(binding.field);
          group.values.push_back(0.);
        }

        rosbag2_storage::StorageOptions options;
        options.storage_id = "mcap";
        options.custom_data = {
            {"riser_motor_units", "m"},
            {"riser_cycle_ns", std::to_string(cycle_ns)},
            {"riser_commissioning_disabled", inhibited ? "1" : "0"},
            {"riser_stamp", "host_system_time_after_ethercat_receive"}};
        rosbag2_cpp::Writer bag;
        open_capture(bag, options, directory, started);
        uri_ = options.uri;
        RCLCPP_INFO(rclcpp::get_logger(kLog), "Cycle bag: %s",
                    options.uri.c_str());
        reported_open = true;
        opened.set_value();

        uint64_t next = 0;
        for (;;) {
          const bool done = stopping_.load(std::memory_order_acquire);
          const auto head = head_.load(std::memory_order_acquire);
          if (head == next) {
            if (done)
              break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
          }
          const auto slot = next % kCapacity;
          const auto sample = (*ring_)[slot];
          std::copy_n(ring_values_.get() + slot * values.size(), values.size(),
                      values.begin());
          tail_.store(++next, std::memory_order_release);
          auto &timing = message.interface_values[0].values;
          timing[0] = sample.sequence;
          timing[1] = sample.dropped;
          timing[2] = sample.entry_ns;
          timing[3] = sample.interval_ns;
          timing[4] = sample.read_ns;
          timing[5] = sample.update_ns;
          timing[6] = sample.write_ns;
          timing[7] = sample.cycle_ns;
          timing[8] = sample.write_errors;
          timing[9] = sample.command_offset_ns;
          for (size_t i = 0; i < locations.size(); ++i) {
            const auto [group, field] = locations[i];
            message.interface_values[group].values[field] = values[i];
          }
          const rclcpp::Time stamp(sample.acquisition_ns, RCL_SYSTEM_TIME);
          message.header.stamp = stamp;
          bag.write(message, kTopic, stamp);
        }

        // Include the end of the capture so a final overflow is detectable.
        bag.close();
        std::ofstream summary(std::filesystem::path(options.uri) /
                              "cycle_summary.json");
        summary.exceptions(std::ios::failbit | std::ios::badbit);
        summary << "{\"attempted_cycles\": " << sample_.sequence
                << ", \"captured_cycles\": " << next
                << ", \"queue_dropped\": " << dropped_ << "}\n";
        summary.close();
        RCLCPP_INFO(rclcpp::get_logger(kLog),
                    "Finalized %s: captured=%lu queue_dropped=%lu",
                    options.uri.c_str(), static_cast<unsigned long>(next),
                    static_cast<unsigned long>(dropped_));
      } catch (const std::exception &error) {
        failed_.store(true, std::memory_order_relaxed);
        if (!reported_open)
          opened.set_exception(std::current_exception());
        else
          RCLCPP_ERROR(rclcpp::get_logger(kLog), "Cycle bag failed: %s",
                       error.what());
      }
    });
    ready.get();
    enabled_.store(true);
    return uri_;
  } catch (...) {
    stop();
    throw;
  }
}

std::string CycleProfile::stop() {
  enabled_.store(false);
  while (gate_.test_and_set(std::memory_order_acquire))
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  stopping_.store(true, std::memory_order_release);
  if (writer_.joinable())
    writer_.join();
  ring_.reset();
  ring_values_.reset();
  gate_.clear(std::memory_order_release);
  return failed_.load() ? std::string{} : uri_;
}

bool CycleProfile::enter() {
  if (!running() || gate_.test_and_set(std::memory_order_acquire))
    return false;
  if (running())
    return true;
  gate_.clear(std::memory_order_release);
  return false;
}

void CycleProfile::copy_fields(CapturePhase phase) {
  for (const auto i : phase_fields_[static_cast<size_t>(phase)])
    sample_values_[i] = *bindings_[i].value;
}

void CycleProfile::read(Clock::time_point entry, Clock::duration interval,
                        int64_t acquisition_ns, Clock::time_point acquisition) {
  if (!enter())
    return;
  acquisition_ = acquisition;
  read_entry_ = entry;
  sample_.entry_ns = ns(entry.time_since_epoch());
  sample_.interval_ns = ns(interval);
  sample_.acquisition_ns = acquisition_ns;
  copy_fields(CapturePhase::Read);
  read_end_ = Clock::now();
  sample_.read_ns = ns(read_end_ - read_entry_);
  gate_.clear(std::memory_order_release);
}

void CycleProfile::commands() {
  if (!enter())
    return;
  copy_fields(CapturePhase::Command);
  gate_.clear(std::memory_order_release);
}

void CycleProfile::write(Clock::time_point entry, int io_errors) {
  const auto end = Clock::now();
  if (!enter())
    return;
  if (sample_.acquisition_ns == 0) {
    gate_.clear(std::memory_order_release);
    return;
  }
  copy_fields(CapturePhase::Send);
  ++sample_.sequence;
  sample_.command_offset_ns = ns(entry - acquisition_);
  sample_.update_ns = ns(entry - read_end_);
  sample_.write_ns = ns(end - entry);
  sample_.cycle_ns = ns(end - read_entry_);
  sample_.write_errors = io_errors;
  sample_.dropped = dropped_;

  const auto head = head_.load(std::memory_order_relaxed);
  if (failed_.load(std::memory_order_relaxed) ||
      head - tail_.load(std::memory_order_acquire) >= kCapacity) {
    ++dropped_;
  } else {
    const auto slot = head % kCapacity;
    (*ring_)[slot] = sample_;
    std::copy(sample_values_.begin(), sample_values_.end(),
              ring_values_.get() + slot * sample_values_.size());
    head_.store(head + 1, std::memory_order_release);
  }
  sample_.acquisition_ns = 0;
  gate_.clear(std::memory_order_release);
}
} // namespace riser_hardware
