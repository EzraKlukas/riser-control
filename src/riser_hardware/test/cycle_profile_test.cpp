#include "../src/cycle_profile.hpp"

#include <algorithm>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <regex>
#include <rosbag2_cpp/reader.hpp>
#include <stdexcept>

int main() {
  char pattern[] = "/tmp/riser-cycle-profile-XXXXXX";
  const char *directory = mkdtemp(pattern);
  if (!directory)
    return 1;
  using riser_hardware::CapturePhase;
  using riser_hardware::CycleProfile;
  using riser_hardware::TimestampWords;
  try {
    CycleProfile profile;
    const auto *vancouver = std::chrono::locate_zone("America/Vancouver");
    const auto now = std::chrono::floor<std::chrono::seconds>(
        std::chrono::system_clock::now());
    // Occupy the plain names so the test covers collisions across a second boundary.
    for (int offset = 0; offset < 30; ++offset) {
      const auto local = vancouver->to_local(now + std::chrono::seconds(offset));
      std::filesystem::create_directory(
          std::filesystem::path(directory) /
          std::format("ethercat_{:%Y%m%dT%H%M%S}", local));
    }
    const std::regex capture_name(R"(ethercat_[0-9]{8}T[0-9]{6}_[23])");
    for (unsigned session = 0; session < 2; ++session) {
      double position = 2., command = 0., staged = 0., wrench = 0.;
      TimestampWords timestamp;
      // The low bits would be lost if stored as one DynamicJointState double.
      constexpr uint64_t dc_ns = 0xfedcba9876543211;
      timestamp.set(dc_ns);
      std::vector<riser_hardware::StateBinding> fields{
           {"drive", "position", &position},
           {"ethercat_slave_0", "dc_0910_ns_lo", &timestamp.lo},
           {"ethercat_slave_0", "dc_0910_ns_hi", &timestamp.hi},
           {"drive", "command", &command, CapturePhase::Command},
           {"drive", "staged", &staged, CapturePhase::Send},
           {"ankle_wrench", "force.z", &wrench, CapturePhase::Send}};
      std::vector<double> extra(session ? 384 : 0);
      for (size_t i = 0; i < extra.size(); ++i) {
        extra[i] = static_cast<double>(i);
        fields.emplace_back("wide_profile", std::to_string(i), &extra[i]);
      }
      const auto path = profile.start(directory, std::move(fields), 1'000'000, true);
      const auto name = std::filesystem::path(path).filename().string();
      if (!std::regex_match(name, capture_name))
        throw std::runtime_error("Unexpected capture directory name: " + name);

      const auto entry = CycleProfile::Clock::now();
      constexpr int64_t acquisition = 1'700'000'000'123'456'789;
      profile.read(entry, std::chrono::milliseconds(1), acquisition, entry);
      position = 3.; // This change must stay out of the read snapshot.
      command = 4.;
      profile.commands();
      command = 9.; // Mapping or limiting can change the storage during write.
      staged = 5.;
      wrench = 6.;
      profile.write(entry + std::chrono::microseconds(100), 0);
      if (profile.stop() != path)
        throw std::runtime_error("Capture did not finalize");

      rosbag2_cpp::Reader bag;
      bag.open(path);
      const auto message =
          bag.read_next<control_msgs::msg::DynamicJointState>();
      const auto value = [&](const std::string &group,
                             const std::string &name) {
        const auto joint = std::find(message.joint_names.begin(),
                                     message.joint_names.end(), group);
        const auto &states =
            message.interface_values.at(joint - message.joint_names.begin());
        const auto field = std::find(states.interface_names.begin(),
                                     states.interface_names.end(), name);
        return states.values.at(field - states.interface_names.begin());
      };
      const auto low =
          static_cast<uint64_t>(value("ethercat_slave_0", "dc_0910_ns_lo"));
      const auto high =
          static_cast<uint64_t>(value("ethercat_slave_0", "dc_0910_ns_hi"));
      if (((high << 32) | low) != dc_ns || bag.has_next() ||
          message.header.stamp.sec * INT64_C(1000000000) +
                  message.header.stamp.nanosec !=
              acquisition ||
          value("cycle", "sequence") != 1. ||
          value("cycle", "command_after_acquisition_ns") != 100'000. ||
          value("drive", "position") != 2. || value("drive", "command") != 4. ||
          value("drive", "staged") != 5. ||
          value("ankle_wrench", "force.z") != 6. ||
          (session && value("wide_profile", "383") != 383.))
        throw std::runtime_error("The captured cycle has incorrect values");
    }
  } catch (const std::exception &error) {
    fprintf(stderr, "%s\n", error.what());
    std::filesystem::remove_all(directory);
    return 2;
  }
  std::filesystem::remove_all(directory);
}
