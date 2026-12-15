// Link this executable to the mock IgH functions below. It never opens a master
// device.
#include "../src/riser_system.cpp"
#include <array>
#include <thread>
#include <unordered_map>

namespace pdo = riser_hardware::pdo;

struct ec_master {};
struct ec_domain {
  std::array<uint8_t, 256> bytes{};
};
struct ec_slave_config {
  unsigned base = 0;
  std::unordered_map<unsigned, unsigned> offsets;
};

namespace {
ec_master master;
ec_domain domain;
std::array<ec_domain, 7> terminal_domains;
std::array<ec_slave_config, 12> slaves;
unsigned count = 0, domains_created = 0;
bool complete = true;
uint64_t application_ns = 0, reference_ns = 0;
} // namespace

ec_master_t *ecrt_request_master(unsigned index) {
  domains_created = 0;
  return index == 0 ? &master : nullptr;
}
void ecrt_release_master(ec_master_t *) {}
int ecrt_master(ec_master_t *, ec_master_info_t *info) {
  info->link_up = 1;
  info->slave_count = count;
  return 0;
}
int ecrt_master_get_slave(ec_master_t *, uint16_t index,
                          ec_slave_info_t *info) {
  if (index >= count)
    return -1;
  info->vendor_id = 0x83;
  info->product_code = 4;
  info->revision_number = 0x20001;
  info->serial_number = 100 + index;
  if (index == 3)
    info->product_code = riser_hardware::kKn15hProduct;
  if (index >= 4) {
    info->vendor_id = riser_hardware::Elm3604::vendor;
    info->product_code = std::array{
        riser_hardware::Elm3604::coupler, riser_hardware::Elm3604::product,
        0x0c061052u, 0x0fe81052u, riser_hardware::El1124::product,
        riser_hardware::El1124::product, 0x084c3052u, 0x0c061052u}[index - 4];
    if (index == 5)
      info->revision_number = riser_hardware::Elm3604::revision;
  }
  return 0;
}
ec_domain_t *ecrt_master_create_domain(ec_master_t *) {
  const auto index = domains_created++;
  if (index == 0)
    return &domain;
  return index <= terminal_domains.size() ? &terminal_domains[index - 1] : nullptr;
}
ec_slave_config_t *ecrt_master_slave_config(ec_master_t *, uint16_t alias,
                                            uint16_t index, uint32_t vendor,
                                            uint32_t product) {
  ec_slave_info_t identity{};
  if (alias || ecrt_master_get_slave(nullptr, index, &identity) ||
      identity.vendor_id != vendor || identity.product_code != product)
    return nullptr;
  slaves[index].base = index * 64;
  return &slaves[index];
}
int ecrt_slave_config_pdos(ec_slave_config_t *sc, unsigned,
                           const ec_sync_info_t syncs[]) {
  unsigned next = sc->base;
  for (unsigned sm : {2U, 3U}) {
    const auto &map = syncs[sm].pdos[0];
    for (unsigned i = 0; i < map.n_entries; ++i) {
      const auto &entry = map.entries[i];
      sc->offsets[entry.index] = next;
      next += entry.bit_length / 8;
    }
  }
  return next == sc->base + 28 && syncs[2].watchdog_mode == EC_WD_ENABLE ? 0
                                                                         : -1;
}
int ecrt_slave_config_reg_pdo_entry(ec_slave_config_t *sc, uint16_t index,
                                    uint8_t sub, ec_domain_t *, unsigned *bit) {
  const unsigned position = sc->base / 64;
  if (position == 5 && sub == 1 && !bit && index >= 0x6000 && index <= 0x6031) {
    const auto entry = index - 0x6000;
    if (entry % 16 <= 1)
      return entry / 16 * 8 + entry % 16 * 4;
  }
  if ((position == 8 || position == 9) && sub == 1 && bit && index >= 0x6000 &&
      index <= 0x6030 && index % 16 == 0) {
    *bit = (index - 0x6000) / 16;
    return 0;
  }
  if ((position == 6 || position == 11) && index >= 0x6000 &&
      index <= 0x6070 && index % 16 == 0) {
    const int byte = (index - 0x6000) / 16 * 6;
    if (sub == 1 && bit) {
      *bit = 0;
      return byte;
    }
    if (sub == 0x13 && !bit)
      return byte + 2;
  }
  if (position == 7 && index % 16 == 0) {
    if (sub == 2 && bit && (index == 0x6000 || index == 0x6010)) {
      *bit = 1;
      return 8 + (index - 0x6000) / 8;
    }
    if (sub == 0x13 && !bit && (index == 0x7000 || index == 0x7010))
      return (index - 0x7000) / 4;
  }
  if (position == 10 && sub == 1 && bit && index >= 0x7000 &&
      index <= 0x7030 && index % 16 == 0) {
    *bit = (index - 0x7000) / 16;
    return 0;
  }
  return sub || !sc->offsets.count(index)
             ? -1
             : static_cast<int>(sc->offsets.at(index));
}
int ecrt_slave_config_dc(ec_slave_config_t *sc, uint16_t assign, uint32_t cycle,
                         int32_t shift, uint32_t, int32_t) {
  if (sc->base == 5 * 64)
    return assign == 0x0700 && cycle == 1000000 && shift == 0 ? 0 : -1;
  return assign == 0x0300 && cycle == 1000000 && shift == 650000 ? 0 : -1;
}
int ecrt_master_activate(ec_master_t *) {
  application_ns = reference_ns = 0;
  return 0;
}
uint8_t *ecrt_domain_data(const ec_domain_t *d) {
  return const_cast<uint8_t *>(d->bytes.data());
}
int ecrt_master_application_time(ec_master_t *, uint64_t time) {
  application_ns = time;
  return 0;
}
int ecrt_master_receive(ec_master_t *) { return 0; }
int ecrt_domain_process(ec_domain_t *) { return 0; }
int ecrt_domain_state(const ec_domain_t *, ec_domain_state_t *state) {
  state->wc_state = complete ? EC_WC_COMPLETE : EC_WC_INCOMPLETE;
  return 0;
}
int ecrt_slave_config_state(const ec_slave_config_t *,
                            ec_slave_config_state_t *state) {
  state->operational = 1;
  return 0;
}
int ecrt_master_sync_reference_clock_to(ec_master_t *, uint64_t time) {
  reference_ns = time;
  return 0;
}
int ecrt_master_sync_slave_clocks(ec_master_t *) { return 0; }
int ecrt_domain_queue(ec_domain_t *) { return 0; }
int ecrt_master_send(ec_master_t *) { return 0; }
int ecrt_slave_config_sdo8(ec_slave_config_t *, uint16_t, uint8_t, uint8_t) {
  return 0;
}
int ecrt_slave_config_sdo16(ec_slave_config_t *, uint16_t, uint8_t, uint16_t) {
  return 0;
}
int ecrt_slave_config_sdo32(ec_slave_config_t *, uint16_t, uint8_t, uint32_t) {
  return 0;
}
int ecrt_slave_config_sync_manager(ec_slave_config_t *sc, uint8_t index,
                                    ec_direction_t direction, ec_watchdog_mode_t mode) {
  return direction == EC_DIR_OUTPUT && mode == EC_WD_ENABLE &&
         ((sc->base == 7 * 64 && index == 2) || (sc->base == 10 * 64 && index == 0))
             ? 0 : -1;
}
int ecrt_slave_config_watchdog(ec_slave_config_t *, uint16_t divider, uint16_t intervals) {
  return divider == 2498 && intervals == 1000 ? 0 : -1;
}

int exercise(unsigned enabled, bool inhibited, bool calibrated,
             bool second_ed = false) {
  using Callback = hardware_interface::CallbackReturn;
  using Result = hardware_interface::return_type;
  hardware_interface::HardwareComponentInterfaceParams params;
  auto &info = params.hardware_info;
  using DriveAxis = riser_hardware::G5Axis;
  constexpr auto commands_per_axis = 3 + DriveAxis::pdo_commands.size();
  info.name = "G5Test";
  info.type = "system";
  info.hardware_parameters = {
      {"position_units_per_m", "1000"},
      {"velocity_units_per_m_s", "1000"},
      {"max_velocity_m_s", "1"},
      {"cycle_ns", "1000000"},
      {"master_index", "0"},
      {"product_code", "4"},
      {"sync0_shift_ns", "650000"},
      {"commissioning_disabled", inhibited ? "1" : "0"}};
  std::vector<std::string> keys;
  for (unsigned i = 0; i < enabled; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = std::array<std::string, 4>{"bottom_motor", "hip_motor",
                                            "torso_motor", "top_motor"}[i];
    keys.push_back(joint.name + "/velocity");
    hardware_interface::InterfaceInfo iface;
    DriveAxis axis;
    std::vector<hardware_interface::CommandInterface> axis_commands;
    axis.export_commands(axis_commands);
    for (const auto &command : axis_commands) {
      iface.name = command.get_interface_name();
      joint.command_interfaces.push_back(iface);
    }
    std::vector<hardware_interface::StateInterface> states;
    axis.export_states(states);
    for (const auto &state : states) {
      iface.name = state.get_interface_name();
      joint.state_interfaces.push_back(iface);
    }
    info.joints.push_back(joint);
    for (const auto &kv : std::vector<std::pair<std::string, std::string>>{
             {"alias", "0"},
             {"position", std::to_string(i)},
             {"serial", std::to_string(100 + i)},
             {"rated_torque_nm", "1.3"},
             {"calibration_switch_span_m", ".12"}})
      info.hardware_parameters[joint.name + "_" + kv.first] = kv.second;
    if (i == 3) {
      info.hardware_parameters["top_motor_product_code"] = "0x0a";
      if (inhibited)
        info.hardware_parameters.erase("top_motor_rated_torque_nm");
    }
    if (i == 0)
      info.hardware_parameters[joint.name + "_torque_angle_fwd_coef"] =
          "0 0 0 0.13";
    if (i == 1)
      info.hardware_parameters[joint.name + "_torque_angle_rev_coef"] =
          "0 0 0 -0.26";
  }
  hardware_interface::ComponentInfo pitch;
  pitch.name = "foot_plate_pitch";
  for (const std::string name : {"position", "velocity", "valid", "reverse_limit",
                                 "forward_limit"}) {
    hardware_interface::InterfaceInfo iface;
    iface.name = name;
    pitch.state_interfaces.push_back(iface);
    if (name == "position" || name == "velocity")
      pitch.command_interfaces.push_back(iface);
  }
  info.joints.push_back(pitch);
  if (enabled == 3) {
    hardware_interface::ComponentInfo ml;
    ml.name = "ml_angle";
    hardware_interface::InterfaceInfo velocity;
    velocity.name = "velocity";
    ml.command_interfaces.push_back(velocity);
    info.joints.push_back(ml);
  }
  auto &parameters = info.hardware_parameters;
  if (enabled == 4) {
    auto backboard = pitch;
    backboard.name = "backboard_pitch";
    info.joints.push_back(backboard);
    parameters["backboard_lower_rad"] = "-0.23006989930207766";
    parameters["backboard_upper_rad"] = "0.216348932826856";
    parameters["backboard_rate_rad_s"] = "0.12";
    parameters["backboard_position_gain_s_inv"] = "2";
    parameters["backboard_neutral_cad_rad"] = "0.001003136473";
    parameters["backboard_encoder_sign"] = "1";
    const auto add_terminal = [&](const char *name, unsigned position,
                                  riser_hardware::FieldTerminalType type) {
      riser_hardware::FieldTerminal terminal(name, position, type);
      hardware_interface::ComponentInfo resource;
      resource.name = name;
      const auto add = [](auto &target, const auto &interfaces) {
        for (const auto &interface : interfaces) {
          hardware_interface::InterfaceInfo iface;
          iface.name = interface.get_interface_name();
          target.push_back(iface);
        }
      };
      std::vector<hardware_interface::StateInterface> states;
      std::vector<hardware_interface::CommandInterface> commands;
      terminal.export_states(states);
      terminal.export_commands(commands);
      add(resource.state_interfaces, states);
      add(resource.command_interfaces, commands);
      info.gpios.push_back(resource);
    };
    using Field = riser_hardware::FieldTerminalType;
    add_terminal("ed4072_7", 7, Field::Ed4072);
    add_terminal("el2124_10", 10, Field::El2124);
    const auto add_input = [&](const std::string &name, const auto &channels,
                               bool pdo_valid) {
      hardware_interface::ComponentInfo sensor;
      sensor.name = name;
      hardware_interface::InterfaceInfo iface;
      for (const auto *channel : channels) {
        iface.name = channel;
        sensor.state_interfaces.push_back(iface);
      }
      if (pdo_valid) {
        iface.name = "pdo_valid";
        sensor.state_interfaces.push_back(iface);
      }
      info.sensors.push_back(sensor);
    };
    using Input = riser_hardware::El1124;
    add_input("elm3604_5", riser_hardware::Elm3604::fields, false);
    using Plate = riser_hardware::ForcePlate;
    for (const char *name : {"left_force_plate", "right_force_plate"}) {
      add_input(name, Plate::fields, false);
      for (const char *field : {"live_mask", "valid"}) {
        hardware_interface::InterfaceInfo iface;
        iface.name = field;
        info.sensors.back().state_interfaces.push_back(iface);
      }
    }
    const std::string identity_rows =
        "0 1 0 0 0 0  0 0 1 0 0 0  0 0 0 1 0 0  0 0 0 0 1 0  0 0 0 0 0 1 ";
    const std::string unit_scales = " 1e6 1e6 1e6 1e6 1e6 1e6 ";
    parameters["left_force_plate_calibration"] =
        "1 0 0 0 0 .5 " + identity_rows + unit_scales + "0 0 .01";
    parameters["right_force_plate_calibration"] =
        "1 0 0 0 0 0 " + identity_rows + unit_scales + "0 0 0";
    parameters["force_plate_ed3078_position"] = "6";
    if (second_ed)
      parameters["right_force_plate_ed3078_position"] = "11";
    add_input("el1124_8", Input::channels, true);
    add_input("el1124_9", Input::channels, true);
    add_input("digital_inputs", Input::buttons, false);
    parameters["button_el1124_position"] = "8";
  }
  parameters["footplate_lower_rad"] = "-0.45";
  parameters["footplate_upper_rad"] = "0.20";
  parameters["footplate_rate_rad_s"] = "0.2";
  parameters["footplate_position_gain_s_inv"] = "2";
  if (enabled == 3) {
    parameters["ml_lower_rad"] = "-0.18";
    parameters["ml_upper_rad"] = "0.18";
    parameters["ml_rate_rad_s"] = "0.05";
    parameters["ml_max_separation_m"] = "0.003";
    parameters["ml_anthropometry"] = "1.65 .56 .50 .28 .16 .14 .54";
  }
  riser_hardware::RiserSystem hw;
  rclcpp_lifecycle::State state;
  if (enabled == 4) {
    auto top_only = params;
    auto &joints = top_only.hardware_info.joints;
    std::erase_if(joints, [](const auto &joint) { return joint.name != "top_motor"; });
    riser_hardware::RiserSystem top_hardware;
    count = slaves.size() - !second_ed;
    if (top_hardware.on_init(top_only) != Callback::SUCCESS ||
        top_hardware.on_configure(state) == Callback::SUCCESS ||
        domains_created != 0)
      return 41;
  }
  if (hw.on_init(params) != Callback::SUCCESS)
    return 1;
  count = enabled - 1;
  if (hw.on_configure(state) == Callback::SUCCESS)
    return 2;
  count = enabled == 4 ? slaves.size() - !second_ed : enabled;
  if (hw.on_configure(state) != Callback::SUCCESS ||
      hw.on_activate(state) != Callback::SUCCESS)
    return 3;
  if (hw.prepare_command_mode_switch(keys, {}) != Result::OK ||
      hw.perform_command_mode_switch(keys, {}) != Result::OK)
    return 4;
  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  const auto set_command = [&](const std::string &key, double value) {
    const auto found = std::find_if(commands.begin(), commands.end(),
                                    [&](const auto &command) {
                                      return command.get_name() == key;
                                    });
    return found != commands.end() && found->set_value(value);
  };
  const auto state_value = [&](const std::string &key) -> double {
    const auto found = std::find_if(states.begin(), states.end(),
                                    [&](const auto &s) { return s.get_name() == key; });
    return found == states.end() ? NAN : found->get_optional().value_or(NAN);
  };
  const auto pitch_state = [&](size_t i) {
    return state_value(pitch.name + "/" +
                       std::array{"position", "velocity", "valid"}[i]);
  };
  const std::string angle = "foot_plate_pitch/position";
  const std::string angular_rate = "foot_plate_pitch/velocity";
  const auto period = rclcpp::Duration::from_seconds(.001);
  const auto tick = [] {
    return std::chrono::steady_clock::time_point(
        std::chrono::nanoseconds(application_ns));
  };
  const auto read_cycle = [&] {
    if (application_ns)
      std::this_thread::sleep_until(tick() + std::chrono::milliseconds(1));
    hw.read(rclcpp::Time(0), period);
  };
  for (unsigned i = 0; i < enabled; ++i) {
    auto &offset = slaves[i].offsets;
    pdo::write_u16(domain.bytes.data() + offset.at(0x6041), inhibited ? 0x40 : 0x27);
    EC_WRITE_S8(domain.bytes.data() + offset.at(0x6061), 9);
    pdo::write_s32(domain.bytes.data() + offset.at(0x6064), 50);
    pdo::write_s32(domain.bytes.data() + offset.at(0x606c), 1);
    if (!commands[commands_per_axis * i].set_value(i % 2 ? -.5 : .5))
      return 5;
  }
  complete = true;
  terminal_domains[1].bytes[0] = 0x01;
  terminal_domains[2].bytes[0] = 0x08;
  pdo::write_u16(terminal_domains[3].bytes.data() + 8, 0);
  read_cycle();
  hw.write(rclcpp::Time(0), period);
  if (enabled == 4 &&
      (state_value("top_motor/position_counts") != 50. ||
       state_value("top_motor/velocity_counts_s") != 1. ||
       state_value("top_motor/commanded_mode") != 9. ||
       state_value("top_motor/target_velocity_counts_s") != (inhibited ? 0. : -500.) ||
       state_value("el1124_8/pdo_valid") != 1. ||
       state_value("el1124_9/pdo_valid") != 1. ||
       state_value("el1124_8/input_4") != 0. ||
       state_value("el1124_9/input_4") != 1. ||
       state_value("digital_inputs/button_1") != 1. ||
       state_value("backboard_pitch/valid") != 0. ||
       hw.prepare_command_mode_switch({"backboard_pitch/velocity"}, keys) != Result::ERROR ||
       (inhibited && !std::isnan(state_value("top_motor/torque_nm")))))
    return 33;
  for (unsigned i = 0; i < enabled; ++i) {
    auto &offset = slaves[i].offsets;
    const auto torque_offset =
        inhibited ? 0 : std::array{100, -200, 0, 0}[i];
    if (pdo::read_u16(domain.bytes.data() + offset.at(0x6040)) !=
            (inhibited ? 0 : 15) ||
        pdo::read_s32(domain.bytes.data() + offset.at(0x60ff)) !=
            (inhibited ? 0 : (i % 2 ? -500 : 500)) ||
        pdo::read_s16(domain.bytes.data() + offset.at(0x60b2)) != torque_offset)
      return 6;
  }
  if (enabled == 4) {
    auto *elm_data = terminal_domains[0].bytes.data();
    auto *primary_data = terminal_domains[5].bytes.data();
    auto *secondary_data = terminal_domains[6].bytes.data();
    const std::array counts{-1000, 2000, -3000, 4000};
    const std::array second_volts{3.5f, -4.5f, 5.5f, -6.5f};
    for (size_t i = 0; i < counts.size(); ++i) {
      pdo::write_u16(elm_data + i * 8, 1);
      pdo::write_s32(elm_data + i * 8 + 4, counts[i]);
      pdo::write_u32(secondary_data + i * 6 + 2,
                     std::bit_cast<uint32_t>(second_volts[i]));
    }
    for (size_t i = 0; i < 8; ++i) {
      pdo::write_u16(primary_data + i * 6, 0);
      pdo::write_u32(primary_data + i * 6 + 2,
                     std::bit_cast<uint32_t>(static_cast<float>(i + 1)));
    }
    read_cycle();
    for (size_t i = 0; i < counts.size(); ++i)
      pdo::write_u16(elm_data + i * 8, 0x4001);
    read_cycle();
    const auto near = [](double value, double expected) {
      return std::abs(value - expected) < 1e-12;
    };
    if (std::any_of(states.begin(), states.end(), [](const auto &interface) {
          return interface.get_name().starts_with("ed3078_");
        }) ||
        state_value("left_force_plate/live_mask") != 63. ||
        state_value("right_force_plate/live_mask") != 63. ||
        state_value("left_force_plate/valid") != 1. ||
        state_value("right_force_plate/valid") != 1. ||
        !std::isfinite(state_value("G5Test/read_time")))
      return 42;
    const std::array left{4., 2., 3., 3.98, 5.04, 6.};
    for (size_t i = 0; i < left.size(); ++i)
      if (!near(state_value(std::string("left_force_plate/") +
                            riser_hardware::ForcePlate::fields[i]), left[i]))
        return 43;
    if (!near(state_value("right_force_plate/force.x"), 7.) ||
        !near(state_value("right_force_plate/force.y"), 8.))
      return 44;
    for (size_t i = 0; i < counts.size(); ++i) {
      const auto volts = counts[i] * 1.28e-6;
      if (!near(state_value(std::string("elm3604_5/") +
                            riser_hardware::Elm3604::fields[i]), volts) ||
          !near(state_value(std::string("right_force_plate/") +
                            riser_hardware::ForcePlate::fields[i + 2]),
                second_ed ? second_volts[i] : volts))
        return 44;
      pdo::write_u16(elm_data + i * 8, 0x8001);
    }
    pdo::write_u16(elm_data + 3 * 8, 0x8201); // ELM channel 4 underrange.
    read_cycle();
    if (state_value("left_force_plate/valid") != 1. ||
        state_value("right_force_plate/valid") != second_ed ||
        !std::isnan(state_value("elm3604_5/input_4_v")) ||
        !near(state_value("elm3604_5/input_3_v"), -.00384))
      return 45;
    for (size_t i = 0; i < counts.size(); ++i)
      pdo::write_u16(elm_data + i * 8, 0xc001);
    pdo::write_u16(primary_data + 7 * 6, 0x4000);
    read_cycle();
    if (state_value("left_force_plate/valid") != 1. ||
        state_value("right_force_plate/valid") != 0. ||
        !std::isnan(state_value("right_force_plate/force.y")))
      return 46;

    const std::vector<std::string> gpio_keys{"ed4072_7/output_1_v", "el2124_10/output_4"};
    if (hw.perform_command_mode_switch(gpio_keys, {}) != Result::OK ||
        !set_command(gpio_keys[0], -3.5) || !set_command(gpio_keys[1], 1.))
      return 34;
    read_cycle();
    hw.write(rclcpp::Time(0), period);
    if (state_value("ed4072_7/output_1_sent_v") != (inhibited ? 0. : -3.5) ||
        state_value("el2124_10/output_4_sent") != (inhibited ? 0. : 1.) ||
        std::bit_cast<float>(pdo::read_u32(terminal_domains[3].bytes.data())) !=
            (inhibited ? 0.f : -3.5f) ||
        terminal_domains[4].bytes[0] != (inhibited ? 0 : 8))
      return 35;
    // An ED4072 field-supply warning and an invalid EL2124 request each
    // latch zero on the corresponding output module.
    pdo::write_u16(terminal_domains[3].bytes.data() + 8, 0x0020);
    if (!set_command(gpio_keys[1], NAN))
      return 36;
    read_cycle();
    hw.write(rclcpp::Time(0), period);
    if (state_value("ed4072_7/output_1_sent_v") != 0. ||
        state_value("el2124_10/output_4_sent") != 0. ||
        state_value("ed4072_7/output_fault") != (inhibited ? 0. : 1.) ||
        state_value("el2124_10/output_fault") != (inhibited ? 0. : 1.) ||
        hw.perform_command_mode_switch({}, gpio_keys) != Result::OK)
      return 37;
  }
  if (inhibited) {
    read_cycle();
    for (unsigned i = 0; i < enabled; ++i) {
      const auto velocity = std::find_if(states.begin(), states.end(), [&](const auto &s) {
        return s.get_name() == keys[i];
      });
      if (velocity == states.end() ||
          velocity->get_optional().value_or(NAN) != (i % 2 ? -.5 : .5))
        return 28;
    }
  }
  if (pitch_state(0) || pitch_state(1) || pitch_state(2) ||
      hw.prepare_command_mode_switch({angular_rate}, keys) != Result::ERROR)
    return 11;
  if (calibrated) {
    auto calibration = keys;
    for (unsigned i = 0; i < enabled; ++i) {
      const auto motor = keys[i].substr(0, keys[i].find('/'));
      calibration.push_back(motor + "/calibration_midpoint");
      calibration.push_back(motor + "/calibration_half_travel");
    }
    if (hw.perform_command_mode_switch(calibration, keys) != Result::OK ||
        !commands[0].set_value(0.) ||
        !commands[1].set_value(inhibited ? 0. : .05) || !commands[2].set_value(.06))
      return 20;
    if (enabled == 4 &&
        (!set_command("top_motor/velocity", 0.) ||
         !set_command("top_motor/calibration_midpoint", inhibited ? 0. : .05) ||
         !set_command("top_motor/calibration_half_travel", .332)))
      return 38;
    read_cycle();
    using namespace riser_kinematics;
    Axis model;
    if (model.configure(canonical_geometry()[FootPitch], {-0.45, 0.20}) != Error::None)
      return 12;
    const double slope = -model.forward(0).jacobian;
    if (slope <= 0 || pitch_state(2) != 1 ||
        (!inhibited && (std::abs(pitch_state(0)) > 1e-10 ||
                        std::abs(pitch_state(1) - .001 / slope) > 1e-10)) ||
        hw.prepare_command_mode_switch({angle, angular_rate}, calibration) != Result::ERROR ||
        hw.prepare_command_mode_switch({angle, keys.front()}, calibration) != Result::ERROR ||
        hw.prepare_command_mode_switch({angle}, {}) != Result::ERROR ||
        hw.perform_command_mode_switch({angular_rate}, calibration) != Result::OK)
      return 13;
    if (enabled == 4) {
      const std::string rate = "backboard_pitch/velocity";
      const auto top_feedback = state_value("backboard_pitch/position");
      if (state_value("backboard_pitch/valid") != 1. || !std::isfinite(top_feedback) ||
          (!inhibited && std::abs(top_feedback) > 1e-9) ||
          hw.perform_command_mode_switch({rate}, {}) != Result::OK ||
          hw.prepare_command_mode_switch({"top_motor/velocity"}, {}) != Result::ERROR ||
          !set_command(rate, .04))
        return 39;
      read_cycle();
      hw.write(rclcpp::Time(0), period);
      const auto target = pdo::read_s32(domain.bytes.data() + slaves[3].offsets.at(0x60ff));
      if ((inhibited ? target != 0 : target == 0) ||
          hw.perform_command_mode_switch({}, {rate}) != Result::OK)
        return 40;
    }
    if (!inhibited) {
      auto *target = domain.bytes.data() + slaves[0].offsets.at(0x60ff);
      for (double rate : {-.08, .08}) {
        if (!set_command(angular_rate, rate))
          return 14;
        read_cycle();
        hw.write(rclcpp::Time(0), period);
        if (pdo::read_s32(target) != std::lround(1000 * slope * rate))
          return 15;
      }
      if (hw.perform_command_mode_switch({angle}, {angular_rate}) != Result::OK ||
          !set_command(angle, .01))
        return 16;
      read_cycle();
      hw.write(rclcpp::Time(0), period);
      if (pdo::read_s32(target) != std::lround(2000 * model.forward(-.01).position) ||
          pdo::read_s32(target) <= 0)
        return 17;
      // A discontinuity can invalidate the encoder reference even with a
      // complete working counter and operation-enabled drive feedback.
      auto *encoder = domain.bytes.data() + slaves[0].offsets.at(0x6064);
      pdo::write_s32(encoder, 20);
      read_cycle();
      if (pitch_state(2) != 0)
        return 21;
      pdo::write_s32(encoder, 50);
      read_cycle();
      if (pitch_state(2) != 0)
        return 22;
    } else {
      if (!set_command(angular_rate, .08))
        return 29;
      if (enabled == 4)
        read_cycle();
      hw.write(rclcpp::Time(0), period);
      read_cycle();
      if (pitch_state(2) != 1 || !(pitch_state(1) > 0.) ||
          pdo::read_u16(domain.bytes.data() + slaves[0].offsets.at(0x6040)) != 0 ||
          pdo::read_s32(domain.bytes.data() + slaves[0].offsets.at(0x60ff)) != 0)
        return 29;
    }
  }
  if (enabled == 3) {
    const std::string ml = "ml_angle/velocity";
    if (hw.prepare_command_mode_switch({ml}, keys) != Result::ERROR)
      return 26;
    const std::vector<std::string> calibration{
        keys[1], keys[2], "hip_motor/calibration_midpoint",
        "hip_motor/calibration_half_travel", "torso_motor/calibration_midpoint",
        "torso_motor/calibration_half_travel"};
    if (hw.perform_command_mode_switch(calibration, keys) != Result::OK)
      return 26;
    for (unsigned i : {1U, 2U}) {
      if (!commands[commands_per_axis * i].set_value(0.) ||
          !commands[commands_per_axis * i + 1].set_value(inhibited ? 0. : .05) ||
          !commands[commands_per_axis * i + 2].set_value(.06))
        return 26;
    }
    read_cycle();
    if (hw.prepare_command_mode_switch({ml}, {}) != Result::ERROR ||
        hw.perform_command_mode_switch({ml}, calibration) != Result::OK ||
        !set_command(ml, .02))
      return 26;
    hw.write(rclcpp::Time(0), period);
    const auto target = [&](unsigned i) {
      return pdo::read_s32(domain.bytes.data() + slaves[i].offsets.at(0x60ff));
    };
    if (inhibited ? (target(1) != 0 || target(2) != 0)
                  : (target(1) <= 0 || target(1) != target(2)))
      return 27;
    if (inhibited) {
      read_cycle();
      const auto rate = std::find_if(states.begin(), states.end(), [&](const auto &s) {
        return s.get_name() == ml;
      });
      if (rate == states.end() || !(rate->get_optional().value_or(0.) > 0.))
        return 30;
    } else {
      pdo::write_s32(domain.bytes.data() + slaves[1].offsets.at(0x6064), 54);
      read_cycle();
      hw.write(rclcpp::Time(0), period);
      const auto separation = std::find_if(
          states.begin(), states.end(), [](const auto &state) {
            return state.get_name() == "ml_angle/separation_limit";
          });
      if (separation == states.end() ||
          separation->get_optional().value_or(0.) != 1. ||
          target(1) <= 0 || target(1) != target(2))
        return 27;
    }
  }
  const auto previous_tick = application_ns;
  std::this_thread::sleep_until(tick() + std::chrono::milliseconds(3));
  read_cycle();
  const auto elapsed_ns = application_ns - previous_tick;
  if (elapsed_ns < 3000000 || elapsed_ns % 1000000 != 0)
    return 31;
  std::this_thread::sleep_until(tick() + std::chrono::milliseconds(1));
  hw.write(rclcpp::Time(0), period);
  if (reference_ns < application_ns + 1000000 ||
      pdo::read_u16(domain.bytes.data() + slaves[0].offsets.at(0x6040)) !=
          (inhibited ? 0 : riser_hardware::kShutdownWord))
    return 32;
  complete = false;
  read_cycle();
  hw.write(rclcpp::Time(0), period);
  if (pitch_state(0) || pitch_state(1) || pitch_state(2) ||
      hw.prepare_command_mode_switch({angular_rate}, {angle}) != Result::ERROR)
    return 18;
  for (unsigned i = 0; i < enabled; ++i)
    if (pdo::read_s32(domain.bytes.data() + slaves[i].offsets.at(0x60ff)) != 0)
      return 7;
  if (hw.on_deactivate(state) != Callback::SUCCESS ||
      hw.on_cleanup(state) != Callback::SUCCESS)
    return 8;
  return 0;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  for (unsigned n : {1U, 3U, 4U})
    for (bool inhibited : {true, false})
      for (bool calibrated : {true, false}) {
        if (n == 3 && calibrated)
          continue;
        const int result = exercise(n, inhibited, calibrated);
        if (result)
          return result;
      }
  if (const int result = exercise(4, true, false, true))
    return result;
  riser_hardware::G5Axis torso, hip;
  riser_hardware::LateralPair ml;
  ml.axes = {&torso, &hip};
  ml.lower = -.18;
  ml.upper = .18;
  ml.rate = .05;
  ml.max_separation = .01;
  if (ml.mapping.configure("1.65 .56 .50 .28 .16 .14 .54", {ml.lower, ml.upper}) !=
      riser_kinematics::Error::None)
    return 23;
  for (auto *axis : ml.axes) {
    axis->ready_ = 2.;
    axis->position_ = .07;
    axis->velocity_ = 0.;
    axis->reverse_limit_ = axis->forward_limit_ = 0.;
  }
  ml.read();
  if (ml.valid)
    return 24;
  for (auto *axis : ml.axes) {
    axis->calibration_midpoint = .05;
    axis->calibration_half_travel = .08;
  }
  ml.command = .02;
  ml.read();
  ml.stage(.1);
  if (!ml.valid || ml.position <= 0. || torso.command_ <= 0. ||
      torso.command_ != hip.command_)
    return 24;
  hip.forward_limit_ = 1.;
  ml.read();
  ml.stage(.1);
  if (!ml.forward || torso.command_ || hip.command_)
    return 25;
  hip.forward_limit_ = 0.;
  hip.position_ += .011;
  ml.command = -.02;
  ml.read();
  ml.stage(.1);
  if (!ml.valid || !ml.separation_limit || torso.command_ >= 0. ||
      torso.command_ != hip.command_)
    return 25;

  riser_hardware::Elm3604 elm;
  elm.domain = &domain;
  elm.slave = &slaves[0];
  elm.data = domain.bytes.data();
  elm.status = {1, 9, 17, 33};
  elm.sample = {5, 13, 21, 37};
  elm.timestamp_lo = 25;
  elm.timestamp_hi = 29;
  pdo::write_u32(domain.bytes.data() + elm.timestamp_lo, 0xfedcba98);
  pdo::write_u32(domain.bytes.data() + elm.timestamp_hi, 0x76543210);
  complete = true;
  for (unsigned i = 0; i < elm.sample.size(); ++i) {
    pdo::write_u16(domain.bytes.data() + elm.status[i], 1);
    pdo::write_s32(domain.bytes.data() + elm.sample[i], -10 + static_cast<int>(i));
  }
  elm.read(true, true);
  for (const auto offset : elm.status)
    pdo::write_u16(domain.bytes.data() + offset, 0x5001); // Counter and diagnostic notice.
  elm.read(true, true);
  if (elm.counter_delta[0] != 1 ||
      elm.raw_counts[3] != -7 || elm.headers[3] != 0x5001 ||
      elm.timestamp.lo != 0xfedcba98 || elm.timestamp.hi != 0x76543210 ||
      elm.volts[0] != -10 * 1.28e-6 || elm.volts[3] != -7 * 1.28e-6)
    return 9;
  elm.read(true, true);
  if (!std::isnan(elm.volts[1]) || elm.counter_delta[1] != 0)
    return 10;
  for (const auto offset : elm.status)
    pdo::write_u16(domain.bytes.data() + offset, 0x9001);
  pdo::write_u16(domain.bytes.data() + elm.status[2], 0x9201); // X3 underrange.
  elm.read(true, true);
  if (!std::isnan(elm.volts[2]) || elm.headers[2] != 0x9201)
    return 19;
  riser_hardware::El1124 digital;
  digital.domain = &domain;
  digital.slave = &slaves[0];
  digital.data = domain.bytes.data();
  digital.bits = {0, 1, 2, 3};
  domain.bytes[0] = 0xf0; // Unused bits can be high while all inputs are low.
  digital.read(true);
  if (digital.values != std::array<double, 4>{0., 0., 0., 0.})
    return 26;
  domain.bytes[0] = 0xf1;
  digital.read(true);
  if (digital.values != std::array<double, 4>{1., 0., 0., 0.})
    return 26;
  complete = false;
  digital.read(true);
  if (!std::all_of(digital.values.begin(), digital.values.end(),
                   [](double value) { return std::isnan(value); }))
    return 26;
  rclcpp::shutdown();
}
