#include "../src/g5_axis.hpp"
#include <array>

int main() {
  using namespace riser_hardware;
  alignas(uint32_t) std::array<uint8_t, 128> domain_bytes{};
  for (unsigned base : {0U, 32U, 64U, 96U}) {
    G5Axis a;
    a.cw_ = base;
    a.mode_ = base + 2;
    a.display_ = base + 3;
    a.target_ = base + 4;
    a.sw_ = base + 8;
    a.pos_ = base + 12;
    a.vel_ = base + 16;
    a.dio_ = base + 20;
    a.torque_offset = base + 24;
    a.fault_offset = base + 26;
    a.torque_offset_cmd_ = base + 29;
    a.rated_torque = 1.3;
    a.calibration_midpoint = .25;
    a.calibration_half_travel = 2.;
    a.torque_angle_rel.fwd_coeff_ = {.13, .26, .39, .52};
    a.torque_angle_rel.rev_coeff_ = {.13, .26, .39, -.52};
    auto *data = domain_bytes.data();
    const auto staged_torque = [&] {
      uint16_t encoded;
      std::memcpy(&encoded, data + a.torque_offset_cmd_, sizeof(encoded));
      return EC_READ_S16(&encoded);
    };
    EC_WRITE_U16(data + a.sw_, 0x27);
    EC_WRITE_S8(data + a.display_, 9);
    EC_WRITE_S32(data + a.pos_, -100);
    EC_WRITE_S16(data + a.torque_offset, -500);
    ec_slave_config_state_t slave{};
    slave.operational = 1;
    ec_domain_state_t domain{};
    domain.wc_state = EC_WC_COMPLETE;
    auto read = [&](bool healthy = true) {
      a.read(data, healthy, slave, domain, std::chrono::milliseconds(1), .001,
             1000000, false, 100, 100, 1);
    };
    read();
    a.stage(data, false, false, 1, 100);
    if (a.ready_ != 2 || EC_READ_U16(data + a.cw_) != 15 ||
        EC_READ_S32(data + a.target_) != 0 ||
        staged_torque() != 0)
      return 6;
    a.claimed_ = true;
    a.command_ = 0.;
    const uint32_t startup_switch = base < 64 ? 1 : 2;
    EC_WRITE_U32(data + a.dio_, startup_switch);
    read();
    a.stage(data, false, false, 1, 100);
    if (EC_READ_S32(data + a.target_) != 0 ||
        staged_torque() != (startup_switch == 1 ? -600 : 200))
      return 13;
    for (uint32_t mask = 0; mask < 4; ++mask) {
      EC_WRITE_U32(data + a.dio_, mask | (1u << 26));
      read();
      if (!a.feedback_valid || a.position_ != -1 || a.torque_nm != -.65 ||
          a.digital_inputs != (mask | (1u << 26)) ||
          a.reverse_limit_ != (mask & 1) ||
          a.forward_limit_ != ((mask >> 1) & 1) || !std::isnan(a.unknown_brake))
        return 1;
      for (int sign : {-1, 1}) {
        EC_WRITE_U32(data + a.dio_, 0);
        read();
        a.command_ = 0;
        a.stage(data, false, false, 1, 100);
        a.command_ = sign * .5;
        a.stage(data, false, false, 1, 100);
        EC_WRITE_U32(data + a.dio_, mask);
        read();
        a.stage(data, false, false, 1, 100);
        const auto expected = mask & (sign < 0 ? 1 : 2) ? 0 : sign * 50;
        const auto expected_torque = sign > 0 ? 200 : -600;
        if (EC_READ_S32(data + a.target_) != expected ||
            EC_READ_U16(data + a.cw_) != 15 ||
            staged_torque() != expected_torque)
          return 2;
        a.command_ = 0.;
        a.stage(data, false, false, 1, 100);
        if (EC_READ_S32(data + a.target_) != 0 ||
            staged_torque() != expected_torque)
          return 14;
      }
    }
    EC_WRITE_U32(data + a.dio_, 0);
    read();
    a.command_ = 0.;
    a.stage(data, false, false, 1, 100);
    a.command_ = .5;
    a.calibrating = true;
    a.stage(data, false, false, 1, 100);
    if (EC_READ_S32(data + a.target_) != 50 || staged_torque() != 400)
      return 10;
    a.calibrating = false;
    a.calibration_midpoint = NAN;
    a.command_ = -.5;
    a.stage(data, false, false, 1, 100);
    if (staged_torque() != -400)
      return 12;
    a.command_ = .5;
    a.torque_angle_rel.fwd_coeff_ = {0., 0., 0., 2.6};
    a.stage(data, false, false, 1, 100);
    if (staged_torque() != 1000)
      return 11;
    a.claimed_ = false;
    a.stage(data, false, false, 1, 100);
    if (EC_READ_U16(data + a.cw_) != 15 || EC_READ_S32(data + a.target_) != 0 ||
        staged_torque() != 0)
      return 7;
    a.claimed_ = true;
    a.command_ = 0.;
    a.write_torque_offset(data, 1000);
    a.stage(data, false, true, 1, 100);
    if (EC_READ_U16(data + a.cw_) != kShutdownWord ||
        EC_READ_S32(data + a.target_) != 0 ||
        staged_torque() != 0)
      return 8;
    a.write_torque_offset(data, 1000);
    a.stage(data, true, false, 1, 100);
    if (EC_READ_U16(data + a.cw_) || EC_READ_S32(data + a.target_) ||
        staged_torque())
      return 3;
    EC_WRITE_U16(data + a.sw_, 0x23);
    read();
    if (a.host_fault != 4 || a.ready_ != 0)
      return 9;
    a.guard_.reset();
    EC_WRITE_U16(data + a.sw_, 8);
    EC_WRITE_U16(data + a.fault_offset, 0x2310);
    read();
    if (!a.host_fault || a.fault_code != 0x2310 || a.ready_ != 0)
      return 4;
    read(false);
    a.stage(data, false, false, 1, 100);
    if (a.feedback_valid || EC_READ_U16(data + a.cw_) != kShutdownWord ||
        EC_READ_S32(data + a.target_) || staged_torque())
      return 5;
  }
}
