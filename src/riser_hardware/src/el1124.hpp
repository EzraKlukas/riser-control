#pragma once

#include <array>
#include <cmath>
#include <ecrt.h>
#include <stdexcept>

namespace riser_hardware {

struct El1124 {
  static constexpr uint32_t product = 0x04643052;
  inline static constexpr char name[] = "digital_inputs";
  inline static constexpr std::array channels{
      "button_1", "button_2", "button_3", "button_4"};

  std::array<double, channels.size()> values{NAN, NAN, NAN, NAN};
  ec_domain_t *domain = nullptr;
  ec_slave_config_t *slave = nullptr;
  const uint8_t *data = nullptr;
  std::array<unsigned, channels.size()> offsets{}, bits{};

  void configure(ec_master_t *master, unsigned position, uint32_t vendor) {
    domain = ecrt_master_create_domain(master);
    slave = ecrt_master_slave_config(master, 0, position, vendor, product);
    if (!domain || !slave)
      throw std::runtime_error("Cannot configure EL1124 input domain");

    // Read the fixed TxPDO map verified on the terminal: 0x6000:01 to
    // 0x6030:01. Use the returned bit positions even when entries share a byte.
    for (std::size_t i = 0; i < channels.size(); ++i) {
      const int offset = ecrt_slave_config_reg_pdo_entry(
          slave, 0x6000 + 0x10 * i, 1, domain, &bits[i]);
      if (offset < 0)
        throw std::runtime_error("Cannot register EL1124 input PDO");
      offsets[i] = offset;
    }
  }

  void queue() {
    if (domain && ecrt_domain_queue(domain))
      values.fill(NAN);
  }

  void read(bool received) {
    if (!data)
      return;
    ec_domain_state_t state{};
    ec_slave_config_state_t terminal{};
    if (ecrt_domain_process(domain) || !received ||
        ecrt_domain_state(domain, &state) || state.wc_state != EC_WC_COMPLETE ||
        ecrt_slave_config_state(slave, &terminal) || !terminal.operational) {
      values.fill(NAN);
      return;
    }
    for (std::size_t i = 0; i < values.size(); ++i)
      values[i] = EC_READ_BIT(data + offsets[i], bits[i]);
  }
};

} // namespace riser_hardware
