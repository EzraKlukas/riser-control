#pragma once

#include <cstdint>
#include <cstring>
#include <ecrt.h>

namespace riser_hardware::pdo {

// Packed PDO fields can start at any byte. IgH's macros use typed pointers.
inline uint16_t read_u16(const uint8_t *data) {
  uint16_t encoded;
  std::memcpy(&encoded, data, sizeof(encoded));
  return EC_READ_U16(&encoded);
}

inline int16_t read_s16(const uint8_t *data) {
  return static_cast<int16_t>(read_u16(data));
}

inline uint32_t read_u32(const uint8_t *data) {
  uint32_t encoded;
  std::memcpy(&encoded, data, sizeof(encoded));
  return EC_READ_U32(&encoded);
}

inline int32_t read_s32(const uint8_t *data) {
  return static_cast<int32_t>(read_u32(data));
}

inline void write_u16(uint8_t *data, uint16_t value) {
  uint16_t encoded;
  EC_WRITE_U16(&encoded, value);
  std::memcpy(data, &encoded, sizeof(encoded));
}

inline void write_s16(uint8_t *data, int16_t value) {
  write_u16(data, static_cast<uint16_t>(value));
}

inline void write_u32(uint8_t *data, uint32_t value) {
  uint32_t encoded;
  EC_WRITE_U32(&encoded, value);
  std::memcpy(data, &encoded, sizeof(encoded));
}

inline void write_s32(uint8_t *data, int32_t value) {
  write_u32(data, static_cast<uint32_t>(value));
}

} // namespace riser_hardware::pdo
