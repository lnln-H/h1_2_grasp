#include "common/motor_crc_hg.h"
#include <cstring>

void get_crc(unitree_hg::msg::LowCmd &msg) {
  // Official HG layout: 2 mode bytes + 2 zero padding bytes, 35 * 28-byte
  // motor commands, then all four reserve words. Exclude the final CRC word.
  // Do not read a float-containing struct through uint32_t*: that violates
  // strict aliasing and produces wrong CRCs with the current GCC -O3 build.
  std::array<uint32_t, 1 + 35 * 7 + 4> words{};
  words[0] = uint32_t(msg.mode_pr) | (uint32_t(msg.mode_machine) << 8);
  const auto float_bits = [](float value) {
    static_assert(sizeof(float) == sizeof(uint32_t), "HG requires 32-bit floats");
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
  };
  for (size_t i = 0; i < 35; ++i) {
    const auto &motor = msg.motor_cmd[i];
    const size_t offset = 1 + i * 7;
    words[offset] = motor.mode;
    words[offset + 1] = float_bits(motor.q);
    words[offset + 2] = float_bits(motor.dq);
    words[offset + 3] = float_bits(motor.tau);
    words[offset + 4] = float_bits(motor.kp);
    words[offset + 5] = float_bits(motor.kd);
    words[offset + 6] = motor.reserve;
  }
  for (size_t i = 0; i < 4; ++i) {
    words[1 + 35 * 7 + i] = msg.reserve[i];
  }
  msg.crc = crc32_core(words.data(), static_cast<uint32_t>(words.size()));
}

uint32_t crc32_core(uint32_t *ptr, uint32_t len) {
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t CRC32 = 0xFFFFFFFF;
  const uint32_t dwPolynomial = 0x04c11db7;
  for (uint32_t i = 0; i < len; i++) {
    xbit = uint32_t{1} << 31;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32; bits++) {
      if (CRC32 & 0x80000000) {
        CRC32 <<= 1;
        CRC32 ^= dwPolynomial;
      } else
        CRC32 <<= 1;
      if (data & xbit) CRC32 ^= dwPolynomial;

      xbit >>= 1;
    }
  }
  return CRC32;
}
