#pragma once

#include <cstdint>

namespace data {

class BatteryInfo {
 public:
  BatteryInfo() = default;
  ~BatteryInfo() = default;

  std::uint8_t soc{0};
  std::uint8_t bms_type{0};
  std::int32_t bms_current{0};
  std::uint32_t total_voltage{0};
  float temp{0.0f};
  std::uint16_t charge_count{0};
  std::uint32_t capacity_remaining{0};
  std::uint32_t protect_word{0};
  std::uint32_t error_word{0};
  std::uint16_t cell_max_voltage{0};
  std::uint16_t cell_min_voltage{0};
  std::uint16_t battery_status{0};
  std::uint16_t cycle_num{0};
  std::uint16_t voltage_diff{0};
  std::uint16_t soh{0};
  std::uint16_t sop{0};
  float ntc0{0.0f};
  float ntc1{0.0f};
  float ntc2{0.0f};
  float ntc3{0.0f};
  float ntc4{0.0f};
  float ntc5{0.0f};
};

}  // namespace data
