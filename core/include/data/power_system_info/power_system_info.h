#pragma once

#include "battery_info/battery_info.h"
#include "power_board_info/power_board_info.h"

namespace data {

class PowerSystemInfo {
 public:
  long battery_timestamp = 0;
  BatteryInfo battery_info;
  PowerBoardInfo power_board_info;
};

}  // namespace data
