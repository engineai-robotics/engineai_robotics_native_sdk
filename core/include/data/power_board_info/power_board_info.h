#pragma once

namespace data {

class PowerBoardInfo {
 public:
  PowerBoardInfo() = default;
  ~PowerBoardInfo() = default;
  bool enable{false};
  float percentage{100.0f};
  float voltage{0.0f};
  float current{0.0f};
  float current_limit{0.0f};
  int error_code{0};
};

}  // namespace data
