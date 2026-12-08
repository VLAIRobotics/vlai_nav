#pragma once

#include <cmath>

namespace bringup
{

inline bool localizationStatusHeartbeatIsFresh(
  bool received, double age_sec, double timeout_sec)
{
  return received && std::isfinite(age_sec) && age_sec >= 0.0 &&
         std::isfinite(timeout_sec) && timeout_sec > 0.0 && age_sec <= timeout_sec;
}

}  // namespace bringup
