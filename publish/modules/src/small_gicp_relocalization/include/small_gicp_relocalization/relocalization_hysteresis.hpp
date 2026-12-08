#pragma once

#include <cstdint>

namespace small_gicp_relocalization
{

inline bool initialSeedMayBeReplaced(
  double seed_age, double retry_period, bool have_primary_candidate, double primary_age)
{
  return seed_age >= retry_period &&
    (!have_primary_candidate || primary_age >= 1.0 || seed_age >= 6.0);
}

inline bool localizedFailureKeepsValidity(
  std::uint32_t consecutive_failures, std::uint32_t max_consecutive_failures,
  double elapsed_since_success, double validity_timeout)
{
  return consecutive_failures < max_consecutive_failures &&
         elapsed_since_success <= validity_timeout;
}

}  // namespace small_gicp_relocalization
