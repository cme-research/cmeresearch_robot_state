// Copyright 2026 CME Research
// SPDX-License-Identifier: GPL-3.0-only

#ifndef CMERESEARCH_ROBOT_STATE__STANDSTILL_HPP_
#define CMERESEARCH_ROBOT_STATE__STANDSTILL_HPP_

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace cmeresearch_robot_state
{

// Suffix that marks a drive wheel joint in /joint_states (URDF convention of
// cmeresearch_description, e.g. "front_left_wheel_joint").
static constexpr char WHEEL_JOINT_SUFFIX[] = "_wheel_joint";

inline bool is_wheel_joint(const std::string & name)
{
  const std::string suffix(WHEEL_JOINT_SUFFIX);
  return name.size() >= suffix.size() &&
         name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

inline bool has_wheel_joint(const std::vector<std::string> & names)
{
  for (const auto & n : names) {
    if (is_wheel_joint(n)) {
      return true;
    }
  }
  return false;
}

struct StandstillResult
{
  bool standing_still;
  std::string reason;  // empty when standing_still
};

// Pure stand-still check (no ROS), used to gate an e-stop reset.
//
// `names` / `velocities` are the latest /joint_states message that contained
// at least one wheel joint; `received` says whether such a message was ever
// received and `age_sec` how long ago (receive time, steady clock).
// Standing still = the message is younger than `max_age_sec` and every wheel
// joint reports |velocity| < `velocity_threshold` (rad/s). A wheel joint
// without a velocity entry counts as "not known to stand still".
inline StandstillResult check_standstill(
  bool received,
  const std::vector<std::string> & names,
  const std::vector<double> & velocities,
  double age_sec,
  double velocity_threshold,
  double max_age_sec)
{
  if (!received || !has_wheel_joint(names)) {
    return {false, "no /joint_states with wheel joints received"};
  }
  char buf[160];
  if (age_sec >= max_age_sec) {
    std::snprintf(buf, sizeof(buf), "/joint_states too old (%.2f s >= %.2f s)",
      age_sec, max_age_sec);
    return {false, buf};
  }
  for (size_t i = 0; i < names.size(); ++i) {
    if (!is_wheel_joint(names[i])) {
      continue;
    }
    if (i >= velocities.size() || !std::isfinite(velocities[i])) {
      return {false, "no velocity for " + names[i]};
    }
    if (std::fabs(velocities[i]) >= velocity_threshold) {
      std::snprintf(buf, sizeof(buf), "%s is moving (%.3f rad/s)",
        names[i].c_str(), velocities[i]);
      return {false, buf};
    }
  }
  return {true, ""};
}

}  // namespace cmeresearch_robot_state

#endif  // CMERESEARCH_ROBOT_STATE__STANDSTILL_HPP_
