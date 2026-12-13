/** @file
 * @brief Depth conventions used by the buoy controller.
 */
#pragma once

#include <algorithm>
#include <cmath>

namespace auv_buoy_vision_control
{

/**
 * @brief Map a reported z coordinate to depth, positive down.
 * @param pose_z_m Position along the source z axis in metres.
 * @param scale Signed conversion factor. Use -1 for a positive-up z axis.
 * @param offset_m Reference correction in metres, added after scaling.
 * @return Finite depth clamped to zero or the non-finite conversion result.
 */
inline double pose_z_to_positive_down_depth(
  const double pose_z_m,
  const double scale,
  const double offset_m)
{
  const double converted_depth_m = scale * pose_z_m + offset_m;
  if (!std::isfinite(converted_depth_m)) {
    return converted_depth_m;
  }
  return std::max(0.0, converted_depth_m);
}

}  // namespace auv_buoy_vision_control
