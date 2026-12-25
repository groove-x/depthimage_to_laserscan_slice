#include "depthimage_to_laserscan_slice/depthimage_to_laserscan_slice.hpp"

#include <algorithm>
#include <cstring>

namespace depthimage_to_laserscan_slice {

DepthimageToLaserscanSlice::DepthimageToLaserscanSlice(int width, int height,
                                                       double fx, double fy,
                                                       double cx, double cy,
                                                       double factor)
    : width_(width),
      height_(height),
      fx_(fx),
      fy_(fy),
      cx_(cx),
      cy_(cy),
      factor_(factor),
      lower_height_(-INFINITY),
      upper_height_(INFINITY),
      lower_range_(0),
      upper_range_(INFINITY),
      optical_axis_pitch_(0) {
  initialize_coefficient();
}

void DepthimageToLaserscanSlice::convert(const uint8_t *depth, size_t step,
                                         std::vector<float> &ranges) const {
  std::vector<float> column_ranges(width_, INFINITY);

  // The image is upside down: walk the pixels from the last one backwards.
  const double *pcoeff = coeff_.data();
  for (int v = 0; v < height_; ++v) {
    const uint8_t *row = depth + (height_ - 1 - v) * step;
    for (int u = 0; u < width_; ++u) {
      // memcpy, because a row is not 2-byte aligned when the step is odd.
      uint16_t d;
      std::memcpy(&d, row + (width_ - 1 - u) * sizeof(uint16_t), sizeof(d));
      auto range = d * *(pcoeff++);
      auto y = d * *(pcoeff++);
      // store minimum range with valid conditions
      if (lower_height_ < y && y < upper_height_ && lower_range_ < range &&
          range < upper_range_ && range < column_ranges[u])
        column_ranges[u] = range;
    }
  }

  ranges.assign(width_, INFINITY);
  for (int i = 0; i < width_; ++i) {
    if (source_columns_[i] >= 0) ranges[i] = column_ranges[source_columns_[i]];
  }
}

void DepthimageToLaserscanSlice::initialize_coefficient() {
  std::vector<double> column_angles(width_, 0);

  // convert() reads the image turned by 180 degrees, so the lens centre is
  // turned too.
  const double cx = width_ - 1 - cx_;
  const double cy = height_ - 1 - cy_;

  coeff_.resize(2 * width_ * height_);
  auto *pcoeff = coeff_.data();
  auto s_pitch = sin(optical_axis_pitch_);
  auto c_pitch = cos(optical_axis_pitch_);
  for (int v = 0; v < height_; ++v) {
    for (int u = 0; u < width_; ++u) {
      auto &range = *(pcoeff++);
      auto &z = *(pcoeff++);

      // camera coordinate
      // (x: right, y: down, z: optical)
      auto x_cam = (u - cx) / fx_ / factor_;
      auto y_cam = (v - cy) / fy_ / factor_;
      auto z_cam = 1.0 / factor_;

      // base coordinate
      // (x: front, y: left, z: up)
      auto x = y_cam * s_pitch + z_cam * c_pitch;
      auto y = -x_cam;
      z = -(y_cam * c_pitch - z_cam * s_pitch);
      range = sqrt(x * x + y * y);
      if (v == int(height_ / 2)) column_angles[u] = atan2(y, x);
    }
  }
  initialize_rays(column_angles);
}

void DepthimageToLaserscanSlice::initialize_rays(
    const std::vector<double> &column_angles) {
  // A LaserScan has evenly spaced rays, and the readers of the upside-down scan
  // reverse the ranges but keep the angles, so the angles must be symmetric.
  // The columns are neither when the lens centre is off the image centre.
  const double max_angle =
      std::max(std::abs(column_angles.front()), std::abs(column_angles.back()));
  const double increment = 2 * max_angle / (width_ - 1);

  angles_ = std::make_shared<std::vector<float>>(width_, 0);
  source_columns_.assign(width_, -1);
  int u = 0;
  for (int i = 0; i < width_; ++i) {
    // from left (positive) to right, as the columns
    const double angle = max_angle - i * increment;
    (*angles_)[i] = angle;
    while (u + 1 < width_ && std::abs(column_angles[u + 1] - angle) <
                                 std::abs(column_angles[u] - angle))
      ++u;
    // The camera sees less on the side that is nearer to the lens centre.
    if (angle <= column_angles.front() + increment / 2 &&
        angle >= column_angles.back() - increment / 2)
      source_columns_[i] = u;
  }
}

}  // namespace depthimage_to_laserscan_slice
