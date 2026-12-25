#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>

#include <depthimage_to_laserscan_slice/depthimage_to_laserscan_slice.hpp>

using depthimage_to_laserscan_slice::DepthimageToLaserscanSlice;

namespace {

constexpr int kWidth = 40;
constexpr int kHeight = 30;

constexpr double kFx = 30.0;
constexpr double kFy = 30.0;
// lens centre in the middle of the image
constexpr double kMiddleCx = (kWidth - 1) / 2.0;
constexpr double kMiddleCy = (kHeight - 1) / 2.0;

DepthimageToLaserscanSlice make_converter(double pitch = 0.0,
                                          double cx = kMiddleCx,
                                          double cy = kMiddleCy) {
  DepthimageToLaserscanSlice c(kWidth, kHeight, kFx, kFy, cx, cy, 1000.0);
  c.set_height(-0.1, 0.1);
  c.set_range(0.2, 6.0);
  c.set_optical_axis_pitch(pitch);
  return c;
}

std::vector<uint16_t> random_depth(unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> dist(0, 7000);
  std::vector<uint16_t> depth(kWidth * kHeight);
  for (auto &d : depth) d = dist(rng);
  return depth;
}

// Ranges computed the slow way: project every pixel, keep the minimum range per
// column inside the height and range limits, and give each ray the range of the
// column with the nearest angle.
// The camera is upside down and rotated by `pitch` about its x axis.
std::vector<float> reference_ranges(const std::vector<uint16_t> &depth,
                                    const std::vector<float> &ray_angles,
                                    double pitch = 0.0) {
  std::vector<double> column_ranges(kWidth, INFINITY);
  std::vector<double> column_angles(kWidth);
  for (int col = 0; col < kWidth; ++col) {
    for (int row = 0; row < kHeight; ++row) {
      const double d = depth[row * kWidth + col] / 1000.0;
      // the left of the image is the right of the robot, the top is down
      const double right = -(col - kMiddleCx) / kFx;
      const double down = -(row - kMiddleCy) / kFy;
      const double x = down * std::sin(pitch) + std::cos(pitch);
      const double z = d * (std::sin(pitch) - down * std::cos(pitch));
      const double range = d * std::hypot(x, right);
      if (row == kHeight - 1 - kHeight / 2)
        column_angles[col] = std::atan2(-right, x);
      if (-0.1 < z && z < 0.1 && 0.2 < range && range < 6.0)
        column_ranges[col] = std::min(column_ranges[col], range);
    }
  }
  std::vector<float> ranges;
  for (const double angle : ray_angles) {
    int nearest = 0;
    for (int col = 1; col < kWidth; ++col) {
      if (std::abs(column_angles[col] - angle) <
          std::abs(column_angles[nearest] - angle))
        nearest = col;
    }
    ranges.push_back(column_ranges[nearest]);
  }
  return ranges;
}

void expect_same_ranges(const std::vector<float> &ranges,
                        const std::vector<float> &expected) {
  ASSERT_EQ(ranges.size(), expected.size());
  int finite = 0;
  for (size_t i = 0; i < ranges.size(); ++i) {
    if (std::isinf(expected[i])) {
      EXPECT_TRUE(std::isinf(ranges[i])) << "ray " << i;
    } else {
      EXPECT_NEAR(ranges[i], expected[i], 1e-5) << "ray " << i;
      ++finite;
    }
  }
  EXPECT_GT(finite, kWidth / 2);
}

// Depth image of a flat wall, `distance` ahead of the upside-down camera at the
// lens centre and turned by `yaw`, as a camera with this lens centre sees it.
std::vector<uint16_t> wall_depth(double distance, double yaw, double cx) {
  std::vector<uint16_t> depth(kWidth * kHeight);
  for (int col = 0; col < kWidth; ++col) {
    const double y = (col - cx) / kFx;  // left of the robot, at 1 m ahead
    const double z = distance * std::cos(yaw) /
                     (std::cos(yaw) + y * std::sin(yaw));
    for (int row = 0; row < kHeight; ++row)
      depth[row * kWidth + col] = std::lround(z * 1000);
  }
  return depth;
}

std::vector<float> convert(const DepthimageToLaserscanSlice &converter,
                           const std::vector<uint16_t> &depth) {
  std::vector<float> ranges;
  converter.convert(reinterpret_cast<const uint8_t *>(depth.data()),
                    kWidth * sizeof(uint16_t), ranges);
  return ranges;
}

}  // namespace

TEST(DepthimageToLaserscanSlice, MatchesReference) {
  auto converter = make_converter();
  const auto depth = random_depth(1);
  expect_same_ranges(convert(converter, depth),
                     reference_ranges(depth, *converter.angles()));
}

TEST(DepthimageToLaserscanSlice, PaddedRowsGiveTheSameRanges) {
  const auto converter = make_converter();
  const auto depth = random_depth(2);
  std::vector<float> contiguous_ranges;
  converter.convert(reinterpret_cast<const uint8_t *>(depth.data()),
                    kWidth * sizeof(uint16_t), contiguous_ranges);

  // An odd padding leaves every other row unaligned for uint16_t.
  for (const size_t padding : {6, 7}) {
    SCOPED_TRACE(padding);
    const size_t padded_step = kWidth * sizeof(uint16_t) + padding;
    std::vector<uint8_t> padded(padded_step * kHeight, 0xff);
    for (int v = 0; v < kHeight; ++v) {
      std::memcpy(padded.data() + v * padded_step, depth.data() + v * kWidth,
                  kWidth * sizeof(uint16_t));
    }
    std::vector<float> padded_ranges;
    converter.convert(padded.data(), padded_step, padded_ranges);
    EXPECT_EQ(contiguous_ranges, padded_ranges);
  }
}

TEST(DepthimageToLaserscanSlice, AppliesOpticalAxisPitch) {
  const double pitch = 0.1;
  auto converter = make_converter(pitch);
  const auto depth = random_depth(3);
  const auto expected = reference_ranges(depth, *converter.angles(), pitch);
  // Make sure the pitch changes the result, so the check below means something.
  ASSERT_NE(expected, reference_ranges(depth, *converter.angles()));
  expect_same_ranges(convert(converter, depth), expected);
}

// The readers of the scan reverse the ranges and keep the angles.
TEST(DepthimageToLaserscanSlice, AnglesAreEvenAndSymmetric) {
  for (const double cx : {kMiddleCx, 16.0, 24.5}) {
    SCOPED_TRACE(cx);
    auto converter = make_converter(0.0, cx);
    const auto &angles = *converter.angles();
    ASSERT_EQ(angles.size(), static_cast<size_t>(kWidth));
    const double side = std::max(cx, kWidth - 1 - cx);
    EXPECT_NEAR(angles.front(), std::atan(side / kFx), 1e-6);
    for (int i = 0; i < kWidth; ++i) {
      EXPECT_NEAR(angles[i], -angles[kWidth - 1 - i], 1e-6) << "ray " << i;
      EXPECT_NEAR(angles[i], angles[0] * (1 - 2.0 * i / (kWidth - 1)), 1e-6)
          << "ray " << i;
    }
  }
}

// A turned wall gives another range on the left than on the right, so both a
// mirrored scan and a wrong lens centre show up.
TEST(DepthimageToLaserscanSlice, OffCentreLensMeasuresTheWall) {
  const double distance = 2.0, yaw = 0.3;
  for (const double cx : {kMiddleCx, 16.0, 24.5}) {
    SCOPED_TRACE(cx);
    auto converter = make_converter(0.0, cx);
    const auto &angles = *converter.angles();
    const auto ranges = convert(converter, wall_depth(distance, yaw, cx));
    const double left = std::atan((kWidth - 1 - cx) / kFx);
    const double right = -std::atan(cx / kFx);
    const double increment = angles[0] - angles[1];
    for (int i = 0; i < kWidth; ++i) {
      if (angles[i] > left + increment || angles[i] < right - increment) {
        EXPECT_TRUE(std::isinf(ranges[i])) << "ray " << i;
      } else if (left > angles[i] && angles[i] > right) {
        const double expected =
            distance * std::cos(yaw) / std::cos(angles[i] - yaw);
        // The nearest column is up to 0.017 rad away.
        EXPECT_NEAR(ranges[i], expected, 0.05) << "ray " << i;
      }
    }
  }
}

// The height limits count from the lens centre, also when it is off the middle.
TEST(DepthimageToLaserscanSlice, OffCentreLensKeepsTheHeight) {
  const double cy = 18.0;
  auto converter = make_converter(0.0, kMiddleCx, cy);
  // At 1.5 m, +-0.1 m is +-2 rows about the lens centre.
  for (int row = 0; row < kHeight; ++row) {
    std::vector<uint16_t> depth(kWidth * kHeight, 0);
    for (int col = 0; col < kWidth; ++col) depth[row * kWidth + col] = 1500;
    const auto ranges = convert(converter, depth);
    EXPECT_EQ(std::isfinite(ranges[kWidth / 2]), std::abs(row - cy) < 1.99)
        << "row " << row;
  }
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
