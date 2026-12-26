// The colour exposure settings file as the camera node reads it, the frame
// period cap and the page's limits (color_exposure.hpp).

#include <string>

#include <gtest/gtest.h>

#include "realsense_camera_bringup/color_exposure.hpp"

namespace ce = realsense_camera_bringup::color_exposure;

namespace
{
// Exactly what rover_monitor writes for exposure 120, gain 64: the same text
// is pinned in rover_monitor's test/test_camera_exposure.cpp
// (camera_exposure::format_settings). Change both together.
constexpr char kWrittenByRoverMonitor[] = "exposure=120\ngain=64\n";
}  // namespace

TEST(ColorExposureFile, ReadsWhatRoverMonitorWrites)
{
  const auto settings = ce::parse_settings(kWrittenByRoverMonitor);
  ASSERT_TRUE(settings.has_value());
  EXPECT_EQ(settings->exposure, 120);
  EXPECT_EQ(settings->gain, 64);
}

TEST(ColorExposureFile, ZeroAndSixDigitsAreNumbers)
{
  const auto zero = ce::parse_settings("exposure=1\ngain=0\n");
  ASSERT_TRUE(zero.has_value());
  EXPECT_EQ(zero->exposure, 1);
  EXPECT_EQ(zero->gain, 0);
  const auto big = ce::parse_settings("exposure=999999\ngain=128\n");
  ASSERT_TRUE(big.has_value());
  EXPECT_EQ(big->exposure, 999999);
}

TEST(ColorExposureFile, AnythingElseIsNotUnderstood)
{
  for (const char * text : {
      "",
      "\n",
      "exposure=120\n",                       // no gain
      "gain=64\n",                            // no exposure
      "gain=64\nexposure=120\n",              // other order
      "exposure=120\ngain=64",                // no final newline
      "exposure=120\ngain=64\n\n",            // something after
      "exposure=120\ngain=64\nauto=1\n",      // another key
      "# kept\nexposure=120\ngain=64\n",      // a comment
      " exposure=120\ngain=64\n",             // a space
      "exposure= 120\ngain=64\n",
      "exposure=120 \ngain=64\n",
      "exposure=120\r\ngain=64\n",            // CR
      "exposure=\ngain=64\n",                 // empty value
      "exposure=-1\ngain=64\n",               // sign
      "exposure=+1\ngain=64\n",
      "exposure=12.5\ngain=64\n",             // not whole
      "exposure=1e2\ngain=64\n",
      "exposure=0x10\ngain=64\n",
      "exposure=1234567\ngain=64\n",          // seven digits
      "exposure=120\nexposure=120\ngain=64\n",
      "Exposure=120\ngain=64\n",
      "exposure=120\ngain=64\nexposure=120\ngain=64\nexposure=120\ngain=64\nexposure=1\n",
    })
  {
    EXPECT_FALSE(ce::parse_settings(text).has_value()) << '"' << text << '"';
  }
  // A NUL byte in the middle.
  const std::string with_nul("exposure=12\0\ngain=64\n", 21);
  EXPECT_FALSE(ce::parse_settings(with_nul).has_value());
}

TEST(ColorExposureFile, LongerThanTheLimitIsNotRead)
{
  std::string text = "exposure=1\ngain=1\n";
  EXPECT_TRUE(ce::parse_settings(text).has_value());
  text.insert(0, ce::kMaxSettingsBytes, 'x');
  EXPECT_FALSE(ce::parse_settings(text).has_value());
}

TEST(ColorExposureCap, OneFramePeriodIn100MicrosecondUnits)
{
  // 1 s = 10000 units of 100 us; floor(10000 / fps).
  EXPECT_EQ(ce::frame_period_cap(30), 333);   // 33.3 ms <= 33.33 ms
  EXPECT_EQ(ce::frame_period_cap(15), 666);
  EXPECT_EQ(ce::frame_period_cap(60), 166);
  EXPECT_EQ(ce::frame_period_cap(6), 1666);
  EXPECT_EQ(ce::frame_period_cap(0), 0);
  EXPECT_EQ(ce::frame_period_cap(-30), 0);
  for (int fps : {6, 15, 30, 60, 90}) {
    // Never longer than the frame period.
    EXPECT_LE(ce::frame_period_cap(fps) * 100e-6, 1.0 / fps + 1e-12) << fps;
  }
}

TEST(ColorExposureLimits, CameraRangeCappedAtTheFramePeriod)
{
  // A camera range 1..10000, gain 0..128, at 30 fps.
  const ce::Limits limits = ce::operator_limits(1.0f, 10000.0f, 0.0f, 128.0f, 30);
  EXPECT_TRUE(limits.valid());
  EXPECT_EQ(limits.exposure.min, 1);
  EXPECT_EQ(limits.exposure.max, 333);
  EXPECT_EQ(limits.gain.min, 0);
  EXPECT_EQ(limits.gain.max, 128);
  EXPECT_TRUE(limits.exposure.contains(333));
  EXPECT_FALSE(limits.exposure.contains(334));
  EXPECT_FALSE(limits.exposure.contains(0));
  EXPECT_FALSE(limits.gain.contains(129));
  EXPECT_FALSE(limits.gain.contains(-1));
}

TEST(ColorExposureLimits, CameraMaxBelowTheCapStays)
{
  const ce::Limits limits = ce::operator_limits(3.0f, 200.0f, 16.0f, 248.0f, 30);
  EXPECT_EQ(limits.exposure.min, 3);
  EXPECT_EQ(limits.exposure.max, 200);
  EXPECT_EQ(limits.gain.min, 16);
  EXPECT_EQ(limits.gain.max, 248);
}

TEST(ColorExposureLimits, ExposureNeverBelowOne)
{
  // 0 means "leave the camera's value" to the node, so the page never sets it.
  const ce::Limits limits = ce::operator_limits(0.0f, 100.0f, 0.0f, 128.0f, 30);
  EXPECT_EQ(limits.exposure.min, 1);
}

TEST(ColorExposureLimits, FractionsRoundInwards)
{
  const ce::Limits limits = ce::operator_limits(1.5f, 99.5f, 0.5f, 127.5f, 30);
  EXPECT_EQ(limits.exposure.min, 2);
  EXPECT_EQ(limits.exposure.max, 99);
  EXPECT_EQ(limits.gain.min, 1);
  EXPECT_EQ(limits.gain.max, 127);
}

TEST(ColorExposureLimits, NothingLeftIsInvalid)
{
  // A camera whose shortest exposure is longer than a frame period.
  EXPECT_FALSE(ce::operator_limits(500.0f, 10000.0f, 0.0f, 128.0f, 30).valid());
  // No frame rate: no exposure.
  EXPECT_FALSE(ce::operator_limits(1.0f, 10000.0f, 0.0f, 128.0f, 0).valid());
}
