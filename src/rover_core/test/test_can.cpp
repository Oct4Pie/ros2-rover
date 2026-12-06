#include <gtest/gtest.h>

#include <fstream>
#include <limits>
#include <string>

#include "rover_core/can_protocol.hpp"

using namespace std::chrono_literals;

TEST(CanCodec, ReplaysCandumpRegressionTrace) {
  // Synthetic controller payloads captured on vcan with candump -L. The replay exercises
  // signed rates, a reported fault, short DLC, unrelated ID and counter wrap.
  std::ifstream fixture(FIXTURE_PATH);
  ASSERT_TRUE(fixture);
  const bool valid[] = {true, true, false, false, true};
  const double left[] = {1, 0, 0, 0, 3};
  const double right[] = {-1, 0, 0, 0, 3};
  const unsigned seq[] = {254, 255, 0, 0, 0};
  const unsigned faults[] = {0, 4, 0, 0, 0};
  std::string line;
  unsigned i = 0;
  while (std::getline(fixture, line)) {
    ASSERT_LT(i, std::size(valid));
    const auto id_start = line.rfind(' ') + 1;
    const auto payload = line.find('#') + 1;
    can_frame frame{};
    frame.can_id = std::stoul(line.substr(id_start, payload - id_start - 1), nullptr, 16);
    frame.len = (line.size() - payload) / 2;
    ASSERT_LE(frame.len, sizeof(frame.data));
    for (unsigned byte = 0; byte < frame.len; ++byte) {
      frame.data[byte] = std::stoul(line.substr(payload + byte * 2, 2), nullptr, 16);
    }
    const auto feedback = rover::decode_feedback(frame);
    EXPECT_EQ(feedback.has_value(), valid[i]) << line;
    if (feedback) {
      EXPECT_DOUBLE_EQ(feedback->velocity.left, left[i]);
      EXPECT_DOUBLE_EQ(feedback->velocity.right, right[i]);
      EXPECT_EQ(feedback->sequence, seq[i]);
      EXPECT_EQ(feedback->faults, faults[i]);
    }
    ++i;
  }
  EXPECT_EQ(i, std::size(valid));
}

TEST(CanCodec, PreservesCurvatureUnderSaturation) {
  const auto velocity = rover::inverse_kinematics(1.5, 4.0, 0.32, 0.065);
  EXPECT_DOUBLE_EQ(velocity.right, 16.0);
  EXPECT_NEAR(velocity.left / velocity.right, 0.86 / 2.14, 1e-12);
  const auto frame = rover::encode_command({-1.0, 3.0}, 255);
  const std::uint8_t expected[] = {0x9c, 0xff, 0x2c, 0x01, 0xff, 0, 1, 0};
  EXPECT_EQ(frame.can_id, rover::kCommandId);
  EXPECT_EQ(frame.len, 8);
  for (unsigned i = 0; i < frame.len; ++i) {
    EXPECT_EQ(frame.data[i], expected[i]);
  }
}

TEST(Watchdog, StopsAtDeadlineAndOnInvalidCommand) {
  rover::Watchdog watchdog(250ms);
  const rover::Watchdog::Time start{};
  EXPECT_DOUBLE_EQ(watchdog.output(start).left, 0.0);
  watchdog.command({1.0, 2.0}, start);
  EXPECT_DOUBLE_EQ(watchdog.output(start + 249ms).left, 1.0);
  EXPECT_DOUBLE_EQ(watchdog.output(start + 250ms).left, 0.0);
  watchdog.command({1.0, 2.0}, start + 400ms);
  EXPECT_DOUBLE_EQ(watchdog.output(start + 400ms).right, 2.0);
  watchdog.command({std::numeric_limits<double>::quiet_NaN(), 0.0}, start + 401ms);
  EXPECT_DOUBLE_EQ(watchdog.output(start + 401ms).right, 0.0);
}

TEST(CanCodec, EncodesEverySupportedSignedWheelRate) {
  for (int ticks = -1600; ticks <= 1600; ++ticks) {
    SCOPED_TRACE(ticks);
    // A different rate on each wheel catches byte swaps and cross-channel copies.
    const int right = 1600 - ((ticks + 1600 + 701) % 3201);
    auto frame = rover::encode_command({ticks / 100.0, right / 100.0}, 17);
    const auto left_word = static_cast<std::uint16_t>(ticks);
    const auto right_word = static_cast<std::uint16_t>(right);
    EXPECT_EQ(frame.data[0], left_word & 0xff);
    EXPECT_EQ(frame.data[1], left_word >> 8);
    EXPECT_EQ(frame.data[2], right_word & 0xff);
    EXPECT_EQ(frame.data[3], right_word >> 8);
    frame.can_id = rover::kFeedbackId;
    const auto feedback = rover::decode_feedback(frame);
    ASSERT_TRUE(feedback);
    EXPECT_DOUBLE_EQ(feedback->velocity.left, ticks / 100.0);
    EXPECT_DOUBLE_EQ(feedback->velocity.right, right / 100.0);
  }
}

TEST(CanCodec, RejectsMalformedFeedbackEvenWithTheCorrectPayload) {
  auto good = rover::encode_command({-16.0, 16.0}, 255);
  good.can_id = rover::kFeedbackId;
  ASSERT_TRUE(rover::decode_feedback(good));

  for (const auto flag : {CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG}) {
    auto frame = good;
    frame.can_id |= flag;
    EXPECT_FALSE(rover::decode_feedback(frame)) << flag;
  }
  auto frame = good;
  frame.data[6] = 2;
  EXPECT_FALSE(rover::decode_feedback(frame));
  frame = good;
  frame.data[7] = 1;
  EXPECT_FALSE(rover::decode_feedback(frame));
  frame = good;
  --frame.data[0];  // -16.01 rad/s
  EXPECT_FALSE(rover::decode_feedback(frame));
  frame = good;
  ++frame.data[2];  // +16.01 rad/s
  EXPECT_FALSE(rover::decode_feedback(frame));
}
