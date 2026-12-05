// Copyright 2026 UTRA-RoboSoccer
// The helpers every test package relies on: a matcher that always matched, or a robot list that
// came back empty, would make the tests that use them pass vacuously.

#include <gmock/gmock.h>

#include <expected>

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

#include "humanoid_test_support/generated_robots.hpp"
#include "humanoid_test_support/manifests.hpp"
#include "humanoid_test_support/matchers.hpp"

namespace
{

using humanoid::test_support::generated_robots;
using humanoid::test_support::HoldsError;
using humanoid::test_support::HoldsValue;
using humanoid::test_support::joint_manifest;
using humanoid::test_support::safety_manifest;
using ::testing::HasSubstr;
using ::testing::Not;

using Result = std::expected<int, std::string>;
using Outcome = std::expected<void, std::string>;

TEST(Matchers, HoldsValueMatchesOnlyAValue)
{
  EXPECT_THAT(Result{7}, HoldsValue());
  EXPECT_THAT(Result{std::unexpected("no")}, Not(HoldsValue()));
  EXPECT_THAT(Outcome{}, HoldsValue());
  EXPECT_THAT(Outcome{std::unexpected("no")}, Not(HoldsValue()));
}

TEST(Matchers, HoldsErrorMatchesOnlyAnErrorItsMatcherAccepts)
{
  const Result wired{std::unexpected("joint 1 already wired")};
  EXPECT_THAT(wired, HoldsError(HasSubstr("already wired")));
  EXPECT_THAT(wired, Not(HoldsError(HasSubstr("sign"))));
  EXPECT_THAT(Result{7}, Not(HoldsError(HasSubstr(""))));
  EXPECT_THAT(Outcome{}, Not(HoldsError(HasSubstr(""))));
  EXPECT_THAT(Result{std::unexpected("exact")}, HoldsError(std::string{"exact"}));
}

TEST(Manifests, NameTheJointsInOrderAndCountThem)
{
  const auto manifest = joint_manifest({"hip", "knee"});
  EXPECT_EQ(manifest.joint_count, 2U);
  EXPECT_STREQ(manifest.joints[0].name.data(), "hip");
  EXPECT_STREQ(manifest.joints[1].name.data(), "knee");

  humanoid::transport::JointEnvelope envelope;
  envelope.torque_peak_nm = 30.0;
  const auto safety = safety_manifest(2U, envelope);
  EXPECT_EQ(safety.joint_count, 2U);
  EXPECT_EQ(safety.envelopes[1].torque_peak_nm, 30.0);
  EXPECT_EQ(safety.envelopes[2].torque_peak_nm, 0.0);  // beyond the count, untouched
}

TEST(GeneratedRobots, ListsEveryInstalledRobotWithItsDescription)
{
  const auto robots = generated_robots();
  ASSERT_FALSE(robots.empty()) << "no robot under " << HUMANOID_TEST_ROBOTS_DIR;
  for (const auto & robot : robots) {
    EXPECT_TRUE(std::filesystem::exists(robot.urdf())) << robot.name;
    EXPECT_TRUE(std::filesystem::exists(robot.safety_manifest())) << robot.name;
  }
  EXPECT_TRUE(std::ranges::is_sorted(robots, {}, &humanoid::test_support::GeneratedRobot::name));
}

}  // namespace
