// Copyright 2026 UTRA-RoboSoccer
// The read-only probe, against the fake master.

#include <gmock/gmock.h>

#include <chrono>
#include <sstream>
#include <string>

#include "fake_master.hpp"
#include "humanoid_transport_stm32/link_probe.hpp"

namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using humanoid::transport_stm32::probe_master;
using humanoid::transport_stm32::testing::FakeMaster;
using ::testing::HasSubstr;

TEST(LinkProbe, ReportsAHealthyMasterAndSendsNothing)
{
  FakeMaster::Config config;
  config.chain_ids = {0, 1};
  config.motors_per_chain = {2, 1};
  FakeMaster fake(config);
  fake.start();

  std::ostringstream out;
  EXPECT_TRUE(probe_master(fake.device(), 1500ms, out)) << out.str();

  const std::string report = out.str();
  EXPECT_THAT(report, HasSubstr("protocol version 10 (matches)"));
  EXPECT_THAT(report, HasSubstr("polls at 200 Hz, telemetry 200 Hz"));
  EXPECT_THAT(report, HasSubstr("= 200.0 Hz"));  // the fake's 5 ms cycle
  EXPECT_THAT(report, HasSubstr("chain 0: link ALIVE, 2 motor(s)"));
  EXPECT_THAT(report, HasSubstr("chain 1: link ALIVE, 1 motor(s)"));
  EXPECT_THAT(report, HasSubstr("DISABLED"));  // a disarmed motor
  EXPECT_THAT(report, HasSubstr("OK"));

  // The one guarantee that matters for first contact with a live robot.
  EXPECT_EQ(fake.commands_received(), 0U);
}

TEST(LinkProbe, NamesAMasterOnAnotherProtocolVersion)
{
  FakeMaster::Config config;
  config.status_version = 7;
  FakeMaster fake(config);
  fake.start();

  std::ostringstream out;
  EXPECT_FALSE(probe_master(fake.device(), 400ms, out));
  EXPECT_THAT(out.str(), HasSubstr("speaks protocol version 7"));
}

TEST(LinkProbe, FailsClearlyOnAMissingDevice)
{
  std::ostringstream out;
  EXPECT_FALSE(probe_master("/dev/definitely-not-a-serial-port", 100ms, out));
  EXPECT_THAT(out.str(), HasSubstr("FAIL"));
}

TEST(LinkProbe, FailsClearlyWhenTheMasterIsSilent)
{
  FakeMaster fake(FakeMaster::Config{});  // never started
  std::ostringstream out;
  EXPECT_FALSE(probe_master(fake.device(), 200ms, out));
  EXPECT_THAT(out.str(), HasSubstr("no MASTER_STATUS"));
}

}  // namespace
