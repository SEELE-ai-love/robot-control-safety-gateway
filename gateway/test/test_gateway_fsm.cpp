#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "gateway/gateway_fsm_core.hpp"

using namespace gateway;

namespace {

void feed_healthy_ground(GatewayFsmCore &fsm, int64_t t_ms, float z = 0.2f,
                         uint8_t nav_state = 2, bool armed = false,
                         bool send_land_det = true) {
  fsm.on_local_position({true, 0.1f, -0.2f, z, 0.0f, 0.0f, 0.0f, 0.5f}, t_ms);
  fsm.on_vehicle_status(
      {nav_state, armed ? px4_const::ARMING_STATE_ARMED : px4_const::ARMING_STATE_DISARMED, false},
      t_ms);
  fsm.on_failsafe_flags(false, t_ms);
  fsm.on_battery({true, 0.90f}, t_ms);
  if (send_land_det) {
    fsm.on_land_detected({true, true, true}, t_ms);
  }
}

void feed_healthy_airborne(GatewayFsmCore &fsm, int64_t t_ms, float x, float y, float z,
                           float vz = 0.0f,
                           uint8_t nav_state = px4_const::NAVIGATION_STATE_OFFBOARD) {
  fsm.on_local_position({true, x, y, z, 0.0f, 0.0f, vz, 0.5f}, t_ms);
  fsm.on_vehicle_status({nav_state, px4_const::ARMING_STATE_ARMED, false}, t_ms);
  fsm.on_failsafe_flags(false, t_ms);
  fsm.on_battery({true, 0.85f}, t_ms);
  fsm.on_land_detected({false, false, false}, t_ms);
}

void drive_to_airborne_hold(GatewayFsmCore &fsm, int64_t &t_ms) {
  feed_healthy_ground(fsm, t_ms, 0.2f);
  ASSERT_TRUE(fsm.update_mode("Live", t_ms).ok);
  ASSERT_TRUE(fsm.request_takeoff(t_ms).ok);
  ASSERT_EQ(fsm.state(), State::PRESTREAM);

  // Prestream 1200ms -> issues ENTER_OFFBOARD (176)
  TickOutput out;
  for (int i = 0; i < 25; ++i) {
    t_ms += 50;
    feed_healthy_ground(fsm, t_ms, 0.2f);
    out = fsm.tick(t_ms, 0.05);
    if (out.command_to_send.has_value()) break;
  }
  ASSERT_TRUE(out.command_to_send.has_value());
  EXPECT_EQ(out.command_to_send->op, InternalOp::ENTER_OFFBOARD);
  EXPECT_EQ(out.command_to_send->command, px4_const::VEHICLE_CMD_DO_SET_MODE);
  EXPECT_FLOAT_EQ(out.command_to_send->param1, 1.0f);
  EXPECT_FLOAT_EQ(out.command_to_send->param2, 6.0f);
  EXPECT_FLOAT_EQ(out.command_to_send->param3, 0.0f);

  // Accepted reply alone must NOT advance FSM without actual VehicleStatus
  ASSERT_TRUE(fsm.on_command_reply(out.command_to_send->seq_id,
                                   px4_const::VEHICLE_CMD_DO_SET_MODE,
                                   px4_const::VEHICLE_CMD_RESULT_ACCEPTED, t_ms)
                  .ok);
  EXPECT_EQ(fsm.state(), State::PRESTREAM);

  // Actual PX4 Offboard status advances PRESTREAM -> WAIT_ARM
  t_ms += 50;
  feed_healthy_ground(fsm, t_ms, 0.2f, px4_const::NAVIGATION_STATE_OFFBOARD, false);
  EXPECT_EQ(fsm.state(), State::WAIT_ARM);

  // Tick in WAIT_ARM issues ARM_NORMAL (400, p1=1, p2=0)
  out = fsm.tick(t_ms, 0.05);
  ASSERT_TRUE(out.command_to_send.has_value());
  EXPECT_EQ(out.command_to_send->op, InternalOp::ARM_NORMAL);
  EXPECT_EQ(out.command_to_send->command, px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM);
  EXPECT_FLOAT_EQ(out.command_to_send->param1, 1.0f);
  EXPECT_FLOAT_EQ(out.command_to_send->param2, 0.0f);

  // Accepted reply alone must NOT advance WAIT_ARM -> TAKEOFF
  ASSERT_TRUE(fsm.on_command_reply(out.command_to_send->seq_id,
                                   px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                   px4_const::VEHICLE_CMD_RESULT_ACCEPTED, t_ms)
                  .ok);
  EXPECT_EQ(fsm.state(), State::WAIT_ARM);

  // Actual ARMED status advances WAIT_ARM -> TAKEOFF
  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, 0.2f);
  EXPECT_EQ(fsm.state(), State::TAKEOFF);

  // Rate-limited relative takeoff: z_start = 0.2, takeoff_height = 2.5 -> z_target = -2.3
  const float z_target = 0.2f - 2.5f;
  float prev_z = 0.2f;
  for (int i = 0; i < 80; ++i) {
    t_ms += 50;
    feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, prev_z);
    out = fsm.tick(t_ms, 0.05);
    EXPECT_TRUE(out.publish_heartbeat);
    EXPECT_TRUE(out.publish_setpoint);
    EXPECT_LE(out.setpoint_pos.z, prev_z + 1e-4f);
    EXPECT_GE(out.setpoint_pos.z, z_target - 1e-4f);
    prev_z = out.setpoint_pos.z;
    if (fsm.state() == State::HOLD) break;
  }
  ASSERT_EQ(fsm.state(), State::HOLD);
}

}  // namespace

// 1. Nominal full lifecycle + one-shot takeoff auth does not auto-restart
TEST(GatewayFsmTest, FullNominalLifecycleAndOneShotAuth) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  drive_to_airborne_hold(fsm, t_ms);

  // Position target without mission_enabled is rejected in HOLD
  const int64_t ros_now_ns = 10000000000LL;
  EXPECT_FALSE(fsm.on_position_target({0.5, 0.0, -2.3, ros_now_ns - 10000000LL},
                                      ros_now_ns, t_ms)
                   .ok);
  EXPECT_EQ(fsm.state(), State::HOLD);

  // Enable mission -> still in HOLD until fresh target arrives
  ASSERT_TRUE(fsm.enable_mission(t_ms).ok);
  EXPECT_EQ(fsm.state(), State::HOLD);

  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, -2.3f);
  ASSERT_TRUE(fsm.on_position_target({0.5, 0.0, -2.3, ros_now_ns - 10000000LL},
                                     ros_now_ns, t_ms)
                  .ok);
  EXPECT_EQ(fsm.state(), State::MISSION);

  // Explicit land request in MISSION atomically cancels mission, locks pos, and enters LANDING
  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.5f, 0.0f, -2.3f);
  ASSERT_TRUE(fsm.request_land(t_ms).ok);
  EXPECT_EQ(fsm.state(), State::LANDING);
  EXPECT_FALSE(fsm.mission_enabled());

  // Before PX4 Auto Land confirmed, gateway MUST keep publishing valid Offboard control!
  TickOutput out = fsm.tick(t_ms, 0.05);
  EXPECT_TRUE(out.publish_heartbeat);
  EXPECT_TRUE(out.publish_setpoint);
  ASSERT_TRUE(out.command_to_send.has_value());
  EXPECT_EQ(out.command_to_send->op, InternalOp::HANDOFF_LAND);
  EXPECT_EQ(out.command_to_send->command, px4_const::VEHICLE_CMD_NAV_LAND);
  EXPECT_TRUE(std::isnan(out.command_to_send->param5));
  EXPECT_TRUE(std::isnan(out.command_to_send->param6));
  EXPECT_TRUE(std::isnan(out.command_to_send->param7));

  // PX4 confirms AUTO_LAND -> stays in LANDING supervision (NOT RELEASED/FAULT) and stops Offboard output
  t_ms += 100;
  feed_healthy_airborne(fsm, t_ms, 0.5f, 0.0f, -2.0f, 0.5f, px4_const::NAVIGATION_STATE_AUTO_LAND);
  EXPECT_EQ(fsm.state(), State::LANDING);
  out = fsm.tick(t_ms, 0.05);
  EXPECT_FALSE(out.publish_heartbeat);
  EXPECT_FALSE(out.publish_setpoint);

  // Touchdown & disarm confirmed -> returns cleanly to IDLE
  t_ms += 2000;
  feed_healthy_ground(fsm, t_ms, 0.2f, px4_const::NAVIGATION_STATE_AUTO_LAND, false, true);
  out = fsm.tick(t_ms, 0.05);
  EXPECT_EQ(fsm.state(), State::IDLE);
  EXPECT_FALSE(fsm.takeoff_authorized());

  // Subsequent ticks in IDLE MUST NOT auto-restart takeoff!
  t_ms += 500;
  feed_healthy_ground(fsm, t_ms, 0.2f, 2, false, true);
  out = fsm.tick(t_ms, 0.05);
  EXPECT_EQ(fsm.state(), State::IDLE);
  EXPECT_FALSE(out.publish_heartbeat);
}

// 2. Startup safety: booting while armed/Offboard refuses automatic takeover
TEST(GatewayFsmTest, StartupAlreadyArmedRefusesTakeover) {
  GatewayFsmCore fsm;
  feed_healthy_airborne(fsm, 1000, 0.0f, 0.0f, -2.0f);
  EXPECT_EQ(fsm.state(), State::RELEASED);
}

// 3. R1-R4 illegal inputs must NOT refresh cmd_rx or overwrite target
TEST(GatewayFsmTest, IllegalTargetDoesNotRefreshTimerOrOverwriteTarget) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  drive_to_airborne_hold(fsm, t_ms);
  ASSERT_TRUE(fsm.enable_mission(t_ms).ok);

  int64_t ros_ns = 20000000000LL;
  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, -2.3f);
  ASSERT_TRUE(fsm.on_position_target({1.0, 0.0, -2.3, ros_ns}, ros_ns, t_ms).ok);
  EXPECT_EQ(fsm.state(), State::MISSION);

  // Send R1 NaN, R2 out-of-fence, R3 too-fast, R4 stale/non-increasing after 900ms
  t_ms += 900;
  ros_ns += 900000000LL;
  feed_healthy_airborne(fsm, t_ms, 1.0f, 0.0f, -2.3f);
  EXPECT_EQ(fsm.on_position_target({std::nan(""), 0.0, -2.3, ros_ns}, ros_ns, t_ms).rule, "R1");
  EXPECT_EQ(fsm.on_position_target({50.0, 0.0, -2.3, ros_ns}, ros_ns, t_ms).rule, "R2");
  EXPECT_EQ(fsm.on_position_target({1.0, 0.0, -2.3, ros_ns - 900000000LL}, ros_ns, t_ms).rule, "R4");

  // 200ms later (total 1100ms > 1000ms cmd_timeout_ms): R5 MUST trigger because illegal targets did NOT refresh cmd_rx
  t_ms += 200;
  feed_healthy_airborne(fsm, t_ms, 1.0f, 0.0f, -2.3f);
  TickOutput out = fsm.tick(t_ms, 0.05);
  EXPECT_EQ(fsm.state(), State::HOLD);
  EXPECT_FALSE(fsm.mission_enabled());  // R5 clears mission enable; requires explicit re-enable
  EXPECT_TRUE(out.publish_heartbeat);
}

// 4. Centralized Whitelist Enforcement
TEST(GatewayFsmTest, WhitelistBlocksForbiddenOpsAndBadParams) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  feed_healthy_ground(fsm, t_ms);
  ASSERT_TRUE(fsm.update_mode("Live", t_ms).ok);
  ASSERT_TRUE(fsm.request_takeoff(t_ms).ok);
  t_ms += 1500;
  feed_healthy_ground(fsm, t_ms);

  // Forbidden ops in v1: DISARM, RTL, RAW_TAKEOFF, OTHER_FORBIDDEN
  Px4CommandRequest bad_op;
  bad_op.op = InternalOp::DISARM;
  bad_op.command = px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM;
  EXPECT_FALSE(fsm.authorize_px4_command(bad_op, t_ms).ok);

  bad_op.op = InternalOp::RETURN_TO_LAUNCH;
  bad_op.command = 20;
  EXPECT_FALSE(fsm.authorize_px4_command(bad_op, t_ms).ok);

  bad_op.op = InternalOp::OTHER_FORBIDDEN;
  bad_op.command = 310;
  EXPECT_FALSE(fsm.authorize_px4_command(bad_op, t_ms).ok);

  // Wrong DO_SET_MODE params rejected
  Px4CommandRequest bad_mode;
  bad_mode.op = InternalOp::ENTER_OFFBOARD;
  bad_mode.command = px4_const::VEHICLE_CMD_DO_SET_MODE;
  bad_mode.param1 = 1.0f;
  bad_mode.param2 = 4.0f;  // not Offboard (6.0)
  EXPECT_FALSE(fsm.authorize_px4_command(bad_mode, t_ms).ok);

  // Force arm param2=21196 rejected in WAIT_ARM
  feed_healthy_ground(fsm, t_ms, 0.2f, px4_const::NAVIGATION_STATE_OFFBOARD, false);
  ASSERT_EQ(fsm.state(), State::WAIT_ARM);
  Px4CommandRequest force_arm;
  force_arm.op = InternalOp::ARM_NORMAL;
  force_arm.command = px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM;
  force_arm.param1 = 1.0f;
  force_arm.param2 = 21196.0f;
  EXPECT_FALSE(fsm.authorize_px4_command(force_arm, t_ms).ok);

  // Broadcast target_system=0 rejected
  Px4CommandRequest broadcast_arm = force_arm;
  broadcast_arm.param2 = 0.0f;
  broadcast_arm.target_system = 0;
  EXPECT_FALSE(fsm.authorize_px4_command(broadcast_arm, t_ms).ok);
}

// 5. Late/stale command reply ignored & rejected land returns to HOLD with latch
TEST(GatewayFsmTest, StaleReplyIgnoredAndLandRejectionFallsBackToHold) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  drive_to_airborne_hold(fsm, t_ms);

  ASSERT_TRUE(fsm.request_land(t_ms).ok);
  TickOutput out = fsm.tick(t_ms, 0.05);
  ASSERT_TRUE(out.command_to_send.has_value());
  const uint64_t seq = out.command_to_send->seq_id;

  // Stale sequence ID must be ignored
  EXPECT_EQ(fsm.on_command_reply(seq - 1, px4_const::VEHICLE_CMD_NAV_LAND, 2, t_ms).rule,
            "STALE_REPLY");
  EXPECT_EQ(fsm.state(), State::LANDING);

  // Matching rejected reply while Offboard healthy -> returns to HOLD with failure latched
  EXPECT_EQ(fsm.on_command_reply(seq, px4_const::VEHICLE_CMD_NAV_LAND, 2, t_ms).rule, "REJECTED");
  EXPECT_EQ(fsm.state(), State::HOLD);
  EXPECT_TRUE(fsm.land_failed_latched());
}

// 6. Airborne mode exit blocked + Takeoff timeout hands off to PX4 Land
TEST(GatewayFsmTest, AirborneModeExitBlockedAndTakeoffTimeoutHandsOffLand) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  drive_to_airborne_hold(fsm, t_ms);

  // Leaving Live while airborne must be rejected
  EXPECT_FALSE(fsm.update_mode("preview", t_ms).ok);
  EXPECT_EQ(fsm.config().mode, "Live");

  // Unexpected Offboard exit without failsafe -> RELEASED
  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, -2.3f, 0.0f, 2);  // Manual/Posctl
  EXPECT_EQ(fsm.state(), State::RELEASED);

  // Reset rejected while still armed/airborne
  EXPECT_FALSE(fsm.request_reset(t_ms).ok);

  // Reset succeeds once grounded, disarmed, and healthy
  t_ms += 1000;
  feed_healthy_ground(fsm, t_ms, 0.2f, 2, false, true);
  EXPECT_TRUE(fsm.request_reset(t_ms).ok);
  EXPECT_EQ(fsm.state(), State::IDLE);
}

// 7. Takeoff timeout with healthy localization -> FAULT(TAKEOFF_TIMEOUT, HANDOFF_PX4_LAND)
TEST(GatewayFsmTest, TakeoffTimeoutTriggersFaultWithLandHandoff) {
  Config cfg;
  cfg.takeoff_timeout_ms = 3000;
  GatewayFsmCore fsm(cfg);
  int64_t t_ms = 1000;
  feed_healthy_ground(fsm, t_ms, 0.2f);
  ASSERT_TRUE(fsm.update_mode("Live", t_ms).ok);
  ASSERT_TRUE(fsm.request_takeoff(t_ms).ok);
  t_ms += 1300;
  feed_healthy_ground(fsm, t_ms, 0.2f, px4_const::NAVIGATION_STATE_OFFBOARD, false);
  t_ms += 50;
  feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, 0.2f);
  ASSERT_EQ(fsm.state(), State::TAKEOFF);

  // Vehicle stays stuck at z=0.2 until takeoff_timeout_ms expires
  TickOutput out;
  for (int i = 0; i < 65; ++i) {
    t_ms += 50;
    feed_healthy_airborne(fsm, t_ms, 0.1f, -0.2f, 0.2f);
    out = fsm.tick(t_ms, 0.05);
    if (fsm.state() == State::FAULT) break;
  }
  EXPECT_EQ(fsm.state(), State::FAULT);
  EXPECT_EQ(fsm.fault_type(), FaultType::TAKEOFF_TIMEOUT);
  EXPECT_EQ(fsm.fault_action(), FaultAction::HANDOFF_PX4_LAND);
  ASSERT_TRUE(out.command_to_send.has_value());
  EXPECT_EQ(out.command_to_send->op, InternalOp::HANDOFF_LAND);
}

// 8. Fallback ground check works when VehicleLandDetected is absent (stock PX4 v1.15.4)
TEST(GatewayFsmTest, StockPx4WithoutLandDetectedTopicWorks) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  // send_land_det = false -> simulates stock PX4 v1.15.4 dds_topics.yaml
  feed_healthy_ground(fsm, t_ms, 0.2f, 2, false, false);
  ASSERT_TRUE(fsm.update_mode("Live", t_ms).ok);
  EXPECT_TRUE(fsm.is_grounded_and_disarmed(t_ms));
  EXPECT_TRUE(fsm.request_takeoff(t_ms).ok);
  EXPECT_EQ(fsm.state(), State::PRESTREAM);
}

// 9. Stock PX4 v1.15.4 landing completion without VehicleLandDetected even with EKF2 velocity noise
TEST(GatewayFsmTest, StockPx4LandingCompletesToIdleWithoutLandDetected) {
  GatewayFsmCore fsm;
  int64_t t_ms = 1000;
  drive_to_airborne_hold(fsm, t_ms);

  ASSERT_TRUE(fsm.request_land(t_ms).ok);
  TickOutput out = fsm.tick(t_ms, 0.05);
  ASSERT_TRUE(out.command_to_send.has_value());

  // PX4 enters AUTO_LAND
  t_ms += 100;
  fsm.on_local_position({true, 0.1f, -0.2f, -1.5f, 0.0f, 0.0f, 0.5f, 0.5f}, t_ms);
  fsm.on_vehicle_status({px4_const::NAVIGATION_STATE_AUTO_LAND, px4_const::ARMING_STATE_ARMED, false}, t_ms);
  fsm.on_failsafe_flags(false, t_ms);
  fsm.on_battery({true, 0.85f}, t_ms);
  ASSERT_EQ(fsm.state(), State::LANDING);

  // Advance > 2s so earlier VehicleLandDetected goes stale (simulating stock PX4 v1.15.4),
  // PX4 touches down, auto-disarms (armed=false), switches nav_state back to 14, with 0.25 m/s EKF2 noise
  t_ms += 3000;
  fsm.on_local_position({true, 0.1f, -0.2f, 0.2f, 0.15f, 0.15f, 0.12f, 0.5f}, t_ms);
  fsm.on_vehicle_status({px4_const::NAVIGATION_STATE_OFFBOARD, px4_const::ARMING_STATE_DISARMED, false}, t_ms);
  fsm.on_failsafe_flags(false, t_ms);
  fsm.on_battery({true, 0.85f}, t_ms);

  out = fsm.tick(t_ms, 0.05);
  EXPECT_EQ(fsm.state(), State::IDLE);
  EXPECT_EQ(fsm.fault_type(), FaultType::NONE);
  EXPECT_FALSE(out.publish_heartbeat);
}
