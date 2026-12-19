// Copyright 2026 MRider team contributors
// SPDX-License-Identifier: Apache-2.0
// Run from firmware/mitt_dbw on the host (no ROS or hardware required):
//   core=lib/dbw_core/src
//   c++ -std=c++17 -I"$core" test/laptop_estop.cpp "$core/supervisor.cpp" "$core/actuators.cpp" -o /tmp/mitt-laptop-estop-test
//   /tmp/mitt-laptop-estop-test
#include <cassert>

#include "dbw_limits.h"
#include "supervisor.h"

#ifdef NDEBUG
#error Build this test with assertions enabled
#endif

namespace {
using namespace dbw;

Inputs ReadyInputs() {
  Inputs in;
  in.estop_high = true;
  in.angle_ok = true;
  in.steer_zeroed = true;
  in.cmd_age_ms = 0;
  return in;
}

void ExpectDisarmed(const Outputs &out) {
  assert(out.mode == Mode::kEstop);
  assert(!out.relay_dbw);
  assert(out.drive_effort == 0.0f);
  assert(out.steer_effort == 0.0f);
}

void PhysicalStopAndRelease() {
  Supervisor sup(AuthoritySource::kLaptop);
  Params params;
  Inputs in = ReadyInputs();
  ExpectDisarmed(sup.Step(in, params, true));  // Boot hold-off consumes this request.
  in.now_ms = limits::kEstopHoldoffMs + 4;
  ExpectDisarmed(sup.Step(in, params));
  in.now_ms += 4;
  assert(sup.Step(in, params, true).mode == Mode::kAutonomous);

  in.now_ms += limits::kArmSettleMs + 4;
  in.cmd_steer_rad = 0.2f;
  in.cmd_speed_mps = 0.3f;
  auto out = sup.Step(in, params);
  assert(out.steer_effort > 0.0f && out.drive_effort > 0.0f);

  in.estop_high = false;
  in.angle_rad = 0.1f;  // Centring the steering here would produce a pulse off neutral.
  for (int tick = 0; tick < 300; ++tick) {
    in.now_ms += 4;
    out = sup.Step(in, params);
    ExpectDisarmed(out);
    assert(out.faults & fault::kEstop);
  }

  in.now_ms += 4;
  in.cmd_speed_mps = 0.0f;
  in.cmd_steer_rad = 0.0f;
  in.angle_rad = 0.0f;
  ExpectDisarmed(sup.Step(in, params, true));  // A fresh, neutral request while still locked.
  in.estop_high = true;
  in.now_ms += 4;
  out = sup.Step(in, params, true);  // A request on release must not be queued.
  ExpectDisarmed(out);
  assert(out.faults & fault::kEstop);
  for (unsigned elapsed = 0; elapsed < limits::kEstopHoldoffMs + 1200; elapsed += 4) {
    in.now_ms += 4;
    if (elapsed > limits::kEstopHoldoffMs) in.cmd_speed_mps = 0.3f;
    ExpectDisarmed(sup.Step(in, params));
  }
  in.cmd_speed_mps = 0.0f;
  in.now_ms += 4;
  out = sup.Step(in, params, true);
  assert(out.mode == Mode::kAutonomous && out.faults == 0);
}

void ArmConditionsAndStreamLoss() {
  Supervisor sup(AuthoritySource::kLaptop);
  Params params;
  Inputs in = ReadyInputs();
  sup.Step(in, params);
  in.now_ms = limits::kEstopHoldoffMs + 4;

  in.cmd_speed_mps = 0.3f;
  ExpectDisarmed(sup.Step(in, params, true));
  in.now_ms += 4;
  in.cmd_speed_mps = 0.0f;
  in.cmd_steer_rad = 0.2f;
  ExpectDisarmed(sup.Step(in, params, true));
  in.now_ms += 4;
  in.cmd_steer_rad = 0.0f;
  in.wheel_speed_mps = 0.3f;
  ExpectDisarmed(sup.Step(in, params, true));
  in.now_ms += 4;
  in.wheel_speed_mps = 0.0f;
  in.cmd_age_ms = limits::kCmdStaleMs + 1;
  ExpectDisarmed(sup.Step(in, params, true));

  in.cmd_age_ms = 0;
  in.rc_age_ms = 0;
  in.rc_switch = RcSwitch::kKill;
  in.now_ms += 4;
  ExpectDisarmed(sup.Step(in, params));
  in.rc_switch = RcSwitch::kAuto;
  in.now_ms += 4;
  ExpectDisarmed(sup.Step(in, params));  // An unrelated RC edge cannot grant laptop authority.
  in.now_ms += 4;
  assert(sup.Step(in, params, true).mode == Mode::kAutonomous);
  in.rc_switch = RcSwitch::kManual;
  in.rc_throttle = 0.6f;
  in.now_ms += limits::kArmSettleMs + 4;
  auto out = sup.Step(in, params);
  assert(out.mode == Mode::kAutonomous && out.drive_effort == 0.0f);

  in.cmd_age_ms = limits::kCmdStaleMs + 1;
  in.now_ms += in.cmd_age_ms;
  out = sup.Step(in, params);
  assert(out.mode == Mode::kEstop && out.drive_effort == 0.0f);
  assert(out.faults & fault::kSetpointStale);
  in.cmd_age_ms = 0;
  in.now_ms += 4;
  assert(sup.Step(in, params, true).mode == Mode::kEstop);  // Centring still in progress.
  for (unsigned elapsed = 0; elapsed < limits::kCentreTimeoutMs + 300; elapsed += 4) {
    in.now_ms += 4;
    out = sup.Step(in, params);
    assert(out.mode == Mode::kEstop && out.drive_effort == 0.0f);
  }
  in.now_ms += 4;
  assert(sup.Step(in, params, true).mode == Mode::kAutonomous);
}

void OriginalRcAuthority() {
  Supervisor sup;
  Params params;
  Inputs in = ReadyInputs();
  in.rc_age_ms = 0;
  in.rc_switch = RcSwitch::kKill;
  sup.Step(in, params);
  in.now_ms = limits::kEstopHoldoffMs + 4;
  ExpectDisarmed(sup.Step(in, params, true));
  in.now_ms += 4;
  in.rc_switch = RcSwitch::kManual;
  assert(sup.Step(in, params).mode == Mode::kManualRc);
  in.rc_age_ms = limits::kRcTimeoutMs + 1;
  in.now_ms += in.rc_age_ms;
  const auto out = sup.Step(in, params);
  assert(out.mode == Mode::kEstop && (out.faults & fault::kRcLoss));
}
}  // namespace

int main() {
  PhysicalStopAndRelease();
  ArmConditionsAndStreamLoss();
  OriginalRcAuthority();
}
