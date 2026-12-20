// Copyright 2026 Jaerock Kwon
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "control.h"

#include <Arduino.h>
#include <IntervalTimer.h>
#include <QuadEncoder.h>

#include "config.h"
#include "dbw_limits.h"
#include "hw.h"
#include "ibus.h"
#include "pulse.h"
#include "sensors.h"
#include "supervisor.h"

namespace control {

namespace {

// Below USB (112) and the UARTs (64) so neither starves; above the main loop,
// which is not an interrupt at all.
constexpr uint8_t kTickPriority = 160;
constexpr uint32_t kPeriodUs = 1000000u / dbw::limits::kLoopHz;

IntervalTimer g_timer;
// channel 1, A = pin 0, B = pin 1, 0 = no internal pull-up: the DRV5013 is
// open-drain and the signal board carries 10 k pull-ups (bench quad_count).
QuadEncoder g_enc(1, cfg::kPinEncA, cfg::kPinEncB, 0);

#ifdef MITT_ENC_SINGLE_B
// BENCH ONLY, off by default: count the B latch alone (vehicle 1,
// 2026-12-10: A is wired and alive but does not see the wheel magnets).
// One latch gives half the edges of the quadrature pair, so each edge counts
// 2 to keep drive_m_per_tick valid. A single channel cannot see direction:
// the sign is taken from the last drive effort this firmware commanded, so a
// wheel pushed or rolling back with no effort counts in the wrong direction.
// Build with PLATFORMIO_BUILD_FLAGS=-DMITT_ENC_SINGLE_B
//
// GLITCH FILTER (2026-12-10): with the wheel standing still in ESTOP, a
// CHANGE interrupt on B counted ~43 edges/s of noise (~1.4 m/s of phantom
// speed). B is therefore no longer interrupt-counted: Tick() samples the pin
// at the loop rate and accepts a new level only after it has held for
// kEncStableSamples consecutive ticks, so any pulse shorter than ~2 periods
// (8 ms at 250 Hz) is ignored. Cost: real edges must be at least that far
// apart - at 2 counts x drive_m_per_tick 0.0157 m per edge, about
// 0.0314 m / (2 x 4 ms) = ~3.9 m/s, above speed_cap_mps (<= 3.0).
int32_t g_enc_single = 0;  // tick-only
int8_t g_enc_dir = 1;      // tick-only
constexpr uint8_t kEncStableSamples = 2;
int g_enc_level = -1;      // accepted level, -1 until the first stable read
int g_enc_cand = -1;       // level being timed
uint8_t g_enc_cand_n = 0;  // consecutive ticks the candidate has held

void SampleEncB() {
  const int lvl = digitalReadFast(cfg::kPinEncB) ? 1 : 0;
  if (lvl != g_enc_cand) {
    g_enc_cand = lvl;
    g_enc_cand_n = 1;
  } else if (g_enc_cand_n < 255) {
    ++g_enc_cand_n;
  }
  if (g_enc_cand_n < kEncStableSamples || lvl == g_enc_level) return;
  if (g_enc_level >= 0) g_enc_single += 2 * g_enc_dir;  // first level is not an edge
  g_enc_level = lvl;
}
#endif

#ifdef MITT_BENCH_AUTOZERO
bool g_autozero_done = false;  // tick-only
int32_t g_autozero_ref = 0;
int32_t g_autozero_sum = 0;
int32_t g_autozero_n = 0;
#endif

#ifdef MITT_LAPTOP_AUTHORITY
#ifdef MITT_BENCH_NO_RC_ESTOP
#error "Laptop authority requires the physical E-stop input"
#endif
dbw::Supervisor g_sup(dbw::AuthoritySource::kLaptop);
enum class ArmReply : uint8_t { kIdle, kPending, kAccepted, kRefused };
volatile ArmReply g_arm_reply = ArmReply::kIdle;
#else
dbw::Supervisor g_sup;
#endif
dbw::AngleSensor g_angle;
dbw::WheelSpeed g_wheel;
dbw::IbusParser g_ibus;
DMAMEM uint8_t g_ibus_rx_buf[256];

// Shared with the main loop. The main loop only ever touches these with
// interrupts off; the tick cannot be interrupted by the main loop at all.
dbw::Params g_params;
volatile float g_cmd_steer = 0.0f;
volatile float g_cmd_speed = 0.0f;
volatile uint32_t g_cmd_rx_ms = 0;
volatile bool g_cmd_seen = false;
volatile uint32_t g_heartbeat_ms = 0;

#ifdef MITT_CAMERA_STEER
// MITT_CAMERA_STEER (vehicle 1, 2026-12-19): the AS5600 slips on its shaft
// under motor torque, so the steering loop runs on the angle a laptop camera
// reads off an ArUco marker (/mitt/dbw/steer_camera, rad, + = left). The
// laptop keeps publishing its last good angle while the marker is not seen;
// here the last value is also held between messages. Only when no message
// at all arrives for kCameraStaleMs is the angle judged bad (fault 1).
// The AS5600 is still read, for raw_counts telemetry only.
constexpr uint32_t kCameraStaleMs = 500;
volatile float g_cam_angle = 0.0f;
volatile uint32_t g_cam_rx_ms = 0;
volatile bool g_cam_seen = false;
#endif
Snapshot g_snap;
LoopStats g_stats;

// E-stop sense on pin 20. MITT_NO_ESTOP_SENSE (BENCH ONLY, off by default,
// vehicle 1 2026-12-19): the sense input is not trusted/wired, so it reads as
// released. The firmware then never sees the button - stopping relies on the
// laptop command stream (stale > 500 ms -> ESTOP) and on the button cutting
// traction power in hardware. Keeps i-BUS and laptop authority as they are.
inline bool EstopSenseHigh() {
#ifdef MITT_NO_ESTOP_SENSE
  return true;
#else
  return digitalReadFast(cfg::kPinEstopSense) == HIGH;
#endif
}

// i-BUS state, tick-only.
dbw::RcCommand g_rc;
uint32_t g_rc_rx_ms = 0;
bool g_rc_seen = false;

// Events: a small ring of string literals, tick -> main.
constexpr int kEvents = 16;
const char *volatile g_events[kEvents];
volatile uint8_t g_ev_head = 0;
volatile uint8_t g_ev_tail = 0;

uint32_t g_last_tick_us = 0;
bool g_first_tick = true;

#ifdef MITT_HANG_TEST
volatile bool g_hang = false;
#endif

void PushEvent(const char *e) {
  const uint8_t next = (uint8_t)((g_ev_head + 1) % kEvents);
  if (next == g_ev_tail) return;  // full: drop the newest, keep the cause
  g_events[g_ev_head] = e;
  g_ev_head = next;
}

void Tick() {
  const uint32_t t0 = micros();
  const uint32_t now_ms = millis();

  // ---- period statistics ("Loop rate >= 200 Hz, 실측") ----------------------
  float dt_s = (float)kPeriodUs * 1e-6f;
  if (!g_first_tick) {
    const uint32_t period = t0 - g_last_tick_us;
    dt_s = (float)period * 1e-6f;
    if (g_stats.ticks == 0 || period < g_stats.min_period_us) g_stats.min_period_us = period;
    if (period > g_stats.max_period_us) g_stats.max_period_us = period;
    if (period > kPeriodUs + kPeriodUs / 2) ++g_stats.overruns;
    ++g_stats.ticks;
  }
  g_first_tick = false;
  g_last_tick_us = t0;
  if (dt_s > 0.05f) dt_s = 0.05f;

  const dbw::Params &p = g_params;

  // ---- sense ----------------------------------------------------------------
  const dbw::AngleSensor::Sample s = hw::AngleRead();
  const uint32_t meas_us = micros();
#ifdef MITT_BENCH_AUTOZERO
  // BENCH ONLY, off by default: the wheels are taken to be STRAIGHT at
  // power-up. The first 200 good AS5600 samples (0.5 s) are averaged into
  // steer_zero_counts, overriding the saved value for this boot only (not
  // written to EEPROM). Bench arming waits for it. Power up with the wheels
  // straight, or the whole steering range is offset by the error.
  if (!g_autozero_done && s.read_ok && s.magnet_ok) {
    if (g_autozero_n == 0) g_autozero_ref = s.raw;
    g_autozero_sum += dbw::AngleSensor::Wrap((int32_t)s.raw - g_autozero_ref);
    if (++g_autozero_n >= 200) {
      int32_t c0 = g_autozero_ref + (int32_t)lroundf((float)g_autozero_sum / (float)g_autozero_n);
      c0 = ((c0 % 4096) + 4096) % 4096;
      g_params.steer_zero_counts = c0;
      g_autozero_done = true;
      PushEvent("boot: steering auto-zeroed (wheels assumed straight)");
    }
  }
#endif
  g_angle.Update(s, dt_s, p);

#ifdef MITT_ENC_SINGLE_B
  SampleEncB();
  const int32_t ticks = g_enc_single;
#else
  const int32_t ticks = g_enc.read();
#endif
  g_wheel.Update(ticks, now_ms, p.drive_m_per_tick);

  while (Serial3.available() > 0) {
    if (g_ibus.Feed((uint8_t)Serial3.read())) {
      uint16_t ch[dbw::IbusParser::kChannels];
      for (int i = 0; i < dbw::IbusParser::kChannels; ++i) ch[i] = g_ibus.channel(i);
      const dbw::RcCommand rc = dbw::DecodeRc(ch);
      if (rc.valid) {
        g_rc = rc;
        g_rc_rx_ms = now_ms;
        g_rc_seen = true;
      }
    }
  }

  const bool estop_high = EstopSenseHigh();

  // ---- decide -----------------------------------------------------------------
  dbw::Inputs in;
  in.now_ms = now_ms;
  in.dt_s = dt_s;
  in.estop_high = estop_high;
  in.angle_ok = g_angle.ok();
  in.angle_rad = g_angle.angle_rad();
  in.angle_rate_rad_s = g_angle.rate_rad_s();
  in.steer_zeroed = p.steer_zero_counts >= 0;
#ifdef MITT_CAMERA_STEER
  // The tick cannot be interrupted by the main loop, so these reads are whole.
  const uint32_t cam_age_ms = g_cam_seen ? (uint32_t)(now_ms - g_cam_rx_ms) : UINT32_MAX;
  in.angle_ok = cam_age_ms <= kCameraStaleMs;
  in.angle_rad = g_cam_angle;  // last value held
  in.angle_rate_rad_s = 0.0f;  // 15 Hz camera: no usable derivative (steer_kd 0)
  in.steer_zeroed = true;      // centre is set on the laptop, not in counts
#endif
  in.rc_age_ms = g_rc_seen ? (uint32_t)(now_ms - g_rc_rx_ms) : UINT32_MAX;
  in.rc_switch = g_rc.sw;
  in.rc_steer = g_rc.steer;
  in.rc_throttle = g_rc.throttle;
  in.cmd_age_ms = g_cmd_seen ? (uint32_t)(now_ms - g_cmd_rx_ms) : UINT32_MAX;
  in.cmd_steer_rad = g_cmd_steer;
  in.cmd_speed_mps = g_cmd_speed;
  in.wheel_speed_mps = g_wheel.speed_mps();

#ifdef MITT_BENCH_NO_RC_ESTOP
  // BENCH ONLY, off by default. WHEELS OFF THE GROUND. Vehicle 1, 2026-12-10:
  // no i-BUS and no E-stop sense wired yet, so the laptop command stream
  // stands in for both. The E-stop SENSE is faked high - the button still
  // cuts traction in hardware through the contactor. The RC switch is
  // synthesised: KILL while /mitt/dbw/command is stale, AUTO while it is
  // live; in ESTOP with a live command it toggles KILL/AUTO every 250 ms so
  // the supervisor gets a KILL->AUTO edge to arm on. Stopping the laptop
  // nodes is therefore the kill. Build with
  // PLATFORMIO_BUILD_FLAGS=-DMITT_BENCH_NO_RC_ESTOP
  {
#ifdef MITT_BENCH_AUTOZERO
    const bool cmd_live = in.cmd_age_ms <= dbw::limits::kCmdStaleMs && g_autozero_done;
#else
    const bool cmd_live = in.cmd_age_ms <= dbw::limits::kCmdStaleMs;
#endif
    const bool armed = g_snap.mode != (uint8_t)dbw::Mode::kEstop;
    dbw::RcSwitch vsw = dbw::RcSwitch::kKill;
    if (cmd_live) {
      vsw = armed ? dbw::RcSwitch::kAuto
                  : (((now_ms / 250u) & 1u) ? dbw::RcSwitch::kAuto : dbw::RcSwitch::kKill);
    }
    in.estop_high = true;
    in.rc_age_ms = 0;
    in.rc_switch = vsw;
    in.rc_steer = 0.0f;
    in.rc_throttle = 0.0f;
  }
#endif

#ifdef MITT_LAPTOP_AUTHORITY
  const bool arm_requested = g_arm_reply == ArmReply::kPending;
  const dbw::Outputs out = g_sup.Step(in, p, arm_requested);
  if (arm_requested) {
    g_arm_reply = out.mode == dbw::Mode::kAutonomous ? ArmReply::kAccepted : ArmReply::kRefused;
  }
#else
  const dbw::Outputs out = g_sup.Step(in, p);
#endif

  // ---- act ------------------------------------------------------------------
  hw::PulsesWrite(dbw::SteerPulseUs(out.steer_effort), dbw::DrivePulseUs(out.drive_effort));
#ifdef MITT_ENC_SINGLE_B
  if (out.drive_effort > 0.02f) g_enc_dir = 1;
  else if (out.drive_effort < -0.02f) g_enc_dir = -1;
#endif
  hw::RelayGate(out.relay_dbw);

  if (out.event) PushEvent(out.event);

  Snapshot &sn = g_snap;
  sn.meas_us = meas_us;
  sn.angle_rad = in.angle_rad;
  sn.setpoint_rad = out.setpoint_rad;
  sn.wheel_speed_mps = g_wheel.speed_mps();
  sn.drive_ticks = ticks;
  sn.mode = (uint8_t)out.mode;
  sn.faults = out.faults;
  sn.raw_counts = g_angle.raw();
  sn.raw_ok = s.read_ok && s.magnet_ok;
  sn.estop_high = estop_high;
  sn.relay_dbw = out.relay_dbw;
  sn.mux_to_receiver = g_rc_seen && g_rc.mux_to_receiver;

  const uint32_t exec = micros() - t0;
  if (exec > g_stats.max_exec_us) g_stats.max_exec_us = exec;

#ifdef MITT_HANG_TEST
  if (g_hang) {
    // The hang under test: the pulse timers run on with the last width, and
    // nothing feeds the watchdog. 04-firmware.md 4.4.
    while (true) {
    }
  }
#endif

  // ---- feed, last -------------------------------------------------------------
  // Only after a tick that read the sensor and wrote both outputs, and only
  // while the main loop is still coming round.
  if ((uint32_t)(now_ms - g_heartbeat_ms) < cfg::kMainLoopStallMs) hw::WatchdogFeed();
}

}  // namespace

void Begin(const dbw::Params &p) {
  g_params = p;
#ifdef MITT_STEER_RAD_PER_COUNT
  // BENCH ONLY, off by default: force the steering scale at every boot,
  // over whatever EEPROM holds. Build with
  // PLATFORMIO_BUILD_FLAGS=-DMITT_STEER_RAD_PER_COUNT=0.0032f
  g_params.steer_rad_per_count = (float)(MITT_STEER_RAD_PER_COUNT);
#endif
  g_heartbeat_ms = millis();

  pinMode(cfg::kPinEstopSense, INPUT);  // the divider drives it; no pull
  hw::AngleBegin();

#ifdef MITT_ENC_SINGLE_B
  pinMode(cfg::kPinEncB, INPUT);  // 10 k pull-up on the signal board; sampled in Tick()
#else
  g_enc.setInitConfig();
  g_enc.init();
#endif

  Serial3.begin(115200);  // 8N1, not inverted: i-BUS
  Serial3.addMemoryForRead(g_ibus_rx_buf, sizeof(g_ibus_rx_buf));

  g_timer.priority(kTickPriority);
  g_timer.begin(Tick, kPeriodUs);
}

void SetParams(const dbw::Params &p) {
  noInterrupts();
  g_params = p;
  interrupts();
}

dbw::Params GetParams() {
  noInterrupts();
  const dbw::Params p = g_params;
  interrupts();
  return p;
}

void OnCommand(float steer_rad, float speed_mps) {
  const uint32_t now = millis();
  noInterrupts();
  g_cmd_steer = steer_rad;
  g_cmd_speed = speed_mps;
  g_cmd_rx_ms = now;
  g_cmd_seen = true;
  interrupts();
}

#ifdef MITT_CAMERA_STEER
void OnCameraAngle(float steer_rad) {
  const uint32_t now = millis();
  noInterrupts();
  g_cam_angle = steer_rad;
  g_cam_rx_ms = now;
  g_cam_seen = true;
  interrupts();
}
#endif

#ifdef MITT_LAPTOP_AUTHORITY
bool RequestLaptopArm() {
  // Called only by the ROS executor. Reject a press during a stop/hold-off;
  // the tick repeats the interlock checks against its own fresh measurements.
  noInterrupts();
  if (!g_snap.estop_high || g_snap.faults != 0 ||
      g_snap.mode != (uint8_t)dbw::Mode::kEstop || g_snap.relay_dbw ||
      !EstopSenseHigh()) {
    interrupts();
    return false;
  }
  g_arm_reply = ArmReply::kPending;
  interrupts();

  // Wait at most three control periods for the ISR, with interrupts enabled.
  // Cancel a request that missed this deadline so it cannot arm on a later tick.
  const uint32_t start = micros();
  while (g_arm_reply == ArmReply::kPending && (uint32_t)(micros() - start) < 3 * kPeriodUs) {
    delayMicroseconds(50);
  }
  noInterrupts();
  const bool accepted = g_arm_reply == ArmReply::kAccepted;
  g_arm_reply = ArmReply::kIdle;
  interrupts();
  return accepted;
}
#endif

void Heartbeat() { g_heartbeat_ms = millis(); }

void PostEvent(const char *literal) {
  noInterrupts();
  PushEvent(literal);
  interrupts();
}

Snapshot Take() {
  noInterrupts();
  const Snapshot s = g_snap;
  interrupts();
  return s;
}

bool PopEvent(const char **literal) {
  noInterrupts();
  const bool any = g_ev_tail != g_ev_head;
  if (any) {
    *literal = g_events[g_ev_tail];
    g_ev_tail = (uint8_t)((g_ev_tail + 1) % kEvents);
  }
  interrupts();
  return any;
}

LoopStats TakeStats() {
  noInterrupts();
  LoopStats s = g_stats;
  g_stats = LoopStats();
  interrupts();
  s.ibus_bad_frames = g_ibus.bad_frames();
  return s;
}

#ifdef MITT_HANG_TEST
void RequestHang() { g_hang = true; }
#endif

}  // namespace control
