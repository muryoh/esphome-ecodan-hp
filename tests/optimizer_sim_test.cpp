// Host-side simulation of the real optimizer sources (components/optimizer/*.cpp)
// against a toy FTC, driven the way the firmware drives it: the 30 s interval
// (check_lockout_expiration + predictive_short_cycle_check), the 5 min
// auto-adaptive loop, and the sensor callbacks (feed, compressor, defrost).
// The ESPHome API is stubbed in tests/stubs/esphome.h.
//
// Run:
//   g++ -std=c++17 -I tests/stubs -I components/optimizer tests/optimizer_sim_test.cpp \
//       components/optimizer/*.cpp -o /tmp/sim && /tmp/sim        (-v: optimizer log)
#include "optimizer.h"

#include <cassert>
#include <cstdio>
#include <cstring>

using namespace esphome;
using namespace esphome::optimizer;
using esphome::ecodan::Status;

namespace {

int failures = 0;
#define CHECK(cond, ...)                                                              \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      failures++;                                                                     \
      std::printf("  FAIL %s:%d [%5.1f min] %s: ", __FILE__, __LINE__,                \
                  sim_now_ms / 60000.0, #cond);                                       \
      std::printf(__VA_ARGS__);                                                       \
      std::printf("\n");                                                              \
    }                                                                                 \
  } while (0)

constexpr uint32_t TICK_MS = 30000;  // the firmware's 30 s interval

// One single-zone radiator install with the ESPHome entities the optimizer reads.
struct Rig {
  ecodan::EcodanHeatpump hp;
  switch_::Switch aa_on, predictive_on, defrost_risk, smart_boost, relay_z1, relay_z2, odin_z1, odin_z2;
  binary_sensor::BinarySensor lockout, boost_active, compressor, defrost, odin_takeover;
  sensor::Sensor hp_feed, z1_feed, z2_feed, op_mode;
  number::Number gap_max, slope, bias, room_z1, room_z2, max_flow, min_flow, max_flow_z2, min_flow_z2,
      min_cool_z1, min_cool_z2, cool_start, min_on_time;
  select::Select heating_type, room_src_z1, room_src_z2, lockout_duration, lockout_strategy;
  climate::Climate vt_z1, vt_z2;
  uint32_t lockout_expiration = 0;
  Optimizer *opt = nullptr;
  uint32_t last_aa_ms = 0;

  Rig() {
    Status &s = hp.status;
    s.Initialized = true;
    s.HeatingCoolingMode = Status::HpMode::HEAT_FLOW_TEMP;
    s.DipSwitch2 |= 1 << 5;  // SW2-6 mixing tank, like the install: zone feed THW6 drives the band
    s.Operation = Status::OperationMode::HEAT_ON;
    s.ServerControl = false;
    s.OutsideTemperature = 3.5f;  // weather ceiling 33 at target 19.5
    s.Zone1SetTemperature = 19.5f;
    s.Zone1RoomTemperature = 18.6f;
    s.Zone1FlowTemperatureSetPoint = 33.0f;
    s.Z1FeedTemperature = 32.0f;
    s.Z1ReturnTemperature = 29.0f;
    s.HpFeedTemperature = 35.0f;
    s.HpReturnTemperature = 32.0f;
    s.CompressorOn = true;
    s.CompressorFrequency = 50;

    aa_on.state = true;
    max_flow.state = 40.0f;
    min_flow.state = 20.0f;
    max_flow_z2.state = 40.0f;
    min_flow_z2.state = 20.0f;
    room_src_z1.index = 1;  // room temperature fed back from HA
    room_z1.state = 18.6f;
    heating_type.index = 2;

    OptimizerState st{
        &hp,
        &aa_on, &predictive_on, &defrost_risk, &smart_boost, &relay_z1, &relay_z2, &odin_z1, &odin_z2,
        &lockout, &boost_active, &compressor, &defrost, &odin_takeover,
        &hp_feed, &z1_feed, &z2_feed, &op_mode,
        &bias, &room_z1, &room_z2, &max_flow, &min_flow, &max_flow_z2, &min_flow_z2,
        &min_cool_z1, &min_cool_z2, &cool_start, &min_on_time,
        &heating_type, &room_src_z1, &room_src_z2, &lockout_duration, &lockout_strategy,
        nullptr, nullptr, nullptr, nullptr,
        &vt_z1, &vt_z2,
        nullptr, nullptr, nullptr, nullptr,
        lockout_expiration};
    gap_max.state = 3.0f;
    st.flow_gap_max = &gap_max;
    slope.state = 0.5f;
    st.weather_ceiling_slope = &slope;
    opt = new Optimizer(st);
    // Compressor callbacks are ignored in the first minute after boot.
    sim_now_ms = 10UL * 60UL * 1000UL;
    last_aa_ms = sim_now_ms;
    publish_all();
  }
  ~Rig() { delete opt; }

  float sp() const { return hp.status.Zone1FlowTemperatureSetPoint; }
  float feed() const { return hp.status.Z1FeedTemperature; }

  void publish_all() {
    const Status &s = hp.status;
    hp_feed.publish_state(s.HpFeedTemperature);
    z1_feed.publish_state(s.Z1FeedTemperature);
    compressor.publish_state(s.CompressorOn);
    defrost.publish_state(s.DefrostActive);
  }

  void set_feed(float f) {
    feed_ = f;
    Status &s = hp.status;
    s.Z1FeedTemperature = std::round(f * 2.0f) / 2.0f;  // the bus reports 0.5 °C steps
    s.Z1ReturnTemperature = s.Z1FeedTemperature - 3.0f;
    s.HpFeedTemperature = s.Z1FeedTemperature + 3.0f;  // primary side of the buffer
    s.HpReturnTemperature = s.Z1FeedTemperature;
    hp_feed.publish_state(s.HpFeedTemperature);
    z1_feed.publish_state(s.Z1FeedTemperature);
  }
  void set_compressor(bool on, uint8_t hz) {
    hp.status.CompressorOn = on;
    hp.status.CompressorFrequency = on ? hz : 0;
    compressor.publish_state(on);
  }
  void set_defrost(bool on) {
    hp.status.DefrostActive = on;
    defrost.publish_state(on);
  }

  // Toy plant: running, the feed climbs in proportion to the setpoint - feed
  // gap (the FTC frequency follows that gap); 0.027 °C a tick per °C of gap
  // fits the measured recoveries: ~4 °C in 16 min at a 4.7 °C gap (custom.11),
  // ~1 h 40 at a 1 °C gap (custom.10). Stopped it cools.
  void plant() {
    if (hp.status.DefrostActive)
      feed_ -= 0.5f;
    else if (is_running())
      feed_ += 0.027f * std::max(sp() - feed_, 0.0f);
    else
      feed_ -= 0.1f;
    set_feed(feed_);
  }
  float feed_ = 32.0f;  // unrounded plant state
  bool is_running() const { return hp.status.CompressorOn && hp.status.CompressorFrequency > 0; }

  // HA re-sends the room feedback every 5 min (heartbeat) while ha_up.
  bool ha_up = true;
  void aa_cycle() {
    if (sim_now_ms - last_aa_ms < 5UL * 60UL * 1000UL) return;
    last_aa_ms = sim_now_ms;
    if (ha_up) room_z1.publish_state(room_z1.state);
    opt->run_auto_adaptive_loop();
  }

  // One 30 s firmware tick.
  void tick() {
    sim_now_ms += TICK_MS;
    plant();
    opt->check_lockout_expiration();
    opt->predictive_short_cycle_check();
    aa_cycle();
  }
  void run(int ticks) { for (int i = 0; i < ticks; i++) tick(); }
  // One tick with the feed pinned (no plant), for the cap test.
  void sim_hold_feed(float f) {
    sim_now_ms += TICK_MS;
    set_feed(f);
    opt->check_lockout_expiration();
    opt->predictive_short_cycle_check();
    aa_cycle();
  }
};

// Defrost shaped like the 2026-11-29 ones: 6 min with the compressor running
// (feed dropping 0.5 °C a tick), then 2 min stopped, then a restart.
void defrost_cycle(Rig &r) {
  r.set_defrost(true);
  r.run(12);
  r.set_compressor(false, 0);
  r.run(4);
  r.set_defrost(false);
  r.set_compressor(true, 26);
}

// Ticks from the restart until the feed is back within 1 °C of `wanted`;
// checks the setpoint never leaves [feed - 0.5, min(wanted, feed + max_gap)].
int recover(Rig &r, float wanted, float max_gap) {
  int ticks = 0;
  while (r.feed() < wanted - 1.0f && ticks < 400) {
    r.tick();
    ticks++;
    CHECK(r.sp() <= r.feed() + max_gap + 0.05f, "setpoint %.1f more than %.1f over feed %.1f", r.sp(), max_gap, r.feed());
    CHECK(r.sp() <= wanted + 0.05f, "setpoint %.1f over the wanted flow %.1f", r.sp(), wanted);
    CHECK(r.sp() >= r.feed() - 0.55f, "setpoint %.1f under feed %.1f - 0.5", r.sp(), r.feed());
  }
  CHECK(ticks < 400, "feed never recovered (feed %.1f, setpoint %.1f)", r.feed(), r.sp());
  return ticks;
}

void test_room_low_restart_gets_gap_3() {
  std::printf("room 0.9 below target: defrost restart at feed + 3, follows the feed up\n");
  Rig r;  // room 18.6, target 19.5
  r.run(10);
  const float wanted = r.sp();
  CHECK(wanted >= 30.0f, "start setpoint %.1f", wanted);
  defrost_cycle(r);
  const float feed_low = r.feed();
  CHECK(feed_low < wanted - 3.0f, "the defrost must cool the feed (feed %.1f)", feed_low);
  r.tick();
  CHECK(std::fabs(r.sp() - std::min(wanted, r.feed() + 3.0f)) < 0.15f,
        "restart: setpoint %.1f, expected feed %.1f + 3", r.sp(), r.feed());
  int t = recover(r, wanted, 3.0f);
  std::printf("  feed back within 1 °C of %.1f after %.1f min\n", wanted, t * 0.5);
  // The room cap survives the defrost (it is not restarted from the cold feed).
  CHECK(t * 0.5 < 60.0, "recovery took %.1f min", t * 0.5);
}

void test_room_at_target_restart_gets_gap_1() {
  std::printf("room at target: defrost restart at feed + 1 (gentle)\n");
  Rig r;
  r.room_z1.state = 19.6f;
  r.run(10);
  defrost_cycle(r);
  // The cap searches down while the room is at target, so no recovery
  // target here: only the gentle gap.
  for (int i = 0; i < 40; i++) {
    r.tick();
    CHECK(r.sp() <= r.feed() + 1.05f, "setpoint %.1f more than 1 over feed %.1f", r.sp(), r.feed());
  }
}

void test_cold_start_is_capped_by_gap() {
  std::printf("cold start (stopped, feed ~21): setpoint at feed + 3, not the wanted flow\n");
  Rig r;
  r.run(10);
  r.set_compressor(false, 0);
  r.set_feed(22.0f);
  r.run(10);  // one AA cycle while stopped
  CHECK(std::fabs(r.sp() - (r.feed() + 3.0f)) < 0.15f, "idle setpoint %.1f, expected feed %.1f + 3", r.sp(), r.feed());
}

void test_late_restart_keeps_cap() {
  std::printf("compressor restarts 7 min after the defrost end: the cap is kept\n");
  Rig r;
  r.run(10);
  const float wanted = r.sp();
  r.set_defrost(true);
  r.run(12);
  r.set_compressor(false, 0);
  r.run(4);
  r.set_defrost(false);
  r.run(14);  // 7 min stopped after the defrost, AA cycles run idle
  r.set_compressor(true, 26);
  int t = recover(r, wanted, 3.0f);
  std::printf("  feed back within 1 °C of %.1f after %.1f min\n", wanted, t * 0.5);
  // The feed starts colder than after a 2-min restart; a reset cap takes ~200 min.
  CHECK(t * 0.5 < 90.0, "recovery took %.1f min: cap restarted from the cold feed", t * 0.5);
}

void test_overshoot_over_ceiling_stays_under_ftc_stop() {
  std::printf("feed overshoots the weather ceiling: setpoint never at feed - 2 (FTC stop)\n");
  Rig r;
  r.run(10);
  for (float f : {35.0f, 35.5f, 36.5f}) {
    for (int i = 0; i < 4; i++) r.sim_hold_feed(f);
    CHECK(r.sp() >= r.feed() - 1.55f, "setpoint %.1f with feed %.1f: FTC stops at feed - 2", r.sp(), r.feed());
  }
}

void test_dhw_to_heating_opens_gap() {
  std::printf("DHW back to heating with a cold zone loop: setpoint at feed + 3\n");
  Rig r;
  r.run(10);
  r.hp.status.Operation = Status::OperationMode::DHW_ON;
  r.op_mode.publish_state(1.0f);
  r.run(10);
  r.set_feed(22.0f);
  r.hp.status.Operation = Status::OperationMode::HEAT_ON;
  r.op_mode.publish_state(2.0f);
  r.run(2);
  CHECK(std::fabs(r.sp() - (r.feed() + 3.0f)) < 0.15f, "setpoint %.1f, expected feed %.1f + 3", r.sp(), r.feed());
}

void test_gap_max_number() {
  std::printf("the HA number sets the largest gap\n");
  Rig r;
  r.gap_max.state = 4.5f;
  r.run(10);
  defrost_cycle(r);
  r.tick();
  CHECK(std::fabs(r.sp() - std::min(33.0f, r.feed() + 4.5f)) < 0.15f, "restart: setpoint %.1f, feed %.1f + 4.5", r.sp(), r.feed());
}

void test_outside_drop_lifts_cap() {
  std::printf("room at target, outside 6 -> 3 °C: the cap follows the weather ceiling up\n");
  Rig r;
  r.hp.status.OutsideTemperature = 6.0f;  // ceiling 31.75 at target 19.5
  r.room_z1.state = 19.6f;  // just above target: the cap searches down
  for (int i = 0; i < 80; i++) r.sim_hold_feed(32.0f);
  r.room_z1.state = 19.5f;  // at target: the cap holds
  for (int i = 0; i < 20; i++) r.sim_hold_feed(32.0f);
  const float held = r.sp();
  for (int i = 0; i < 20; i++) r.sim_hold_feed(32.0f);
  CHECK(std::fabs(r.sp() - held) < 0.05f, "at target the cap moved: %.1f -> %.1f", held, r.sp());
  CHECK(held < 32.6f, "cap did not search down (setpoint %.1f)", held);
  r.hp.status.OutsideTemperature = 3.0f;  // ceiling 31.75 -> 33.25
  for (int i = 0; i < 20; i++) r.sim_hold_feed(32.0f);
  std::printf("  setpoint %.1f -> %.1f\n", held, r.sp());
  CHECK(r.sp() >= held + 0.6f, "setpoint %.1f, held %.1f: cap did not follow the ceiling", r.sp(), held);
}

void test_target_and_slope_set_ceiling() {
  std::printf("room target and HA slope number set the weather ceiling\n");
  {
    Rig r;
    r.room_z1.state = 19.6f;  // just above target: the cap searches down under the feed + 1 limit
    for (int i = 0; i < 80; i++) r.sim_hold_feed(32.0f);
    r.room_z1.state = 19.5f;  // at target: the cap holds
    for (int i = 0; i < 20; i++) r.sim_hold_feed(32.0f);
    const float held = r.sp();
    r.hp.status.Zone1SetTemperature = 20.0f;  // ceiling +0.75
    r.room_z1.state = 20.0f;                  // room kept at target: only the ceiling moves the cap
    for (int i = 0; i < 10; i++) r.sim_hold_feed(32.0f);
    std::printf("  target 19.5 -> 20: setpoint %.1f -> %.1f\n", held, r.sp());
    CHECK(r.sp() >= held + 0.7f, "setpoint %.1f, held %.1f: ceiling did not follow the target", r.sp(), held);
  }
  {
    Rig r;
    r.slope.state = 0.2f;  // ceiling 19.5 + 5.5 + 0.2 x 16 = 28.2
    // Feed low enough that the over-ceiling floor (feed - 1.5) is not the limit.
    for (int i = 0; i < 20; i++) r.sim_hold_feed(27.0f);
    CHECK(r.sp() <= 28.3f, "slope 0.2: setpoint %.1f over the 28.2 ceiling", r.sp());
  }
}

}  // namespace

// HA down (2026-12-03, 13 h): the feedback number stays frozen. After 30 min
// without a write the FTC room sensor drives the cap; the next write switches back.
void test_stale_room_feedback_falls_back_to_ftc() {
  std::printf("HA down: frozen room feedback replaced by the FTC room sensor after 30 min\n");
  Rig r;
  r.hp.status.Zone1RoomTemperature = 20.2f;  // FTC sensor: room 0.7 above target
  r.room_z1.state = 18.6f;                   // frozen HA value: 0.9 below
  int answered = -1;
  r.run(10);
  float t = r.opt->room_temp_and_source(OptimizerZone::ZONE_1, &answered);
  CHECK(answered == 1 && std::fabs(t - 18.6f) < 0.01f, "HA up: room %.1f from source %d, wanted 18.6 from 1", t, answered);
  r.ha_up = false;
  r.run(50);  // 25 min since the last write: still the HA value
  t = r.opt->room_temp_and_source(OptimizerZone::ZONE_1, &answered);
  CHECK(answered == 1, "stale too early: source %d after 25 min", answered);
  r.run(20);  // 35 min
  t = r.opt->room_temp_and_source(OptimizerZone::ZONE_1, &answered);
  CHECK(answered == 0 && std::fabs(t - 20.2f) < 0.01f, "HA down 35 min: room %.1f from source %d, wanted 20.2 from 0", t, answered);
  r.ha_up = true;
  r.run(10);  // next 5 min write
  t = r.opt->room_temp_and_source(OptimizerZone::ZONE_1, &answered);
  CHECK(answered == 1 && std::fabs(t - 18.6f) < 0.01f, "HA back: room %.1f from source %d, wanted 18.6 from 1", t, answered);
}

int main(int argc, char **argv) {
  sim_verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;
  test_room_low_restart_gets_gap_3();
  test_room_at_target_restart_gets_gap_1();
  test_cold_start_is_capped_by_gap();
  test_late_restart_keeps_cap();
  test_overshoot_over_ceiling_stays_under_ftc_stop();
  test_dhw_to_heating_opens_gap();
  test_gap_max_number();
  test_outside_drop_lifts_cap();
  test_target_and_slope_set_ceiling();
  test_stale_room_feedback_falls_back_to_ftc();
  if (failures) {
    std::printf("optimizer_sim_test: %d FAILED\n", failures);
    return 1;
  }
  std::printf("optimizer_sim_test: OK\n");
  return 0;
}
