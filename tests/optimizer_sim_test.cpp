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
  number::Number bias, room_z1, room_z2, max_flow, min_flow, max_flow_z2, min_flow_z2,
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
    s.Operation = Status::OperationMode::HEAT_ON;
    s.ServerControl = false;
    s.OutsideTemperature = 2.0f;
    s.Zone1SetTemperature = 19.5f;
    s.Zone1RoomTemperature = 18.6f;
    s.Zone1FlowTemperatureSetPoint = 33.0f;
    s.HpFeedTemperature = 32.0f;
    s.HpReturnTemperature = 28.0f;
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
    opt = new Optimizer(st);
    // Compressor callbacks are ignored in the first minute after boot.
    sim_now_ms = 10UL * 60UL * 1000UL;
    last_aa_ms = sim_now_ms;
    publish_all();
  }
  ~Rig() { delete opt; }

  float sp() const { return hp.status.Zone1FlowTemperatureSetPoint; }
  float feed() const { return hp.status.HpFeedTemperature; }

  void publish_all() {
    const Status &s = hp.status;
    hp_feed.publish_state(s.HpFeedTemperature);
    compressor.publish_state(s.CompressorOn);
    defrost.publish_state(s.DefrostActive);
  }

  void set_feed(float f) {
    hp.status.HpFeedTemperature = std::round(f * 2.0f) / 2.0f;  // the bus reports 0.5 °C steps
    hp_feed.publish_state(hp.status.HpFeedTemperature);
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

  // Toy plant: running, the feed climbs towards setpoint + 2 at 0.25 °C a tick
  // (a setpoint at feed + 1 still lets it rise, slowly); stopped it cools.
  void plant() {
    float f = feed();
    if (hp.status.DefrostActive)
      f -= 0.5f;
    else if (is_running())
      f += std::clamp((sp() + 2.0f - f) * 0.1f, -0.25f, 0.25f);
    else
      f -= 0.1f;
    set_feed(f);
  }
  bool is_running() const { return hp.status.CompressorOn && hp.status.CompressorFrequency > 0; }

  // One 30 s firmware tick.
  void tick() {
    sim_now_ms += TICK_MS;
    plant();
    opt->check_lockout_expiration();
    opt->predictive_short_cycle_check();
    if (sim_now_ms - last_aa_ms >= 5UL * 60UL * 1000UL) {
      last_aa_ms = sim_now_ms;
      opt->run_auto_adaptive_loop();
    }
  }
  void run(int ticks) { for (int i = 0; i < ticks; i++) tick(); }
  // One tick with the feed pinned (no plant), for the cap test.
  void sim_hold_feed(float f) {
    sim_now_ms += TICK_MS;
    set_feed(f);
    opt->check_lockout_expiration();
    opt->predictive_short_cycle_check();
    if (sim_now_ms - last_aa_ms >= 5UL * 60UL * 1000UL) {
      last_aa_ms = sim_now_ms;
      opt->run_auto_adaptive_loop();
    }
  }
};

// Defrost shaped like the 2026-11-28 18:48 one: 6 min with the compressor
// running (feed dropping 0.5 °C a tick), then 2 min stopped, then a restart.
void defrost_cycle(Rig &r) {
  r.set_defrost(true);
  r.run(12);
  r.set_compressor(false, 0);
  r.run(4);
  r.set_defrost(false);
  r.set_compressor(true, 26);
}

void test_hold_through_defrost_and_recovery() {
  std::printf("hold through defrost and recovery\n");
  Rig r;
  r.run(10);  // settle the guard and the AA loop at the start state
  const float before = r.sp();
  CHECK(before >= 30.0f, "start setpoint %.1f", before);

  r.set_defrost(true);
  for (int i = 0; i < 12; i++) {
    r.tick();
    CHECK(std::fabs(r.sp() - before) < 0.05f, "during defrost setpoint %.1f, before %.1f", r.sp(), before);
  }
  r.set_compressor(false, 0);
  r.run(4);
  CHECK(std::fabs(r.sp() - before) < 0.05f, "stop in defrost: setpoint %.1f, before %.1f", r.sp(), before);
  const float feed_low = r.feed();
  CHECK(feed_low < before - 5.0f, "the defrost must cool the feed well below the hold (feed %.1f)", feed_low);

  // Restart: the bug case. Before the fix the setpoint fell to feed + 1 here.
  r.set_defrost(false);
  r.set_compressor(true, 26);
  r.tick();
  CHECK(std::fabs(r.sp() - before) < 0.05f, "restart: setpoint %.1f, expected the hold %.1f (feed %.1f)",
        r.sp(), before, r.feed());

  // Held while the feed recovers, released within 1 °C of the hold.
  int ticks = 0;
  while (r.feed() < before - 1.0f && ticks < 90) {
    CHECK(std::fabs(r.sp() - before) < 0.05f, "recovery: setpoint %.1f, hold %.1f, feed %.1f", r.sp(), before, r.feed());
    r.tick();
    ticks++;
  }
  CHECK(ticks < 90, "feed never recovered (feed %.1f)", r.feed());
  std::printf("  feed back within 1 °C of %.1f after %.1f min\n", before, ticks * 0.5);

  // After release the normal live band applies: never below feed - 0.5.
  r.run(20);
  CHECK(r.sp() >= r.feed() - 0.55f, "after release: setpoint %.1f below feed %.1f - 0.5", r.sp(), r.feed());
}

void test_hold_capped_at_45_min() {
  std::printf("hold released after 45 min if the feed never recovers\n");
  Rig r;
  r.run(10);
  const float before = r.sp();
  defrost_cycle(r);
  // Pin the feed low: the plant cannot recover.
  int held = 0;
  for (int i = 0; i < 120; i++) {
    r.sim_hold_feed(20.0f);
    if (std::fabs(r.sp() - before) < 0.05f) held = i + 1;
  }
  // Defrost started 8 min before the restart; the cap counts from the defrost start.
  const double held_min = held * 0.5 + 8.0;
  std::printf("  hold kept %.1f min after the defrost start\n", held_min);
  CHECK(held_min >= 44.0 && held_min <= 46.5, "hold lasted %.1f min, expected 45", held_min);
  CHECK(r.sp() < before - 0.5f, "after the cap the setpoint follows the feed again (%.1f)", r.sp());
}

void test_dhw_takes_no_hold() {
  std::printf("a DHW run (hands-off, no defrost) takes no hold\n");
  Rig r;
  r.run(10);
  r.hp.status.Operation = Status::OperationMode::DHW_ON;
  r.op_mode.publish_state(1.0f);
  r.run(10);
  r.hp.status.Operation = Status::OperationMode::HEAT_ON;
  r.op_mode.publish_state(2.0f);
  r.set_feed(22.0f);
  r.run(2);
  CHECK(r.sp() < 30.0f, "no defrost: setpoint %.1f should follow the cold feed, not a hold", r.sp());
}

void test_two_defrosts_in_a_row() {
  std::printf("a second defrost takes a fresh hold\n");
  Rig r;
  r.run(10);
  defrost_cycle(r);
  r.run(120);  // recover and release
  const float before = r.sp();
  defrost_cycle(r);
  r.tick();
  CHECK(std::fabs(r.sp() - before) < 0.05f, "second defrost: setpoint %.1f, expected %.1f", r.sp(), before);
}

}  // namespace

int main(int argc, char **argv) {
  sim_verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;
  test_hold_through_defrost_and_recovery();
  test_hold_capped_at_45_min();
  test_dhw_takes_no_hold();
  test_two_defrosts_in_a_row();
  if (failures) {
    std::printf("optimizer_sim_test: %d FAILED\n", failures);
    return 1;
  }
  std::printf("optimizer_sim_test: OK\n");
  return 0;
}
