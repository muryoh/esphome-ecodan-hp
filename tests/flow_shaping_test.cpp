// Host-side check of components/optimizer/flow_shaping.h.
// Run: g++ -std=c++17 -I components/optimizer tests/flow_shaping_test.cpp -o /tmp/fs && /tmp/fs
#include <cassert>
#include <cmath>
#include <cstdio>
#include "flow_shaping.h"

using namespace esphome::optimizer;

static bool near(float a, float b) { return std::fabs(a - b) < 0.01f; }

int main()
{
  // Start with cold water: target 24, feed 20.5 -> only feed + 1.
  assert(near(live_heating_flow(24.0f, 20.5f), 21.5f));
  // Target within the band is kept.
  assert(near(live_heating_flow(25.3f, 25.0f), 25.3f));
  // Target far below the feed is raised to feed - 0.5 (no stop).
  assert(near(live_heating_flow(24.0f, 27.0f), 26.5f));
  // Above the weather ceiling the setpoint walks down at feed - 1.5 (the FTC stops at
  // feed = setpoint + 2), then stops at the ceiling.
  assert(near(live_heating_flow(29.0f, 37.0f, 29.0f), 35.5f));
  assert(near(live_heating_flow(29.0f, 31.0f, 29.0f), 29.5f));
  assert(near(live_heating_flow(29.0f, 30.0f, 29.0f), 29.0f));
  assert(near(live_heating_flow(29.0f, 29.4f, 29.0f), 29.0f));
  assert(near(live_heating_flow(24.0f, 27.0f, 29.0f), 26.5f));
  // Missing feed leaves the target alone.
  assert(near(live_heating_flow(24.0f, NAN), 24.0f));
  // Stopped: setpoint held at feed + 1 over a cold loop, target kept when warmer.
  assert(near(idle_heating_flow(24.0f, 20.5f), 21.5f));
  assert(near(idle_heating_flow(24.0f, 27.0f), 24.0f));
  assert(near(idle_heating_flow(24.0f, NAN), 24.0f));
  // Gap above the feed from the room error: 1 at or above target, 2 at 0.1 low, 3 from 0.2 low.
  assert(near(room_flow_gap(-0.3f), 1.0f));
  assert(near(room_flow_gap(0.0f), 1.0f));
  assert(near(room_flow_gap(0.1f), 2.0f));
  assert(near(room_flow_gap(0.2f), 3.0f));
  assert(near(room_flow_gap(0.8f), 3.0f));
  assert(near(room_flow_gap(NAN), 1.0f));
  // gap_max from the HA number: caps the gap, a missing or bogus value falls back.
  assert(near(room_flow_gap(0.8f, 4.5f), 4.5f));
  assert(near(room_flow_gap(0.15f, 4.5f), 2.5f));
  assert(near(room_flow_gap(0.8f, NAN), 3.0f));
  assert(near(room_flow_gap(0.8f, 0.0f), 1.0f));
  // Defrost restart (feed 28, wanted 32.8): room low -> feed + 3, room at target -> feed + 1.
  assert(near(live_heating_flow(32.8f, 28.0f, 34.0f, room_flow_gap(0.3f)), 31.0f));
  assert(near(live_heating_flow(32.8f, 28.0f, 34.0f, room_flow_gap(0.0f)), 29.0f));
  assert(near(idle_heating_flow(32.8f, 28.0f, room_flow_gap(0.3f)), 31.0f));
  // The gap never lifts the setpoint over the wanted flow.
  assert(near(live_heating_flow(30.0f, 28.5f, 34.0f, 3.0f), 30.0f));
  // Room cap starts at the max, then follows the room.
  assert(near(next_room_cap(NAN, NAN, 19.0f, 19.0f, 20.0f, 35.0f), 35.0f));
  assert(near(next_room_cap(28.0f, NAN, 19.4f, 19.0f, 20.0f, 35.0f), 27.8f));
  // Just above target: slow search down. At target: hold. Below: rise.
  assert(near(next_room_cap(28.0f, NAN, 19.1f, 19.0f, 20.0f, 35.0f), 27.9f));
  assert(near(next_room_cap(28.0f, NAN, 19.2f, 19.0f, 20.0f, 35.0f), 27.9f));
  assert(near(next_room_cap(28.0f, NAN, 19.04f, 19.0f, 20.0f, 35.0f), 28.0f));
  assert(near(next_room_cap(28.0f, NAN, 18.96f, 19.0f, 20.0f, 35.0f), 28.0f));
  assert(near(next_room_cap(28.0f, NAN, 18.9f, 19.0f, 20.0f, 35.0f), 28.1f));
  // The rise grows with the deficit, up to ROOM_CAP_RISE_STEP_MAX.
  assert(near(next_room_cap(28.0f, NAN, 18.85f, 19.0f, 20.0f, 35.0f), 28.15f));
  assert(near(next_room_cap(28.0f, NAN, 18.8f, 19.0f, 20.0f, 35.0f), 28.2f));
  assert(near(next_room_cap(28.0f, NAN, 18.7f, 19.0f, 20.0f, 35.0f), 28.3f));
  assert(near(next_room_cap(28.0f, NAN, 18.0f, 19.0f, 20.0f, 35.0f), 28.3f));
  // A new cap starts from the setpoint in use, not from the max.
  assert(near(next_room_cap(NAN, 26.0f, 19.1f, 19.0f, 20.0f, 29.0f), 25.9f));
  assert(near(next_room_cap(NAN, 26.0f, 19.0f, 19.0f, 20.0f, 29.0f), 26.0f));
  assert(near(next_room_cap(NAN, 26.0f, 18.5f, 19.0f, 20.0f, 29.0f), 26.3f));
  // A live cap follows the weather ceiling's change; a new cap does not.
  assert(near(next_room_cap(28.0f, NAN, 19.0f, 19.0f, 20.0f, 31.75f, 30.5f), 29.25f));
  assert(near(next_room_cap(28.0f, NAN, 18.8f, 19.0f, 20.0f, 31.75f, 30.5f), 29.45f));
  assert(near(next_room_cap(28.0f, NAN, 19.0f, 19.0f, 20.0f, 30.5f, 31.75f), 26.75f));
  assert(near(next_room_cap(28.0f, NAN, 19.0f, 19.0f, 20.0f, 31.75f, NAN), 28.0f));
  assert(near(next_room_cap(NAN, 26.0f, 19.0f, 19.0f, 20.0f, 31.0f, 30.0f), 26.0f));
  assert(near(next_room_cap(30.5f, NAN, 19.0f, 19.0f, 20.0f, 29.0f, 30.5f), 29.0f));
  // Night of 2026-11-30 replayed: cap at the floor (24.5), desk 18.8 then 18.7.
  // The fixed 0.1 rise reached 26.9 after these 2 h; now the ceiling is near.
  {
    float cap = 24.5f;
    for (int k = 0; k < 24; k++)
      cap = next_room_cap(cap, NAN, k < 12 ? 18.8f : 18.7f, 19.0f, 24.0f, 31.3f);
    assert(cap >= 30.0f);
  }
  // No wind-down below the running floor, never above the max.
  assert(near(next_room_cap(26.0f, NAN, 19.5f, 19.0f, 26.5f, 35.0f), 26.5f));
  assert(near(next_room_cap(35.0f, NAN, 18.0f, 19.0f, 20.0f, 35.0f), 35.0f));
  // Floor above the max: the max wins (the live guard handles the feed).
  assert(near(next_room_cap(30.0f, NAN, 19.0f, 19.0f, 31.0f, 29.0f), 29.0f));
  // Weather ceiling: slope 0.5 at a 19 target is the old fixed curve.
  assert(near(weather_flow_ceiling(10.0f, 19.0f), 29.0f));
  assert(near(weather_flow_ceiling(5.0f, 19.0f), 31.5f));
  assert(near(weather_flow_ceiling(0.0f, 19.0f), 34.0f));
  assert(near(weather_flow_ceiling(-7.0f, 19.0f), 37.5f));
  // One degree of target adds 1 + slope.
  assert(near(weather_flow_ceiling(5.0f, 20.0f), 33.0f));
  assert(near(weather_flow_ceiling(5.0f, 20.0f, 0.3f), 30.0f));
  // Unknown slope falls back to the default; unknown outside to 38.
  assert(near(weather_flow_ceiling(5.0f, 19.0f, NAN), 31.5f));
  assert(near(weather_flow_ceiling(NAN, 19.0f), 38.0f));
  std::puts("flow_shaping_test: OK");
  return 0;
}
