#pragma once

// Pure flow-setpoint shaping helpers used by the auto-adaptive loop.
// Kept free of ESPHome types so tests/flow_shaping_test.cpp can build them on a PC.

#include <algorithm>
#include <cmath>

namespace esphome
{
  namespace optimizer
  {
    // A setpoint more than this below the feed risks an FTC compressor stop.
    constexpr float FLOW_FLOOR_BELOW_FEED = 0.5f;
    // Above the weather ceiling the setpoint may sit this far below the feed.
    // The FTC stops the compressor at feed = setpoint + 2 (2026-11-29 02:06,
    // 20 s after a setpoint written at feed - 2), so stay under that.
    constexpr float FLOW_FLOOR_BELOW_FEED_OVER_CEILING = 1.5f;

    // How far above the zone feed the heating setpoint may go, from how far
    // the room is below its target. The FTC picks the compressor frequency from
    // that gap: 0.5-1 °C gave 30-52 Hz starts, 4-4.8 °C gave 94 Hz on every
    // defrost restart (2026-11-29). At target the gap stays at 1 °C (gentle,
    // efficient); a room 0.1 °C low gets 2 °C, 0.2 °C or more low gets
    // gap_max (default 3 °C; ~70 Hz is an interpolation, no starts were
    // measured between 1.5 and 3.5 °C), so a cold start or a defrost restart
    // catches up without the 94 Hz ramp and its overshoot. No
    // defrost-specific state: a defrost restart is a start with a cold loop.
    constexpr float FLOW_GAP_MIN = 1.0f;
    constexpr float FLOW_GAP_PER_K = 10.0f;
    constexpr float FLOW_GAP_MAX = 3.0f;

    inline float room_flow_gap(float room_error, float gap_max = FLOW_GAP_MAX)
    {
      if (std::isnan(gap_max))
        gap_max = FLOW_GAP_MAX;
      gap_max = std::max(gap_max, FLOW_GAP_MIN);
      if (std::isnan(room_error))
        return FLOW_GAP_MIN;
      return std::clamp(FLOW_GAP_MIN + FLOW_GAP_PER_K * std::max(room_error, 0.0f), FLOW_GAP_MIN, gap_max);
    }

    // Heating setpoint for a running compressor: the target, kept between
    // feed - FLOW_FLOOR_BELOW_FEED and feed + gap (room_flow_gap). Above
    // `ceiling` (the weather ceiling) the floor drops to feed -
    // FLOW_FLOOR_BELOW_FEED_OVER_CEILING and the setpoint walks down to the
    // ceiling as the feed falls. Without that the floor chases a feed the FTC
    // keeps pushing up after a cold start (66 Hz ramp), and the setpoint climbs
    // far past the weather curve with the compressor at 50+ Hz; a setpoint
    // dropped straight to the ceiling stops the compressor instead.
    inline float live_heating_flow(float target, float feed, float ceiling = NAN, float gap = FLOW_GAP_MIN)
    {
      if (std::isnan(feed) || std::isnan(target))
        return target;
      float flow = std::min(target, feed + gap);
      flow = std::max(flow, feed - FLOW_FLOOR_BELOW_FEED);
      if (!std::isnan(ceiling))
        flow = std::min(flow, std::max(ceiling, feed - FLOW_FLOOR_BELOW_FEED_OVER_CEILING));
      return std::round(flow * 10.0f) / 10.0f;
    }

    // Heating setpoint while the compressor is stopped: at most feed + gap.
    // The FTC picks its start frequency from the gap between setpoint and zone
    // feed (see room_flow_gap). It restarts with the setpoint at the feed, so
    // this does not block the restart.
    inline float idle_heating_flow(float target, float feed, float gap = FLOW_GAP_MIN)
    {
      if (std::isnan(feed) || std::isnan(target))
        return target;
      return std::round(std::min(target, feed + gap) * 10.0f) / 10.0f;
    }

    // Room-driven cap on the heating flow, moved once per auto-adaptive cycle
    // (5 min): down by ROOM_CAP_STEP while the room is above target +
    // ROOM_CAP_ABOVE_TARGET, down by ROOM_CAP_SEARCH_STEP while it reads just
    // above target, held while it reads the target, up while it reads below.
    // The rise is ROOM_CAP_RISE_PER_K per K below target, kept between
    // ROOM_CAP_RISE_STEP and ROOM_CAP_RISE_STEP_MAX: one reading low creeps up
    // (the room answers in hours, a fast rise overshoots), a room well below
    // catches up. The old fixed 0.1 rise and hold at target - 0.1 left the desk
    // at 18.6 for 4 h on 2026-11-30 after a cooling night. The slow search down
    // finds the lowest flow that still holds the target. Auto-adaptive itself
    // never aims below return + base delta-T, so without this cap the flow
    // only ratchets up.
    constexpr float ROOM_CAP_STEP = 0.2f;
    constexpr float ROOM_CAP_SEARCH_STEP = 0.1f;
    constexpr float ROOM_CAP_RISE_PER_K = 1.0f;
    constexpr float ROOM_CAP_RISE_STEP = 0.1f;
    // 0.3 K over the feed per cycle keeps starts near 30-40 Hz; 0.5 pushed past 50.
    constexpr float ROOM_CAP_RISE_STEP_MAX = 0.3f;
    constexpr float ROOM_CAP_ABOVE_TARGET = 0.2f;
    // One 0.1 °C sensor reading at target, with float noise: hold.
    constexpr float ROOM_CAP_DEADBAND = 0.05f;

    // lo should include feed - FLOW_FLOOR_BELOW_FEED while the compressor runs,
    // so the cap does not wind down below what can actually be applied.
    // A cap that is not set yet (boot, new run) starts from `start`, the flow
    // setpoint in use, so a run never begins with a free climb to hi.
    // hi_prev is the ceiling given last cycle (NAN when unknown): a live cap
    // follows the ceiling's change, so a cooling night lifts it along the
    // weather curve before the room falls, and a warming day lowers it.
    inline float next_room_cap(float cap, float start, float room, float target, float lo, float hi, float hi_prev = NAN)
    {
      if (std::isnan(cap))
        cap = std::isnan(start) ? hi : start;
      else if (!std::isnan(hi_prev))
        cap += hi - hi_prev;
      if (!std::isnan(room) && !std::isnan(target))
      {
        if (room > target + ROOM_CAP_ABOVE_TARGET)
          cap -= ROOM_CAP_STEP;
        else if (room > target + ROOM_CAP_DEADBAND)
          cap -= ROOM_CAP_SEARCH_STEP;
        else if (room < target - ROOM_CAP_DEADBAND)
          cap += std::clamp(ROOM_CAP_RISE_PER_K * (target - room), ROOM_CAP_RISE_STEP, ROOM_CAP_RISE_STEP_MAX);
      }
      return std::clamp(cap, std::min(lo, hi), hi);
    }

    // Weather ceiling for the room cap: a heating curve, target +
    // WEATHER_CEILING_OFFSET + slope x (target - outside). The slope is the
    // house's heat loss against its radiators (lower = better insulated); 0.5
    // at a 19 °C target gives 29 °C at +10 °C outside, 34 °C at 0 °C and 37.5
    // °C at -7 °C, the fixed curve this replaced, which held the desk near 19
    // at 31-32 °C flow and 3-7 °C outside (2026-11-30/12-01). Each degree of
    // target adds 1 + slope to the flow.
    constexpr float WEATHER_CEILING_OFFSET = 5.5f;
    constexpr float WEATHER_CEILING_SLOPE = 0.5f;

    inline float weather_flow_ceiling(float outside, float target, float slope = WEATHER_CEILING_SLOPE)
    {
      if (std::isnan(outside) || std::isnan(target))
        return 38.0f;
      if (std::isnan(slope))
        slope = WEATHER_CEILING_SLOPE;
      return target + WEATHER_CEILING_OFFSET + slope * (target - outside);
    }
  } // namespace optimizer
} // namespace esphome
