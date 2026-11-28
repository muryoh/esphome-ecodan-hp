#pragma once
// Host stand-in for the ESPHome API the optimizer uses, so the real optimizer
// sources build and run in tests/optimizer_sim_test.cpp. Only what the
// optimizer touches is here; behaviour is the simplest that matches ESPHome.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace esphome {
inline uint32_t sim_now_ms = 0;
inline uint32_t millis() { return sim_now_ms; }
inline bool sim_verbose = false;
template <typename T> std::optional<T> parse_number(const std::string &s) {
  try { return static_cast<T>(std::stol(s)); } catch (...) { return std::nullopt; }
}
}
#define ESP_LOG_(lvl, tag, fmt, ...) do { if (esphome::sim_verbose) std::printf("[%7.1f min] %s %s: " fmt "\n", esphome::sim_now_ms / 60000.0, lvl, tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGE(tag, fmt, ...) ESP_LOG_("E", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) ESP_LOG_("W", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) ESP_LOG_("I", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) ESP_LOG_("D", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGV(tag, fmt, ...) do {} while (0)
#define ESP_LOGCONFIG(tag, fmt, ...) do {} while (0)

namespace esphome {
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
};

template <typename T> class StateHolder {
 public:
  T state{};
  bool has_state() const { return true; }
  void add_on_state_callback(std::function<void(T)> cb) { cbs_.push_back(cb); }
  void publish_state(T x) { state = x; for (auto &cb : cbs_) cb(x); }
 private:
  std::vector<std::function<void(T)>> cbs_;
};

namespace switch_ {
class Switch : public StateHolder<bool> {
 public:
  void turn_on() { publish_state(true); }
  void turn_off() { publish_state(false); }
};
}
namespace binary_sensor { class BinarySensor : public StateHolder<bool> {}; }
namespace sensor { class Sensor : public StateHolder<float> {}; }
namespace number { class Number : public StateHolder<float> {}; }
namespace select {
class Select {
 public:
  size_t index = 0;
  bool has_state() const { return true; }
  std::optional<size_t> active_index() const { return index; }
  std::string current_option() const { return std::to_string(index); }
};
}
namespace climate {
enum ClimateMode { CLIMATE_MODE_OFF = 0, CLIMATE_MODE_HEAT = 3 };
class ClimateCall {
 public:
  ClimateCall &set_target_temperature(float) { return *this; }
  void perform() {}
};
class Climate {
 public:
  float current_temperature = NAN;
  float target_temperature = NAN;
  ClimateMode mode = CLIMATE_MODE_HEAT;
  ClimateCall make_call() { return {}; }
};
}
namespace globals {
template <typename T> class RestoringGlobalsComponent {
 public:
  T &value() { return v_; }
 private:
  T v_{};
};
}
}  // namespace esphome

#include "../../components/ecodan/proto.h"
#include "../../components/ecodan/status.h"

namespace esphome {
namespace ecodan {
// The FTC as the optimizer sees it: a status and a setpoint write that the
// FTC echoes back at once (the real one echoes within a few seconds).
class EcodanHeatpump {
 public:
  Status status;
  int setpoint_writes = 0;
  const Status &get_status() const { return status; }
  void set_flow_target_temperature(float v, Zone zone) {
    setpoint_writes++;
    if (zone == Zone::ZONE_2) status.Zone2FlowTemperatureSetPoint = v;
    else status.Zone1FlowTemperatureSetPoint = v;
  }
  void set_controller_mode(CONTROLLER_FLAG, bool) {}
  void set_svc_state_before_lockout(CONTROLLER_FLAG f) { svc_ = f; }
  void reset_svc_state_before_lockout() { svc_.reset(); }
  std::optional<CONTROLLER_FLAG> get_svc_state_before_lockout() { return svc_; }
 private:
  std::optional<CONTROLLER_FLAG> svc_;
};
}
}
