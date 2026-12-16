#pragma once
// ComfortNet / ClimateTalk RECEIVE-ONLY bus monitor for ESPHome (ESP-IDF).
// Decodes status from whichever equipment reports on the bus, keyed by the
// originating node type in header byte 6:
//   0x02 gas furnace / 0x03 air handler  -> indoor_* values
//   0x05 heat pump                       -> hp_* values
// Our bus: Amana gas furnace control = network coordinator (addr 0xFF, reports
// as node type 0x02), ComfortNet thermostat at addr 0x01. Other address roles
// are learned from the coordinator's node-list message (0x14).
//
// What this adds over uart debug:
//  * every byte is timestamped ON THE ESP32 (esp_timer, microseconds), so
//    poll -> reply turnaround and bus gaps are measured on the wire, not by
//    when a log line reached the PC over Wi-Fi;
//  * complete frames are logged one per line (still "<<< AA:BB:..." so the
//    project's replay tools keep working);
//  * events: unanswered polls, coordinator retries/probing, re-registration,
//    session-ID changes, every control command, and any change in any data
//    payload (status, sensor data, defrost/aux bits) with the changed bytes;
//  * a summary every 60 s and Home Assistant sensors.
//
// NO TRANSMIT: the UART driver is installed with no TX pin, a zero-size TX
// buffer, and nothing in this file ever calls uart_write_bytes().
#include <algorithm>
#include <cctype>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#ifndef CN_NATIVE_TEST
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#endif

namespace cn {

constexpr uint8_t TEMP_SCALE_UNKNOWN = 0;
constexpr uint8_t TEMP_SCALE_CELSIUS = 1;
constexpr uint8_t TEMP_SCALE_FAHRENHEIT = 2;

static const char *const TAG = "cn";        // events, summaries
static const char *const TAGF = "cn.frame";  // raw frames

#ifndef CN_RX_GPIO
#define CN_RX_GPIO 16  // override per board: platformio_options build_flags -DCN_RX_GPIO=<n>
#endif
constexpr int RX_GPIO = CN_RX_GPIO;
constexpr uint32_t BYTE_US = 1042;     // 10 bits per byte at 9600 8N1
constexpr int64_t POLL_TIMEOUT_US = 1000000;  // no frame at all within 1 s = unanswered
constexpr int64_t PARTIAL_RESET_US = 200000;  // drop half-frames after 200 ms idle
constexpr int64_t SUMMARY_US = 60000000;      // summary every 60 s
constexpr size_t MAX_FRAME = 267;             // 10 header + <=255 payload + 2 checksum

struct Frame {
  int64_t last_us = 0;  // time the last byte finished arriving
  uint16_t len = 0;
  uint8_t d[MAX_FRAME] = {};
  // Set by the bus node when it queues the frame: its address and the request it
  // had outstanding at that moment. The monitor decodes the frame later, when the
  // node may already have moved on to its next request.
  bool self_ctx = false;
  uint8_t self_addr = 0, self_req_type = 0, self_req_mt = 0;
  int64_t start_us() const { return last_us - int64_t(len) * BYTE_US; }  // est. first start bit
};

inline bool checksum_ok(const uint8_t *d, size_t n) {
  unsigned a = 0xAA, b = 0;
  for (size_t i = 0; i < n; ++i) { a = (a + d[i]) % 255u; b = (b + a) % 255u; }
  return a == 0 && b == 0;
}

// Same framing rules as the decoder in this project's earlier bench prototype
// (GoodmanStandalone v2.0, MIT), plus per-byte timestamps.
class Decoder {
 public:
  uint32_t good = 0, bad = 0, dropped = 0;
  template <class F> void feed(uint8_t b, int64_t ts, F &&emit) {
    if (used_ == CAP) { shift(1); ++dropped; }
    buf_[used_] = b; ts_[used_] = ts; ++used_;
    decode(emit);
  }
  void reset_partial() { dropped += used_; used_ = 0; }
  size_t pending() const { return used_; }
  int64_t last_ts() const { return used_ ? ts_[used_ - 1] : 0; }

 private:
  static constexpr size_t CAP = MAX_FRAME * 2;
  uint8_t buf_[CAP] = {};
  int64_t ts_[CAP] = {};
  size_t used_ = 0;
  void shift(size_t n) {
    if (n >= used_) { used_ = 0; return; }
    memmove(buf_, buf_ + n, used_ - n);
    memmove(ts_, ts_ + n, (used_ - n) * sizeof(int64_t));
    used_ -= n;
  }
  template <class F> void decode(F &&emit) {
    while (used_ >= 10) {
      if ((buf_[2] != 0x00 && buf_[2] != 0x02) || (buf_[8] != 0x20 && buf_[8] != 0xA0)) {
        shift(1); ++dropped; continue;
      }
      const size_t n = 12u + buf_[9];
      if (used_ < n) return;
      if (checksum_ok(buf_, n)) {
        Frame f; f.len = uint16_t(n); memcpy(f.d, buf_, n); f.last_us = ts_[n - 1];
        ++good; emit(f); shift(n);
      } else { ++bad; ++dropped; shift(1); }
    }
  }
};

inline void to_hex(const uint8_t *d, size_t n, char *out, size_t cap) {
  static const char hx[] = "0123456789ABCDEF";
  size_t at = 0;
  for (size_t i = 0; i < n && at + 4 < cap; ++i) {
    if (i) out[at++] = ':';
    out[at++] = hx[d[i] >> 4]; out[at++] = hx[d[i] & 15];
  }
  out[at] = 0;
}

inline const char *mt_name(uint8_t mt) {
  // Names follow published ClimateTalk listings; treat as labels, not proof.
  switch (mt & 0x7F) {
    case 0x00: return "R2R/poll";
    case 0x01: return "get-config";
    case 0x02: return "get-status";
    case 0x03: return "control";
    case 0x05: return "msg-0x05";
    case 0x06: return "get-diagnostics";
    case 0x07: return "get-sensor";
    case 0x0E: return "get-ident";
    case 0x10: return "shared-data-0x10";
    case 0x14: return "node-list";
    case 0x1D: return "dma-read";
    case 0x1E: return "dma-motor";
    case 0x21: return "mfg-motor";
    case 0x41: return "get-user-menu";
    case 0x79: return "discovery";
    case 0x7A: return "set-address";
    case 0x7B: return "get-node-id";
    case 0x7D: return "shared-data-sector";
    default: return nullptr;
  }
}

struct Latency {
  uint32_t n = 0, min_us = UINT32_MAX, max_us = 0, last_us = 0;
  uint64_t sum_us = 0;
  uint32_t hist[8] = {};  // <5, <10, <20, <50, <100, <200, <300, >=300 ms
  void add(int64_t v) {
    if (v < 0) v = 0;
    const uint32_t u = uint32_t(v);
    ++n; sum_us += u; last_us = u;
    if (u < min_us) min_us = u;
    if (u > max_us) max_us = u;
    static const uint32_t edges[7] = {5000, 10000, 20000, 50000, 100000, 200000, 300000};
    int i = 0; while (i < 7 && u >= edges[i]) ++i;
    ++hist[i];
  }
  uint32_t avg_us() const { return n ? uint32_t(sum_us / n) : 0; }
};

struct Node {
  uint32_t polls = 0, replies = 0, unanswered = 0, consec_unanswered = 0, max_consec = 0;
  uint32_t data_sent = 0, acks_sent = 0;
  int64_t last_poll_us = 0, last_heard_us = 0;
  uint32_t last_poll_gap_ms = 0, max_poll_gap_ms = 0, window_max_poll_gap_ms = 0;
  Latency reply, window_reply, ack;
  std::vector<uint8_t> session;
};

class Monitor {
 public:
  std::map<uint8_t, Node> nodes;
  std::map<uint8_t, uint8_t> node_types;
  // Header byte 6 (source node type) last seen from each subordinate address;
  // names a node before the coordinator's node list has been heard.
  std::map<uint8_t, uint8_t> header_types_;
  // "[01 Thermostat -> FF Gas Furnace (coordinator)] ", sender and destination
  // of the frame being processed, prepended to every log line about it.
  std::string from_;
  uint32_t frames = 0, data_frames = 0, not_acked = 0, marks = 0;
  uint32_t max_gap_ms = 0, window_max_gap_ms = 0;
  int64_t last_frame_us = 0;
  std::string last_command = "none yet";
  std::string last_sensor_87 = "none yet";
  // Decoded values. Status layouts per kdschlosser/ClimateTalk MDI decoders (MIT);
  // the gas-furnace layout additionally confirmed against live captures
  // (fan 25%->50% moved d[5]/d[17] 0x32->0x64 and d[13..14] 550->1100 CFM).
  float outdoor_f = NAN;            // 0x87 sensor reply, if anything reports one
  int64_t outdoor_us = 0;           // when outdoor_f was last received (esp_timer us; 0 = never)
  // Indoor unit: filled by whichever of gas furnace (0x02) or air handler (0x03)
  // reports status on this bus.
  std::string indoor_type = "unknown";   // "gas furnace" / "air handler"
  float indoor_cfm = NAN;                // airflow
  float indoor_fan_pct = NAN;            // fan demand actual
  float indoor_heat_pct = NAN;           // heat demand
  float indoor_heat_actual = NAN;        // furnace d[15]; not present in air handler MDI
  float indoor_cool_actual = NAN;        // furnace d[16]; not present in air handler MDI
  uint8_t indoor_fault_crit = 0, indoor_fault_minor = 0;   // status d[0]/d[1] (0 = no fault)
  float indoor_humid_pct = NAN;          // humidification demand
  float indoor_dehum_pct = NAN, indoor_dehum_actual = NAN;
  std::string indoor_fan_mode = "unknown";
  // Heat pump (node type 0x05), if one reports on this bus.
  float hp_heat_actual = NAN;       // compressor capacity actually running, heat (status d[5])
  float hp_cool_actual = NAN;       // same, cooling (status d[6])
  bool hp_defrost = false;          // heat pump reports defrost
  uint8_t hp_fault_crit = 0, hp_fault_minor = 0;   // heat pump status d[0]/d[1]
  float hp_dehum_pct = NAN, hp_dehum_actual = NAN; // heat pump status d[4] / d[11]
  float stat_dehum_pct = 0;         // thermostat's last dehumidify command (0x62)
  bool defrost = false, aux_heat = false, emergency_heat = false;
  // Tier-2 opportunistic decodes: appear when equipment registers (0x81 config),
  // or when the thermostat's dealer/diagnostic menus query the bus (0x8E ident,
  // 0x86 fault history, 0x1D/0x1E ECM motor data).
  std::string indoor_ident;              // combined identification from 0x8E
  std::string indoor_model_number, indoor_serial_number;
  std::string indoor_menu_model_number, indoor_menu_serial_number, indoor_menu_software_version;
  // Editable menu items: the [selected] value plus every choice the menu offered, in menu order.
  std::string indoor_setup_ht_trim, indoor_setup_ht_on, indoor_setup_ht_off, indoor_setup_ht_adj;
  std::vector<std::string> indoor_setup_ht_trim_options, indoor_setup_ht_on_options;
  std::vector<std::string> indoor_setup_ht_off_options, indoor_setup_ht_adj_options;
  std::string indoor_status_menu_mode;
  float indoor_status_menu_cfm = NAN;
  std::string indoor_nonct_cl_kbtu, indoor_nonct_cl_trim, indoor_nonct_cl_profile;
  std::string indoor_nonct_cl_on, indoor_nonct_cl_off;
  std::vector<std::string> indoor_nonct_cl_kbtu_options, indoor_nonct_cl_trim_options;
  std::vector<std::string> indoor_nonct_cl_profile_options, indoor_nonct_cl_on_options;
  std::vector<std::string> indoor_nonct_cl_off_options;
  // Indoor unit CONFIG menu (main 1, sub 0): "HT STG MOD", "INPUT RATE 120 KBTU", "FAN HP 1".
  std::string indoor_config_ht_stages, indoor_config_fan_hp;
  float indoor_config_input_kbtu = NAN;
  // Indoor unit Diagnostics menu (main 2, sub 0): stored fault codes, compacted to
  // "1: B4 MOTOR TRIPS; 2: B6 MOTOR VOLTS; ..." (or "none") to fit a HA text sensor.
  std::string indoor_diag_faults;
  std::string stat_ident;               // combined thermostat identification from 0x8E
  std::string stat_model_number, stat_serial_number;
  float indoor_heat_stages = NAN, indoor_cool_stages = NAN;  // config d[1] nibbles (0x0F = variable)
  float indoor_btu = NAN;                // config d[4] * 1000
  float indoor_max_cfm = NAN;            // config d[7..8] (little endian, like every CFM field)
  std::string fault_history;             // 0x86 reply, null-separated ASCII entries
  float motor_rpm = NAN, motor_cfm = NAN;  // 0x1E DMA motor status reply
  // Thermostat status (0x82) and configuration (0x81), requested by the
  // diagnostic node. stat_display_temp_raw keeps the two display-temperature
  // bytes in wire order (d[7]<<8 | d[8]); stat_room_f is the decoded value.
  float stat_room_f = NAN, stat_display_temp_raw = NAN, stat_rh = NAN;
  float stat_heat_sp = NAN, stat_cool_sp = NAN;
  // CmdRef Table 160: MDI byte 4 = humidification, byte 5 = de-humidification
  // setpoint (0 = not enabled, 1-100 = %RH).
  float stat_humidification_sp = NAN, stat_dehumidification_sp = NAN;
  // Thermostat clock from the status MDI, raw as sent (0xFF = unknown/unavailable):
  // byte 11 day of week (0 = Monday), 12 hour, 13 minute, 14 second,
  // 25 year offset from 2000, 26 month (0 = January), 27 date (1-31).
  uint8_t stat_clock_dow = 0xFF, stat_clock_hour = 0xFF, stat_clock_min = 0xFF, stat_clock_sec = 0xFF;
  uint8_t stat_clock_year = 0xFF, stat_clock_month = 0xFF, stat_clock_date = 0xFF;
  // "Mon 20:12:00", or "" until a status reply with a valid hour/minute arrives.
  std::string stat_clock_time() const {
    if (stat_clock_hour > 23 || stat_clock_min > 59) return "";
    static const char *const days[] = {"Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};
    char s[24];
    if (stat_clock_sec <= 59)
      snprintf(s, sizeof(s), "%s %02u:%02u:%02u", stat_clock_dow <= 6 ? days[stat_clock_dow] : "???",
               stat_clock_hour, stat_clock_min, stat_clock_sec);
    else
      snprintf(s, sizeof(s), "%s %02u:%02u", stat_clock_dow <= 6 ? days[stat_clock_dow] : "???",
               stat_clock_hour, stat_clock_min);
    return s;
  }
  // "2026-12-14", or the raw bytes when they are not a valid date (the CTK02
  // seen so far sends 00/00/00 instead of 0xFF), "" before any status reply.
  std::string stat_clock_date_str() const {
    if (!stat_status_us) return "";
    char s[48];
    if (stat_clock_year != 0xFF && stat_clock_month <= 11 && stat_clock_date >= 1 && stat_clock_date <= 31)
      snprintf(s, sizeof(s), "%04u-%02u-%02u", 2000u + stat_clock_year, stat_clock_month + 1u, stat_clock_date);
    else
      snprintf(s, sizeof(s), "not set (raw y/m/d %02X/%02X/%02X)", stat_clock_year, stat_clock_month,
               stat_clock_date);
    return s;
  }
  // Thermostat time minus the real time-of-day when that status reply arrived,
  // in minutes (wrapped to +/-12 h). wall_seconds_of_day_now is "now" from a
  // real clock; now_us is esp_timer time. NAN if either side is unknown.
  float stat_clock_offset_min(int wall_seconds_of_day_now, int64_t now_us) const {
    if (wall_seconds_of_day_now < 0 || !stat_status_us || now_us < stat_status_us ||
        stat_clock_hour > 23 || stat_clock_min > 59) return NAN;
    const double at_reply = wall_seconds_of_day_now - double(now_us - stat_status_us) / 1e6;
    const double stat = stat_clock_hour * 3600.0 + stat_clock_min * 60.0 + (stat_clock_sec <= 59 ? stat_clock_sec : 0);
    double diff = std::fmod(stat - at_reply, 86400.0);
    if (diff > 43200.0) diff -= 86400.0;
    if (diff < -43200.0) diff += 86400.0;
    return float(diff / 60.0);
  }
  std::string stat_temp_scale = "unknown";
  std::atomic<uint8_t> stat_temp_scale_id{TEMP_SCALE_UNKNOWN};
  int64_t stat_status_us = 0;
  uint8_t stat_system_mode = 0xFF, stat_fan_setting = 0xFF;
  // Fan setting as the thermostat acts on it: from its manual-mode fan demand (66, fan mode 0)
  // to the furnace, > 0 % = 1 (On), 0 % = 0 (Auto); 0xFF until one is seen. The CTK thermostat
  // leaves status byte 30 (stat_fan_setting) at 0 even while its fan is on.
  uint8_t stat_fan_manual = 0xFF;
  int64_t stat_fan_manual_us = 0;
  // Status MDI byte 6: working (active) setpoint, degrees F.
  float stat_working_sp = NAN;
  // Status MDI byte 15 (CmdRef Table 160): bit 0 permanent hold, 1 temporary hold,
  // 2 startup hold, 3 programmable hold. 0xFF = not reported yet.
  uint8_t stat_hold_flags = 0xFF;
  // "permanent" / "temporary" / "startup" / "programmable" / "none", "" before any status.
  std::string stat_hold_str() const {
    if (stat_hold_flags == 0xFF) return "";
    if (stat_hold_flags & 0x01) return "permanent";
    if (stat_hold_flags & 0x02) return "temporary";
    if (stat_hold_flags & 0x04) return "startup";
    if (stat_hold_flags & 0x08) return "programmable";
    return "none";
  }
  std::string heat_pump_user_menu = "";
  std::map<std::tuple<uint8_t, uint8_t, uint8_t, uint16_t>, std::string> user_menus;
  int64_t heat_pump_user_menu_us = 0;
  float stat_demand_pct = 0;        // thermostat's current heat/cool/backup demand
  std::string stat_mode = "idle";
  std::string wall = "--:--:--";
  bool log_all = true;
  // Set by the diagnostic bus node (components/comfortnet_diag) while it is
  // joined: its own address, the node type its last request asked about and
  // that request's message type (0 = not given: any reply type matches).
  // All stay 0 in the receive-only sniffer.
  volatile uint8_t self_addr = 0, self_req_type = 0, self_req_mt = 0;

  // Node type a status (0x82) record belongs to, from its DB ID length byte
  // (CmdRef Tables 160-164); 0 when the length matches no known record.
  static uint8_t status_type_for_length(uint8_t len) {
    switch (len) {
      case 31: return 0x01;  // thermostat
      case 22: return 0x02;  // gas furnace
      case 20: return 0x03;  // air handler
      case 9: return 0x04;   // air conditioner
      case 12: return 0x05;  // heat pump
      default: return 0;
    }
  }

  // Node type names from CmdRef Annex B, Table 180. nullptr for reserved codes.
  static const char *node_type_name(uint8_t type) {
    static const char *const names[] = {
        nullptr, "Thermostat", "Gas Furnace", "Air Handler", "Air Conditioner", "Heat Pump",
        "Electric Furnace", "Package System - Gas", "Package System - Electric", "Crossover",
        "Secondary Compressor", "Air Exchanger", "Unitary Control", "Dehumidifier",
        "Electronic Air Cleaner", "ERV", "Humidifier (Evaporative)", "Humidifier (Steam)", "HRV",
        "IAQ Analyzer", "Media Air Cleaner", "Zone Control", "Zone User Interface", "Boiler",
        "Water Heater - Gas", "Water Heater - Electric", "Water Heater - Commercial", "Pool Heater",
        "Ceiling Fan", "Gateway", "Diagnostic Device", "Lighting Control", "Security System",
        "UV Light", "Weather Data Device", "Whole House Fan", "Solar Inverter", "Zone Damper",
        "Zone Temperature Control", "Temperature Sensor", "Occupancy Sensor"};
    if (type < sizeof(names) / sizeof(names[0])) return names[type];
    if (type == 0xA5) return "Network Coordinator";
    return nullptr;
  }

  // Node type at an address: our own bus node's address (when joined) is the
  // Diagnostic Device it joined as; otherwise the coordinator's node list (its
  // index 0 is the coordinator's own internal subordinate), else the source
  // node type the node itself put in header byte 6. 0 when none is known.
  uint8_t node_type_at(uint8_t addr) const {
    if (self_addr && addr == self_addr) return 0x1E;  // our own bus node: Diagnostic Device
    auto it = node_types.find(addr);
    if (it != node_types.end() && it->second) return it->second;
    auto h = header_types_.find(addr);
    return h != header_types_.end() ? h->second : 0;
  }

  // Spec name of the node at an address, e.g. "Thermostat"; the coordinator
  // address is always "Network Coordinator" (see who() for its device type).
  const char *node_name(uint8_t addr) const {
    if (addr == 0xFF) return "Network Coordinator";
    if (addr == 0x00) return "broadcast";
    const uint8_t t = node_type_at(addr);
    if (!t) return "unknown";
    const char *n = node_type_name(t);
    return n ? n : "reserved type";
  }

  // Log label for an address: "01 Thermostat", "FF Gas Furnace (coordinator)",
  // "0A not in node list", "03 type 2B (reserved)".
  std::string who(uint8_t addr) const {
    char s[64];
    if (addr == 0xFF) {
      const uint8_t t = node_type_at(0xFF);
      const char *n = t && t != 0xA5 ? node_type_name(t) : nullptr;
      if (n) snprintf(s, sizeof(s), "FF %s (coordinator)", n);
      else snprintf(s, sizeof(s), "FF Network Coordinator");
      return s;
    }
    if (addr == 0x00) return "00 broadcast";
    const uint8_t t = node_type_at(addr);
    const char *n = t ? node_type_name(t) : nullptr;
    if (n) snprintf(s, sizeof(s), "%02X %s%s", addr, n, self_addr && addr == self_addr ? " (this node)" : "");
    else if (t) snprintf(s, sizeof(s), "%02X type %02X (reserved)", addr, t);
    else snprintf(s, sizeof(s), "%02X not in node list", addr);
    return s;
  }

  // "[01 Thermostat -> FF Gas Furnace (coordinator)] ": log prefix for a frame.
  std::string route(uint8_t src, uint8_t dst) const {
    return "[" + who(src) + " -> " + who(dst) + "] ";
  }

  float stat_value(float value, int64_t now, bool polling_enabled, int64_t poll_interval_us) const {
    if (!polling_enabled || !stat_status_us || poll_interval_us <= 0 ||
        now < stat_status_us || now - stat_status_us > 2 * poll_interval_us)
      return NAN;
    return value;
  }

  std::map<uint32_t, std::vector<uint8_t>> last_frame_payload_;  // raw data-frame dedupe (log_all OFF)
  std::map<uint32_t, std::string> last_line_;                    // decoded-line dedupe (log_all OFF)

  static uint32_t control_key_(uint8_t src, uint8_t dst, uint8_t mt, uint8_t code) {
    return (uint32_t(src) << 24) | (uint32_t(dst) << 16) | (uint32_t(mt) << 8) | code;
  }

  // True when log_all is OFF and this data frame's payload matches the last one
  // seen for the same src/dst/node type/message type. Always records the payload,
  // so turning log_all OFF later compares against current data, not stale data.
  bool repeat_frame_(const Frame &f) {
    const uint8_t plen = f.d[9];
    const uint32_t key = (uint32_t(f.d[1]) << 24) | (uint32_t(f.d[0]) << 16) | (uint32_t(f.d[6]) << 8) | f.d[7];
    std::vector<uint8_t> now(f.d + 10, f.d + 10 + plen);
    auto &last = last_frame_payload_[key];
    const bool same = last == now;
    if (!same) last = std::move(now);
    return same && !log_all;
  }

  // Same idea for decoded event lines: true when log_all is OFF and 'what detail'
  // is unchanged for this key since it was last seen.
  bool repeat_line_(uint32_t key, const char *what, const char *detail) {
    std::string now = std::string(what) + " " + detail;
    auto &last = last_line_[key];
    const bool same = last == now;
    if (!same) last = std::move(now);
    return same && !log_all;
  }

  void on_frame(const Frame &f) {
    const uint8_t dst = f.d[0], src = f.d[1], mt = f.d[7], cls = f.d[8], plen = f.d[9];
    const uint8_t *p = f.d + 10;
    const int64_t start = f.start_us();
    int64_t gap = last_frame_us ? start - last_frame_us : 0;
    if (gap < 0) gap = 0;
    ++frames;
    const uint32_t gap_ms = uint32_t(gap / 1000);
    if (last_frame_us) {
      if (gap_ms > max_gap_ms) max_gap_ms = gap_ms;
      if (gap_ms > window_max_gap_ms) window_max_gap_ms = gap_ms;
      if (gap_ms >= 5000) ESP_LOGW(TAG, "[%s] BUS WAS SILENT %u.%01u s before this frame", wall.c_str(), unsigned(gap_ms / 1000), unsigned(gap_ms % 1000 / 100));
    }
    nodes[src].last_heard_us = f.last_us;
    last_frame_us = f.last_us;
    // The sender on the wire. Frames the coordinator relays carry its source
    // address and (on this furnace) its own node type, so the original sender
    // of a relayed reply cannot be told from the header and is not guessed.
    if (src != 0xFF && src != 0x00 && f.d[6]) header_types_[src] = f.d[6];
    from_ = route(src, dst);

    // ---- raw frame line (compatible with tools/trace_summary.py & replay_audit.py:
    // the sender goes in front, "<<< hex" stays last on the line)
    const bool is_poll = cls == 0xA0 && mt == 0x00 && src == 0xFF && dst != 0x00;
    // log_all OFF: data frames only, and only when the payload differs from the
    // last one with the same source, destination, node type and message type.
    const bool repeated_data = cls == 0x20 && repeat_frame_(f);
    if (log_all || (cls == 0x20 && !repeated_data)) {
      char hx[MAX_FRAME * 3 + 4];
      to_hex(f.d, f.len, hx, sizeof(hx));
      const uint32_t ms = uint32_t(f.last_us / 1000);
      ESP_LOGD(TAGF, "%st=%lu.%03lums gap=%lu.%01lums <<< %s", from_.c_str(), (unsigned long)ms,
               (unsigned long)(f.last_us % 1000), (unsigned long)(gap / 1000),
               (unsigned long)(gap % 1000 / 100), hx);
    }

    // ---- poll / reply bookkeeping
    if (poll_pending_) {
      Node &n = nodes[poll_addr_];
      if (src == poll_addr_) {
        n.replies++; n.consec_unanswered = 0;
        n.reply.add(start - poll_end_us_); n.window_reply.add(start - poll_end_us_);
      } else {
        unanswered(n, src);
      }
      poll_pending_ = false;
    }
    if (ack_pending_) {
      if (cls == 0xA0 && src == ack_to_ && dst == ack_from_) {
        nodes[src].ack.add(start - ack_end_us_);
        nodes[src].acks_sent++;
      } else {
        ++not_acked;
        ESP_LOGI(TAG, "[%s] %sdata mt=%02X was not immediately ACKed (next frame %02X->%02X)",
                 wall.c_str(), route(ack_from_, ack_to_).c_str(), ack_mt_, src, dst);
      }
      ack_pending_ = false;
    }
    if (is_poll) {
      Node &n = nodes[dst];
      if (n.polls == 0 && dst != 0x01)
        ESP_LOGI(TAG, "[%s] %scoordinator started polling this address", wall.c_str(), from_.c_str());
      if (n.last_poll_us) {
        n.last_poll_gap_ms = uint32_t((f.last_us - n.last_poll_us) / 1000);
        if (n.last_poll_gap_ms > n.max_poll_gap_ms) n.max_poll_gap_ms = n.last_poll_gap_ms;
        if (n.last_poll_gap_ms > n.window_max_poll_gap_ms) n.window_max_poll_gap_ms = n.last_poll_gap_ms;
        // Only warn about nodes that have answered before; unused addresses may
        // be probed repeatedly without indicating a previously-working node failed.
        if (n.replies > 0 && n.consec_unanswered > 0)
          ESP_LOGW(TAG, "[%s] %sre-polled after %lu ms (unanswered run=%lu)", wall.c_str(),
                   from_.c_str(), (unsigned long)n.last_poll_gap_ms,
                   (unsigned long)n.consec_unanswered);
      }
      n.polls++; n.last_poll_us = f.last_us;
      poll_pending_ = true; poll_addr_ = dst; poll_end_us_ = f.last_us;
    }
    if (cls == 0x20 && dst != 0x00 && src != 0x00) {
      ack_pending_ = true; ack_from_ = src; ack_to_ = dst; ack_mt_ = mt; ack_end_us_ = f.last_us;
      nodes[src].data_sent++;
    }

    // ---- session ID carried in every 17-byte A0 frame (bytes 3..16)
    if (cls == 0xA0 && plen == 0x11) {
      std::vector<uint8_t> id(p + 3, p + 17);
      Node &n = nodes[src];
      if (n.session != id) {
        char hx[64]; to_hex(id.data(), id.size(), hx, sizeof(hx));
        ESP_LOGI(TAG, "[%s] %ssession id %s %s", wall.c_str(), from_.c_str(),
                 n.session.empty() ? "is" : "CHANGED to", hx);
        n.session = id;
      }
    }
    if (cls != 0x20) return;
    ++data_frames;
    if (mt == 0x14 && src == 0xFF && plen) {
      node_types.clear();
      node_types[0xFF] = p[0];
      for (size_t addr = 1; addr < plen; ++addr) {
        if (p[addr]) node_types[uint8_t(addr)] = p[addr];
        else node_types.erase(uint8_t(addr));
      }
    }

    // ---- data-class events
    if (mt == 0x79) return;  // discovery broadcast every ~6 s: counted only
    if (!mt_name(mt) && seen_unknown_.insert_new(mt))
      ESP_LOGW(TAG, "[%s] %sNEW message type %02X len %u", wall.c_str(), from_.c_str(), mt, plen);
    if (mt == 0xF9 || mt == 0x7A || mt == 0xFA || mt == 0x7B || mt == 0xFB) {
      char hx[64]; to_hex(p, plen < 19 ? plen : 19, hx, sizeof(hx));
      ESP_LOGI(TAG, "[%s] %sREGISTRATION %s%s: %s", wall.c_str(), from_.c_str(), mt & 0x80 ? "reply " : "",
               mt_name(mt), hx);
    }
    if ((mt == 0x03 || mt == 0x83) && plen >= 4) describe_control(src, dst, mt, p, plen);
    // A reply addressed to our own bus node answers the node type that node asked
    // about, whatever source type the relaying coordinator stamps on the frame.
    // That hint only holds for a reply to the current request: a late answer to
    // an earlier one (say a thermostat status arriving after a furnace user-menu
    // request went out) must not be decoded as the newer target's type. A status
    // record names its own type through its length, which beats any hint.
    uint8_t nt = f.d[6];
    const uint8_t my_addr = f.self_ctx ? f.self_addr : self_addr;
    if (my_addr && dst == my_addr) {
      const uint8_t req_type = f.self_ctx ? f.self_req_type : self_req_type;
      const uint8_t req_mt = f.self_ctx ? f.self_req_mt : self_req_mt;
      const bool current = req_type && (req_mt == 0 || mt == uint8_t(req_mt | 0x80));
      nt = current ? req_type : 0;
      if (mt == 0x82 && plen >= 2) {
        const uint8_t by_length = status_type_for_length(p[1]);
        if (by_length) nt = by_length;
      }
    }
    if (mt == 0xC1) {
      std::vector<uint8_t> menu_payload(p, p + plen);
      if (dst != my_addr && src == 0xFF) {
        // Direct response: remember the exact CTUM payload's originating node type.
        user_menu_reply_types_[menu_payload] = f.d[6];
        nt = f.d[6];
      } else if (my_addr && dst == my_addr) {
        // Coordinator relay: match the payload to the direct reply, not the
        // potentially newer menu target request that may already be queued.
        auto menu_it = user_menu_reply_types_.find(menu_payload);
        if (menu_it != user_menu_reply_types_.end()) nt = menu_it->second;
      }
    }
    if (mt == 0x87) {
      char hx[32]; to_hex(p, plen < 8 ? plen : 8, hx, sizeof(hx));
      last_sensor_87 = std::string(wall) + " " + hx;
      if (nt == 0x02 || nt == 0x05) { decode_outdoor(p, plen); if (!std::isnan(outdoor_f)) outdoor_us = f.last_us; }
    }
    if (mt == 0x82) decode_status(nt, p, plen);
    if (mt == 0x81) decode_config(nt, p, plen);
    if (mt == 0xC1) decode_user_menu(nt, p, plen);
    if (mt == 0x8E) decode_ident(src, nt, p, plen);
    if (mt == 0x86) decode_diagnostics(src, p, plen);
    if (mt == 0x1D && plen >= 4) { dma_mdi_ = p[0]; dma_start_ = p[2]; }  // remembered for the 0x1E reply
    if (mt == 0x1E) decode_motor(p, plen);
    // Control, outdoor temperature and status are logged decoded above; raw-track everything else.
    const bool decoded = (mt & 0x7F) == 0x03 || mt == 0xC1 || (mt == 0x87 && (nt == 0x02 || nt == 0x05)) ||
                         (mt == 0x82 && (nt == 0x01 || nt == 0x02 || nt == 0x03 || nt == 0x05)) ||
                         (mt == 0x81 && (nt == 0x01 || nt == 0x02)) ||
                         mt == 0x8E || mt == 0x86 || mt == 0x1E;
    if (!decoded) track_change(src, dst, f.d[6], mt, p, plen);
  }

  // Called from the ESPHome main loop.
  void service(int64_t now) {
    if (poll_pending_ && now - poll_end_us_ > POLL_TIMEOUT_US) {
      unanswered(nodes[poll_addr_], -1);
      poll_pending_ = false;
    }
    if (!next_summary_us_) next_summary_us_ = now + SUMMARY_US;
    if (now >= next_summary_us_) { summary(now); next_summary_us_ = now + SUMMARY_US; }
  }

  void summary(int64_t now) {
    ESP_LOGI(TAG, "[%s] SUMMARY frames=%lu data=%lu not_acked=%lu max_gap=%lums (window %lums) since_last=%lums",
             wall.c_str(), (unsigned long)frames, (unsigned long)data_frames, (unsigned long)not_acked,
             (unsigned long)max_gap_ms, (unsigned long)window_max_gap_ms,
             (unsigned long)(last_frame_us ? (now - last_frame_us) / 1000 : 0));
    window_max_gap_ms = 0;
    for (auto &kv : nodes) {
      Node &n = kv.second;
      if (!n.polls || (!n.replies && !n.window_reply.n)) continue;
      const Latency &w = n.window_reply;
      ESP_LOGI(TAG,
               "  %02X %-20s polls=%lu replies=%lu unanswered=%lu (max run %lu) poll_gap max=%lums window=%lums | "
               "reply turnaround window: n=%lu min=%lu.%01lu avg=%lu.%01lu max=%lu.%01lu ms | hist <5:%lu <10:%lu "
               "<20:%lu <50:%lu <100:%lu <200:%lu <300:%lu >=300:%lu",
               kv.first, node_name(kv.first), (unsigned long)n.polls, (unsigned long)n.replies,
               (unsigned long)n.unanswered, (unsigned long)n.max_consec, (unsigned long)n.max_poll_gap_ms,
               (unsigned long)n.window_max_poll_gap_ms, (unsigned long)w.n,
               (unsigned long)(w.n ? w.min_us / 1000 : 0), (unsigned long)(w.n ? w.min_us % 1000 / 100 : 0),
               (unsigned long)(w.avg_us() / 1000), (unsigned long)(w.avg_us() % 1000 / 100),
               (unsigned long)(w.max_us / 1000), (unsigned long)(w.max_us % 1000 / 100),
               (unsigned long)w.hist[0], (unsigned long)w.hist[1], (unsigned long)w.hist[2],
               (unsigned long)w.hist[3], (unsigned long)w.hist[4], (unsigned long)w.hist[5],
               (unsigned long)w.hist[6], (unsigned long)w.hist[7]);
      n.window_reply = Latency{};
      n.window_max_poll_gap_ms = 0;
    }
  }

  void mark(const std::string &note) {
    ++marks;
    ESP_LOGI(TAG, "==================== MARK #%lu [%s] %s ====================", (unsigned long)marks,
             wall.c_str(), note.c_str());
  }

  bool defrost_active() const { return defrost || defrost_hp_; }

  // Values for Home Assistant sensors.
  float node_value(uint8_t addr, int which, int64_t now) {
    auto it = nodes.find(addr);
    if (it == nodes.end()) return 0;
    const Node &n = it->second;
    switch (which) {
      case 0: return n.reply.n ? n.reply.last_us / 1000.0f : 0;
      case 1: return n.reply.n ? n.reply.max_us / 1000.0f : 0;
      case 2: return n.reply.n ? n.reply.avg_us() / 1000.0f : 0;
      case 3: return float(n.unanswered);
      case 4: return float(n.max_poll_gap_ms);
      case 5: return n.last_heard_us ? (now - n.last_heard_us) / 1e6f : 0;
      case 6: return float(n.polls);
      case 7: return n.reply.n ? n.reply.min_us / 1000.0f : 0;
      default: return 0;
    }
  }

 private:
  struct ByteSet {
    bool bits[256] = {};
    bool insert_new(uint8_t x) { if (bits[x]) return false; bits[x] = true; return true; }
  } seen_unknown_;
  std::map<uint32_t, std::vector<uint8_t>> last_payload_;
  std::map<std::vector<uint8_t>, uint8_t> user_menu_reply_types_;
  bool poll_pending_ = false, ack_pending_ = false;
  uint8_t poll_addr_ = 0, ack_from_ = 0, ack_to_ = 0, ack_mt_ = 0;
  int64_t poll_end_us_ = 0, ack_end_us_ = 0, next_summary_us_ = 0;

  void unanswered(Node &n, int next_src) {
    n.unanswered++; n.consec_unanswered++;
    if (n.consec_unanswered > n.max_consec) n.max_consec = n.consec_unanswered;
    char reason[48];
    if (next_src < 0) snprintf(reason, sizeof(reason), "no frame at all within 1 s");
    else snprintf(reason, sizeof(reason), "next frame came from %02X", unsigned(next_src));
    // Polls only come from the coordinator; the frame that revealed the missing
    // reply is somebody else's, so the poll's sender is named explicitly here.
    if (n.replies == 0) {  // address that has never answered (coordinator probing empty slots)
      ESP_LOGD(TAG, "[%s] %sprobe of empty address unanswered (%s)", wall.c_str(),
               route(0xFF, poll_addr_).c_str(), reason);
      return;
    }
    ESP_LOGW(TAG, "[%s] %sPOLL UNANSWERED run=%lu total=%lu (%s)", wall.c_str(),
             route(0xFF, poll_addr_).c_str(), (unsigned long)n.consec_unanswered, (unsigned long)n.unanswered, reason);
  }

  static const char *fan_mode_name(uint8_t m) {
    static const char *const n[] = {"manual", "cool", "heat", "aux-heat", "emergency", "defrost"};
    return m < 6 ? n[m] : "mode?";
  }
  // Refresh timer byte: high nibble = minutes, low nibble = 1/16 minute (3.75 s).
  static void refresh_str(uint8_t r, char *out, size_t cap) {
    const unsigned ms = (r >> 4) * 60000u + (r & 15u) * 3750u;
    snprintf(out, cap, "%um%02u.%us", ms / 60000u, (ms / 1000u) % 60u, (ms / 100u) % 10u);
  }
  static float pct(uint8_t v) { return v / 2.0f; }  // 0-200 = 0-100 %, 0.5 % steps

  void describe_control(uint8_t src, uint8_t dst, uint8_t mt, const uint8_t *p, uint8_t plen) {
    if (plen == 0) return;
    const char *what;
    switch (p[0]) {
      case 0x01: what = "HEAT SETPOINT"; break;
      case 0x02: what = "COOL SETPOINT"; break;
      case 0x05: what = "SYSTEM MODE"; break;
      case 0x06: what = "PERMANENT SETPOINT + HOLD"; break;
      case 0x07: what = "FAN KEY"; break;
      case 0x08: what = "HOLD OVERRIDE"; break;
      case 0x5E: what = "HUMIDIFICATION SETPOINT"; break;
      case 0x62: what = "DEHUMIDIFY"; break;
      case 0x63: what = "HUMIDIFY"; break;
      case 0x64: what = "HEAT"; break;
      case 0x65: what = "COOL"; break;
      case 0x66: what = "FAN"; break;
      case 0x67: what = "BACKUP/EMERGENCY HEAT"; break;
      case 0x68: what = "DEFROST HEAT"; break;
      case 0x69: what = "AUX HEAT"; break;
      default: what = "control"; break;
    }
    char hx[64]; to_hex(p, plen < 16 ? plen : 16, hx, sizeof(hx));
    const bool setting = p[0] == 0x01 || p[0] == 0x02 || p[0] == 0x05 || p[0] == 0x06 || p[0] == 0x07 ||
                         p[0] == 0x08 || p[0] == 0x5E;
    if (setting) {
      // CmdRef §6.4-6.10: command code (2 bytes, low first), then the data byte at p[2].
      // A reply is an echo or the command code alone (§5.3.2.4; an AC 06 reply is not decoded here).
      char detail[96] = "payload incomplete";
      if (plen == 2 && (mt & 0x80)) {
        snprintf(detail, sizeof(detail), "command code only (accepted)");
      } else if (plen >= 3) {
        const uint8_t v = p[2];
        if (p[0] == 0x01 || p[0] == 0x02 || p[0] == 0x06) {
          snprintf(detail, sizeof(detail), "value=%u F", unsigned(v));
        } else if (p[0] == 0x08) {
          snprintf(detail, sizeof(detail), "%s (%u)",
                   v == 0 ? "hold off: resume schedule" : v == 1 ? "hold on" : "unsupported", unsigned(v));
        } else if (p[0] == 0x5E) {
          snprintf(detail, sizeof(detail), "data=%u (not a CmdRef command)", unsigned(v));
        } else if (p[0] == 0x05) {
          static const char *const modes[] = {"off", "cool", "auto", "heat", "backup heat"};
          snprintf(detail, sizeof(detail), "mode=%s (%u)",
                   v < sizeof(modes) / sizeof(modes[0]) ? modes[v] : "unsupported", unsigned(v));
        } else if (plen >= 4) {
          snprintf(detail, sizeof(detail), "mode=%s (%u) demand %.1f%%",
                   v == 0 ? "auto" : v == 1 ? "manual/on" : "unsupported", unsigned(v), pct(p[3]));
        } else {
          snprintf(detail, sizeof(detail), "mode=%s (%u)",
                   v == 0 ? "auto" : v == 1 ? "manual/on" : "unsupported", unsigned(v));
        }
        if (plen > 3 && p[0] != 0x07) {   // 07 may carry an optional % demand byte
          const size_t used = strlen(detail);
          snprintf(detail + used, sizeof(detail) - used, " +%u extra byte(s)", unsigned(plen - 3));
        }
      }
      if (repeat_line_(control_key_(src, dst, mt, p[0]), what, detail)) return;
      ESP_LOGI(TAG, "[%s] %s%s%s %s  [%s]", wall.c_str(), from_.c_str(),
               (mt & 0x80) ? "reply: " : "", what, detail, hx);
      return;
    }
    if (plen < 4) return;
    // Only the demand family (60-69) has the refresh/demand layout below. Anything else,
    // e.g. the CTK's 52 55 54 .. answer to a fan key (07) command, is shown raw.
    if (p[0] < 0x60 || p[0] > 0x69) {
      if (!repeat_line_(control_key_(src, dst, mt, p[0]), what, hx))
        ESP_LOGI(TAG, "[%s] %s%s%s (not a known command layout)  [%s]", wall.c_str(), from_.c_str(),
                 (mt & 0x80) ? "reply: " : "", what, hx);
      return;
    }
    char rf[16]; refresh_str(p[2], rf, sizeof(rf));
    const bool reply = mt & 0x80;
    char detail[96];
    float demand;
    if (p[0] == 0x66 && plen >= 5) {
      demand = pct(p[4]);
      if (plen >= 6)
        snprintf(detail, sizeof(detail), "mode=%s %.1f%% rate=0x%02X", fan_mode_name(p[3]), demand, p[5]);
      else
        snprintf(detail, sizeof(detail), "mode=%s %.1f%%", fan_mode_name(p[3]), demand);
    } else {
      demand = pct(p[3]);
      snprintf(detail, sizeof(detail), "%.1f%%%s", demand,
               p[3] == 0 ? " (OFF)" : p[0] == 0x64 || p[0] == 0x65 ? (p[3] <= 0x3C ? " (stage 1)" : " (stage 2)") : "");
    }
    // The refresh timer is left out of the comparison: the thermostat re-sends
    // an unchanged demand with a new refresh value as a keep-alive.
    if (!repeat_line_(control_key_(src, dst, mt, p[0]), what, detail))
      ESP_LOGI(TAG, "[%s] %s%s%s %s refresh=%s  [%s]", wall.c_str(), from_.c_str(), reply ? "reply: " : "", what,
               detail, rf, hx);
    if (!reply && src == 0x01) {
      last_command = wall + " " + what + " " + detail;
      if (p[0] == 0x62) stat_dehum_pct = demand;
      if (p[0] == 0x66 && plen >= 5 && p[3] == 0x00) {   // manual fan = the thermostat's Fan On/Auto
        stat_fan_manual = p[4] > 0 ? 1 : 0;
        stat_fan_manual_us = last_frame_us;
      }
      if (p[0] == 0x64 || p[0] == 0x65 || p[0] == 0x67) {
        stat_demand_pct = demand;
        stat_mode = demand > 0 ? (p[0] == 0x64 ? "heat" : p[0] == 0x65 ? "cool" : "emergency heat") : "idle";
      }
    }
  }

  // 0x87 sensor reply: 00 02 <lo> <hi>. Bit 15 valid, bit 14 negative, bits 13-4 whole, bits 3-0 sixteenths.
  void decode_outdoor(const uint8_t *p, uint8_t plen) {
    if (plen < 4 || p[0] != 0x00 || p[1] < 2) return;
    const uint16_t v = uint16_t(p[2] | (p[3] << 8));
    if (!(v & 0x8000)) return;
    float t = float((v >> 4) & 0x3FF) + (v & 0x0F) / 16.0f;
    if (v & 0x4000) t = -t;
    if (std::isnan(outdoor_f) || std::fabs(t - outdoor_f) >= 0.5f)
      ESP_LOGI(TAG, "[%s] %sOUTDOOR %.1f F", wall.c_str(), from_.c_str(), t);
    outdoor_f = t;
  }

  void edge(const char *name, bool now_on, bool &state, float value) {
    if (now_on == state) return;
    state = now_on;
    if (now_on) {
      flag_since_[name] = last_frame_us;
      ESP_LOGW(TAG, "[%s] %s***** %s STARTED (%.1f%%) *****", wall.c_str(), from_.c_str(), name, value);
    } else {
      const int64_t d = last_frame_us - flag_since_[name];
      ESP_LOGW(TAG, "[%s] %s***** %s ENDED after %lu s *****", wall.c_str(), from_.c_str(), name, (unsigned long)(d / 1000000));
    }
  }

  static std::string user_menu_field(const std::string &text, const char *label) {
    const std::string marker = std::string("[auto]") + label;
    size_t begin = 0;
    while (begin <= text.size()) {
      size_t end = text.find('\n', begin);
      if (end == std::string::npos) end = text.size();
      size_t first = begin;
      while (first < end && text[first] == ' ') ++first;
      if (text.compare(first, marker.size(), marker) == 0) {
        size_t value = first + marker.size();
        while (value < end && text[value] == ' ') ++value;
        size_t last = end;
        while (last > value && text[last - 1] == ' ') --last;
        return text.substr(value, last - value);
      }
      if (end == text.size()) break;
      begin = end + 1;
    }
    return {};
  }

  // An editable item line, e.g. "[editable concat]HT TRM -15% -12% ... [selected]0% 3% ...":
  // fills `options` with every choice after the label (menu order, duplicates dropped) and
  // `selected` with the one the E8 tag marks. Both are left empty if the label is absent;
  // `selected` is also empty when the line carries no [selected] marker.
  static void user_menu_choice(const std::string &text, const char *label, std::string &selected,
                               std::vector<std::string> &options) {
    selected.clear();
    options.clear();
    static const char *const kMarkers[] = {"[editable concat]", "[editable]"};
    size_t begin = 0;
    while (begin <= text.size()) {
      size_t end = text.find('\n', begin);
      if (end == std::string::npos) end = text.size();
      size_t first = begin;
      while (first < end && text[first] == ' ') ++first;
      size_t value = std::string::npos;
      for (const char *m : kMarkers) {
        const std::string marker = std::string(m) + label;
        const size_t after = first + marker.size();
        // The label must end at a separator so "CL ON" does not match "CL ONX".
        if (text.compare(first, marker.size(), marker) == 0 &&
            (after >= end || text[after] == ' ' || text[after] == '[')) {
          value = after;
          break;
        }
      }
      if (value != std::string::npos) {
        bool mark_next = false;
        size_t i = value;
        while (i < end) {
          if (text[i] == ' ') { ++i; continue; }
          if (text[i] == '[') {  // a decoder tag such as "[selected]"
            size_t close = text.find(']', i);
            if (close == std::string::npos || close >= end) break;
            if (text.compare(i, close + 1 - i, "[selected]") == 0) mark_next = true;
            i = close + 1;
            continue;
          }
          size_t j = i;
          while (j < end && text[j] != ' ' && text[j] != '[') ++j;
          std::string option = text.substr(i, j - i);
          if (mark_next) {
            selected = option;
            mark_next = false;
          }
          if (std::find(options.begin(), options.end(), option) == options.end())
            options.push_back(std::move(option));
          i = j;
        }
        return;
      }
      if (end == text.size()) break;
      begin = end + 1;
    }
  }

  // "[auto]FAULT 1 B4  MOTOR TRIPS" lines -> "1: B4 MOTOR TRIPS; ...", or "none".
  static std::string user_menu_faults(const std::string &text) {
    static const char marker[] = "[auto]FAULT";
    std::string out;
    size_t begin = 0;
    while (begin < text.size()) {
      size_t end = text.find('\n', begin);
      if (end == std::string::npos) end = text.size();
      size_t first = begin;
      while (first < end && text[first] == ' ') ++first;
      if (text.compare(first, sizeof(marker) - 1, marker) == 0) {
        std::string words;  // the rest of the line with runs of spaces collapsed
        for (size_t i = first + sizeof(marker) - 1; i < end; ++i) {
          if (text[i] == ' ') {
            if (!words.empty() && words.back() != ' ') words.push_back(' ');
          } else {
            words.push_back(text[i]);
          }
        }
        while (!words.empty() && words.back() == ' ') words.pop_back();
        const size_t sp = words.find(' ');  // "1 B4 MOTOR TRIPS" -> "1: B4 MOTOR TRIPS"
        if (sp != std::string::npos) words.insert(sp, ":");
        if (!words.empty()) {
          if (!out.empty()) out.append("; ");
          out.append(words);
        }
      }
      begin = end + 1;
    }
    if (out.empty()) return "none";
    if (out.size() > 255) out.resize(255);  // Home Assistant state limit
    return out;
  }

  static bool user_menu_number(const std::string &text, float &value) {
    if (text.empty()) return false;
    char *end = nullptr;
    const float parsed = std::strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || !std::isfinite(parsed)) return false;
    value = parsed;
    return true;
  }

  void decode_user_menu(uint8_t nt, const uint8_t *p, uint8_t plen) {
    if (plen < 7 || p[0] != 0x01) return;
    heat_pump_user_menu_us = last_frame_us;
    std::string text;
    for (uint8_t i = 6; i < plen; ++i) {
      const uint8_t b = p[i];
      if (b >= 0x20 && b <= 0x7E) {
        text.push_back(char(b));
      } else if (b == 0xB6) {
        text.push_back('\n');
      } else if (b == 0xB7) {
        text.push_back('\n');
      } else if (b == 0xC2) {
        text.append("\n  ");
      } else if (b == 0xC3) {
        text.push_back('\n');
      } else if (b == 0xC5) {
        text.append(" [refresh]");
      } else if (b == 0xE8) {
        text.append(" [selected]");
      } else if (b == 0xE5) {
        text.append(" [editable concat]");
      } else if (b == 0xE1) {
        text.append(" [editable]");
      } else if (b == 0xE2) {
        text.append(" [auto]");
      } else if (b == 0xE6) {
        text.append(" [auto advanced]");
      } else if (b >= 0xD0 && b <= 0xDF) {
        char tag[24];
        snprintf(tag, sizeof(tag), " [refresh %u s]", unsigned(b - 0xD0));
        text.append(tag);
      } else if (b == 0xE0) {
        text.push_back(' ');
      }
    }
    while (!text.empty() && (text.front() == '\n' || text.front() == ' ')) text.erase(text.begin());
    while (!text.empty() && (text.back() == '\n' || text.back() == ' ')) text.pop_back();
    size_t pos = 0;
    while ((pos = text.find("\n\n", pos)) != std::string::npos) text.erase(pos, 1);
    heat_pump_user_menu = text;
    const uint16_t offset = uint16_t(p[3]) << 8 | p[4];
    user_menus[std::make_tuple(nt, p[1], p[2], offset)] = text;
    if ((nt == 0x01 || nt == 0x02) && p[1] == 0x03 && p[2] == 0x00) {
      indoor_menu_model_number = user_menu_field(text, "MOD NUM");
      indoor_menu_serial_number = user_menu_field(text, "SER NUM");
      indoor_menu_software_version = user_menu_field(text, "SOFTWARE");
    }
    // The furnace's Diagnostics reply arrives stamped with either the furnace (02) or
    // the coordinator/thermostat (01) node type, like the identification menu above;
    // the "DIAG" title / FAULT lines confirm it is the indoor unit's menu.
    if ((nt == 0x01 || nt == 0x02) && p[1] == 0x02 && p[2] == 0x00 && offset == 0 &&
        (text.compare(0, 4, "DIAG") == 0 || text.find("[auto]FAULT") != std::string::npos)) {
      indoor_diag_faults = user_menu_faults(text);
    }
    // Like identification, the reply may be stamped 01 or 02; the CONFIG title or its
    // fields confirm it is the indoor unit's menu.
    if ((nt == 0x01 || nt == 0x02) && p[1] == 0x01 && p[2] == 0x00 && offset == 0 &&
        (text.compare(0, 6, "CONFIG") == 0 || text.find("[auto]INPUT RATE") != std::string::npos)) {
      indoor_config_ht_stages = user_menu_field(text, "HT STG");
      indoor_config_fan_hp = user_menu_field(text, "FAN HP");
      const std::string rate = user_menu_field(text, "INPUT RATE");  // "120 KBTU"
      char *end = nullptr;
      const float kbtu = std::strtof(rate.c_str(), &end);
      if (end != rate.c_str() && std::isfinite(kbtu)) {
        indoor_config_input_kbtu = kbtu;
      } else {
        indoor_config_input_kbtu = NAN;
        ESP_LOGW(TAG, "[%s] %sindoor CONFIG menu INPUT RATE is missing or not numeric", wall.c_str(), from_.c_str());
      }
    }
    if (nt == 0x02 && p[1] == 0x04 && p[2] == 0x00) {
      user_menu_choice(text, "HT TRM", indoor_setup_ht_trim, indoor_setup_ht_trim_options);
      user_menu_choice(text, "HT ON", indoor_setup_ht_on, indoor_setup_ht_on_options);
      user_menu_choice(text, "HT OFF", indoor_setup_ht_off, indoor_setup_ht_off_options);
      user_menu_choice(text, "HT ADJ", indoor_setup_ht_adj, indoor_setup_ht_adj_options);
    }
    if (nt == 0x02 && p[1] == 0x05 && p[2] == 0x00) {
      indoor_status_menu_mode = user_menu_field(text, "MODE");
      const std::string cfm = user_menu_field(text, "CFM");
      if (!user_menu_number(cfm, indoor_status_menu_cfm)) {
        indoor_status_menu_cfm = NAN;
        ESP_LOGW(TAG, "[%s] %sindoor Status menu CFM is missing or not numeric", wall.c_str(), from_.c_str());
      }
    }
    if (nt == 0x02 && p[1] == 0x06 && p[2] == 0x00) {
      user_menu_choice(text, "CL KBTU", indoor_nonct_cl_kbtu, indoor_nonct_cl_kbtu_options);
      user_menu_choice(text, "CL TRM", indoor_nonct_cl_trim, indoor_nonct_cl_trim_options);
      user_menu_choice(text, "CL PRFL", indoor_nonct_cl_profile, indoor_nonct_cl_profile_options);
      user_menu_choice(text, "CL ON", indoor_nonct_cl_on, indoor_nonct_cl_on_options);
      user_menu_choice(text, "CL OFF", indoor_nonct_cl_off, indoor_nonct_cl_off_options);
    }
    char raw[768];
    to_hex(p, plen, raw, sizeof(raw));
    ESP_LOGI(TAG, "[%s] %sUSER MENU node-type=%02X main=%u sub=%u offset=%u max=%u decoded: %s",
             wall.c_str(), from_.c_str(), nt, unsigned(p[1]), unsigned(p[2]),
             unsigned(offset), unsigned(p[5]), text.c_str());
    ESP_LOGI(TAG, "[%s] %sUSER MENU RAW node-type=%02X main=%u sub=%u offset=%u payload[%u]: %s",
             wall.c_str(), from_.c_str(), nt, unsigned(p[1]), unsigned(p[2]), unsigned(offset),
             unsigned(plen), raw);
  }

  // 0x82 status replies, dispatched on the originating node type (header byte 6).
  // Layouts: kdschlosser/ClimateTalk MDI decoders (MIT). Gas furnace layout also
  // checked against our live captures:
  //   d[0] critical fault   d[1] minor fault     d[2] heat demand      d[3] cool demand
  //   d[4] fan mode         d[5] fan demand      d[6] fan rate         d[7] fan delay
  //   d[8] defrost          d[9] emergency heat  d[10] aux heat        d[11] humidify
  //   d[12] dehumidify      d[13..14] CFM (LE)   d[15] heat actual     d[16] cool actual
  //   d[17] fan actual      d[18] fan rate act.  d[19] fan delay rem.  d[20] humid act.
  //   d[21] dehumidify actual     (all demand/actual percentages are value/2)
  void decode_status(uint8_t nt, const uint8_t *p, uint8_t plen) {
    if (plen < 4 || p[0] != 0x00) return;
    // A record whose length belongs to another node type is not this type's
    // status: reading a thermostat record with the furnace layout turned its
    // setpoints into "emergency heat" and "aux heat" demands.
    const uint8_t by_length = status_type_for_length(p[1]);
    if (by_length && by_length != nt) {
      const uint16_t key = uint16_t(nt) << 8 | p[1];
      if (key != status_mismatch_warned_) {
        ESP_LOGW(TAG, "[%s] %sstatus record length %u belongs to node type %02X, not %02X: not decoded",
                 wall.c_str(), from_.c_str(), unsigned(p[1]), by_length, nt);
        status_mismatch_warned_ = key;
      }
      return;
    }
    const uint8_t *d = p + 2;
    const uint8_t n = uint8_t(plen - 2);
    char line[220];
    if (nt == 0x02 && n >= 22) {  // gas furnace
      const float cfm = float(d[13] | (d[14] << 8));
      snprintf(line, sizeof(line),
               "FURNACE: fan %s demand %.1f%% actual %.1f%% %.0f CFM rate=%u | heat %.1f%% (actual %.1f%%) "
               "cool %.1f%% (actual %.1f%%) | defrost %.1f%% emergency %.1f%% aux %.1f%% | "
               "humid %.1f%% dehum %.1f%% (actual %.1f%%) | faults %02X/%02X",
               fan_mode_name(d[4]), pct(d[5]), pct(d[17]), cfm, d[6], pct(d[2]), pct(d[15]),
               pct(d[3]), pct(d[16]), pct(d[8]), pct(d[9]), pct(d[10]),
               pct(d[11]), pct(d[12]), pct(d[21]), d[0], d[1]);
      if (line != last_indoor_line_) { ESP_LOGI(TAG, "[%s] %s%s", wall.c_str(), from_.c_str(), line); last_indoor_line_ = line; }
      indoor_type = "gas furnace";
      indoor_cfm = cfm; indoor_fan_pct = pct(d[17]); indoor_fan_mode = fan_mode_name(d[4]);
      indoor_heat_pct = pct(d[2]); indoor_heat_actual = pct(d[15]); indoor_cool_actual = pct(d[16]);
      indoor_fault_crit = d[0]; indoor_fault_minor = d[1];
      indoor_humid_pct = pct(d[11]); indoor_dehum_pct = pct(d[12]); indoor_dehum_actual = pct(d[21]);
      edge("DEFROST", d[8] > 0, defrost, pct(d[8]));
      edge("EMERGENCY HEAT", d[9] > 0, emergency_heat, pct(d[9]));
      edge("AUX HEAT", d[10] > 0, aux_heat, pct(d[10]));
      indoor_fault(d[0], d[1]);
    } else if (nt == 0x03 && n >= 20) {  // air handler
      const float cfm = float(d[12] | (d[13] << 8));
      snprintf(line, sizeof(line),
               "AIR HANDLER: fan %s demand %.1f%% actual %.1f%% %.0f CFM | heat %.1f%% defrost %.1f%% "
               "emergency %.1f%% aux %.1f%% | humid %.1f%% dehum %.1f%% | faults %02X/%02X",
               fan_mode_name(d[3]), pct(d[4]), pct(d[15]), cfm, pct(d[2]), pct(d[7]), pct(d[8]), pct(d[9]),
               pct(d[10]), pct(d[11]), d[0], d[1]);
      if (line != last_indoor_line_) { ESP_LOGI(TAG, "[%s] %s%s", wall.c_str(), from_.c_str(), line); last_indoor_line_ = line; }
      indoor_type = "air handler";
      indoor_cfm = cfm; indoor_fan_pct = pct(d[15]); indoor_fan_mode = fan_mode_name(d[3]);
      indoor_heat_pct = pct(d[2]);
      indoor_fault_crit = d[0]; indoor_fault_minor = d[1];
      indoor_humid_pct = pct(d[10]); indoor_dehum_pct = pct(d[11]); indoor_dehum_actual = pct(d[19]);
      edge("DEFROST (air handler)", d[7] > 0, defrost, pct(d[7]));
      edge("EMERGENCY HEAT (air handler)", d[8] > 0, emergency_heat, pct(d[8]));
      edge("AUX HEAT STRIPS (air handler)", d[9] > 0, aux_heat, pct(d[9]));
      indoor_fault(d[0], d[1]);
    } else if (nt == 0x05 && n >= 12) {  // heat pump
      snprintf(line, sizeof(line),
               "HEAT PUMP: heat %.1f%% (actual %.1f%%) cool %.1f%% (actual %.1f%%) defrost %.1f%% fan %.1f%% "
               "dehum %.1f%% | faults %02X/%02X",
               pct(d[2]), pct(d[5]), pct(d[3]), pct(d[6]), pct(d[7]), pct(d[8]), pct(d[4]), d[0], d[1]);
      if (line != last_hp_line_) { ESP_LOGI(TAG, "[%s] %s%s", wall.c_str(), from_.c_str(), line); last_hp_line_ = line; }
      hp_heat_actual = pct(d[5]); hp_cool_actual = pct(d[6]); this->hp_defrost = d[7] > 0;
      hp_fault_crit = d[0]; hp_fault_minor = d[1];
      hp_dehum_pct = pct(d[4]); hp_dehum_actual = pct(d[11]);
      bool hp_defrost_edge = defrost_hp_;
      edge("DEFROST (heat pump)", d[7] > 0, hp_defrost_edge, pct(d[7]));
      defrost_hp_ = hp_defrost_edge;
      if ((d[0] || d[1]) && !hp_fault_logged_) {
        ESP_LOGW(TAG, "[%s] %sHEAT PUMP FAULT critical=%02X minor=%02X", wall.c_str(), from_.c_str(), d[0], d[1]);
        hp_fault_logged_ = true;
      }
      if (!d[0] && !d[1]) hp_fault_logged_ = false;
    } else if (nt == 0x01 && n >= 11) {  // thermostat (only if something polls the stat)
      if (plen > 15) {
        char raw[120];
        snprintf(raw, sizeof(raw), "p[8..15]=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X "
                 "display MDI[7..8]=%02X:%02X time MDI[12..13]=%02X:%02X",
                 p[8], p[9], p[10], p[11], p[12], p[13], p[14], p[15], d[7], d[8], d[12], d[13]);
        if (!repeat_line_(0xFFFFFFFFu, "THERMOSTAT STATUS raw", raw))
          ESP_LOGD(TAG, "[%s] %sTHERMOSTAT STATUS raw %s", wall.c_str(), from_.c_str(), raw);
      }
      stat_display_temp_raw = float((uint16_t(d[7]) << 8) | d[8]);
      // Display Temperature (CmdRef Table 160, MDI bytes 7-8): 0000 wwwwwwww ffff,
      // whole degrees F then sixteenths. The CTK02 sends it low byte first:
      // 30:04 -> 0x0430 -> 67.0 F, matching its screen. Top nibble must be 0.
      {
        const uint16_t t = uint16_t(d[7] | (uint16_t(d[8]) << 8));
        stat_room_f = (t & 0xF000) ? NAN : float(t) / 16.0f;
      }
      stat_heat_sp = d[9]; stat_cool_sp = d[10];
      if (n >= 5) stat_humidification_sp = d[4];
      if (n >= 6) stat_dehumidification_sp = d[5];
      if (n >= 12) stat_clock_dow = d[11];
      if (n >= 13) stat_clock_hour = d[12];
      if (n >= 14) stat_clock_min = d[13];
      if (n >= 15) stat_clock_sec = d[14];
      if (n >= 28) { stat_clock_year = d[25]; stat_clock_month = d[26]; stat_clock_date = d[27]; }
      if (n >= 29) stat_rh = d[28];
      if (n >= 3) stat_system_mode = d[2];
      if (n >= 7) stat_working_sp = d[6];
      if (n >= 16) stat_hold_flags = uint8_t(d[15] & 0x0F);
      if (n >= 31) stat_fan_setting = d[30];
      stat_status_us = last_frame_us;
      snprintf(line, sizeof(line),
               "THERMOSTAT STATUS: room %.4fF (display raw 0x%04X, %s) rh %.0f%% humidify sp %u%% dehumidify sp %u%% "
               "setpoints heat %.0f cool %.0f "
               "(working %u) op=%u fan-setting=%u fan-manual=%s hold=%s | faults %02X/%02X",
               stat_room_f, unsigned(stat_display_temp_raw), stat_temp_scale.c_str(), stat_rh,
               unsigned(stat_humidification_sp), unsigned(stat_dehumidification_sp), stat_heat_sp,
               stat_cool_sp, d[6], d[2], stat_fan_setting,
               stat_fan_manual == 0xFF ? "?" : stat_fan_manual ? "on" : "auto",
               stat_hold_flags == 0xFF ? "?" : stat_hold_str().c_str(), d[0], d[1]);
      if (line != last_stat_line_) { ESP_LOGI(TAG, "[%s] %s%s", wall.c_str(), from_.c_str(), line); last_stat_line_ = line; }
      // The clock is logged on its own line so that it changing every minute
      // does not make the status line above count as "changed".
      if (n >= 15) {
        const std::string clock = stat_clock_time() + " " + stat_clock_date_str();
        if (clock != last_stat_clock_line_) {
          ESP_LOGD(TAG, "[%s] %sTHERMOSTAT CLOCK: %s", wall.c_str(), from_.c_str(), clock.c_str());
          last_stat_clock_line_ = clock;
        }
      }
    }
  }

  // 0x81 configuration replies; thermostat MDI scale is bit 5 of d[10]
  // (kdschlosser/ClimateTalk ThermostatMDI.scale). Furnace fields are also
  // decoded for the coordinator's gas-furnace node.
  void decode_config(uint8_t nt, const uint8_t *p, uint8_t plen) {
    if (plen < 4 || p[0] != 0x00) return;
    const uint8_t *d = p + 2;
    if (nt == 0x01) {
      if (uint8_t(plen - 2) <= 10) return;
      stat_temp_scale = (d[10] & 0x20) ? "fahrenheit" : "celsius";
    stat_temp_scale_id.store((d[10] & 0x20) ? TEMP_SCALE_FAHRENHEIT : TEMP_SCALE_CELSIUS);
      ESP_LOGI(TAG, "[%s] %sTHERMOSTAT CONFIG: display scale %s", wall.c_str(), from_.c_str(), stat_temp_scale.c_str());
      return;
    }
    if (nt != 0x02) return;
    if (uint8_t(plen - 2) < 9) return;
    indoor_heat_stages = d[1] >> 4; indoor_cool_stages = d[1] & 0x0F;
    indoor_btu = d[4] * 1000.0f;
    indoor_max_cfm = float(d[7] | (d[8] << 8));  // LE: air handler sends D0 07 = 2000
    static const char *const fuel[] = {"propane", "natural-gas", "fuel?", "fuel?"};  // CmdRef Table 153
    ESP_LOGI(TAG, "[%s] %sFURNACE CONFIG: heat stages %u, cool stages %u (0xF=variable), %.0f BTU, "
             "blower max %.0f CFM, fuel=%s, fan speeds %u",
             wall.c_str(), from_.c_str(), unsigned(d[1] >> 4), unsigned(d[1] & 15), indoor_btu, indoor_max_cfm,
             fuel[(d[2] >> 2) & 3], unsigned(d[0] >> 4));
  }

  // The furnace's 0x8E response uses three strings after its 4-byte header;
  // other devices may use the standard counted MDI layout.
  void decode_ident(uint8_t /*src*/, uint8_t nt, const uint8_t *p, uint8_t plen) {
    if (plen < 7) return;
    size_t at = 4;
    auto get_str = [&](char *out, size_t cap) -> bool {
      size_t o = 0;
      while (at < plen && p[at] != 0x00) {
        const char c = char(p[at++]);
        if (o + 1 < cap) out[o++] = isprint((unsigned char) c) ? c : '.';
      }
      out[o] = 0;
      if (at >= plen) return false;
      ++at;  // skip the terminator
      return true;
    };
    char model_board[48], firmware[32], serial[48];
    bool short_layout = p[3] == 1 && get_str(model_board, sizeof(model_board)) &&
                        get_str(firmware, sizeof(firmware)) &&
                        get_str(serial, sizeof(serial));
    std::string model_number, serial_number;
    if (short_layout) {
      for (size_t i = at; i < plen; ++i)
        if (p[i] != 0) { short_layout = false; break; }
    }
    // Worst case: four 47-character fields plus the fixed text = 199 bytes.
    char buf[200];
    if (short_layout) {
      model_number = model_board;
      serial_number = serial;
      snprintf(buf, sizeof(buf), "%s fw %s serial %s", model_board, firmware, serial);
    } else {
      at = 4;
      char tmp[48], manu[48] = "", cname[48] = "", model[48] = "";
      const unsigned pairs = unsigned(p[3]) + 1;
      for (unsigned i = 0; i < pairs * 2; ++i)
        if (!get_str(tmp, sizeof(tmp))) return;
      if (!get_str(serial, sizeof(serial))) return;
      at += 10;
      char addr_s[48], zip[16];
      if (get_str(addr_s, sizeof(addr_s)) && get_str(zip, sizeof(zip)) &&
          get_str(manu, sizeof(manu)) && get_str(cname, sizeof(cname)))
        get_str(model, sizeof(model));
      model_number = model[0] ? model : cname;
      serial_number = serial;
      snprintf(buf, sizeof(buf), "%s %s serial %s%s%s", manu[0] ? manu : "?",
               model[0] ? model : cname, serial[0] ? serial : "?",
               cname[0] && model[0] ? " " : "", cname[0] && model[0] ? cname : "");
    }
    ESP_LOGI(TAG, "[%s] %sIDENTIFICATION (type %02X): %s", wall.c_str(), from_.c_str(), nt, buf);
    if (nt == 0x02 || nt == 0x03) {
      indoor_ident = buf;
      indoor_model_number = model_number;
      indoor_serial_number = serial_number;
    } else if (nt == 0x01) {
      stat_ident = buf;
      stat_model_number = model_number;
      stat_serial_number = serial_number;
    }
  }

  // 0x86 diagnostics replies: p[0] echoes the fault type, then null-terminated
  // ASCII fault-history entries (what the thermostat's dealer menu shows).
  void decode_diagnostics(uint8_t /*src*/, const uint8_t *p, uint8_t plen) {
    if (plen < 2) return;
    char buf[200]; size_t o = 0;
    for (size_t i = 1; i < plen && o + 2 < sizeof(buf); ++i) {
      const char c = char(p[i]);
      if (c == 0) { if (o && buf[o - 1] != ' ') { buf[o++] = ';'; buf[o++] = ' '; } }
      else buf[o++] = isprint((unsigned char) c) ? c : '.';
    }
    while (o && (buf[o - 1] == ' ' || buf[o - 1] == ';')) --o;
    buf[o] = 0;
    if (!o) return;
    fault_history = std::string(wall) + " " + buf;
    ESP_LOGW(TAG, "[%s] %sFAULT HISTORY: %s", wall.c_str(), from_.c_str(), buf);
  }

  // 0x1E DMA-read motor replies. Fully decoded only when the preceding 0x1D
  // request asked for the status MDI (0x02) from byte 0: speed, torque and CFM
  // live in the first six bytes (big endian, per kdschlosser/ClimateTalk motor MDI).
  void decode_motor(const uint8_t *p, uint8_t plen) {
    // Some replies wrap the MDI like status does (00 <len> <data...>).
    const uint8_t *d = (plen >= 8 && p[0] == 0x00) ? p + 2 : p;
    const uint8_t n = uint8_t(plen - (d - p));
    char hx[64]; to_hex(p, plen < 16 ? plen : 16, hx, sizeof(hx));
    if (dma_mdi_ == 0x02 && dma_start_ == 0 && n >= 6) {
      motor_rpm = float((d[0] << 8) | d[1]);
      motor_cfm = float((d[4] << 8) | d[5]);
      ESP_LOGI(TAG, "[%s] %sMOTOR: %.0f RPM, torque %u, %.0f CFM [%s]", wall.c_str(), from_.c_str(), motor_rpm,
               unsigned((d[2] << 8) | d[3]), motor_cfm, hx);
    } else {
      ESP_LOGI(TAG, "[%s] %sMOTOR DMA reply (mdi %02X start %u): %s", wall.c_str(), from_.c_str(),
               dma_mdi_, dma_start_, hx);
    }
  }

  void indoor_fault(uint8_t crit, uint8_t minor) {
    if ((crit || minor) && !indoor_fault_logged_) {
      ESP_LOGW(TAG, "[%s] %s%s FAULT critical=%02X minor=%02X", wall.c_str(), from_.c_str(),
               indoor_type == "air handler" ? "AIR HANDLER" : "FURNACE", crit, minor);
      indoor_fault_logged_ = true;
    }
    if (!crit && !minor) indoor_fault_logged_ = false;
  }

  std::map<std::string, int64_t> flag_since_;
  std::string last_indoor_line_, last_hp_line_, last_stat_line_, last_stat_clock_line_;
  bool defrost_hp_ = false, indoor_fault_logged_ = false, hp_fault_logged_ = false;
  uint16_t status_mismatch_warned_ = 0;  // (node type << 8 | length) last warned about
  uint8_t dma_mdi_ = 0, dma_start_ = 0;  // last 0x1D request, for decoding 0x1E replies
  void track_change(uint8_t src, uint8_t dst, uint8_t nt, uint8_t mt, const uint8_t *p, uint8_t plen) {
    if (mt == 0xFD && plen == 0) return;
    // nt (header byte 6) = type of the node that originated the data, so data
    // relayed for different node types is tracked separately.
    const uint32_t key = (uint32_t(src) << 24) | (uint32_t(dst) << 16) | (uint32_t(nt) << 8) | mt;
    std::vector<uint8_t> now(p, p + plen);
    auto it = last_payload_.find(key);
    if (it != last_payload_.end() && it->second == now) return;
    char hx[MAX_FRAME * 3 + 4];
    to_hex(p, plen < 48 ? plen : 48, hx, sizeof(hx));
    if (it == last_payload_.end()) {
      ESP_LOGI(TAG, "[%s] %sfirst %s (from type %02X) len=%u: %s%s", wall.c_str(), from_.c_str(), mt_name(mt) ? mt_name(mt) : "?",
               nt, plen, hx, plen > 48 ? " ..." : "");
    } else {
      char idx[160]; size_t at = 0; idx[0] = 0;
      const size_t n = plen > it->second.size() ? plen : it->second.size();
      for (size_t i = 0; i < n && at + 6 < sizeof(idx); ++i) {
        const int a = i < it->second.size() ? it->second[i] : -1, b = i < plen ? p[i] : -1;
        if (a != b) at += snprintf(idx + at, sizeof(idx) - at, "%s%u", at ? "," : "", unsigned(i));
      }
      ESP_LOGI(TAG, "[%s] %sCHANGED %s (from type %02X) len=%u bytes[%s]: %s%s", wall.c_str(), from_.c_str(),
               mt_name(mt) ? mt_name(mt) : "?", nt, plen, idx, hx, plen > 48 ? " ..." : "");
    }
    last_payload_[key] = now;
  }

};

// ------------------------------------------------------------------ globals
inline Decoder &decoder() { static Decoder d; return d; }
inline Monitor &monitor() { static Monitor m; return m; }

#ifndef CN_NATIVE_TEST
constexpr uart_port_t PORT = UART_NUM_2;
inline QueueHandle_t &queue() { static QueueHandle_t q = nullptr; return q; }
inline volatile uint32_t &queue_overflow() { static volatile uint32_t n = 0; return n; }
inline bool &started() { static bool s = false; return s; }

inline void reader_task(void *) {
  uint8_t buf[129];
  for (;;) {
    // Block until one byte arrives (wakes as soon as the RX interrupt stores it).
    int n = uart_read_bytes(PORT, buf, 1, pdMS_TO_TICKS(20));
    const int64_t now = esp_timer_get_time();
    Decoder &dec = decoder();
    if (n <= 0) {
      if (dec.pending() && now - dec.last_ts() > PARTIAL_RESET_US) dec.reset_partial();
      continue;
    }
    size_t more = 0;
    uart_get_buffered_data_len(PORT, &more);
    if (more > sizeof(buf) - 1) more = sizeof(buf) - 1;
    if (more) { int m = uart_read_bytes(PORT, buf + 1, more, 0); if (m > 0) n += m; }
    // Bytes read together arrived back-to-back; the last one arrived at 'now'.
    for (int i = 0; i < n; ++i) {
      const int64_t ts = now - int64_t(n - 1 - i) * BYTE_US;
      dec.feed(buf[i], ts, [](const Frame &f) {
        if (xQueueSend(queue(), &f, 0) != pdTRUE) queue_overflow() = queue_overflow() + 1;
      });
    }
  }
}

// Call once from on_boot.
inline void start() {
  if (started()) return;
  uart_config_t c;
  memset(&c, 0, sizeof(c));
  c.baud_rate = 9600;
  c.data_bits = UART_DATA_8_BITS;
  c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1;
  c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  c.source_clk = UART_SCLK_DEFAULT;
  esp_err_t e1 = uart_param_config(PORT, &c);
  // TX, RTS, CTS: not connected. Only the RX GPIO is routed.
  esp_err_t e2 = uart_set_pin(PORT, UART_PIN_NO_CHANGE, RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  // 4 KB RX ring buffer, NO TX buffer, no event queue.
  esp_err_t e3 = uart_driver_install(PORT, 4096, 0, 0, nullptr, 0);
  uart_set_rx_full_threshold(PORT, 1);  // interrupt on every byte -> accurate timestamps
  uart_set_rx_timeout(PORT, 2);
  queue() = xQueueCreate(48, sizeof(Frame));
  if (e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK || !queue()) {
    ESP_LOGE(TAG, "UART start failed (param=%d pin=%d install=%d queue=%p)", e1, e2, e3, (void *)queue());
    return;
  }
  xTaskCreatePinnedToCore(reader_task, "cn_rx", 4096, nullptr, 10, nullptr, 1);
  started() = true;
  ESP_LOGI(TAG, "ComfortNet RX-only monitor on UART2 RX=GPIO%d 9600 8N1. TX not configured; nothing is ever sent.",
           RX_GPIO);
}

// Call every loop pass (interval: 20ms). Drains frames and runs timers.
inline void service(const std::string &wall, bool log_all) {
  if (!started()) return;
  Monitor &m = monitor();
  m.wall = wall; m.log_all = log_all;
  Frame f;
  int budget = 32;
  while (budget-- > 0 && xQueueReceive(queue(), &f, 0) == pdTRUE) {
    m.on_frame(f);
  }
  static uint32_t reported_overflow = 0;
  if (queue_overflow() != reported_overflow) {
    ESP_LOGW(TAG, "frame queue overflowed: %lu frames lost (main loop stalled)", (unsigned long)queue_overflow());
    reported_overflow = queue_overflow();
  }
  m.service(esp_timer_get_time());
}

inline float uptime_s() { return esp_timer_get_time() / 1e6f; }
inline float node_value(uint8_t addr, int which) { return monitor().node_value(addr, which, esp_timer_get_time()); }
// Seconds since the last outdoor-temperature reading (NAN = none yet).
inline float outdoor_age_s() {
  const int64_t t = monitor().outdoor_us;
  return t ? (esp_timer_get_time() - t) / 1e6f : NAN;
}
inline float bus_silence_s() {
  const int64_t t = monitor().last_frame_us;
  return t ? (esp_timer_get_time() - t) / 1e6f : 0;
}
#endif

}  // namespace cn
