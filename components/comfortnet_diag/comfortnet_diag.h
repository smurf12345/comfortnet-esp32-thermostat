#pragma once
// ComfortNet / ClimateTalk DIAGNOSTIC NODE for ESPHome (ESP-IDF)  - diag-v1
//
// Joins the bus NEXT TO the real thermostat as a Diagnostic Device (node type
// 0x1E) - never as a thermostat - and reads its configuration and status, so
// Home Assistant gets the display-scale setting, raw display-temperature value,
// humidity and setpoints. The real thermostat keeps running the equipment.
//
// Adapted from thermostat/comfortnet_node.h (the thermostat node), keeping its
// network layer, which matches what the thermostat does in our captures:
//   * answers the coordinator's Node Discovery (after a random slot delay),
//     the Set Address message, Get Node ID (0x7B), Node List (0x14),
//     message 0x05 and the shared-data sector (0x7D);
//   * ACKs every poll and every data frame ~105 ms after the frame ends;
//   * holds its own frames until the coordinator polls it, then sends one;
//   * rejoins if the coordinator stops polling it for 30 s.
//
// What it asks (routed through the coordinator by node type), one at a time,
// from the PRIME / FAST / SLOW request lists below:
//   FF<-addr  hdr 02 01 00  msg 02  (get status of node type 01 = thermostat)
//   FF<-addr  hdr 02 01 00  msg 01  (get config of node type 01 = thermostat)
//   FF<-addr  hdr 02 02 00  msg 41  (get user-menu level of node type 02 = furnace)
// Every packet waits for 100 ms of bus quiet (CT-485 Physical §10.5).
// Replies are decoded by comfortnet_monitor.h. Status temperature is retained
// raw; the scale flag is reported but not used to guess its numeric conversion.
//
// Optional thermostat settings are available only behind a separate, default-OFF
// switch and a strict allow-list. The diagnostic node cannot send
// equipment demands or arbitrary control payloads. Settings are routed like reads:
//   FF<-addr  hdr 02 01 00  msg 03  payload 01 00 <F>  (heat setpoint; 02 cool, 05 mode,
//                                                       06 permanent hold, 07 fan,
//                                                       08 00 00 = resume schedule)
// and are checked afterwards against a fresh thermostat status.
//
// Three independent switches, OFF until turned on:
//   enabled           OFF = completely silent (identical to the sniffer)
//   requests_enabled  OFF = joins and answers polls, but asks nothing
//   controls_enabled   OFF = rejects thermostat setting changes
#include "../comfortnet/comfortnet_monitor.h"

#include <atomic>
#include <cstdarg>
#include <cstdlib>
#include <deque>

#ifndef CN_NATIVE_TEST
#include "driver/gpio.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#endif

namespace ctd {

using cn::BYTE_US;
using cn::Frame;
using cn::MAX_FRAME;

static const char *const TAG = "diag";

#ifndef CTD_NODE_TYPE
#define CTD_NODE_TYPE 0x1E
#endif
constexpr uint8_t NODE_TYPE = CTD_NODE_TYPE;
static_assert(NODE_TYPE == 0x1E || NODE_TYPE == 0x1D,
              "the diagnostic node may only join as a Diagnostic Device (0x1E) or a Gateway (0x1D)");
constexpr uint8_t COORD = 0xFF;      // coordinator address (furnace / air handler control)
constexpr uint8_t THERMOSTAT_ADDR = 0x01;
constexpr uint8_t STAT_TYPE = 0x01;  // node type we ask about
constexpr uint8_t CTL_HEAT_SETPOINT = 0x01;
constexpr uint8_t CTL_COOL_SETPOINT = 0x02;
constexpr uint8_t CTL_SYSTEM_MODE = 0x05;
constexpr uint8_t CTL_PERMANENT_HOLD = 0x06;  // CmdRef §6.9: set the active setpoint and hold it
constexpr uint8_t CTL_HOLD_OVERRIDE = 0x08;   // CmdRef §6.11: 00 = hold off (back to the schedule)
constexpr uint8_t CTL_FAN_MODE = 0x07;          // CmdRef §6.10 Fan Key Selection: 00 auto, 01 on
// Fan "On" carries the optional Fan Definition byte (% demand, 0.5 % steps). The thermostat
// refuses 07 00 01 without it (it answered 52 55 54), and pressing Fan On on its own screen
// makes it send the furnace a manual fan demand of 0x32 = 25 %, so that is what we ask for.
constexpr uint8_t FAN_ON_DEMAND = 0x32;
// Setpoint limits enforced here. The thermostat does not apply its installer
// limits to network commands (a malformed write set 40 F under a 55 F installer
// minimum), so these must not be looser than the installer settings.
constexpr uint8_t HEAT_MIN_F = 55, HEAT_MAX_F = 90;
constexpr uint8_t COOL_MIN_F = 60, COOL_MAX_F = 90;
constexpr int64_t MS = 1000;

constexpr uint8_t FURNACE_TYPE = 0x02;  // indoor unit (gas furnace); its user menus

// One read-only request: thermostat config/status, or one user-menu level.
struct Req {
  uint8_t mt;      // 0x01 get config, 0x02 get status, 0x41 get user menu
  uint8_t target;  // node type the coordinator routes it to
  uint8_t main;    // user menu only
  uint8_t sub;     // user menu only
  bool operator==(const Req &o) const { return mt == o.mt && target == o.target && main == o.main && sub == o.sub; }
};
constexpr Req REQ_STAT_CONFIG = {0x01, STAT_TYPE, 0, 0};     // display scale
constexpr Req REQ_STAT_STATUS = {0x02, STAT_TYPE, 0, 0};     // room temp + RH, setpoints, mode, fan, clock
// Furnace's own MDIs (CmdRef §7.3.2 Table 153 / §7.4.2 Table 161). The thermostat on
// this bus never asks for them, so the sniffer alone never sees them.
constexpr Req REQ_FURNACE_CONFIG = {0x01, FURNACE_TYPE, 0, 0};  // heat/cool stages, kBTU, blower max CFM
constexpr Req REQ_FURNACE_STATUS = {0x02, FURNACE_TYPE, 0, 0};  // fan mode, demands, CFM, faults
constexpr Req REQ_MENU_CONFIG = {0x41, FURNACE_TYPE, 1, 0};  // input rate, heat stages, fan HP
constexpr Req REQ_MENU_DIAG = {0x41, FURNACE_TYPE, 2, 0};    // fault list
constexpr Req REQ_MENU_IDENT = {0x41, FURNACE_TYPE, 3, 0};   // model, serial, software version
constexpr Req REQ_MENU_SETUP = {0x41, FURNACE_TYPE, 4, 0};   // HT trim / on / off / adjustment
constexpr Req REQ_MENU_STATUS = {0x41, FURNACE_TYPE, 5, 0};  // Status Menu mode + CFM
constexpr Req REQ_MENU_NONCT = {0x41, FURNACE_TYPE, 6, 0};   // Non-CT AC settings

// Once after joining (and whenever the poll switch is turned on): one read of
// everything this node feeds, so every entity has a value. Fast-changing first.
constexpr Req PRIME_REQUESTS[] = {REQ_STAT_CONFIG, REQ_STAT_STATUS, REQ_FURNACE_STATUS, REQ_MENU_STATUS,
                                  REQ_FURNACE_CONFIG, REQ_MENU_DIAG, REQ_MENU_IDENT, REQ_MENU_CONFIG,
                                  REQ_MENU_SETUP, REQ_MENU_NONCT};
// Every "Bus node: poll interval": the values that change while the system runs.
constexpr Req FAST_REQUESTS[] = {REQ_STAT_STATUS, REQ_FURNACE_STATUS, REQ_MENU_STATUS};
// Every Config::slow_every_us: things that change rarely. Identification, set-up and
// Non-CT AC values only change when someone edits them, so they are read at priming only.
constexpr Req SLOW_REQUESTS[] = {REQ_STAT_CONFIG, REQ_FURNACE_CONFIG, REQ_MENU_DIAG, REQ_MENU_CONFIG};

struct Config {
  int64_t reply_delay_us = 105 * MS;      // after the last byte of the frame we answer
  int64_t min_gap_us = 100 * MS;          // CT-485 Physical §10.5: quiet bus before each packet
  int64_t rejoin_after_us = 30000 * MS;   // no poll for this long -> give up address
  int64_t set_address_wait_us = 5000 * MS;
  int64_t slot_min_us = 150 * MS, slot_max_us = 1200 * MS;  // spec allows 100-2500 ms
  int64_t first_request_us = 15000 * MS;  // after joining
  int64_t slow_every_us = 3600000 * MS;   // SLOW_REQUESTS interval (1 h)
  // The furnace coordinator is slow (~0.5 s turnarounds, 3-4 s idle gaps), and a routed
  // request needs our poll, the thermostat's poll and the relay back.
  int64_t request_timeout_us = 20000 * MS;
  // A setting the coordinator ACKed: read status back when its 83 reply is relayed,
  // or this long after the ACK if no reply comes. Give up checking after verify_timeout_us.
  int64_t verify_read_after_us = 10000 * MS;
  int64_t verify_timeout_us = 60000 * MS;
  int max_resends = 3;
  int max_request_failures = 3;           // unanswered requests in a row before pausing
  int max_join_failures = 8;              // discovery replies in a row that got no address
  int64_t backoff_us = 600000 * MS;       // pause length: don't pester a bus that won't answer
};

struct Out {
  uint16_t len = 0;
  uint8_t d[MAX_FRAME] = {};
  const char *why = "";
};

// Builds a frame and appends the two check bytes (0 is sent as 0xFF, as the
// equipment does).
inline uint16_t build(Out &o, uint8_t dst, uint8_t src, uint8_t subnet, uint8_t b3, uint8_t b4, uint8_t b5,
                      uint8_t mt, uint8_t cls, const uint8_t *p, uint8_t n, const char *why) {
  uint8_t *d = o.d;
  d[0] = dst; d[1] = src; d[2] = subnet; d[3] = b3; d[4] = b4; d[5] = b5;
  d[6] = NODE_TYPE; d[7] = mt; d[8] = cls; d[9] = n;
  if (n) memcpy(d + 10, p, n);
  unsigned a = 0xAA, b = 0;
  for (size_t i = 0; i < 10u + n; ++i) { a = (a + d[i]) % 255u; b = (b + a) % 255u; }
  const unsigned a1 = (255u - b) % 255u;
  unsigned x = (a1 + 255u - a) % 255u, y = (255u - a1) % 255u;
  d[10 + n] = uint8_t(x ? x : 255); d[11 + n] = uint8_t(y ? y : 255);
  o.len = uint16_t(12 + n); o.why = why;
  return o.len;
}

inline bool is_request(const Out &o) {
  return o.d[8] == 0x20 && (o.d[7] == 0x01 || o.d[7] == 0x02 || o.d[7] == 0x07 || o.d[7] == 0x41);
}

// Outgoing allow-list. ACKs (class A0) are always allowed. Data frames are
// limited to join/maintenance replies, empty routed reads, and narrowly
// validated thermostat setting commands when the write gate is enabled.
inline bool thermostat_setting_value_allowed(uint8_t command, uint8_t value) {
  switch (command) {
    case CTL_HEAT_SETPOINT: return value >= HEAT_MIN_F && value <= HEAT_MAX_F;
    case CTL_COOL_SETPOINT: return value >= COOL_MIN_F && value <= COOL_MAX_F;
    case CTL_SYSTEM_MODE: return value <= 3;  // Off, Cool, Auto, Heat; backup heat intentionally excluded
    // Applies to the active mode's setpoint, so either range; queue_setting() narrows it to the mode.
    case CTL_PERMANENT_HOLD:
      return value >= (HEAT_MIN_F < COOL_MIN_F ? HEAT_MIN_F : COOL_MIN_F) &&
             value <= (HEAT_MAX_F > COOL_MAX_F ? HEAT_MAX_F : COOL_MAX_F);
    case CTL_FAN_MODE: return value <= 1;     // Auto or manual/On
    case CTL_HOLD_OVERRIDE: return value == 0;  // disable only ("resume schedule"); holds go through 06
    default: return false;
  }
}

// Set Control Command (message 03) for the thermostat, routed through the
// coordinator. Subordinates may only send to the coordinator (CT-485 Networking
// §6.3), so it goes to FF with send method 2 (by node type), parameter 01
// (thermostat), parameter 2 = 0. Payload (CmdRef §6.4-6.11): 2-byte command code
// low byte first, then one data byte: 3 bytes in all, e.g. 01 00 40 = heat 64 F.
// The one exception is fan On (§6.10, Table 30), which adds the % demand: 07 00 01 32.
inline uint8_t setting_payload_len(uint8_t command, uint8_t value) {
  return command == CTL_FAN_MODE && value == 1 ? 4 : 3;
}
inline uint16_t build_setting(Out &o, uint8_t src, uint8_t subnet, uint8_t command, uint8_t value) {
  const uint8_t payload[4] = {command, 0x00, value, FAN_ON_DEMAND};
  return build(o, COORD, src, subnet, 0x02, STAT_TYPE, 0x00, 0x03, 0x20, payload,
               setting_payload_len(command, value), "thermostat setting");
}

inline bool allowed_out(const Out &o, bool controls_enabled = false) {
  const uint8_t mt = o.d[7], cls = o.d[8];
  if (cls == 0xA0) return true;
  if (cls != 0x20) return false;
  switch (mt) {
    case 0xF9: case 0xFA: case 0xFB: case 0x94: case 0x85: case 0xFD:  // join / maintenance replies
      return true;
    case 0x01: case 0x02: case 0x07:                                    // get-config / get-status / get-sensor
      return o.d[0] == COORD && o.d[9] == 0;
    case 0x41: {                                                            // read-only user-menu fetch
      return o.d[0] == COORD && o.d[2] == 0x02 && o.d[3] == 0x02 &&
             (o.d[4] == 0x01 || o.d[4] == 0x02 || o.d[4] == 0x03 || o.d[4] == 0x05) && o.d[5] == 0x00 && o.d[6] == NODE_TYPE &&
             o.d[9] == 6 && (o.d[11] != 0x00 || o.d[12] == 0x00) &&
             o.d[10] == 0x01 && o.d[11] <= 0x0A && o.d[12] <= 0x0A &&
             o.d[13] == 0x00 && o.d[14] == 0x00 && o.d[15] == 0xF0;
    }
    case 0x03: {  // thermostat setting, exactly as build_setting() makes it
      const uint8_t plen = setting_payload_len(o.d[10], o.d[12]);
      return controls_enabled && o.len == 12 + plen && o.d[0] == COORD && o.d[1] != 0 &&
             o.d[1] != THERMOSTAT_ADDR && o.d[2] != 0 && o.d[3] == 0x02 && o.d[4] == STAT_TYPE &&
             o.d[5] == 0 && o.d[6] == NODE_TYPE && o.d[9] == plen && o.d[11] == 0 &&
             thermostat_setting_value_allowed(o.d[10], o.d[12]) &&
             (plen == 3 || o.d[13] == FAN_ON_DEMAND);
    }
    default:
      return false;
  }
}

enum class State { UNADDRESSED, WAIT_SET_ADDRESS, ADDRESSED };

struct Stats {
  uint32_t polls = 0, poll_replies = 0, data_rx = 0, acks_sent = 0, responses_sent = 0, responses_acked = 0,
           resends = 0, dropped_responses = 0, joins = 0, drops = 0, echoes = 0, busy_skips = 0, blocked = 0,
           unhandled = 0, naks = 0, discoveries = 0, discovery_replies = 0, requests_sent = 0,
           request_replies = 0, request_timeouts = 0, request_naks = 0, request_unrelayed = 0, request_pauses = 0,
           late_tx = 0, join_pauses = 0, controls_sent = 0, control_replies = 0,
           duplicate_requests = 0;
  // Settings checked against the next thermostat status (written by the main loop).
  std::atomic<uint32_t> controls_confirmed{0}, controls_mismatched{0};
  uint32_t controls_unverified = 0;
  cn::Latency reply;        // end of received frame -> start of our transmission
  int64_t last_poll_us = 0;
  int64_t last_reply_us = 0;  // last thermostat status answer (not a config read)
};

class Node {
 public:
  Config cfg;
  Stats st;
  uint8_t mac[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  std::atomic<bool> enabled{false};            // OFF = completely silent on the bus
  std::atomic<bool> requests_enabled{false};   // OFF = join and answer polls only
  std::atomic<bool> controls_enabled{false};   // OFF = no thermostat setting commands
  std::atomic<bool> rejoin_request{false};     // set from the main loop; handled in tick()
  std::atomic<uint32_t> request_every_s{60};   // FAST_REQUESTS interval
  void (*event_fn)(char level, const char *msg) = nullptr;
  uint32_t (*rand_fn)() = nullptr;

  State state = State::UNADDRESSED;
  uint8_t addr = 0, subnet = 0;
  uint8_t session[8] = {};
  uint8_t coord_id[14] = {};
  bool have_coord = false;
  int64_t joined_us = 0;
  int last_filter = -1;   // node-type filter of the last discovery broadcast (-1 = none seen)

  void set_controls_enabled(bool on) {
    controls_enabled.store(on);
    if (!on) control_pending_.store(0);
  }
  bool set_heat_setpoint(uint8_t value) { return queue_setting(CTL_HEAT_SETPOINT, value); }
  bool set_cool_setpoint(uint8_t value) { return queue_setting(CTL_COOL_SETPOINT, value); }
  bool set_system_mode(uint8_t value) { return queue_setting(CTL_SYSTEM_MODE, value); }
  bool set_permanent_hold(uint8_t value) { return queue_setting(CTL_PERMANENT_HOLD, value); }
  bool resume_schedule() { return queue_setting(CTL_HOLD_OVERRIDE, 0); }
  bool set_fan_mode(uint8_t value) { return queue_setting(CTL_FAN_MODE, value); }
  // Main loop (same thread as the monitor): compare the thermostat status that came
  // in after our read-back request with the setting we sent. Logs the result once.
  // Returns +1 confirmed, -1 mismatch, 0 nothing to report yet.
  int check_setting_result() {
    int64_t since = verify_since_us_.load();
    const cn::Monitor &m = cn::monitor();
    if (!since || !m.stat_status_us || m.stat_status_us <= verify_status_after_us_.load()) return 0;
    if (!verify_since_us_.compare_exchange_strong(since, 0)) return 0;   // timed out meanwhile
    const uint8_t cmd = verify_cmd_.load(), want = verify_value_.load();
    float have = NAN;
    bool ok = false;
    switch (cmd) {
      case CTL_HEAT_SETPOINT: have = m.stat_heat_sp; ok = have == want; break;
      case CTL_COOL_SETPOINT: have = m.stat_cool_sp; ok = have == want; break;
      // Status byte 2 (CmdRef Table 160) reports Auto as 2 (Auto-Cool) or 4 (Auto-Heat).
      case CTL_SYSTEM_MODE: have = m.stat_system_mode; ok = have == want || (want == 2 && have == 4); break;
      // This thermostat leaves status byte 30 at 0 even with the fan on, so its last manual
      // fan demand (66) to the furnace is used when there is one: > 0 % = On, 0 % = Auto.
      case CTL_FAN_MODE:
        have = m.stat_fan_manual != 0xFF ? m.stat_fan_manual : m.stat_fan_setting;
        ok = have == want;
        break;
      // Working setpoint (MDI byte 6) at the value, and the permanent-hold bit (byte 15 bit 0) set.
      case CTL_PERMANENT_HOLD:
        have = m.stat_working_sp;
        ok = have == want && m.stat_hold_flags != 0xFF && (m.stat_hold_flags & 0x01);
        if (have == want && !ok) {
          ++st.controls_mismatched;
          ev('W', "thermostat setting 06: working setpoint is %u, but its status reports no permanent hold (%s)",
             want, m.stat_hold_str().c_str());
          return -1;
        }
        break;
      // Hold off: neither the permanent nor the temporary hold bit (byte 15 bits 0-1) is set.
      case CTL_HOLD_OVERRIDE:
        have = m.stat_hold_flags;
        ok = m.stat_hold_flags != 0xFF && (m.stat_hold_flags & 0x03) == 0;
        if (!ok) {
          ++st.controls_mismatched;
          ev('W', "thermostat setting 08 (resume schedule): its status still reports a %s hold",
             m.stat_hold_str().c_str());
          return -1;
        }
        break;
      default: break;
    }
    if (ok) {
      ++st.controls_confirmed;
      ev('I', "thermostat setting %02X = %u confirmed by its status", cmd, want);
      return 1;
    }
    ++st.controls_mismatched;
    ev('W', "thermostat setting %02X: sent %u, but its status reports %.0f", cmd, want, have);
    return -1;
  }
  // Called from the main loop: hands the fetch to the bus task through an atomic
  // mailbox (the bus task owns the request queues). It is queued behind other
  // requests. False if not joined, invalid, or the previous one is not yet taken.
  bool request_user_menu(uint8_t target_type, uint8_t main_menu, uint8_t sub_menu = 0) {
    if (!enabled.load() || state != State::ADDRESSED) return false;
    if (target_type != 0x01 && target_type != 0x02 && target_type != 0x03 && target_type != 0x05) return false;
    if (main_menu > 0x0A || sub_menu > 0x0A || (main_menu == 0 && sub_menu != 0)) return false;
    uint32_t none = 0;
    return menu_mailbox_.compare_exchange_strong(
        none, 1u << 24 | uint32_t(target_type) << 16 | uint32_t(main_menu) << 8 | sub_menu);
  }
  bool request_user_menus() {
    if (!enabled.load() || state != State::ADDRESSED) return false;
    fetch_all_menus_.store(true);
    return true;
  }

  void begin(int64_t now) {
    new_session();
    control_joined_.store(false);
    state = State::UNADDRESSED;
    ev('I', "diagnostic node ready (node type %02X), MAC %s", NODE_TYPE, hex(mac, 8).c_str());
    (void)now;
  }

  // ---- called by the UART reader for every received byte (bus activity)
  void on_byte(int64_t now) { last_rx_byte_us_ = now; if (slot_armed_) slot_traffic_ = true; }

  // ---- called for every complete, checksum-valid frame. Returns true if it was our own echo.
  bool on_frame(const Frame &f, int64_t now) {
    if (last_tx_.len && f.len == last_tx_.len && memcmp(f.d, last_tx_.d, f.len) == 0 &&
        now - last_tx_start_us_ < int64_t(f.len) * BYTE_US + 80 * MS) {
      ++st.echoes; last_tx_.len = 0;
      if (!echo_reported_) { echo_reported_ = true; ev('I', "RS-485 module echoes our own transmissions (handled)"); }
      return true;
    }
    if (!enabled.load()) return false;
    const uint8_t dst = f.d[0], src = f.d[1], sub = f.d[2], mt = f.d[7], cls = f.d[8], n = f.d[9];
    const uint8_t *p = f.d + 10;
    const int64_t end = f.last_us;
    // The target's own answer to our request, on its way to the coordinator.
    if (req_pending_ && src != COORD && dst == COORD && cls == 0x20 && mt == (req_mt_ | 0x80) &&
        f.d[6] == req_target_) {
      req_overheard_ = true;
      if (req_mt_ == 0x41 && mt == 0xC1 && n >= 7 && p[0] == 0x01 &&
          p[1] == req_user_menu_main_ && p[2] == req_user_menu_sub_) {
        queue_user_menu_titles(p, n);
        req_pending_ = false;
        req_failures_ = 0;
        ++st.request_replies;
      }
    }
    if (src != COORD) return false;  // only the coordinator talks to us (Networking §6.3)

    // ---------------- broadcasts on subnet 0 (discovery, set address)
    if (dst == 0x00 && sub == 0x00) {
      if (mt == 0x79 && cls == 0x20) on_discovery(n ? p[0] : 0, end);
      else if (mt == 0x7A && cls == 0x20) on_set_address(p, n, end);
      return false;
    }
    if (state != State::ADDRESSED || dst != addr || sub != subnet) return false;

    // ---------------- poll (R2R): A0, message type 0, payload starts 00
    if (cls == 0xA0 && mt == 0x00 && n >= 1 && p[0] == 0x00) {
      ++st.polls; st.last_poll_us = end;
      if (n >= 17) remember_coord(p + 3);
      if (awaiting_ack_) {  // our last data frame was never ACKed
        awaiting_ack_ = false;
        if (++tries_ > cfg.max_resends) {
          ++st.dropped_responses;
          ev('W', "giving up on message %02X after %d tries", outbox_.front().d[7], tries_);
          if (is_request(outbox_.front())) request_failed(end);
          outbox_.pop_front(); tries_ = 0;
        } else {
          ++st.resends;
        }
      }
      // Never let a frame the allow-list would refuse sit at the head of the outbox.
      while (!outbox_.empty() && !allowed_out(outbox_.front(), controls_enabled.load())) {
        ++st.blocked; tries_ = 0;
        ev('E', "BLOCKED outgoing message %02X (not on allow-list) - dropped", outbox_.front().d[7]);
        if (is_request(outbox_.front())) req_pending_ = false;
        outbox_.pop_front();
      }
      if (!outbox_.empty()) {
        Out o = outbox_.front();
        awaiting_ack_ = true; awaiting_mt_ = o.d[7];
        schedule(o, end);
        ++st.responses_sent;
      } else {
        schedule_ack(0x00, 0x00, 0x00, 0x00, end, "poll ack");
      }
      ++st.poll_replies;
      return false;
    }

    // ---------------- ACK from coordinator for our data frame
    if (cls == 0xA0) {
      handle_data_ack(mt, p, n, end);
      return false;
    }

    // ---------------- data frame addressed to us: ACK it, then queue the reply
    if (cls != 0x20) return false;
    ++st.data_rx;
    schedule_ack(f.d[3], f.d[4], f.d[5], mt, end, "data ack");
    Out r;
    switch (mt) {
      case 0x7B: {  // get node ID -> node type + MAC + session
        uint8_t q[17]; q[0] = NODE_TYPE; memcpy(q + 1, mac, 8); memcpy(q + 9, session, 8);
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0xFB, 0x20, q, 17, "node id");
        queue_reply(r);
        break;
      }
      case 0x14:  // node list -> echo
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0x94, 0x20, p, n, "node list echo");
        queue_reply(r);
        break;
      case 0x05: {  // the thermostat always answers AC 06
        static const uint8_t q[2] = {0xAC, 0x06};
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0x85, 0x20, q, 2, "0x05 reply");
        queue_reply(r);
        break;
      }
      case 0x7D:  // shared-data sector -> echo
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0xFD, 0x20, p, n, "sector echo");
        queue_reply(r);
        break;
      case 0x81: case 0x82: case 0x87: case 0xC1:  // replies to our read-only requests
        if (req_pending_ && (mt & 0x7F) == req_mt_) {
          if (req_mt_ == 0x41) {
            if (mt != 0xC1 || n < 7 || p[0] != 0x01 ||
                p[1] != req_user_menu_main_ || p[2] != req_user_menu_sub_) break;
            queue_user_menu_titles(p, n);
          }
          req_pending_ = false; req_failures_ = 0; ++st.request_replies;
          if (req_mt_ == 0x02) st.last_reply_us = end;
        }
        break;
      case 0x83:  // the thermostat's reply to our setting, relayed by the coordinator
        on_setting_reply(p, n, end);
        break;
      default: {
        ++st.unhandled;
        const bool first = !(seen_unhandled_[mt >> 3] & (1u << (mt & 7)));
        seen_unhandled_[mt >> 3] |= uint8_t(1u << (mt & 7));
        ev(first ? 'W' : 'D', "message %02X (%u bytes) from coordinator: ACKed, no reply known", mt, n);
        break;
      }
    }
    return false;
  }

  // ---- timers. Call often (every loop of the reader task).
  void tick(int64_t now) {
    if (rejoin_request.exchange(false)) {
      drop(now, "rejoin requested");
      join_failures_ = 0; join_paused_until_us_ = 0;
    }
    if (!enabled.load()) {
      if (state != State::UNADDRESSED) drop(now, "bus node switched off");
      tx_pending_ = false; slot_armed_ = false;
      join_failures_ = 0; join_paused_until_us_ = 0;
      return;
    }
    if (slot_armed_ && now >= slot_due_) {
      slot_armed_ = false;
      if (slot_traffic_) {
        ev('D', "traffic during slot delay; waiting for next discovery");
      } else {
        uint8_t q[18]; q[0] = NODE_TYPE; q[1] = 0x00; memcpy(q + 2, mac, 8); memcpy(q + 10, session, 8);
        Out o; build(o, COORD, 0x00, 0x00, 0, 0, 0, 0xF9, 0x20, q, 18, "discovery reply");
        schedule(o, now - cfg.reply_delay_us);  // send now
        state = State::WAIT_SET_ADDRESS; wait_since_ = now; ++st.discovery_replies;
        ev('I', "answered discovery, waiting for an address");
      }
    }
    if (state == State::WAIT_SET_ADDRESS && now - wait_since_ > cfg.set_address_wait_us) {
      state = State::UNADDRESSED;
      ev('W', "no Set Address after discovery reply");
      join_failed(now);
    }
    if (state == State::ADDRESSED && now - st.last_poll_us > cfg.rejoin_after_us) {
      drop(now, "not polled for 30 s");
    }
    // read-only requests, one at a time, never while a reply is waiting
    if (state == State::ADDRESSED) {
      take_manual_requests();
      if (req_pending_ && req_sent_us_ != INT64_MAX && now - req_sent_us_ > cfg.request_timeout_us) {
        req_pending_ = false;
        if (req_overheard_) {
          // The thermostat answered on the bus (the monitor decoded it) but the
          // coordinator did not pass the answer on to us. Good enough.
          ++st.request_unrelayed; req_failures_ = 0;
          if (req_mt_ == 0x02) st.last_reply_us = now;
          if (!unrelayed_reported_) {
            unrelayed_reported_ = true;
            ev('I', "thermostat answers on the bus, but the coordinator does not relay the answer to us (values still decoded)");
          }
        } else {
          ++st.request_timeouts;
          ev('W', "no answer to request %02X for node type %02X", req_mt_, req_target_);
          request_failed(now);
        }
      }
      const bool req_on = requests_enabled.load();
      if (req_on && !req_was_on_) {  // switched on: forget an earlier pause and prime again
        paused_until_us_ = 0; req_failures_ = 0; prime_due_ = true;
      }
      if (!req_on) sched_.clear();   // switched off: drop scheduled reads (one in flight finishes)
      req_was_on_ = req_on;
      // Scheduled reads start first_request_us after joining and stop during a pause.
      if (req_on && now >= joined_us + cfg.first_request_us && now >= paused_until_us_) {
        uint32_t every = request_every_s.load();
        if (every < 15) every = 15;
        const int64_t fast_us = int64_t(every) * 1000 * MS;
        if (prime_due_) {
          prime_due_ = false;
          for (const Req &r : PRIME_REQUESTS) schedule_request(r);
          next_fast_us_ = now + fast_us;
          next_slow_us_ = now + cfg.slow_every_us;
          ev('I', "priming: %u reads queued (thermostat config/status, indoor unit menus)", unsigned(sched_.size()));
        }
        if (now >= next_fast_us_) {
          for (const Req &r : FAST_REQUESTS) schedule_request(r);
          next_fast_us_ = now + fast_us;
        }
        if (now >= next_slow_us_) {
          for (const Req &r : SLOW_REQUESTS) schedule_request(r);
          next_slow_us_ = now + cfg.slow_every_us;
        }
      }
      // After the coordinator accepts a setting: read the thermostat's status back
      // (even with the poll switch OFF) once the relayed 83 reply is in, or after
      // verify_read_after_us without one. No other setting goes out until the main
      // loop has compared that status (check_setting_result) or the check times out.
      if (verify_read_at_ && now >= verify_read_at_ && !req_pending_ && outbox_.empty()) {
        verify_read_at_ = 0;
        verify_status_after_us_.store(now);
        send_request(REQ_STAT_STATUS);
      }
      int64_t verify_since = verify_since_us_.load();
      if (verify_since && now - verify_since > cfg.verify_timeout_us &&
          verify_since_us_.compare_exchange_strong(verify_since, 0)) {
        verify_read_at_ = 0;
        ++st.controls_unverified;
        ev('W', "thermostat setting %02X = %u: no thermostat status arrived to check it", verify_cmd_.load(),
           verify_value_.load());
      }
      if (controls_enabled.load() && !req_pending_ && outbox_.empty() && !verify_since_us_.load())
        queue_pending_setting();
      // One request at a time. Scheduled reads go before a long manual menu scan.
      if (!req_pending_ && outbox_.empty()) {
        if (!sched_.empty()) {
          const Req r = sched_.front(); sched_.pop_front();
          send_request(r);
        } else if (!manual_.empty()) {
          const Req r = manual_.front(); manual_.pop_front();
          send_request(r);
        }
      }
    }
  }

  // Next time tick()/take_tx() needs to run (for the reader's wait).
  int64_t next_deadline() const {
    int64_t t = INT64_MAX;
    if (tx_pending_) t = tx_due_ > bus_quiet_at() ? tx_due_ : bus_quiet_at();
    if (slot_armed_ && slot_due_ < t) t = slot_due_;
    return t;
  }

  // Earliest time a packet may start: min_gap_us after the last byte on the bus,
  // whoever sent it (CT-485 Physical §10.5).
  int64_t bus_quiet_at() const {
    const int64_t last = last_rx_byte_us_ > last_tx_end_us_ ? last_rx_byte_us_ : last_tx_end_us_;
    return last + cfg.min_gap_us;
  }

  // If a transmission is due, copy it out and return true. 'bus_busy' = bytes are
  // arriving right now. Busy, or less than min_gap_us since the last byte: wait
  // (up to 300 ms past the due time) rather than collide or crowd the next packet.
  bool take_tx(int64_t now, bool bus_busy, Out &out) {
    if (!tx_pending_ || now < tx_due_) return false;
    if (bus_busy || now < bus_quiet_at()) {
      if (now - tx_due_ > 300 * MS) {
        tx_pending_ = false; ++st.busy_skips;
        ev('W', "bus %s, skipped %s", bus_busy ? "busy" : "not quiet for 100 ms", tx_.why);
      }
      return false;
    }
    tx_pending_ = false;
    if (!enabled.load()) return false;
    if (!allowed_out(tx_, controls_enabled.load())) {  // belt and braces: nothing outside the allow-list leaves
      ++st.blocked;
      ev('E', "BLOCKED outgoing message %02X (not on allow-list)", tx_.d[7]);
      if (awaiting_ack_ && !outbox_.empty() && outbox_.front().len == tx_.len &&
          memcmp(outbox_.front().d, tx_.d, tx_.len) == 0) {   // don't retry it on every poll
        if (is_request(outbox_.front())) req_pending_ = false;
        outbox_.pop_front(); awaiting_ack_ = false; tries_ = 0;
      }
      return false;
    }
    out = tx_;
    return true;
  }

  // Tell the node a frame actually went out at 'start' (start of first byte).
  void tx_started(const Out &o, int64_t start) {
    last_tx_ = o; last_tx_start_us_ = start;
    last_tx_end_us_ = start + int64_t(o.len) * BYTE_US;
    if (o.d[8] == 0xA0) ++st.acks_sent;
    if (o.d[7] == 0x03 && o.d[8] == 0x20) ++st.controls_sent;
    const int64_t lat = start - tx_ref_us_;
    if (lat >= 0) st.reply.add(lat);
    if (lat > cfg.reply_delay_us + 60 * MS) ++st.late_tx;
    if (o.d[7] == 0xFA) finish_join(start);
    if (req_pending_ && req_sent_us_ == INT64_MAX && o.d[8] == 0x20 && o.d[7] == req_mt_) req_sent_us_ = start;
  }

  // Bring the node to a clean, unjoined state (also used by the "rejoin" button).
  void drop(int64_t now, const char *why) {
    if (state == State::ADDRESSED) ++st.drops;
    ev('W', state == State::ADDRESSED ? "leaving the network: %s" : "join attempt reset: %s", why);
    state = State::UNADDRESSED; addr = 0; subnet = 0;
    control_joined_.store(false);
    control_pending_.store(0);
    verify_since_us_.store(0); verify_read_at_ = 0;
    outbox_.clear(); awaiting_ack_ = false; tries_ = 0; req_pending_ = false; tx_pending_ = false;
    sched_.clear(); manual_.clear();
    slot_armed_ = false;
    new_session();
    (void)now;
  }

  size_t outbox_size() const { return outbox_.size(); }
  size_t scheduled_requests() const { return sched_.size(); }
  size_t manual_requests() const { return manual_.size(); }
  uint8_t last_request_target() const { return req_target_; }
  uint8_t last_request_mt() const { return req_mt_; }
  bool requests_paused(int64_t now) const { return paused_until_us_ > now; }
  bool join_paused(int64_t now) const { return join_paused_until_us_ > now; }

 private:
  enum ControlBit : uint8_t {
    PENDING_MODE = 1u << 0,
    PENDING_HEAT = 1u << 1,
    PENDING_COOL = 1u << 2,
    PENDING_FAN = 1u << 3,
    PENDING_HOLD = 1u << 4,
    PENDING_RESUME = 1u << 5
  };
  std::atomic<bool> control_joined_{false};
  std::atomic<uint8_t> control_pending_{0};
  std::atomic<uint8_t> pending_mode_{0}, pending_heat_{68}, pending_cool_{73}, pending_fan_{0}, pending_hold_{68},
      pending_resume_{0};
  // The setting in flight (bus task), and the one being checked (shared with the main loop).
  uint8_t sent_cmd_ = 0, sent_value_ = 0;
  int64_t verify_read_at_ = 0;                       // bus task: when to ask for status (0 = no)
  std::atomic<int64_t> verify_since_us_{0};          // 0 = nothing to check
  std::atomic<int64_t> verify_status_after_us_{0};   // a status newer than this is the answer
  std::atomic<uint8_t> verify_cmd_{0}, verify_value_{0};
  std::deque<Out> outbox_;
  bool awaiting_ack_ = false; uint8_t awaiting_mt_ = 0; int tries_ = 0;
  bool tx_pending_ = false; int64_t tx_due_ = 0, tx_ref_us_ = 0; Out tx_;
  Out last_tx_; int64_t last_tx_start_us_ = 0, last_tx_end_us_ = 0;
  int64_t last_rx_byte_us_ = 0;
  // Read requests waiting to be sent. Owned by the bus task; the main loop hands
  // manual fetches over through the two atomics below.
  std::deque<Req> sched_, manual_;
  std::atomic<uint32_t> menu_mailbox_{0};   // 1<<24 | target<<16 | main<<8 | sub; 0 = empty
  std::atomic<bool> fetch_all_menus_{false};
  bool prime_due_ = false;
  int64_t next_fast_us_ = 0, next_slow_us_ = 0;
  bool slot_armed_ = false, slot_traffic_ = false; int64_t slot_due_ = 0;
  int64_t wait_since_ = 0;
  uint8_t join_addr_ = 0, join_subnet_ = 0;
  bool req_pending_ = false, req_overheard_ = false; uint8_t req_mt_ = 0, req_target_ = 0;
  uint8_t req_user_menu_main_ = 0, req_user_menu_sub_ = 0;
  bool req_user_menu_titles_expanded_ = false;
  Req cur_req_ = {0, 0, 0, 0};
  int64_t req_sent_us_ = 0, paused_until_us_ = 0;
  int req_failures_ = 0;
  int join_failures_ = 0; int64_t join_paused_until_us_ = 0;
  bool echo_reported_ = false, unrelayed_reported_ = false, req_was_on_ = false;
  uint8_t seen_unhandled_[32] = {};

  static uint8_t user_menu_title_count(const uint8_t *p, uint8_t n) {
    uint8_t count = 0;
    bool in_title = false, has_text = false;
    for (uint8_t i = 6; i < n; ++i) {
      if (p[i] == 0xB6) {
        in_title = true;
        has_text = false;
      } else if (p[i] == 0xB7 && in_title) {
        if (has_text && count < 10) ++count;
        in_title = false;
      } else if (in_title && p[i] >= 0x20 && p[i] <= 0x7E) {
        has_text = true;
      }
    }
    return count;
  }

  void queue_user_menu_titles(const uint8_t *p, uint8_t n) {
    if (req_user_menu_main_ != 0 || req_user_menu_titles_expanded_ ||
        n < 7 || p[0] != 0x01 || p[1] != 0x00 || p[2] != 0x00)
      return;
    const uint8_t count = user_menu_title_count(p, n);
    for (uint8_t main = 1; main <= count; ++main)
      for (uint8_t sub = 0; sub <= 0x0A; ++sub)
        manual_.push_back(Req{0x41, req_target_, main, sub});
    req_user_menu_titles_expanded_ = true;
    ev('I', "user-menu title list for node type %02X contains %u Main Menus; probing Sub Menus 0-10",
       req_target_, count);
  }

  // Bus task: move fetches the main loop asked for into the manual queue.
  void take_manual_requests() {
    const uint32_t m = menu_mailbox_.exchange(0);
    if (m) {
      const Req r{0x41, uint8_t(m >> 16), uint8_t(m >> 8), uint8_t(m)};
      bool dup = req_pending_ && cur_req_ == r;
      for (const Req &q : manual_) dup |= q == r;
      if (!dup) manual_.push_back(r);
    }
    if (fetch_all_menus_.exchange(false)) {
      // 01 thermostat, 02 furnace/coordinator, 03 air handler, 05 heat pump.
      // Absent node types are routed away and simply time out; no write is sent.
      static const uint8_t types[4] = {0x02, 0x01, 0x03, 0x05};
      for (uint8_t type : types) manual_.push_back(Req{0x41, type, 0, 0});
    }
  }

  // Queue a scheduled read unless the same read is already queued or in flight.
  void schedule_request(const Req &r) {
    if (req_pending_ && cur_req_ == r) return;
    for (const Req &q : sched_)
      if (q == r) return;
    sched_.push_back(r);
  }

  void send_request(const Req &r) {
    Out o;
    if (r.mt == 0x41) {
      const uint8_t payload[6] = {0x01, r.main, r.sub, 0x00, 0x00, 0xF0};
      build(o, COORD, addr, subnet, 0x02, r.target, 0x00, 0x41, 0x20, payload, sizeof(payload),
            "get user-menu level");
      req_user_menu_main_ = r.main;
      req_user_menu_sub_ = r.sub;
      req_user_menu_titles_expanded_ = false;
    } else {
      build(o, COORD, addr, subnet, 0x02, r.target, 0x00, r.mt, 0x20, nullptr, 0,
            r.mt == 0x01 ? "ask configuration" : r.mt == 0x02 ? "ask status" : "ask sensor data");
    }
    queue_reply(o);
    req_pending_ = true; req_overheard_ = false; req_mt_ = r.mt; req_target_ = r.target; cur_req_ = r;
    req_sent_us_ = INT64_MAX; ++st.requests_sent;  // timer starts when sent
  }

  // A request went unanswered (timeout, NAK or never ACKed). After a few in a
  // row, stop asking for a while instead of repeating it at full rate.
  void request_failed(int64_t now) {
    req_pending_ = false;
    // A menu the unit may not have, or a furnace MDI read this coordinator may not
    // answer for a diagnostic device: move on. It neither counts towards a pause nor
    // clears the count of thermostat reads that went unanswered.
    if (req_mt_ == 0x41 || req_target_ != STAT_TYPE) return;
    if (++req_failures_ < cfg.max_request_failures) return;
    req_failures_ = 0; ++st.request_pauses;
    paused_until_us_ = now + cfg.backoff_us;
    sched_.clear();
    prime_due_ = true;   // read everything again once the pause is over
    ev('W', "%d requests in a row unanswered: pausing requests for %d min", cfg.max_request_failures,
       int(cfg.backoff_us / (60000 * MS)));
  }

  // A discovery reply got us no (usable) address. A coordinator that will not
  // take a diagnostic device is not asked again and again: stop answering its
  // discovery broadcasts for a while.
  void join_failed(int64_t now) {
    if (++join_failures_ < cfg.max_join_failures) return;
    join_failures_ = 0; ++st.join_pauses;
    join_paused_until_us_ = now + cfg.backoff_us;
    ev('W', "%d discovery replies in a row got no address: not answering discovery for %d min "
            "(\"rejoin\" retries now)", cfg.max_join_failures, int(cfg.backoff_us / (60000 * MS)));
  }

  void ev(char lvl, const char *fmt, ...) {
    if (!event_fn) return;
    char b[160]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    event_fn(lvl, b);
  }
  bool queue_setting(uint8_t command, uint8_t value) {
    if (!controls_enabled.load()) {
      ev('W', "thermostat setting %02X rejected: control switch is OFF", command);
      return false;
    }
    if (!enabled.load() || !control_joined_.load()) {
      ev('W', "thermostat setting %02X rejected: bus node is not joined", command);
      return false;
    }
    const uint8_t temp_scale = cn::monitor().stat_temp_scale_id.load();
    if ((command == CTL_HEAT_SETPOINT || command == CTL_COOL_SETPOINT) &&
        temp_scale == cn::TEMP_SCALE_CELSIUS) {
      ev('W', "thermostat setting %02X rejected: thermostat reports Celsius", command);
      return false;
    }
    if ((command == CTL_HEAT_SETPOINT || command == CTL_COOL_SETPOINT) &&
        temp_scale == cn::TEMP_SCALE_UNKNOWN) {
      ev('W', "thermostat setting %02X using Fahrenheit assumption: display scale is unknown", command);
    }
    if (!thermostat_setting_value_allowed(command, value)) {
      ev('W', "thermostat setting %02X rejected: value %u is outside the allow-list", command, value);
      return false;
    }
    // A permanent hold sets the setpoint of the mode the thermostat is in, so it gets that
    // mode's limits. Off: the thermostat would ACK and ignore it (CmdRef §6.9); unknown: no
    // way to pick the limits. Both are refused.
    if (command == CTL_PERMANENT_HOLD) {
      const uint8_t mode = cn::monitor().stat_system_mode;
      const bool heat = mode == 3 || mode == 4 || mode == 5;   // heat, auto-heat, backup heat
      const bool cool = mode == 1 || mode == 2;                // cool, auto-cool
      if (!heat && !cool) {
        ev('W', "thermostat setting 06 rejected: system mode is %s; a hold needs heat, cool or auto",
           mode == 0 ? "off" : "not known yet (no thermostat status)");
        return false;
      }
      if (heat ? (value < HEAT_MIN_F || value > HEAT_MAX_F) : (value < COOL_MIN_F || value > COOL_MAX_F)) {
        ev('W', "thermostat setting 06 rejected: %u is outside the %s limits", value, heat ? "heat" : "cool");
        return false;
      }
    }
    uint8_t bit;
    std::atomic<uint8_t> *slot;
    switch (command) {
      case CTL_HEAT_SETPOINT: bit = PENDING_HEAT; slot = &pending_heat_; break;
      case CTL_COOL_SETPOINT: bit = PENDING_COOL; slot = &pending_cool_; break;
      case CTL_SYSTEM_MODE: bit = PENDING_MODE; slot = &pending_mode_; break;
      case CTL_FAN_MODE: bit = PENDING_FAN; slot = &pending_fan_; break;
      case CTL_PERMANENT_HOLD: bit = PENDING_HOLD; slot = &pending_hold_; break;
      case CTL_HOLD_OVERRIDE: bit = PENDING_RESUME; slot = &pending_resume_; break;
      default: return false;
    }
    // A hold and a resume cancel each other while still queued: the later request wins.
    if (bit == PENDING_HOLD) control_pending_.fetch_and(uint8_t(~PENDING_RESUME));
    if (bit == PENDING_RESUME) control_pending_.fetch_and(uint8_t(~PENDING_HOLD));
    slot->store(value);
    control_pending_.fetch_or(bit);
    return true;
  }
  void queue_pending_setting() {
    if (!controls_enabled.load() || !control_joined_.load() || !enabled.load() ||
        req_pending_ || !outbox_.empty())
      return;
    const uint8_t pending = control_pending_.exchange(0);
    if (!pending) return;
    uint8_t bit, command, value;
    if (pending & PENDING_MODE) {
      bit = PENDING_MODE; command = CTL_SYSTEM_MODE; value = pending_mode_.load();
    } else if (pending & PENDING_HEAT) {
      bit = PENDING_HEAT; command = CTL_HEAT_SETPOINT; value = pending_heat_.load();
    } else if (pending & PENDING_COOL) {
      bit = PENDING_COOL; command = CTL_COOL_SETPOINT; value = pending_cool_.load();
    } else if (pending & PENDING_HOLD) {
      bit = PENDING_HOLD; command = CTL_PERMANENT_HOLD; value = pending_hold_.load();
    } else if (pending & PENDING_RESUME) {
      bit = PENDING_RESUME; command = CTL_HOLD_OVERRIDE; value = pending_resume_.load();
    } else {
      bit = PENDING_FAN; command = CTL_FAN_MODE; value = pending_fan_.load();
    }
    const uint8_t remaining = uint8_t(pending & uint8_t(~bit));
    if (remaining) control_pending_.fetch_or(remaining);
    Out o;
    build_setting(o, addr, subnet, command, value);
    queue_reply(o);
    sent_cmd_ = command; sent_value_ = value;
    ev('I', "queued thermostat setting %02X value %u (via coordinator: payload %s)", command, value,
       hex(o.d + 10, o.d[9]).c_str());
  }
  // The coordinator took our setting for routing: from now on, check its effect.
  void start_verify(int64_t end) {
    verify_cmd_.store(sent_cmd_); verify_value_.store(sent_value_);
    verify_status_after_us_.store(INT64_MAX);   // set when the status read actually goes out
    verify_read_at_ = end + cfg.verify_read_after_us;
    verify_since_us_.store(end);
  }
  // 83 relayed from the thermostat. CmdRef §5.3: either an echo of our payload,
  // the command code alone, or the confirmation code AC 06. Anything else is logged.
  void on_setting_reply(const uint8_t *p, uint8_t n, int64_t end) {
    ++st.control_replies;
    const bool echo = n >= 2 && p[0] == sent_cmd_ && p[1] == 0x00;
    const bool confirm = n == 2 && p[0] == 0xAC && p[1] == 0x06;
    if (!echo && !confirm)
      ev('W', "thermostat answered setting %02X with %s (not an echo or AC 06: probably refused)", sent_cmd_,
         hex(p, n).c_str());
    else if (echo && n >= 3 && p[2] != sent_value_)
      ev('W', "thermostat echoed setting %02X with value %u, not %u", sent_cmd_, p[2], sent_value_);
    // Read status back now. Not for the fan: its result shows in the thermostat's next fan
    // demand to the furnace, which can come a few seconds later, so keep the normal delay.
    if (verify_since_us_.load() && verify_read_at_ && sent_cmd_ != CTL_FAN_MODE) verify_read_at_ = end;
  }
  void handle_data_ack(uint8_t mt, const uint8_t *p, uint8_t n, int64_t end) {
    if (!awaiting_ack_ || mt != awaiting_mt_) return;
    awaiting_ack_ = false;
    tries_ = 0;
    if (n >= 1 && p[0] != 0x06) {
      ++st.naks;
      ev('W', "peer answered our %02X with %02X (not ACK)", mt, p[0]);
      if (!outbox_.empty() && is_request(outbox_.front())) {
        ++st.request_naks;
        request_failed(end);
      }
    } else {
      ++st.responses_acked;
      if (mt == 0x03 && !outbox_.empty() && outbox_.front().d[7] == 0x03) start_verify(end);
    }
    if (!outbox_.empty()) outbox_.pop_front();
  }
  static std::string hex(const uint8_t *d, size_t n) {
    char b[64]; cn::to_hex(d, n, b, sizeof(b)); return b;
  }
  uint32_t rnd() { return rand_fn ? rand_fn() : 0x12345678u; }
  void new_session() {
    session[0] = NODE_TYPE;  // first session byte = node type (every device on the bus does this)
    bool any = false;
    for (int i = 1; i < 8; ++i) { session[i] = uint8_t(rnd() >> 8); any |= session[i] != 0; }
    if (!any) session[7] = 1;
  }
  void schedule(const Out &o, int64_t frame_end) {
    if (tx_pending_) ev('W', "replaced unsent %s with %s", tx_.why, o.why);
    tx_ = o; tx_pending_ = true; tx_ref_us_ = frame_end; tx_due_ = frame_end + cfg.reply_delay_us;
  }
  void schedule_ack(uint8_t b3, uint8_t b4, uint8_t b5, uint8_t mt, int64_t end, const char *why) {
    uint8_t q[17] = {0x06, 0x00, 0x00};
    memcpy(q + 3, mac + 2, 6); memcpy(q + 9, session, 8);
    Out o; build(o, COORD, addr, subnet, b3, b4, b5, mt, 0xA0, q, 17, why);
    schedule(o, end);
  }
  void queue_reply(const Out &r) {
    for (const Out &q : outbox_)
      if (q.len == r.len && memcmp(q.d, r.d, r.len) == 0) { ++st.duplicate_requests; return; }
    if (outbox_.size() >= 6) { ++st.dropped_responses; ev('W', "reply queue full, dropped %s", r.why); return; }
    outbox_.push_back(r);
  }
  void remember_coord(const uint8_t *id) {
    if (have_coord && memcmp(id, coord_id, 14) != 0)
      ev('W', "coordinator ID changed to %s (it restarted?)", hex(id, 14).c_str());
    memcpy(coord_id, id, 14); have_coord = true;
  }
  void on_discovery(uint8_t filter, int64_t end) {
    ++st.discoveries;
    if (filter != last_filter) {
      last_filter = filter;
      ev('I', "coordinator discovery broadcast, node-type filter %02X%s", filter,
         filter == 0x00 || filter == NODE_TYPE ? "" : " (not for us)");
    }
    // 00 = any new node. A filter for another type (e.g. 01 while the coordinator
    // has no thermostat) is not ours to answer, joined or not.
    if (filter != 0x00 && filter != NODE_TYPE) return;
    if (state == State::ADDRESSED) {
      if (filter != NODE_TYPE) return;   // routine search for new nodes: we already have an address
      drop(end, "coordinator is searching for our node type (it restarted or dropped us)");
    }
    if (join_paused_until_us_ > end) return;
    if (state == State::WAIT_SET_ADDRESS) state = State::UNADDRESSED;
    const int64_t span = cfg.slot_max_us - cfg.slot_min_us;
    slot_due_ = end + cfg.slot_min_us + int64_t(rnd() % uint32_t(span / MS)) * MS;
    slot_armed_ = true; slot_traffic_ = false;
  }
  void on_set_address(const uint8_t *p, uint8_t n, int64_t end) {
    if (n < 19 || state != State::WAIT_SET_ADDRESS) return;
    if (memcmp(p + 2, mac, 8) != 0) return;  // for someone else
    if (memcmp(p + 10, session, 8) != 0) { ev('W', "Set Address with our MAC but an old session; ignored"); return; }
    if (p[18] != 0x01) { ev('W', "Set Address without write-enable; ignored"); return; }
    if (p[0] == 0x00 || p[1] == 0x00) { drop(end, "coordinator assigned address 0"); return; }
    if (p[0] == 0x01) {
      // Address 01 is the thermostat's on every system we have seen. Never take it.
      drop(end, "coordinator offered the thermostat's address 01; refused");
      join_failed(end);
      return;
    }
    Out o; build(o, COORD, 0x00, 0x00, 0, 0, 0, 0xFA, 0x20, p, n, "set address ack");
    schedule(o, end);
    join_addr_ = p[0]; join_subnet_ = p[1];
  }
  void finish_join(int64_t now) {
    addr = join_addr_; subnet = join_subnet_;
    new_session();  // the thermostat starts a new session once addressed; do the same
    state = State::ADDRESSED; control_joined_.store(true);
    control_pending_.store(0);
    joined_us = now; st.last_poll_us = now; ++st.joins;
    req_failures_ = 0; paused_until_us_ = 0; join_failures_ = 0; join_paused_until_us_ = 0;
    sched_.clear(); prime_due_ = true;   // first scheduled reads: first_request_us from now
    ev('I', "JOINED as address %02X subnet %02X, session %s", addr, subnet, hex(session, 8).c_str());
  }
};

// ====================================================================== ESP32 glue
#ifndef CN_NATIVE_TEST
// Bus pins: set by the comfortnet_diag: yaml block (tx_pin / rx_pin).
#ifndef CTD_TX_GPIO
#define CTD_TX_GPIO 17
#endif
#ifndef CTD_RX_GPIO
#define CTD_RX_GPIO 16
#endif
constexpr int TX_GPIO = CTD_TX_GPIO;
constexpr int RX_GPIO = CTD_RX_GPIO;
constexpr uart_port_t PORT = cn::PORT;

struct Msg { char level; char text[159]; };

inline Node &node() { static Node n; return n; }
inline QueueHandle_t &events() { static QueueHandle_t q = nullptr; return q; }
inline bool &started() { static bool s = false; return s; }

inline void push_event(char level, const char *text) {
  Msg m; m.level = level; strncpy(m.text, text, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = 0;
  if (events()) xQueueSend(events(), &m, 0);
}
inline uint32_t esp_rand() { return esp_random(); }

inline void push_monitor(const uint8_t *d, size_t n, int64_t last_us) {
  Frame f; f.len = uint16_t(n); memcpy(f.d, d, n); f.last_us = last_us;
  // Stamp the node's address and outstanding request now, on the bus task: by the
  // time the main loop decodes this frame the node may have sent its next request,
  // and a menu reply would then decode as node type 00 and fill no entities.
  const Node &nd = node();
  f.self_ctx = true;
  f.self_addr = nd.state == State::ADDRESSED ? nd.addr : 0;
  f.self_req_type = nd.last_request_target();
  f.self_req_mt = nd.last_request_mt();
  if (xQueueSend(cn::queue(), &f, 0) != pdTRUE) cn::queue_overflow() = cn::queue_overflow() + 1;
}

inline void node_task(void *) {
  uint8_t buf[129];
  Node &nd = node();
  cn::Decoder &dec = cn::decoder();
  const int64_t tick_us = int64_t(portTICK_PERIOD_MS) * 1000;
  for (;;) {
    int64_t now = esp_timer_get_time();
    int64_t wait_us = 20 * MS;
    const int64_t dl = nd.next_deadline();
    if (dl != INT64_MAX) wait_us = dl - now;
    if (wait_us > 20 * MS) wait_us = 20 * MS;
    int n = 0;
    if (wait_us >= tick_us + 1000) {
      n = uart_read_bytes(PORT, buf, 1, pdMS_TO_TICKS((wait_us - 1000) / 1000));
    } else if (wait_us > 0) {
      // Closer than one RTOS tick: wait precisely, but keep checking for bytes.
      const int64_t until = now + wait_us;
      while (esp_timer_get_time() < until) {
        size_t avail = 0; uart_get_buffered_data_len(PORT, &avail);
        if (avail) { n = uart_read_bytes(PORT, buf, 1, 0); break; }
        esp_rom_delay_us(200);
      }
    }
    now = esp_timer_get_time();
    if (n > 0) {
      size_t more = 0; uart_get_buffered_data_len(PORT, &more);
      if (more > sizeof(buf) - 1) more = sizeof(buf) - 1;
      if (more) { int m = uart_read_bytes(PORT, buf + 1, more, 0); if (m > 0) n += m; }
      for (int i = 0; i < n; ++i) {
        const int64_t ts = now - int64_t(n - 1 - i) * BYTE_US;
        nd.on_byte(ts);
        dec.feed(buf[i], ts, [&](const Frame &f) {
          if (!nd.on_frame(f, ts)) push_monitor(f.d, f.len, f.last_us);
        });
      }
    } else if (dec.pending() && now - dec.last_ts() > cn::PARTIAL_RESET_US) {
      dec.reset_partial();
    }
    nd.tick(now);
    // Lets the monitor decode replies addressed to us as the node type we asked about.
    cn::monitor().self_addr = nd.state == State::ADDRESSED ? nd.addr : 0;
    cn::monitor().self_req_type = nd.last_request_target();
    cn::monitor().self_req_mt = nd.last_request_mt();
    Out o;
    size_t inflight = 0; uart_get_buffered_data_len(PORT, &inflight);
    const bool busy = inflight > 0 || (dec.pending() > 0 && now - dec.last_ts() < 20 * MS);
    if (nd.take_tx(now, busy, o)) {
      const int64_t start = esp_timer_get_time();
      uart_write_bytes(PORT, o.d, o.len);
      nd.tx_started(o, start);
      push_monitor(o.d, o.len, start + int64_t(o.len) * BYTE_US);
    }
  }
}

inline void set_mac_from_string(const std::string &s) {
  Node &nd = node();
  if (s == "auto" || s.empty()) {
    uint8_t m[6] = {};
    esp_read_mac(m, ESP_MAC_WIFI_STA);
    nd.mac[0] = 0; nd.mac[1] = 0; memcpy(nd.mac + 2, m, 6);
    return;
  }
  int k = 0;
  for (size_t i = 0; i + 1 < s.size() && k < 8;) {
    if (!isxdigit((unsigned char)s[i])) { ++i; continue; }
    nd.mac[k++] = uint8_t(strtoul(s.substr(i, 2).c_str(), nullptr, 16));
    i += 2;
  }
}

// Call from on_boot (early, so the TX line is parked at idle as soon as possible).
// mac: "auto" (00 00 + this ESP32's MAC) or 16 hex digits. Do NOT also call cn::start().
inline void start(const std::string &mac) {
  if (started()) return;
  if (cn::started()) {
    ESP_LOGE(TAG, "cn::start() already owns the UART; use either the sniffer or the diagnostic node, not both");
    return;
  }
  set_mac_from_string(mac);
  // Idle level (high) on the transceiver's DI before the UART takes the pin over,
  // so an auto-direction RS-485 module never sees a low and keys its driver.
  gpio_set_level((gpio_num_t)TX_GPIO, 1);
  gpio_set_direction((gpio_num_t)TX_GPIO, GPIO_MODE_OUTPUT);
  uart_config_t c;
  memset(&c, 0, sizeof(c));
  c.baud_rate = 9600;
  c.data_bits = UART_DATA_8_BITS;
  c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1;
  c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  c.source_clk = UART_SCLK_DEFAULT;
  esp_err_t e1 = uart_param_config(PORT, &c);
  esp_err_t e2 = uart_set_pin(PORT, TX_GPIO, RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  esp_err_t e3 = uart_driver_install(PORT, 4096, 1024, 0, nullptr, 0);
  uart_set_rx_full_threshold(PORT, 1);
  uart_set_rx_timeout(PORT, 2);
  cn::queue() = xQueueCreate(48, sizeof(Frame));
  events() = xQueueCreate(24, sizeof(Msg));
  if (e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK || !cn::queue() || !events()) {
    ESP_LOGE(TAG, "UART start failed (param=%d pin=%d install=%d)", e1, e2, e3);
    return;
  }
  Node &nd = node();
  nd.event_fn = push_event;
  nd.rand_fn = esp_rand;
  nd.begin(esp_timer_get_time());
  xTaskCreatePinnedToCore(node_task, "cn_diag", 6144, nullptr, 12, nullptr, 1);
  started() = true;
  cn::started() = true;  // lets cn::service() drain the shared monitor queue
  ESP_LOGI(TAG, "ComfortNet diagnostic node (type %02X) on UART2 TX=GPIO%d RX=GPIO%d. Silent until switched on; "
                "thermostat setting writes require their separate switch.", NODE_TYPE, TX_GPIO, RX_GPIO);
}

// Call from an interval (20 ms). Logs node events and runs the frame monitor.
inline void service(const std::string &wall, bool log_all) {
  if (!started()) return;
  Msg m;
  int budget = 12;
  while (budget-- > 0 && xQueueReceive(events(), &m, 0) == pdTRUE) {
    if (m.level == 'E') ESP_LOGE(TAG, "[%s] %s", wall.c_str(), m.text);
    else if (m.level == 'W') ESP_LOGW(TAG, "[%s] %s", wall.c_str(), m.text);
    else if (m.level == 'I') ESP_LOGI(TAG, "[%s] %s", wall.c_str(), m.text);
    else ESP_LOGD(TAG, "[%s] %s", wall.c_str(), m.text);
  }
  cn::service(wall, log_all);
  node().check_setting_result();   // after the monitor has decoded any new status
}

inline bool joined() { return node().state == State::ADDRESSED; }

// "off" / "waiting for discovery" / "joined as 03" ...
inline std::string status() {
  const Node &n = node();
  char b[64];
  if (!started()) return "not started";
  if (!n.enabled.load()) return "off (listening only)";
  if (n.state == State::ADDRESSED) {
    const bool paused = n.requests_enabled.load() && n.requests_paused(esp_timer_get_time());
    snprintf(b, sizeof(b), "joined as %02X%s", n.addr, paused ? " (requests paused)" : "");
    return b;
  }
  if (n.state == State::WAIT_SET_ADDRESS) return "waiting for address";
  if (n.join_paused(esp_timer_get_time())) return "join paused (coordinator gave no address)";
  if (n.last_filter < 0) return "waiting for discovery";
  if (n.last_filter != 0x00 && n.last_filter != NODE_TYPE) {
    snprintf(b, sizeof(b), "waiting (discovery filter %02X is not for us)", n.last_filter);
    return b;
  }
  return "answering discovery";
}

inline void summary() {
  const Stats &s = node().st;
  ESP_LOGI(TAG,
           "NODE %s polls=%lu replies=%lu acks=%lu data_rx=%lu sent=%lu acked=%lu resends=%lu dropped=%lu "
           "joins=%lu join_pauses=%lu drops=%lu echoes=%lu busy=%lu blocked=%lu late=%lu unhandled=%lu naks=%lu | "
           "controls sent=%lu replies=%lu confirmed=%lu mismatched=%lu unverified=%lu | requests "
           "answered=%lu/%lu timeouts=%lu refused=%lu unrelayed=%lu pauses=%lu | reply min=%lu avg=%lu max=%lu ms",
           status().c_str(), (unsigned long)s.polls, (unsigned long)s.poll_replies, (unsigned long)s.acks_sent,
           (unsigned long)s.data_rx, (unsigned long)s.responses_sent, (unsigned long)s.responses_acked,
           (unsigned long)s.resends, (unsigned long)s.dropped_responses, (unsigned long)s.joins, (unsigned long)s.join_pauses,
           (unsigned long)s.drops, (unsigned long)s.echoes, (unsigned long)s.busy_skips, (unsigned long)s.blocked,
           (unsigned long)s.late_tx, (unsigned long)s.unhandled, (unsigned long)s.naks,
           (unsigned long)s.controls_sent, (unsigned long)s.control_replies,
           (unsigned long)s.controls_confirmed.load(), (unsigned long)s.controls_mismatched.load(),
           (unsigned long)s.controls_unverified,
           (unsigned long)s.request_replies, (unsigned long)s.requests_sent, (unsigned long)s.request_timeouts,
           (unsigned long)s.request_naks, (unsigned long)s.request_unrelayed, (unsigned long)s.request_pauses,
           (unsigned long)(s.reply.n ? s.reply.min_us / 1000 : 0), (unsigned long)(s.reply.avg_us() / 1000),
           (unsigned long)(s.reply.max_us / 1000));
}

// ---- API for the YAML (called from the main loop)
inline void set_enabled(bool on) { node().enabled.store(on); }
inline void set_requests_enabled(bool on) { node().requests_enabled.store(on); }
inline void set_controls_enabled(bool on) { node().set_controls_enabled(on); }
inline bool set_heat_setpoint_f(float value) {
  if (!std::isfinite(value) || value < HEAT_MIN_F || value > HEAT_MAX_F ||
      std::fabs(value - std::round(value)) > 0.01f) {
    ESP_LOGW(TAG, "heat setpoint rejected: expected a whole Fahrenheit degree from %u to %u", HEAT_MIN_F, HEAT_MAX_F);
    return false;
  }
  return node().set_heat_setpoint(uint8_t(std::lround(value)));
}
inline bool set_cool_setpoint_f(float value) {
  if (!std::isfinite(value) || value < COOL_MIN_F || value > COOL_MAX_F ||
      std::fabs(value - std::round(value)) > 0.01f) {
    ESP_LOGW(TAG, "cool setpoint rejected: expected a whole Fahrenheit degree from %u to %u", COOL_MIN_F, COOL_MAX_F);
    return false;
  }
  return node().set_cool_setpoint(uint8_t(std::lround(value)));
}
// Permanent setpoint + hold for the thermostat's current mode (heat or cool limits apply).
inline bool set_permanent_hold_f(float value) {
  if (!std::isfinite(value) || value < 0 || value > 255 || std::fabs(value - std::round(value)) > 0.01f) {
    ESP_LOGW(TAG, "permanent hold rejected: expected a whole Fahrenheit degree");
    return false;
  }
  return node().set_permanent_hold(uint8_t(std::lround(value)));
}
inline bool set_system_mode(uint8_t value) { return node().set_system_mode(value); }
// CmdRef 08 with 00: cancel a hold, so the thermostat follows its schedule again.
inline bool resume_schedule() { return node().resume_schedule(); }
inline bool set_fan_mode(uint8_t value) { return node().set_fan_mode(value); }
inline bool request_user_menus() { return node().request_user_menus(); }
inline bool request_user_menu(uint8_t target_type, uint8_t main_menu, uint8_t sub_menu = 0) {
  return node().request_user_menu(target_type, main_menu, sub_menu);
}
inline void set_poll_interval_s(float s) {
  if (std::isnan(s)) return;
  node().request_every_s.store(s < 15 ? 15u : s > 3600 ? 3600u : uint32_t(s));
}
inline void rejoin() { node().rejoin_request.store(true); }
inline float address() { return joined() ? float(node().addr) : NAN; }
inline float seconds_since_poll() {
  const int64_t t = node().st.last_poll_us;
  return (joined() && t) ? (esp_timer_get_time() - t) / 1e6f : NAN;
}
// Seconds since the thermostat last answered one of our status requests.
inline float seconds_since_reply() {
  const int64_t t = node().st.last_reply_us;
  return t ? (esp_timer_get_time() - t) / 1e6f : NAN;
}
inline float reply_time_ms() { return node().st.reply.n ? node().st.reply.avg_us() / 1000.0f : NAN; }
inline float requests_answered() { return float(node().st.request_replies + node().st.request_unrelayed); }
inline float requests_failed() { return float(node().st.request_timeouts + node().st.request_naks); }
inline float polls_answered() { return float(node().st.poll_replies); }
inline std::string mac_string() { char b[32]; cn::to_hex(node().mac, 8, b, sizeof(b)); return b; }
#endif

}  // namespace ctd
