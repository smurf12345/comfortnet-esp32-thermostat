// Host test for the diagnostic bus node (components/comfortnet_diag): plays the
// coordinator against ctd::Node with frames taken from a live Amana furnace bus
// and checks the join, poll, request and safety behaviour. No ESP32 needed.
bool g_show_frames = false;
#include "../components/comfortnet_diag/comfortnet_diag.h"

#include <cstdlib>
#include <vector>

// Always on (assert() disappears under NDEBUG, and some checks have side effects).
#define CHECK(c) do { if (!(c)) { printf("FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

using ctd::Node;
using ctd::Out;
using ctd::State;
using cn::Frame;

static const int64_t MS = 1000;
static const uint8_t COORD_ID[14] = {0x09, 0x10, 0x0C, 0x03, 0x3F, 0x57, 0x02, 0x96, 0xD7, 0x26, 0x2A, 0xD2, 0xC5, 0xF1};

static Frame mk(uint8_t dst, uint8_t src, uint8_t sub, uint8_t b3, uint8_t b4, uint8_t b5, uint8_t nt, uint8_t mt,
                uint8_t cls, const std::vector<uint8_t> &p, int64_t end) {
  Frame f;
  uint8_t *d = f.d;
  d[0] = dst; d[1] = src; d[2] = sub; d[3] = b3; d[4] = b4; d[5] = b5; d[6] = nt; d[7] = mt; d[8] = cls;
  d[9] = uint8_t(p.size());
  for (size_t i = 0; i < p.size(); ++i) d[10 + i] = p[i];
  const size_t n = 10 + p.size();
  unsigned a = 0xAA, b = 0;
  for (size_t i = 0; i < n; ++i) { a = (a + d[i]) % 255u; b = (b + a) % 255u; }
  const unsigned a1 = (255u - b) % 255u;
  const unsigned x = (a1 + 255u - a) % 255u, y = (255u - a1) % 255u;
  d[n] = uint8_t(x ? x : 255); d[n + 1] = uint8_t(y ? y : 255);
  f.len = uint16_t(n + 2); f.last_us = end;
  CHECK(cn::checksum_ok(f.d, f.len));
  return f;
}

struct Sent { Out o; int64_t at; };

struct Bus {
  Node nd;
  int64_t now = 1000 * MS;
  std::vector<Sent> sent;
  cn::Decoder dec;
  uint8_t last_discovery_session[8] = {};

  Bus() {
    static const uint8_t mac[8] = {0x00, 0x00, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
    memcpy(nd.mac, mac, 8);
    nd.event_fn = [](char lvl, const char *m) { printf("    [%c] %s\n", lvl, m); };
    static uint32_t seed = 0x1234567;
    nd.rand_fn = []() { seed = seed * 1664525u + 1013904223u; return seed; };
    nd.begin(now);
  }
  // Advance time in 1 ms steps, collecting whatever the node transmits.
  void run(int64_t ms) {
    for (int64_t i = 0; i < ms; ++i) {
      now += MS;
      nd.tick(now);
      Out o;
      if (nd.take_tx(now, false, o)) {
        nd.tx_started(o, now);
        // Everything that leaves must be on the allow-list and accepted by the
        // bus decoder. Settings require the explicit test gate.
        CHECK(ctd::allowed_out(o, nd.controls_enabled.load()));
        CHECK(cn::checksum_ok(o.d, o.len));
        CHECK(o.d[6] == ctd::NODE_TYPE);
        if (o.d[7] == 0x03) CHECK(nd.controls_enabled.load());
        int frames = 0;
        for (uint16_t k = 0; k < o.len; ++k) dec.feed(o.d[k], now + k * 1042, [&](const Frame &) { ++frames; });
        CHECK(frames == 1);
        sent.push_back({o, now});
      }
    }
  }
  void rx(const Frame &f0) {
    Frame f = f0; f.last_us = now;
    nd.on_byte(now);
    nd.on_frame(f, now);
  }
  void discovery(uint8_t filter) { rx(mk(0x00, 0xFF, 0x00, 0, 0, 0, 0xA5, 0x79, 0x20, {filter}, now)); }
  void poll(uint8_t addr) {
    std::vector<uint8_t> p = {0x00, 0x00, 0x00};
    p.insert(p.end(), COORD_ID, COORD_ID + 14);
    rx(mk(addr, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x00, 0xA0, p, now));
  }
  void coord_ack(uint8_t addr, uint8_t b3, uint8_t b4, uint8_t b5, uint8_t mt, uint8_t code = 0x06) {
    std::vector<uint8_t> p = {code, 0x00, 0x00};
    p.insert(p.end(), COORD_ID, COORD_ID + 14);
    rx(mk(addr, 0xFF, 0x02, b3, b4, b5, 0xA5, mt, 0xA0, p, now));
  }
  size_t count(uint8_t mt, uint8_t cls) const {
    size_t n = 0;
    for (const Sent &s : sent) n += s.o.d[7] == mt && s.o.d[8] == cls;
    return n;
  }
  const Out &last() const { CHECK(!sent.empty()); return sent.back().o; }

  // Discovery -> F9 -> Set Address -> FA. Returns the address we ended up with.
  uint8_t join(uint8_t offer_addr) {
    const size_t before = sent.size();
    discovery(0x00);
    const int64_t t0 = now;
    run(1300);
    CHECK(sent.size() == before + 1);
    const Sent &s = sent.back();
    CHECK(s.o.d[7] == 0xF9 && s.o.d[8] == 0x20 && s.o.d[0] == 0xFF && s.o.d[1] == 0x00 && s.o.d[9] == 18);
    CHECK(s.at - t0 >= 150 * MS && s.at - t0 <= 1201 * MS);   // inside the slot window
    CHECK(s.o.d[10] == ctd::NODE_TYPE && memcmp(s.o.d + 12, nd.mac, 8) == 0 && s.o.d[20] == ctd::NODE_TYPE);
    memcpy(last_discovery_session, s.o.d + 20, sizeof(last_discovery_session));
    std::vector<uint8_t> p = {offer_addr, 0x02};
    p.insert(p.end(), s.o.d + 12, s.o.d + 28);   // MAC + session, echoed by the coordinator
    p.push_back(0x01);
    rx(mk(0x00, 0xFF, 0x00, 0, 0, 0, 0xA5, 0x7A, 0x20, p, now));
    run(200);
    return nd.state == State::ADDRESSED ? nd.addr : 0;
  }
};

static void test_allow_list() {
  int allowed = 0;
  for (int mt = 0; mt < 256; ++mt) {
    Out o; ctd::build(o, 0xFF, 3, 2, 0, 0, 0, uint8_t(mt), 0x20, nullptr, 0, "t");
    CHECK(cn::checksum_ok(o.d, o.len));
    const bool a = ctd::allowed_out(o);
    const bool expect = mt == 0xF9 || mt == 0xFA || mt == 0xFB || mt == 0x94 || mt == 0x85 || mt == 0xFD ||
                        mt == 0x01 || mt == 0x02 || mt == 0x07;
    CHECK(a == expect);
    allowed += a;
  }
  CHECK(allowed == 9);
  // Equipment-demand commands and setting commands are refused unless the exact
  // thermostat-setting allow-list and the separate write gate both match.
  static const uint8_t cmds[5][3] = {{0x64, 0x01, 0x64}, {0x65, 0x01, 0x65}, {0x66, 0x01, 0x66}, {0x67, 0x01, 0x67},
                                     {0x62, 0x02, 0x05}};
  for (const auto &c : cmds)
    for (int dem = 0; dem <= 0xC8; dem += 0x3C) {
      const uint8_t q[5] = {c[0], 0x00, 0x60, uint8_t(dem), uint8_t(dem)};
      Out o; ctd::build(o, 0xFF, 3, 2, c[1], c[2], 0, 0x03, 0x20, q, c[0] == 0x66 ? 5 : 4, "ctl");
      CHECK(!ctd::allowed_out(o));
    }
  const uint8_t menu_q[6] = {0x01, 0x00, 0x00, 0x00, 0x00, 0xF0};
  Out menu; ctd::build(menu, ctd::COORD, 3, 2, 0x02, 0x05, 0x00, 0x41, 0x20, menu_q, sizeof(menu_q), "menu");
  CHECK(ctd::allowed_out(menu));
  menu.d[12] = 0x0A;
  CHECK(!ctd::allowed_out(menu));   // a sub menu needs a main menu
  menu.d[11] = 0x01;
  CHECK(ctd::allowed_out(menu));
  menu.d[12] = 0x0B;
  CHECK(!ctd::allowed_out(menu));
  menu.d[11] = 0x00;
  menu.d[12] = 0x01;
  CHECK(!ctd::allowed_out(menu));
  // Raw setting frame: any destination, header, node type and payload, re-checksummed.
  const auto raw = [](uint8_t dst, uint8_t src_type, uint8_t b3, uint8_t b4, uint8_t b5,
                      std::vector<uint8_t> p) {
    Out frame;
    ctd::build(frame, dst, 3, 2, b3, b4, b5, 0x03, 0x20, p.data(), uint8_t(p.size()), "setting");
    frame.d[6] = src_type;
    const size_t length = p.size();
    unsigned a = 0xAA, b = 0;
    for (size_t i = 0; i < 10u + length; ++i) { a = (a + frame.d[i]) % 255u; b = (b + a) % 255u; }
    const unsigned a1 = (255u - b) % 255u;
    const unsigned x = (a1 + 255u - a) % 255u, y = (255u - a1) % 255u;
    frame.d[10 + length] = uint8_t(x ? x : 255); frame.d[11 + length] = uint8_t(y ? y : 255);
    return frame;
  };
  // The one accepted shape (CmdRef §6.4, Networking §6.3): to the coordinator, routed by
  // node type to the thermostat, 3-byte payload. 64 F is 01 00 40.
  const auto routed = [&](uint8_t command, uint8_t value) {
    return raw(ctd::COORD, ctd::NODE_TYPE, 0x02, ctd::STAT_TYPE, 0x00, {command, 0x00, value});
  };
  Out built; ctd::build_setting(built, 3, 2, ctd::CTL_HEAT_SETPOINT, 64);
  const uint8_t want[13] = {0xFF, 0x03, 0x02, 0x02, 0x01, 0x00, ctd::NODE_TYPE, 0x03, 0x20, 0x03, 0x01, 0x00, 0x40};
  CHECK(built.len == 15 && memcmp(built.d, want, sizeof(want)) == 0 && cn::checksum_ok(built.d, built.len));
  CHECK(!ctd::allowed_out(built));            // write gate OFF
  CHECK(ctd::allowed_out(built, true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_HEAT_SETPOINT, ctd::HEAT_MIN_F), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_HEAT_SETPOINT, ctd::HEAT_MAX_F), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_HEAT_SETPOINT, ctd::HEAT_MIN_F - 1), true));  // 54: below installer min
  CHECK(!ctd::allowed_out(routed(ctd::CTL_HEAT_SETPOINT, 40), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_HEAT_SETPOINT, 0), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_COOL_SETPOINT, 60), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_COOL_SETPOINT, 59), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_COOL_SETPOINT, 91), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_SYSTEM_MODE, 3), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_SYSTEM_MODE, 4), true));   // backup heat excluded
  // Fan (CmdRef §6.10): Auto is 07 00 00; On must carry the % demand byte, 07 00 01 32.
  const auto routed4 = [&](uint8_t command, uint8_t value, uint8_t extra) {
    return raw(ctd::COORD, ctd::NODE_TYPE, 0x02, ctd::STAT_TYPE, 0x00, {command, 0x00, value, extra});
  };
  Out fan_on; ctd::build_setting(fan_on, 3, 2, ctd::CTL_FAN_MODE, 1);
  CHECK(fan_on.len == 16 && fan_on.d[9] == 4 && fan_on.d[10] == 0x07 && fan_on.d[12] == 1 &&
        fan_on.d[13] == ctd::FAN_ON_DEMAND && cn::checksum_ok(fan_on.d, fan_on.len));
  CHECK(ctd::allowed_out(fan_on, true));
  CHECK(ctd::allowed_out(routed4(ctd::CTL_FAN_MODE, 1, ctd::FAN_ON_DEMAND), true));
  CHECK(!ctd::allowed_out(routed4(ctd::CTL_FAN_MODE, 1, 0xC8), true));   // other demand
  CHECK(!ctd::allowed_out(routed(ctd::CTL_FAN_MODE, 1), true));           // the form it refused
  CHECK(ctd::allowed_out(routed(ctd::CTL_FAN_MODE, 0), true));
  CHECK(!ctd::allowed_out(routed4(ctd::CTL_FAN_MODE, 0, ctd::FAN_ON_DEMAND), true));
  CHECK(!ctd::allowed_out(routed4(ctd::CTL_HEAT_SETPOINT, 64, 0x00), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_FAN_MODE, 2), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_PERMANENT_HOLD, 55), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_PERMANENT_HOLD, 90), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_PERMANENT_HOLD, 54), true));
  CHECK(!ctd::allowed_out(routed(ctd::CTL_PERMANENT_HOLD, 91), true));
  CHECK(ctd::allowed_out(routed(ctd::CTL_HOLD_OVERRIDE, 0), true));    // resume schedule
  CHECK(!ctd::allowed_out(routed(ctd::CTL_HOLD_OVERRIDE, 1), true));   // hold on: use 06
  CHECK(!ctd::allowed_out(routed(0x3D, 0), true));                     // hold release: not offered
  CHECK(!ctd::allowed_out(routed(0x5E, 55), true));                  // not a CmdRef command
  CHECK(!ctd::allowed_out(routed(0x64, 60), true));                  // equipment demand
  // The layout that set 40 F: an extra 00 before the value (4-byte payload).
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x02, 0x01, 0x00, {0x01, 0x00, 0x00, 64}), true));
  // Sent straight to the thermostat (send method 0): subordinates may not do that.
  CHECK(!ctd::allowed_out(raw(ctd::THERMOSTAT_ADDR, ctd::NODE_TYPE, 0, 0, 0, {0x01, 0x00, 64}), true));
  CHECK(!ctd::allowed_out(raw(ctd::THERMOSTAT_ADDR, ctd::NODE_TYPE, 0, 0, 0, {0x01, 0x00, 0x00, 64}), true));
  // Wrong routing: not by node type, not to the thermostat type, or a non-zero parameter 2.
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x00, 0x00, 0x00, {0x01, 0x00, 64}), true));
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x02, 0x02, 0x00, {0x01, 0x00, 64}), true));
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x01, 0x01, 0x00, {0x01, 0x00, 64}), true));
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x02, 0x01, 0x01, {0x01, 0x00, 64}), true));
  // Wrong node type, or a non-zero command-code high byte.
  CHECK(!ctd::allowed_out(raw(ctd::COORD, 0x01, 0x02, 0x01, 0x00, {0x01, 0x00, 64}), true));
  CHECK(!ctd::allowed_out(raw(ctd::COORD, ctd::NODE_TYPE, 0x02, 0x01, 0x00, {0x01, 0x01, 64}), true));
  // "Get" requests must be empty and go to the coordinator.
  const uint8_t q[1] = {0x00};
  Out o; ctd::build(o, 0xFF, 3, 2, 2, 1, 0, 0x02, 0x20, q, 1, "t"); CHECK(!ctd::allowed_out(o));
  ctd::build(o, 0x01, 3, 2, 2, 1, 0, 0x02, 0x20, nullptr, 0, "t"); CHECK(!ctd::allowed_out(o));
  ctd::build(o, 0xFF, 3, 2, 2, 1, 0, 0x02, 0x20, nullptr, 0, "t"); CHECK(ctd::allowed_out(o));
  printf("allow-list ok\n");
}

static void test_captured_frames() {
  // Straight from the live bus: discovery (filter 00), the thermostat's get-status
  // request, and its 0x85 reply. The decoder's checksum rule must accept them.
  static const uint8_t disc[] = {0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xA5, 0x79, 0x20, 0x01, 0x00, 0x3B, 0xD9};
  static const uint8_t req[] = {0xFF, 0x01, 0x02, 0x02, 0x02, 0x00, 0x01, 0x02, 0x20, 0x00, 0x03, 0x28};
  static const uint8_t r85[] = {0xFF, 0x01, 0x02, 0x02, 0x01, 0x00, 0x01, 0x85, 0x20, 0x02, 0xAC, 0x06, 0x33, 0xC0};
  CHECK(cn::checksum_ok(disc, sizeof(disc)) && cn::checksum_ok(req, sizeof(req)) && cn::checksum_ok(r85, sizeof(r85)));
  // Our frame maker reproduces the captured check bytes, so the simulated coordinator is faithful.
  Frame f = mk(0xFF, 0x01, 0x02, 0x02, 0x02, 0x00, 0x01, 0x02, 0x20, {}, 0);
  CHECK(f.len == sizeof(req) && memcmp(f.d, req, sizeof(req)) == 0);
  printf("captured frames ok\n");
}

static void test_silent_when_off() {
  Bus b;   // enabled defaults to OFF
  for (int i = 0; i < 5; ++i) { b.discovery(0x00); b.run(4000); b.poll(0x03); b.run(700); }
  CHECK(b.sent.empty() && b.nd.state == State::UNADDRESSED);
  printf("silent when off ok\n");
}

static void test_join_and_poll() {
  Bus b;
  b.nd.enabled = true;
  // A search for thermostats (filter 01) is not ours to answer.
  b.discovery(0x01); b.run(3000);
  CHECK(b.sent.empty());
  // Refuse the thermostat's address.
  CHECK(b.join(0x01) == 0);
  CHECK(b.count(0xFA, 0x20) == 0);
  b.run(500);
  // Normal join.
  const uint8_t addr = b.join(0x03);
  CHECK(addr == 0x03 && b.nd.subnet == 0x02 && b.count(0xFA, 0x20) == 1);
  CHECK(b.nd.session[0] == ctd::NODE_TYPE);
  CHECK(memcmp(b.last_discovery_session, b.nd.session, sizeof(b.last_discovery_session)) != 0);
  const uint8_t joined_session[8] = {b.nd.session[0], b.nd.session[1], b.nd.session[2], b.nd.session[3],
                                     b.nd.session[4], b.nd.session[5], b.nd.session[6], b.nd.session[7]};

  // Poll -> ACK 105 ms later, with the same payload shape the thermostat uses.
  b.poll(0x03);
  const int64_t t0 = b.now;
  b.run(300);
  const Sent &s = b.sent.back();
  CHECK(s.o.d[0] == 0xFF && s.o.d[1] == 0x03 && s.o.d[2] == 0x02 && s.o.d[7] == 0x00 && s.o.d[8] == 0xA0);
  CHECK(s.o.d[9] == 17 && s.o.d[10] == 0x06 && memcmp(s.o.d + 13, b.nd.mac + 2, 6) == 0 &&
         memcmp(s.o.d + 19, b.nd.session, 8) == 0);
  CHECK(b.nd.st.polls == 1 && b.nd.st.poll_replies == 1);
  CHECK(memcmp(joined_session, b.nd.session, sizeof(joined_session)) == 0);
  CHECK(s.at - t0 >= 105 * MS && s.at - t0 <= 107 * MS);

  // Polls for other addresses and data for the thermostat are none of our business.
  const size_t n0 = b.sent.size();
  b.poll(0x01); b.run(300); b.poll(0x0A); b.run(300);
  b.rx(mk(0x01, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x82, 0x20, std::vector<uint8_t>(24, 0), b.now)); b.run(300);
  CHECK(b.sent.size() == n0);

  // Get Node ID: ACK now, the answer at the next poll, then the coordinator ACKs it.
  b.rx(mk(0x03, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x7B, 0x20, {}, b.now)); b.run(300);
  CHECK(b.last().d[7] == 0x7B && b.last().d[8] == 0xA0);
  b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0xFB && b.last().d[8] == 0x20 && b.last().d[10] == ctd::NODE_TYPE &&
         memcmp(b.last().d + 11, b.nd.mac, 8) == 0 && memcmp(b.last().d + 19, joined_session, 8) == 0);
  b.coord_ack(0x03, 0, 0, 0, 0xFB); b.run(300);
  CHECK(b.nd.outbox_size() == 0);

  // Node list: echoed back.
  b.rx(mk(0x03, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x14, 0x20, {0x02, 0x01, 0x1E, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, b.now));
  b.run(300); b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0x94 && b.last().d[9] == 16 && b.last().d[12] == 0x1E);
  b.coord_ack(0x03, 0, 0, 0, 0x94); b.run(300);

  // Joined: routine discovery (00) and a thermostat search (01) must not make us leave.
  b.discovery(0x00); b.run(2000); b.discovery(0x01); b.run(2000);
  CHECK(b.nd.state == State::ADDRESSED && b.nd.st.drops == 0);

  // Requests are OFF: a minute of polls produces ACKs only.
  const size_t data0 = b.count(0x02, 0x20);
  for (int i = 0; i < 20; ++i) { b.poll(0x03); b.run(3000); }
  CHECK(b.count(0x02, 0x20) == data0 && b.nd.st.requests_sent == 0);

  // Switched off while joined: leaves, and stays silent when polled.
  b.nd.enabled = false; b.run(50);
  const size_t n1 = b.sent.size();
  b.poll(0x03); b.run(500); b.discovery(0x00); b.run(3000);
  CHECK(b.sent.size() == n1 && b.nd.state == State::UNADDRESSED && b.nd.st.drops == 1);
  printf("join and poll ok\n");
}

static Out next_request(Bus &b);

// A thermostat status (0x82) as the monitor sees it: system state at MDI byte 2,
// working setpoint at 6, heat/cool setpoints at 9/10, hold flags at 15, fan mode at 30
// (CmdRef Table 160).
static std::vector<uint8_t> stat_status(uint8_t heat, uint8_t cool, uint8_t state, uint8_t fan,
                                        uint8_t working = 0, uint8_t hold = 0) {
  std::vector<uint8_t> p(33, 0);
  p[1] = 31;
  p[2 + 2] = state; p[2 + 6] = working; p[2 + 9] = heat; p[2 + 10] = cool; p[2 + 15] = hold;
  p[2 + 30] = fan;
  return p;
}

static void test_thermostat_settings() {
  Bus b;
  b.nd.enabled = true;
  CHECK(!b.nd.set_heat_setpoint(68));  // not joined, even before the write gate is enabled
  CHECK(b.join(0x03) == 0x03);
  CHECK(!b.nd.set_heat_setpoint(68));  // the joined node still rejects writes while the gate is OFF
  b.nd.set_controls_enabled(true);
  cn::monitor().stat_temp_scale_id.store(cn::TEMP_SCALE_CELSIUS);
  CHECK(!b.nd.set_heat_setpoint(68));
  cn::monitor().stat_temp_scale_id.store(cn::TEMP_SCALE_FAHRENHEIT);
  CHECK(!b.nd.set_heat_setpoint(ctd::HEAT_MIN_F - 1));   // below the installer minimum
  CHECK(!b.nd.set_heat_setpoint(40));
  CHECK(!b.nd.set_system_mode(4));

  // Thermostat state as its status would report it; each setting updates it.
  uint8_t heat = 68, cool = 75, state = 3, fan = 0, hold = 0;
  bool hold_bit_works = true;   // false: the thermostat takes the setpoint but never reports the hold
  bool fan_via_demand = false;  // true: like the CTK, fan shows only in its manual fan demand (66)
  // reply: what the coordinator relays back as 83 (echo, code only, AC 06), or nothing.
  // applied: whether the thermostat really takes the value.
  const auto send_setting = [&](uint8_t command, uint8_t value, std::vector<uint8_t> reply, bool applied) {
    CHECK(b.nd.outbox_size() == 0);
    bool queued = false;
    if (command == ctd::CTL_HEAT_SETPOINT) queued = b.nd.set_heat_setpoint(value);
    else if (command == ctd::CTL_COOL_SETPOINT) queued = b.nd.set_cool_setpoint(value);
    else if (command == ctd::CTL_SYSTEM_MODE) queued = b.nd.set_system_mode(value);
    else if (command == ctd::CTL_FAN_MODE) queued = b.nd.set_fan_mode(value);
    else if (command == ctd::CTL_PERMANENT_HOLD) queued = b.nd.set_permanent_hold(value);
    else if (command == ctd::CTL_HOLD_OVERRIDE) queued = b.nd.resume_schedule();
    CHECK(queued);
    b.poll(0x03); b.run(300);  // ACK the poll; setting waits in the node's response queue
    b.poll(0x03); b.run(300);  // coordinator polls again; the setting is sent
    const Out out = b.last();
    // To the coordinator, routed by node type 01, payload <cmd> 00 <value> (fan On: + 32).
    const uint8_t plen = ctd::setting_payload_len(command, value);
    const uint8_t expected[14] = {ctd::COORD, 0x03, 0x02, 0x02, ctd::STAT_TYPE, 0x00, ctd::NODE_TYPE,
                                  0x03, 0x20, plen, command, 0x00, value, ctd::FAN_ON_DEMAND};
    CHECK(out.len == 12 + plen && memcmp(out.d, expected, 10u + plen) == 0);
    const uint32_t sent0 = b.nd.st.controls_sent;
    CHECK(sent0 > 0);
    b.run(400); b.coord_ack(0x03, 0x02, ctd::STAT_TYPE, 0x00, 0x03); b.run(300);
    CHECK(b.nd.outbox_size() == 0);
    if (applied) {
      if (command == ctd::CTL_HEAT_SETPOINT) heat = value;
      else if (command == ctd::CTL_COOL_SETPOINT) cool = value;
      else if (command == ctd::CTL_SYSTEM_MODE) state = value == 2 ? 4 : value;  // Auto shows as Auto-Heat
      else if (command == ctd::CTL_PERMANENT_HOLD) {
        if (state == 1 || state == 2) cool = value; else heat = value;
        if (hold_bit_works) hold = 0x01;
      } else if (command == ctd::CTL_HOLD_OVERRIDE) {
        hold = 0;
      } else if (fan_via_demand) {
        // The thermostat tells the furnace: 66 00 <refresh> <manual> <25 % or 0> <rate>.
        cn::monitor().on_frame(mk(0xFF, ctd::THERMOSTAT_ADDR, 0x02, 0x01, 0x66, 0x00, ctd::STAT_TYPE, 0x03,
                                  0x20, {0x66, 0x00, 0xA0, 0x00, uint8_t(value ? 0x32 : 0x00), 0xC8}, b.now));
      } else fan = value;
    }
    // A second setting may be queued now, but must wait until this one is checked.
    CHECK(b.nd.set_fan_mode(1));
    const uint32_t replies0 = b.nd.st.control_replies;
    if (!reply.empty()) {
      b.rx(mk(0x03, ctd::COORD, 0x02, 0x02, ctd::STAT_TYPE, 0x00, ctd::STAT_TYPE, 0x83, 0x20, reply, b.now));
      b.run(300);
      CHECK(b.last().d[7] == 0x83 && b.last().d[8] == 0xA0);   // link ACK to the coordinator
      CHECK(b.nd.st.control_replies == replies0 + 1);
    } else {
      b.run(10500);   // no 83 relayed: the status is read back 10 s after the coordinator's ACK
    }
    // Next poll: the node asks for the thermostat's status.
    const Out q = next_request(b);
    CHECK(q.d[7] == 0x02 && q.d[0] == ctd::COORD && q.d[3] == 0x02 && q.d[4] == ctd::STAT_TYPE);
    CHECK(b.nd.check_setting_result() == 0);    // nothing to compare yet
    CHECK(b.nd.st.controls_sent == sent0);      // the fan setting waited
    b.run(400); b.coord_ack(0x03, 0x02, ctd::STAT_TYPE, 0x00, 0x02); b.run(2000);
    const uint8_t working = (state == 1 || state == 2) ? cool : heat;
    const std::vector<uint8_t> st = stat_status(heat, cool, state, fan, working, hold);
    cn::monitor().on_frame(mk(0xFF, ctd::THERMOSTAT_ADDR, 0x02, 0x02, 0x02, 0x00, ctd::STAT_TYPE, 0x82, 0x20,
                              st, b.now));
    b.rx(mk(0x03, ctd::COORD, 0x02, 0x02, ctd::STAT_TYPE, 0x00, ctd::STAT_TYPE, 0x82, 0x20, st, b.now));
    b.run(300);
    const int result = b.nd.check_setting_result();
    CHECK(result == (applied && hold_bit_works ? 1 : -1));
    CHECK(b.nd.check_setting_result() == 0);    // reported once
    // The queued fan setting goes out at the next poll, then is dropped for the next case.
    b.poll(0x03); b.run(300); b.poll(0x03); b.run(300);
    CHECK(b.last().d[7] == 0x03 && b.last().d[10] == ctd::CTL_FAN_MODE && b.last().d[12] == 1 &&
          b.last().d[9] == 4 && b.last().d[13] == ctd::FAN_ON_DEMAND);
    b.run(400); b.coord_ack(0x03, 0x02, ctd::STAT_TYPE, 0x00, 0x03); b.run(300);
    if (!fan_via_demand) fan = 1;
    b.nd.set_controls_enabled(false); b.nd.set_controls_enabled(true);
    for (int i = 0; i < 31; ++i) { b.poll(0x03); b.run(2000); }   // its check times out (60 s)
    CHECK(b.nd.outbox_size() == 0 && b.nd.state == State::ADDRESSED);
  };
  cn::monitor().stat_temp_scale_id.store(cn::TEMP_SCALE_UNKNOWN);
  send_setting(ctd::CTL_HEAT_SETPOINT, 64, {0x01, 0x00, 64}, true);          // echo
  cn::monitor().stat_temp_scale_id.store(cn::TEMP_SCALE_FAHRENHEIT);
  send_setting(ctd::CTL_COOL_SETPOINT, 73, {0x02, 0x00}, true);              // command code only
  send_setting(ctd::CTL_SYSTEM_MODE, 2, {0xAC, 0x06}, true);                 // confirmation code
  send_setting(ctd::CTL_FAN_MODE, 0, {}, true);                              // no 83 relayed
  send_setting(ctd::CTL_HEAT_SETPOINT, 66, {0x01, 0x00, 66}, false);         // acked but not applied
  CHECK(b.nd.st.controls_confirmed.load() == 4 && b.nd.st.controls_mismatched.load() == 1);
  CHECK(b.nd.st.controls_unverified == 5);   // the five follow-up fan settings, never read back

  // Permanent hold (06): the limits follow the thermostat's current mode, as last reported.
  cn::Monitor &mon = cn::monitor();
  mon.stat_system_mode = 0;      // off: the thermostat would ignore it
  CHECK(!b.nd.set_permanent_hold(66));
  mon.stat_system_mode = 0xFF;   // no status yet
  CHECK(!b.nd.set_permanent_hold(66));
  mon.stat_system_mode = 3;      // heat: 55..90
  CHECK(!b.nd.set_permanent_hold(54));
  state = 3;
  send_setting(ctd::CTL_PERMANENT_HOLD, 55, {0xAC, 0x06}, true);
  CHECK(b.nd.st.controls_confirmed.load() == 5 && hold == 0x01);
  mon.stat_system_mode = 1;      // cool: 60..90
  CHECK(!b.nd.set_permanent_hold(58));
  hold = 0; state = 1;
  send_setting(ctd::CTL_PERMANENT_HOLD, 74, {0x06, 0x00, 74}, true);
  CHECK(b.nd.st.controls_confirmed.load() == 6);
  // Setpoint taken, but the status shows no permanent hold: reported as a mismatch.
  hold = 0; hold_bit_works = false;
  send_setting(ctd::CTL_PERMANENT_HOLD, 76, {0xAC, 0x06}, true);
  CHECK(b.nd.st.controls_confirmed.load() == 6 && b.nd.st.controls_mismatched.load() == 2);
  CHECK(mon.stat_hold_str() == "none" && mon.stat_working_sp == 76);

  // Resume schedule (08 00 00): confirmed once neither hold bit is set.
  hold_bit_works = true; hold = 0x01;
  send_setting(ctd::CTL_HOLD_OVERRIDE, 0, {0xAC, 0x06}, true);
  CHECK(b.nd.st.controls_confirmed.load() == 7 && mon.stat_hold_str() == "none");
  // Acknowledged, but a temporary hold is still reported: a mismatch.
  hold = 0x02;
  send_setting(ctd::CTL_HOLD_OVERRIDE, 0, {0x08, 0x00, 0x00}, false);
  CHECK(b.nd.st.controls_mismatched.load() == 3);
  // Hold, then resume before the hold went out: only the later request is sent.
  CHECK(b.nd.set_permanent_hold(80) && b.nd.resume_schedule());
  b.poll(0x03); b.run(300); b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0x03 && b.last().d[10] == ctd::CTL_HOLD_OVERRIDE && b.last().d[12] == 0);
  b.run(400); b.coord_ack(0x03, 0x02, ctd::STAT_TYPE, 0x00, 0x03); b.run(300);
  for (int i = 0; i < 31; ++i) { b.poll(0x03); b.run(2000); }   // its check times out
  for (const Sent &x : b.sent)
    CHECK(!(x.o.d[7] == 0x03 && x.o.d[10] == ctd::CTL_PERMANENT_HOLD && x.o.d[12] == 80));

  // Fan like the CTK thermostat: status byte 30 stays 0, the manual fan demand (66) it
  // sends the furnace shows the setting. A refused On (52 55 54, not applied) is a mismatch.
  fan_via_demand = true; fan = 0;
  CHECK(mon.stat_fan_manual == 0xFF);
  send_setting(ctd::CTL_FAN_MODE, 1, {0x52, 0x55, 0x54}, false);
  CHECK(b.nd.st.controls_mismatched.load() == 4);
  send_setting(ctd::CTL_FAN_MODE, 1, {0xAC, 0x06}, true);
  CHECK(mon.stat_fan_manual == 1 && mon.stat_fan_setting == 0 && b.nd.st.controls_confirmed.load() == 8);
  send_setting(ctd::CTL_FAN_MODE, 0, {0xAC, 0x06}, true);
  CHECK(mon.stat_fan_manual == 0 && b.nd.st.controls_confirmed.load() == 9);

  // A frame from the thermostat itself, addressed to us, is ignored: only the
  // coordinator talks to a subordinate.
  const size_t n0 = b.sent.size();
  b.rx(mk(0x03, ctd::THERMOSTAT_ADDR, 0x02, 0, 0, 0, ctd::STAT_TYPE, 0x83, 0x20, {0x01, 0x00, 64}, b.now));
  b.run(300);
  CHECK(b.sent.size() == n0);

  b.nd.set_controls_enabled(false);
  CHECK(!b.nd.set_fan_mode(0));
  CHECK(b.nd.outbox_size() == 0);
  CHECK(b.nd.st.drops == 0);
  printf("thermostat settings ok\n");
}

// One read-only request cycle. relay: the coordinator passes the thermostat's answer on to us.
// overheard: the thermostat's own answer (01 -> FF) is seen on the bus.
static bool is_read_request(const Out &o) {
  return o.d[8] == 0x20 && (o.d[7] == 0x01 || o.d[7] == 0x02 || o.d[7] == 0x41);
}

// Polls until the node transmits its next read request and returns it.
// The coordinator polls us every 2 s.
static Out next_request(Bus &b) {
  const size_t from = b.sent.size();
  for (int i = 0; i < 60; ++i) {
    b.poll(0x03); b.run(300);
    for (size_t k = from; k < b.sent.size(); ++k)
      if (is_read_request(b.sent[k].o)) { CHECK(k == b.sent.size() - 1); return b.sent[k].o; }
    b.run(1700);
  }
  CHECK(false);
  return Out();
}

// The coordinator ACKs a user-menu read; answered: it relays the menu back.
static void menu_cycle(Bus &b, const Out &q, bool answered) {
  CHECK(q.d[7] == 0x41 && q.d[0] == 0xFF && q.d[3] == 0x02 && q.d[9] == 6);
  b.run(400); b.coord_ack(0x03, 0x02, q.d[4], 0x00, 0x41); b.run(300);
  if (answered) {
    const std::vector<uint8_t> menu = {0x01, q.d[11], q.d[12], 0x00, 0x00, 0xF0, 0xB6, 'M', 0xB7};
    b.rx(mk(0x03, 0xFF, 0x02, 0x02, q.d[4], 0x00, q.d[4], 0xC1, 0x20, menu, b.now)); b.run(300);
  } else {
    for (int k = 0; k < 8; ++k) { b.poll(0x03); b.run(3000); }   // > request timeout
  }
}

// The config/status read q just went out: the coordinator ACKs it, then the answer
// is overheard and/or relayed. q.d[4] is the node type it is routed to: 01 thermostat
// or 02 the furnace (which is the coordinator and answers for itself).
static void stat_cycle(Bus &b, const Out &q, uint8_t request_mt, bool relay, bool overheard) {
  const uint8_t t = q.d[4];
  CHECK(t == 0x01 || t == 0x02);
  // FF <- 03, routed by node type: hdr 02 <type> 00, get message, no payload.
  const uint8_t want[10] = {0xFF, 0x03, 0x02, 0x02, t, 0x00, 0x1E, request_mt, 0x20, 0x00};
  CHECK(q.len == 12 && memcmp(q.d, want, 10) == 0);
  b.run(400);
  b.coord_ack(0x03, 0x02, t, 0x00, request_mt); b.run(300);
  CHECK(b.nd.outbox_size() == 0);
  std::vector<uint8_t> reply;
  if (t == 0x02 && request_mt == 0x01) {   // CmdRef Table 153, DB ID 0 (9 bytes)
    reply = {0x00, 0x09, 0x10, 0x20, 0x05, 0x00, 60, 0x00, 6, 0x4C, 0x04};  // 2 heat stages, 60 kBTU, 1100 CFM (0x044C LE)
  } else if (t == 0x02) {                  // CmdRef Table 161 (22 bytes)
    reply.assign(24, 0);
    reply[0] = 0x00; reply[1] = 22;
    reply[2 + 4] = 0x02;                  // fan requested mode: heat
    reply[2 + 13] = 0x26; reply[2 + 14] = 0x02;  // 550 CFM (LE)
  } else if (request_mt == 0x01) {
    reply.assign(33, 0);   // 2-byte config header + 31 MDI bytes
    reply[0] = 0x00; reply[1] = 0x1F; reply[12] = 0x20;  // MDI d[10], Fahrenheit flag
  } else {
    reply.assign(31, 0);   // 2-byte status header + 29 MDI bytes
    reply[0] = 0x00; reply[1] = 0x1F;
    reply[9] = 0x40; reply[10] = 0x04; reply[11] = 68; reply[12] = 75; reply[30] = 41;
    reply[14] = 0x13; reply[15] = 0x2D;  // 19:45; not a temperature field
  }
  const uint8_t reply_mt = uint8_t(request_mt | 0x80);
  if (overheard) { b.rx(mk(0xFF, 0x01, 0x02, 0x02, t, 0x00, t, reply_mt, 0x20, reply, b.now)); b.run(600); }
  if (relay) {
    const size_t acks = b.count(reply_mt, 0xA0);
    b.rx(mk(0x03, 0xFF, 0x02, 0x02, t, 0x00, t, reply_mt, 0x20, reply, b.now)); b.run(300);
    CHECK(b.count(reply_mt, 0xA0) == acks + 1);   // we ACK the relayed answer
  }
}

static void request_cycle(Bus &b, bool relay, bool overheard, uint8_t request_mt = 0x02, bool answer_menus = true) {
  // Indoor-unit reads (menus, furnace config/status) come between thermostat reads;
  // answer them (or let them time out) on the way.
  Out q = next_request(b);
  while (q.d[7] == 0x41 || q.d[4] != 0x01) {
    if (q.d[7] == 0x41) menu_cycle(b, q, answer_menus);
    else if (answer_menus) stat_cycle(b, q, q.d[7], true, false);
    else for (int k = 0; k < 8; ++k) { b.poll(0x03); b.run(3000); }   // > request timeout
    q = next_request(b);
  }
  stat_cycle(b, q, request_mt, relay, overheard);
}

// Answers whatever read the node sends next and returns it.
static Out answer_next(Bus &b) {
  const Out q = next_request(b);
  if (q.d[7] == 0x41) menu_cycle(b, q, true);
  else stat_cycle(b, q, q.d[7], true, false);
  return q;
}

static bool is_req(const Out &q, const ctd::Req &r) {
  return q.d[7] == r.mt && q.d[4] == r.target && (r.mt != 0x41 || (q.d[11] == r.main && q.d[12] == r.sub));
}

static void test_poll_lists() {
  Bus b;
  b.nd.enabled = true; b.nd.requests_enabled = true; b.nd.request_every_s = 30;
  b.nd.cfg.slow_every_us = 150000 * MS;
  CHECK(b.join(0x03) == 0x03);
  // Priming: every read in PRIME_REQUESTS once, in that order.
  int64_t t_prime = 0;
  for (const ctd::Req &r : ctd::PRIME_REQUESTS) {
    const Out q = answer_next(b);
    CHECK(is_req(q, r));
    if (!t_prime) t_prime = b.sent.back().at;
  }
  CHECK(b.nd.st.request_replies == sizeof(ctd::PRIME_REQUESTS) / sizeof(ctd::PRIME_REQUESTS[0]));
  CHECK(b.nd.st.request_timeouts == 0 &&
        b.nd.scheduled_requests() <= sizeof(ctd::FAST_REQUESTS) / sizeof(ctd::FAST_REQUESTS[0]));
  // Then FAST_REQUESTS once per poll interval. Reads are queued exactly 30 s apart
  // and go out on our next poll (every ~2.3 s here), so allow that much either way.
  int64_t prev_at = t_prime;
  for (int cycle = 0; cycle < 3; ++cycle) {
    int64_t first_at = 0;
    for (const ctd::Req &r : ctd::FAST_REQUESTS) {
      const Out q = answer_next(b);
      CHECK(is_req(q, r));
      if (!first_at) first_at = b.sent.back().at;
    }
    CHECK(first_at - prev_at >= 27500 * MS && first_at - prev_at <= 32500 * MS);
    prev_at = first_at;
  }
  // SLOW_REQUESTS join the fast ones once slow_every_us has passed.
  constexpr size_t N_SLOW = sizeof(ctd::SLOW_REQUESTS) / sizeof(ctd::SLOW_REQUESTS[0]);
  bool saw_slow[N_SLOW] = {};
  for (int i = 0; i < 40; ++i) {
    const Out q = answer_next(b);
    for (size_t k = 0; k < N_SLOW; ++k) saw_slow[k] |= is_req(q, ctd::SLOW_REQUESTS[k]) && b.sent.back().at - t_prime >= 150000 * MS;
  }
  for (bool seen : saw_slow) CHECK(seen);
  CHECK(b.nd.st.request_timeouts == 0 && b.nd.st.duplicate_requests == 0);

  // A manual fetch waits behind scheduled reads but is not lost.
  CHECK(b.nd.request_user_menu(0x02, 0x07, 0x00));
  CHECK(!b.nd.request_user_menu(0x02, 0x08, 0x00));   // mailbox holds one until the bus task takes it
  b.run(1);
  CHECK(b.nd.manual_requests() == 1);
  bool saw_manual = false;
  for (int i = 0; i < 6 && !saw_manual; ++i) saw_manual = is_req(answer_next(b), ctd::Req{0x41, 0x02, 7, 0});
  CHECK(saw_manual && b.nd.manual_requests() == 0);

  // Poll switch OFF: scheduled reads stop. ON again: everything is read again.
  b.nd.requests_enabled = false; b.run(10);
  CHECK(b.nd.scheduled_requests() == 0);
  for (int k = 0; k < 20; ++k) { b.poll(0x03); b.run(3000); }   // lets an in-flight read finish
  const uint32_t n = b.nd.st.requests_sent;
  for (int k = 0; k < 20; ++k) { b.poll(0x03); b.run(3000); }
  CHECK(b.nd.st.requests_sent == n);
  b.nd.requests_enabled = true;
  for (const ctd::Req &r : ctd::PRIME_REQUESTS) CHECK(is_req(answer_next(b), r));
  printf("poll lists ok\n");
}

static void test_inter_packet_gap() {
  Bus b;
  b.nd.enabled = true;
  CHECK(b.join(0x03) == 0x03);
  // Normal case: the poll ACK goes out reply_delay (105 ms) after the poll.
  b.poll(0x03); const int64_t t_poll = b.now; b.run(300);
  CHECK(b.sent.back().at - t_poll == 105 * MS);
  // Another frame ends 40 ms after our poll: we wait until the bus has been quiet for 100 ms.
  b.poll(0x03); const int64_t t_poll2 = b.now; b.run(40);
  std::vector<uint8_t> p = {0x00, 0x00, 0x00};
  p.insert(p.end(), COORD_ID, COORD_ID + 14);
  b.rx(mk(0x01, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x00, 0xA0, p, b.now));   // poll for the thermostat
  const int64_t t_other = b.now;
  b.run(300);
  CHECK(b.sent.back().at > t_poll2 && b.sent.back().at - t_other == 100 * MS);
  CHECK(b.nd.next_deadline() == INT64_MAX);
  // Traffic that never leaves 100 ms of quiet in time: the ACK is skipped, not squeezed in.
  const uint32_t skips = b.nd.st.busy_skips;
  const size_t sent = b.sent.size();
  b.poll(0x03);
  for (int i = 0; i < 10; ++i) { b.run(60); b.rx(mk(0x01, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x00, 0xA0, p, b.now)); }
  b.run(300);
  CHECK(b.sent.size() == sent && b.nd.st.busy_skips == skips + 1);
  // After our own transmission the same 100 ms applies.
  b.run(1000);
  b.poll(0x03); b.run(300);
  CHECK(b.sent.size() == sent + 1);
  printf("inter-packet gap ok\n");
}

static void test_requests() {
  Bus b;
  b.nd.enabled = true; b.nd.requests_enabled = true; b.nd.request_every_s = 30;
  CHECK(b.join(0x04) == 0x04);
  // Nothing is asked in the first 15 s after joining.
  for (int i = 0; i < 4; ++i) { b.poll(0x04); b.run(3000); }
  CHECK(b.nd.st.requests_sent == 0);
  b.nd.drop(b.now, "test: start over at address 03"); b.run(100);
  CHECK(b.join(0x03) == 0x03);

  request_cycle(b, true, false, 0x01);  // priming starts with the thermostat config
  CHECK(b.nd.st.request_replies == 1 && b.nd.st.request_timeouts == 0);
  int64_t t_prime = 0;
  for (const Sent &s : b.sent) if (s.o.d[7] == 0x01 && s.o.d[8] == 0x20) t_prime = s.at;
  request_cycle(b, true, false);        // then its status, then the indoor unit menus
  CHECK(b.nd.st.request_replies == 2 && b.nd.st.request_timeouts == 0);
  // The next status read comes one poll interval (30 s) after priming, not sooner
  // (less the up to 2.3 s a queued read waits for our next poll).
  request_cycle(b, true, true);
  CHECK(b.nd.st.request_timeouts == 0);
  int64_t t_status = 0;
  for (const Sent &s : b.sent) if (s.o.d[7] == 0x02 && s.o.d[8] == 0x20) t_status = s.at;
  CHECK(t_status - t_prime >= 27500 * MS);

  // Answer visible on the bus but not relayed: counted as answered, no failure, no pause.
  for (int i = 0; i < 4; ++i) {
    request_cycle(b, false, true);
    for (int k = 0; k < 8; ++k) { b.poll(0x03); b.run(3000); }
  }
  CHECK(b.nd.st.request_unrelayed == 4 && b.nd.st.request_timeouts == 0 && b.nd.st.request_pauses == 0);

  // No answer at all (menus neither): three thermostat timeouts in a row, then the
  // node stops asking for 10 minutes. Unanswered menus in between do not reset the count.
  for (int i = 0; i < 3; ++i) {
    request_cycle(b, false, false, 0x02, false);
    for (int k = 0; k < 8; ++k) { b.poll(0x03); b.run(3000); }
  }
  CHECK(b.nd.st.request_pauses == 1 && b.nd.requests_paused(b.now));
  CHECK(b.nd.scheduled_requests() == 0);
  const uint32_t n = b.nd.st.requests_sent;
  for (int k = 0; k < 100; ++k) { b.poll(0x03); b.run(3000); }   // 5 minutes
  CHECK(b.nd.st.requests_sent == n && b.nd.state == State::ADDRESSED);
  // Switching requests off and on again clears the pause and primes again.
  b.nd.requests_enabled = false; b.poll(0x03); b.run(3000);
  b.nd.requests_enabled = true;
  request_cycle(b, true, false, 0x01);
  CHECK(b.nd.st.requests_sent > n && !b.nd.requests_paused(b.now));

  // A refusal (NAK) from the coordinator counts as a failure too.
  const uint32_t naks0 = b.nd.st.request_naks;
  CHECK(next_request(b).d[7] == 0x02);
  b.run(400); b.coord_ack(0x03, 0x02, 0x01, 0x00, 0x02, 0x15); b.run(300);
  CHECK(b.nd.st.request_naks == naks0 + 1);
  CHECK(is_req(next_request(b), ctd::REQ_FURNACE_STATUS));   // moves on; the refused read is not retried

  // Not polled for 30 s: gives the address up and waits for the next discovery.
  b.run(31000);
  CHECK(b.nd.state == State::UNADDRESSED);
  printf("requests ok\n");
}

static void test_join_backoff() {
  // A coordinator that never hands out an address: 8 discovery replies, then the
  // node stops answering discovery for 10 minutes. "Rejoin" retries at once.
  Bus b;
  b.nd.enabled = true;
  for (int i = 0; i < 12; ++i) { b.discovery(0x00); b.run(13000); }
  CHECK(b.count(0xF9, 0x20) == 8 && b.sent.size() == 8 && b.nd.st.join_pauses == 1 && b.nd.join_paused(b.now));
  b.nd.rejoin_request = true; b.run(10);
  CHECK(!b.nd.join_paused(b.now));
  CHECK(b.join(0x03) == 0x03 && b.count(0xF9, 0x20) == 9);
  // Being offered the thermostat's address over and over ends the same way.
  Bus c;
  c.nd.enabled = true;
  for (int i = 0; i < 8; ++i) { CHECK(c.join(0x01) == 0); c.run(11000); }
  CHECK(c.nd.join_paused(c.now) && c.count(0xFA, 0x20) == 0);
  const size_t n = c.sent.size();
  for (int i = 0; i < 5; ++i) { c.discovery(0x00); c.run(13000); }
  CHECK(c.sent.size() == n);
  printf("join backoff ok\n");
}

static void test_stale_request_hint() {
  // Live symptom: DEFROST 2.0%, EMERGENCY HEAT 34.0% and AUX HEAT 36.5% all started at
  // once on a gas furnace. Those are the thermostat's display-temperature high byte
  // (0x04) and its 68/73 F setpoints read with the furnace layout: a thermostat status
  // answer relayed to us after a furnace user-menu request had replaced the hint.
  std::vector<uint8_t> st(33, 0);   // 2-byte status header + 31 thermostat MDI bytes
  st[1] = 31;
  st[2 + 7] = 0x30; st[2 + 8] = 0x04; st[2 + 9] = 68; st[2 + 10] = 73;
  cn::Monitor m;
  m.self_addr = 0x03; m.self_req_type = 0x02; m.self_req_mt = 0x41;  // furnace menu pending
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 5000000));
  CHECK(!m.defrost && !m.emergency_heat && !m.aux_heat);
  CHECK(m.indoor_type == "unknown" && std::isnan(m.indoor_cfm));
  // The record's length still identifies it, so the thermostat values are kept.
  CHECK(m.stat_heat_sp == 68 && m.stat_cool_sp == 73 && m.stat_room_f == 67.0f);

  // A late config answer has no length to go by: it is not decoded as furnace config.
  std::vector<uint8_t> cfg(13, 0);
  cfg[1] = 0x0B; cfg[2 + 4] = 80; cfg[2 + 10] = 0x20;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x81, 0x20, cfg, 5100000));
  CHECK(std::isnan(m.indoor_btu) && m.stat_temp_scale_id.load() == cn::TEMP_SCALE_UNKNOWN);
  // ...but the answer to the request still pending uses the hint as before.
  m.self_req_type = 0x01; m.self_req_mt = 0x01;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x81, 0x20, cfg, 5200000));
  CHECK(m.stat_temp_scale_id.load() == cn::TEMP_SCALE_FAHRENHEIT && std::isnan(m.indoor_btu));

  // Plain sniffer: a thermostat-length record stamped with the furnace type is skipped,
  std::vector<uint8_t> fs = st;
  cn::Monitor s;
  s.on_frame(mk(0x01, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x82, 0x20, fs, 6000000));
  CHECK(!s.defrost && !s.emergency_heat && !s.aux_heat && s.indoor_type == "unknown");
  // while a real furnace record still raises the flags it carries.
  fs.assign(24, 0);
  fs[1] = 22; fs[2 + 8] = 4; fs[2 + 9] = 68; fs[2 + 10] = 73;
  s.on_frame(mk(0x01, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x82, 0x20, fs, 7000000));
  CHECK(s.defrost && s.emergency_heat && s.aux_heat && s.indoor_type == "gas furnace");
  printf("stale request hint ok\n");
}

// The furnace's own config (0x81) and status (0x82), answering this node's
// REQ_FURNACE_CONFIG / REQ_FURNACE_STATUS reads, fill the heat stages, BTU,
// blower max airflow and fan mode entities. Layouts: CmdRef Tables 153 and 161.
static void test_furnace_reads_decode() {
  cn::Monitor m;
  m.self_addr = 0x03; m.self_req_type = 0x02; m.self_req_mt = 0x01;
  // fan speeds 15 / inducer 1, 2 heat / 0 cool stages, natural gas + serial, 60 kBTU, 1100 CFM
  const std::vector<uint8_t> cfg = {0x00, 0x09, 0xF1, 0x20, 0x05, 0x00, 60, 0x00, 6, 0x4C, 0x04};  // 0x044C LE
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x81, 0x20, cfg, 1000000));
  CHECK(m.indoor_heat_stages == 2 && m.indoor_cool_stages == 0);
  CHECK(m.indoor_btu == 60000.0f && m.indoor_max_cfm == 1100.0f);
  m.self_req_mt = 0x02;
  std::vector<uint8_t> st(24, 0);
  st[1] = 22;
  st[2 + 4] = 0x02;                       // fan requested mode: heat
  st[2 + 13] = 0x26; st[2 + 14] = 0x02;   // 550 CFM, little endian
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x82, 0x20, st, 2000000));
  CHECK(m.indoor_fan_mode == std::string("heat") && m.indoor_cfm == 550.0f && m.indoor_type == "gas furnace");
  printf("furnace reads decode ok\n");
}

static void test_monitor_hint() {
  // A status answer relayed to our own address is decoded as the node type we asked
  // about (thermostat), even if the coordinator stamps its own type (furnace) on it.
  cn::Monitor m;
  m.self_addr = 0x03; m.self_req_type = 0x01;
  std::vector<uint8_t> st(33, 0);   // 2-byte status header + 31 MDI bytes
  st[0] = 0x00; st[1] = 0x1F; st[4] = 3; st[9] = 0x40; st[10] = 0x04;
  st[11] = 68; st[12] = 75; st[30] = 41;
  st[32] = 1;
  st[14] = 0x13; st[15] = 0x2D;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 5000000));
  CHECK(m.stat_room_f == 68.0f && m.stat_display_temp_raw == 0x4004 &&
        m.stat_heat_sp == 68 && m.stat_cool_sp == 75 && m.stat_rh == 41 &&
        m.stat_system_mode == 3 && m.stat_fan_setting == 1);
  CHECK(m.stat_status_us == 5000000);
  CHECK(m.stat_value(m.stat_rh, 45000000, true, 20000000) == 41);
  CHECK(std::isnan(m.stat_value(m.stat_rh, 45000001, true, 20000000)));
  CHECK(std::isnan(m.stat_value(m.stat_rh, 5000000, false, 20000000)));
  CHECK(m.stat_value(m.stat_display_temp_raw, 45000000, true, 20000000) == 0x4004);
  // Live CTK02 capture: display bytes 30:04 while its screen showed 67 F.
  st[9] = 0x30; st[10] = 0x04;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 6000000));
  CHECK(m.stat_room_f == 67.0f && m.stat_display_temp_raw == 0x3004);
  st[9] = 0x38;  // 0x0438 -> 67.5 F
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 7000000));
  CHECK(m.stat_room_f == 67.5f);
  st[9] = 0x31;  // 0x0431 -> 67.0625 F: the full 1/16 degree is kept, not rounded
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 7500000));
  CHECK(m.stat_room_f == 67.0625f);
  st[10] = 0x14;  // top nibble set: not a valid display temperature
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 8000000));
  CHECK(std::isnan(m.stat_room_f));
  st[9] = 0x40; st[10] = 0x04;
  CHECK(std::isnan(m.indoor_cfm) && m.indoor_type == "unknown");
  // Without the hint (plain sniffer) the same bytes from the furnace to the thermostat are furnace status.
  cn::Monitor s;
  st[1] = 22;  // the furnace status record's own length
  s.on_frame(mk(0x01, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0x82, 0x20, st, 5000000));
  CHECK(std::isnan(s.stat_room_f) && !std::isnan(s.indoor_cfm));
  st[1] = 0x1F;

  std::vector<uint8_t> cfg(13, 0);  // short config MDI through thermostat scale byte
  cfg[0] = 0x00; cfg[1] = 0x0B; cfg[12] = 0x20;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x81, 0x20, cfg, 5500000));
  CHECK(m.stat_temp_scale == "fahrenheit" &&
        m.stat_temp_scale_id.load() == cn::TEMP_SCALE_FAHRENHEIT);
  cfg[12] = 0x00;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x81, 0x20, cfg, 5600000));
  CHECK(m.stat_temp_scale == "celsius" && m.stat_temp_scale_id.load() == cn::TEMP_SCALE_CELSIUS);

  cn::Monitor short_config;
  std::vector<uint8_t> short_cfg = {0x00, 0x09, 0xF2, 0x21, 0x5A, 0x00, 0x46, 0x01, 0x06, 0xD0, 0x07};
  short_config.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x81, 0x20,
                           short_cfg, 5700000));
  CHECK(short_config.stat_temp_scale_id.load() == cn::TEMP_SCALE_UNKNOWN);

  st[32] = 0;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 5800000));
  CHECK(m.stat_fan_setting == 0);
  st[32] = 2;
  m.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x01, 0x00, 0x02, 0x82, 0x20, st, 5900000));
  CHECK(m.stat_fan_setting == 2);

  cn::Monitor roles;
  roles.on_frame(mk(0x03, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x14, 0x20,
                    {0x02, 0x01, 0x1E, 0}, 6000000));
  CHECK(strcmp(roles.node_name(0xFF), "Network Coordinator") == 0);
  CHECK(strcmp(roles.node_name(0x01), "Thermostat") == 0);
  CHECK(strcmp(roles.node_name(0x02), "Diagnostic Device") == 0);
  CHECK(roles.who(0xFF) == "FF Gas Furnace (coordinator)");
  CHECK(roles.who(0x01) == "01 Thermostat");
  CHECK(roles.who(0x0A) == "0A not in node list");
  roles.on_frame(mk(0x03, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x14, 0x20, {0x02, 0x01, 0x05}, 6500000));
  CHECK(strcmp(roles.node_name(0x02), "Heat Pump") == 0);
  // Before any node list: a subordinate is named from its own header node type.
  cn::Monitor early;
  early.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x00, 0xA0, {0x00}, 100000));
  CHECK(early.who(0x01) == "01 Thermostat");
  CHECK(early.who(0xFF) == "FF Network Coordinator");
  CHECK(early.route(0xFF, 0x01) == "[FF Network Coordinator -> 01 Thermostat] ");
  early.self_addr = 0x03;
  CHECK(early.who(0x03) == "03 Diagnostic Device (this node)");

  cn::Monitor ident;
  std::vector<uint8_t> id = {0x14, 0x00, 0x10, 0x01};
  auto append = [&](const char *v) { while (*v) id.push_back(uint8_t(*v++)); id.push_back(0); };
  append("S9241F2001~PCBKF202"); append("1.07"); append("1628J32382");
  id.insert(id.end(), 17, 0);
  ident.on_frame(mk(0x01, 0xFF, 0x02, 0, 0, 0, 0x02, 0x8E, 0x20, id, 7000000));
  CHECK(ident.indoor_ident == "S9241F2001~PCBKF202 fw 1.07 serial 1628J32382");
  CHECK(ident.indoor_model_number == "S9241F2001~PCBKF202" &&
        ident.indoor_serial_number == "1628J32382");

  cn::Monitor standard_ident;
  std::vector<uint8_t> standard_id = {0x14, 0x00, 0x10, 0x00};
  auto append_standard = [&](const char *v) {
    while (*v) standard_id.push_back(uint8_t(*v++));
    standard_id.push_back(0);
  };
  append_standard("SW1"); append_standard("REV1"); append_standard("SN123");
  standard_id.insert(standard_id.end(), 10, 0);
  append_standard("address"); append_standard("zip"); append_standard("Goodman");
  append_standard("CONTROL"); append_standard("MODEL");
  standard_ident.on_frame(mk(0x01, 0xFF, 0x02, 0, 0, 0, 0x02, 0x8E, 0x20,
                             standard_id, 8000000));
  CHECK(standard_ident.indoor_ident == "Goodman MODEL serial SN123 CONTROL");
  CHECK(standard_ident.indoor_model_number == "MODEL" &&
        standard_ident.indoor_serial_number == "SN123");
  printf("monitor hint ok\n");
}

static void test_user_menu_decode() {
  cn::Monitor monitor;
  std::vector<uint8_t> payload = {0x01, 0x06, 0x00, 0x00, 0x00, 0xF0,
                                  0xB6, 0x53, 0x45, 0x54, 0x55, 0x50, 0xB7,
                                  0xC2, 0xE5, 0x44, 0x45, 0x48, 0x55, 0x4D,
                                  0xE8, 0x4F, 0x4E, 0xE0, 0x4F, 0x46, 0x46, 0xC3};
  monitor.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x05, 0x00, 0x05, 0xC1, 0x20, payload, 10000000));
  CHECK(monitor.heat_pump_user_menu_us == 10000000);
  CHECK(monitor.heat_pump_user_menu.find("DEHUM") != std::string::npos);
  CHECK(monitor.heat_pump_user_menu.find("[selected]") != std::string::npos);
  CHECK(monitor.heat_pump_user_menu.find("[editable concat]") != std::string::npos);
  const auto menu_key = std::make_tuple(uint8_t(0x05), uint8_t(0x06), uint8_t(0), uint16_t(0));
  CHECK(monitor.user_menus[menu_key].find("DEHUM") != std::string::npos);
  payload[2] = 0x01;
  monitor.on_frame(mk(0x03, 0xFF, 0x02, 0x02, 0x05, 0x00, 0x05, 0xC1, 0x20, payload, 10500000));
  const auto sub_menu_key = std::make_tuple(uint8_t(0x05), uint8_t(0x06), uint8_t(1), uint16_t(0));
  CHECK(monitor.user_menus[sub_menu_key].find("DEHUM") != std::string::npos);
  CHECK(monitor.user_menus.size() == 2);
  monitor.self_addr = 0x02;
  monitor.self_req_type = 0x03;
  monitor.on_frame(mk(0x02, 0xFF, 0x02, 0x02, 0x02, 0x00, 0x02, 0xC1, 0x20, payload, 11000000));
  CHECK(monitor.user_menus[menu_key].find("DEHUM") != std::string::npos);
  CHECK(monitor.user_menus.find(std::make_tuple(uint8_t(0x03), uint8_t(0x06), uint8_t(0), uint16_t(0))) ==
        monitor.user_menus.end());

  cn::Monitor indoor;
  const std::vector<uint8_t> diagnostics = {
      0x01, 0x02, 0x00, 0x00, 0x00, 0xF0, 0xC2, 0xE2,
      'F', 'A', 'U', 'L', 'T', ' ', '1', ' ', 'B', '4',
      ' ', ' ', 'M', 'O', 'T', 'O', 'R', ' ', 'T', 'R', 'I', 'P', 'S', 0xC3};
  indoor.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, diagnostics, 12000000));
  const auto diagnostic_key = std::make_tuple(uint8_t(0x02), uint8_t(0x02), uint8_t(0), uint16_t(0));
  CHECK(indoor.user_menus[diagnostic_key].find("FAULT 1 B4  MOTOR TRIPS") != std::string::npos);
  CHECK(indoor.indoor_diag_faults == "1: B4 MOTOR TRIPS");

  // Live capture: the furnace's Diagnostics reply arrives stamped node type 01.
  const std::vector<uint8_t> diag_live = {
      0x01,0x02,0x00,0x00,0x00,0xF0,0xB6,0x44,0x49,0x41,0x47,0xB7,0xC2,0xE2,0x46,0x41,0x55,0x4C,0x54,0x20,0x31,0x20,
      0x42,0x34,0x20,0xE0,0x4D,0x4F,0x54,0x4F,0x52,0x20,0x54,0x52,0x49,0x50,0x53,0x20,0x20,0x20,0x20,0xC3,0xC2,0xE2,
      0x46,0x41,0x55,0x4C,0x54,0x20,0x32,0x20,0x42,0x36,0x20,0xE0,0x4D,0x4F,0x54,0x4F,0x52,0x20,0x56,0x4F,0x4C,0x54,
      0x53,0x20,0x20,0x20,0x20,0xC3,0xC2,0xE2,0x46,0x41,0x55,0x4C,0x54,0x20,0x33,0x20,0x42,0x34,0x20,0xE0,0x4D,0x4F,
      0x54,0x4F,0x52,0x20,0x54,0x52,0x49,0x50,0x53,0x20,0x20,0x20,0x20,0xC3,0xC2,0xE2,0x46,0x41,0x55,0x4C,0x54,0x20,
      0x34,0x20,0x42,0x34,0x20,0xE0,0x4D,0x4F,0x54,0x4F,0x52,0x20,0x54,0x52,0x49,0x50,0x53,0x20,0x20,0x20,0x20,0xC3,
      0xC2,0xE2,0x46,0x41,0x55,0x4C,0x54,0x20,0x35,0x20,0x42,0x36,0x20,0xE0,0x4D,0x4F,0x54,0x4F,0x52,0x20,0x56,0x4F,
      0x4C,0x54,0x53,0x20,0x20,0x20,0x20,0xC3,0xC2,0xE2,0x46,0x41,0x55,0x4C,0x54,0x20,0x36,0x20,0x42,0x34,0x20,0xE0,
      0x4D,0x4F,0x54,0x4F,0x52,0x20,0x54,0x52,0x49,0x50,0x53,0x20,0x20,0x20,0x20,0xC3,0xC2,0xE5,0x43,0x4C,0x52,0x20,
      0xE0,0x4E,0x4F,0xE0,0x59,0x45,0x53,0xC3};
  CHECK(diag_live.size() == 206);
  cn::Monitor indoor_type_01;
  indoor_type_01.on_frame(mk(0xFF, 0x01, 0x02, 0x02, 0x1E, 0x00, 0x01, 0xC1, 0x20, diag_live, 12500000));
  CHECK(indoor_type_01.indoor_diag_faults ==
        "1: B4 MOTOR TRIPS; 2: B6 MOTOR VOLTS; 3: B4 MOTOR TRIPS; "
        "4: B4 MOTOR TRIPS; 5: B6 MOTOR VOLTS; 6: B4 MOTOR TRIPS");

  cn::Monitor identity;
  const std::vector<uint8_t> identification = {
      0x01, 0x03, 0x00, 0x00, 0x00, 0xF0,
      0xC2, 0xE2, 'M', 'O', 'D', ' ', 'N', 'U', 'M', ' ', 'A', 'M', 'V', 'M', '9', '7', '1', '2', '0', '5', 'D', 'N', 'A', 'A', 0xC3,
      0xC2, 0xE2, 'S', 'E', 'R', ' ', 'N', 'U', 'M', ' ', '1', '6', '1', '2', '0', '3', '6', '3', '8', '7', 0xC3,
      0xC2, 0xE2, 'S', 'O', 'F', 'T', 'W', 'A', 'R', 'E', ' ', '1', '.', '0', '7', 0xC3};
  identity.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, identification, 13000000));
  CHECK(identity.indoor_menu_model_number == "AMVM971205DNAA");
  CHECK(identity.indoor_menu_serial_number == "1612036387");
  CHECK(identity.indoor_menu_software_version == "1.07");

  cn::Monitor identity_type_01;
  identity_type_01.on_frame(mk(0xFF, 0x01, 0x02, 0x02, 0x1E, 0x00, 0x01, 0xC1, 0x20, identification, 13500000));
  CHECK(identity_type_01.indoor_menu_model_number == "AMVM971205DNAA");
  CHECK(identity_type_01.indoor_menu_serial_number == "1612036387");
  CHECK(identity_type_01.indoor_menu_software_version == "1.07");

  cn::Monitor setup;
  const std::vector<uint8_t> setup_menu = {
      0x01, 0x04, 0x00, 0x00, 0x00, 0xF0,
      0xC2, 0xE5, 'H', 'T', ' ', 'T', 'R', 'M', 0xE0,
      '-', '1', '5', '%', 0xE0, '0', '%', 0xE8, '0', '%', 0xE0, '3', '%', 0xC3,
      0xC2, 0xE5, 'H', 'T', ' ', 'O', 'N', 0xE0, '5', 0xE0, '1', '0',
      0xE8, '2', '0', 0xE0, '2', '5', 0xE0, '3', '0', 0xC3,
      0xC2, 0xE5, 'H', 'T', ' ', 'O', 'F', 'F', 0xE0, '3', '0',
      0xE0, '6', '0', 0xE0, '9', '0', 0xE8, '1', '2', '0',
      0xE0, '1', '5', '0', 0xE0, '1', '8', '0', 0xC3,
      0xC2, 0xE1, 'H', 'T', ' ', 'A', 'D', 'J', 0xE0, '1',
      0xE8, '2', 0xE0, '3', 0xE0, '4', 0xC3};
  setup.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, setup_menu, 14000000));
  CHECK(setup.indoor_setup_ht_trim == "0%");
  CHECK(setup.indoor_setup_ht_on == "20");
  CHECK(setup.indoor_setup_ht_off == "120");
  CHECK(setup.indoor_setup_ht_adj == "2");
  // Options come from the reply in menu order; the fixture's repeated "0%" is kept once.
  CHECK((setup.indoor_setup_ht_trim_options == std::vector<std::string>{"-15%", "0%", "3%"}));
  CHECK((setup.indoor_setup_ht_on_options == std::vector<std::string>{"5", "10", "20", "25", "30"}));
  CHECK((setup.indoor_setup_ht_off_options == std::vector<std::string>{"30", "60", "90", "120", "150", "180"}));
  CHECK((setup.indoor_setup_ht_adj_options == std::vector<std::string>{"1", "2", "3", "4"}));

  // An item without an E8 marker still yields its options, with no selected value;
  // an item missing from the reply clears both.
  {
    cn::Monitor unmarked;
    const std::vector<uint8_t> menu = {
        0x01, 0x04, 0x00, 0x00, 0x00, 0xF0,
        0xC2, 0xE5, 'H', 'T', ' ', 'O', 'N', 0xE0, '5', 0xE0, '1', '0', 0xC3};
    unmarked.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, menu, 14500000));
    CHECK(unmarked.indoor_setup_ht_on.empty());
    CHECK((unmarked.indoor_setup_ht_on_options == std::vector<std::string>{"5", "10"}));
    CHECK(unmarked.indoor_setup_ht_off.empty() && unmarked.indoor_setup_ht_off_options.empty());
  }

  cn::Monitor status;
  const std::vector<uint8_t> status_menu = {
      0x01, 0x05, 0x00, 0x00, 0x00, 0xF0,
      0xB6, 0xC5, 0xD5, 'S', 'T', 'A', 'T', 'U', 'S', 0xB7,
      0xC2, 0xE2, 'M', 'O', 'D', 'E', ' ', 'F', 'A', 'N', 0xC3,
      0xC2, 0xE2, 'C', 'F', 'M', 0xE0, '5', '5', '0', 0xC3};
  status.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, status_menu, 15000000));
  CHECK(status.indoor_status_menu_mode == "FAN");
  CHECK(status.indoor_status_menu_cfm == 550.0f);

  cn::Monitor nonct;
  const std::vector<uint8_t> nonct_menu = {
      0x01, 0x06, 0x00, 0x00, 0x00, 0xF0,
      0xC2, 0xE5, 'C', 'L', ' ', 'K', 'B', 'T', 'U', 0xE0,
      '1', '8', 0xE0, '2', '4', 0xE0, '3', '0', 0xE0, '3', '6',
      0xE0, '4', '2', 0xE8, '4', '8', 0xE0, '6', '0', 0xC3,
      0xC2, 0xE5, 'C', 'L', ' ', 'T', 'R', 'M', 0xE0,
      '-', '1', '5', '%', 0xE0, '0', '%', 0xE8, '0', '%', 0xE0, '3', '%', 0xC3,
      0xC2, 0xE5, 'C', 'L', ' ', 'P', 'R', 'F', 'L', 0xE8, 'A',
      0xE0, 'B', 0xE0, 'C', 0xE0, 'D', 0xC3,
      0xC2, 0xE5, 'C', 'L', ' ', 'O', 'N', 0xE8, '5',
      0xE0, '1', '0', 0xE0, '2', '0', 0xE0, '3', '0', 0xC3,
      0xC2, 0xE5, 'C', 'L', ' ', 'O', 'F', 'F', 0xE8, '3', '0',
      0xE0, '6', '0', 0xE0, '9', '0', 0xE0, '1', '2', '0', 0xC3};
  nonct.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, nonct_menu, 16000000));
  CHECK(nonct.indoor_nonct_cl_kbtu == "48");
  CHECK(nonct.indoor_nonct_cl_trim == "0%");
  CHECK(nonct.indoor_nonct_cl_profile == "A");
  CHECK(nonct.indoor_nonct_cl_on == "5");
  CHECK(nonct.indoor_nonct_cl_off == "30");
  CHECK((nonct.indoor_nonct_cl_kbtu_options == std::vector<std::string>{"18", "24", "30", "36", "42", "48", "60"}));
  CHECK((nonct.indoor_nonct_cl_profile_options == std::vector<std::string>{"A", "B", "C", "D"}));
  CHECK((nonct.indoor_nonct_cl_on_options == std::vector<std::string>{"5", "10", "20", "30"}));
  CHECK((nonct.indoor_nonct_cl_off_options == std::vector<std::string>{"30", "60", "90", "120"}));

  // Live capture: indoor unit CONFIG menu (main 1, sub 0).
  const std::vector<uint8_t> config_live = {
      0x01,0x01,0x00,0x00,0x00,0xF0,0xB6,0x43,0x4F,0x4E,0x46,0x49,0x47,0xB7,0xC2,0xE2,0x48,0x54,0x20,0x53,0x54,0x47,
      0x20,0xE0,0x4D,0x4F,0x44,0xC3,0xC2,0xE2,0x49,0x4E,0x50,0x55,0x54,0x20,0x52,0x41,0x54,0x45,0x20,0xE0,0x31,0x32,
      0x30,0x20,0x4B,0x42,0x54,0x55,0xC3,0xC2,0xE2,0x46,0x41,0x4E,0x20,0x48,0x50,0x20,0xE0,0x20,0x20,0x31,0x20,0xC3};
  CHECK(config_live.size() == 66);
  cn::Monitor config;
  config.on_frame(mk(0xFF, 0x02, 0x02, 0x02, 0x1E, 0x00, 0x02, 0xC1, 0x20, config_live, 17000000));
  CHECK(config.indoor_config_ht_stages == "MOD");
  CHECK(config.indoor_config_input_kbtu == 120.0f);
  CHECK(config.indoor_config_fan_hp == "1");
  cn::Monitor config_type_01;
  config_type_01.on_frame(mk(0xFF, 0x01, 0x02, 0x02, 0x1E, 0x00, 0x01, 0xC1, 0x20, config_live, 17500000));
  CHECK(config_type_01.indoor_config_input_kbtu == 120.0f);
  printf("user menu decode ok\n");
}

static void test_user_menu_fetch_expands_titles() {
  Bus b;
  b.nd.enabled = true;
  CHECK(b.join(0x03) == 0x03);
  CHECK(b.nd.request_user_menu(0x02, 0x00));
  b.run(1);
  b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0x41 && b.last().d[10] == 0x01 && b.last().d[11] == 0x00);
  b.coord_ack(0x03, 0x02, 0x05, 0x00, 0x41); b.run(100);

  const std::vector<uint8_t> titles = {
      0x01, 0x00, 0x00, 0x00, 0x00, 0xF0,
      0xB6, 'C', 'O', 'N', 'F', 'I', 'G', 0xB7,
      0xB6, 'D', 'I', 'A', 'G', 0xB7};
  b.rx(mk(0x03, 0xFF, 0x02, 0x02, 0x05, 0x00, 0x02, 0xC1, 0x20, titles, b.now));
  b.run(300);
  b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0x41 && b.last().d[10] == 0x01 &&
        b.last().d[11] == 0x01 && b.last().d[12] == 0x00);
  CHECK(b.nd.manual_requests() == 21);
  b.coord_ack(0x03, 0x02, 0x05, 0x00, 0x41); b.run(100);
  const std::vector<uint8_t> main_1_sub_0 = {0x01, 0x01, 0x00, 0x00, 0x00, 0xF0,
                                             0xB6, 'M', 'A', 'I', 'N', 0xB7};
  b.rx(mk(0x03, 0xFF, 0x02, 0x02, 0x05, 0x00, 0x02, 0xC1, 0x20, main_1_sub_0, b.now));
  b.run(100);
  b.run(1); b.poll(0x03); b.run(300);
  CHECK(b.last().d[7] == 0x41 && b.last().d[11] == 0x01 && b.last().d[12] == 0x01);

  Bus specific;
  specific.nd.enabled = true;
  CHECK(specific.join(0x03) == 0x03);
  CHECK(specific.nd.request_user_menu(0x01, 0x01, 0x07));
  specific.run(1); specific.poll(0x03); specific.run(300);
  CHECK(specific.last().d[7] == 0x41 && specific.last().d[10] == 0x01 &&
        specific.last().d[11] == 0x01 && specific.last().d[12] == 0x07);
  specific.coord_ack(0x03, 0x02, 0x05, 0x00, 0x41); specific.run(100);
  const std::vector<uint8_t> direct_submenu = {0x01, 0x01, 0x07, 0x00, 0x00, 0xF0,
                                               0xB6, 'T', 'S', 'T', 'A', 'T', 0xB7};
  specific.rx(mk(0xFF, 0x01, 0x02, 0x02, 0x05, 0x00, 0x01, 0xC1, 0x20, direct_submenu, specific.now));
  CHECK(specific.nd.st.request_replies == 1 && specific.nd.st.request_timeouts == 0);

  Bus diagnostics;
  diagnostics.nd.enabled = true;
  CHECK(diagnostics.join(0x03) == 0x03);
  CHECK(diagnostics.nd.request_user_menu(0x02, 0x02, 0x00));
  diagnostics.run(1); diagnostics.poll(0x03); diagnostics.run(300);
  CHECK(diagnostics.last().d[7] == 0x41 && diagnostics.last().d[4] == 0x02 && diagnostics.last().d[10] == 0x01 &&
        diagnostics.last().d[11] == 0x02 && diagnostics.last().d[12] == 0x00);
  printf("user menu fetch expansion ok\n");
}

static void test_humidification_status() {
  cn::Monitor monitor;
  std::vector<uint8_t> status(33, 0);
  status[1] = 31;
  status[2 + 4] = 45;  // MDI byte 4: humidification setpoint (CmdRef Table 160)
  status[2 + 5] = 55;  // MDI byte 5: de-humidification setpoint
  monitor.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, status, 9000000));
  CHECK(monitor.stat_humidification_sp == 45);
  CHECK(monitor.stat_dehumidification_sp == 55);

  status[2 + 4] = 0;  // zero reports "Not Enabled"
  monitor.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, status, 10000000));
  CHECK(monitor.stat_humidification_sp == 0);
  CHECK(monitor.stat_dehumidification_sp == 55);
  printf("humidification status ok\n");
}

static void test_hold_status() {
  cn::Monitor m;
  CHECK(m.stat_hold_str().empty() && std::isnan(m.stat_working_sp));
  m.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, stat_status(64, 73, 3, 0, 64, 0x01), 9000000));
  CHECK(m.stat_hold_str() == "permanent" && m.stat_working_sp == 64);
  m.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, stat_status(64, 73, 3, 0, 64, 0x02), 9100000));
  CHECK(m.stat_hold_str() == "temporary");
  m.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, stat_status(64, 73, 3, 0, 64, 0xF0), 9200000));
  CHECK(m.stat_hold_str() == "none");   // spare bits ignored
  printf("hold status ok\n");
}

static void test_thermostat_clock() {
  // Captured on equipment (20:11:58 Monday): MDI 11..14 = 00:14:0C:00, 25..27 = 00:00:00.
  const std::vector<uint8_t> status = {0x00, 0x1F, 0x00, 0x00, 0x03, 0x00, 0x32, 0x00, 0x44, 0x40, 0x04,
                                       0x44, 0x49, 0x00, 0x14, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                       0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2F, 0x00, 0x00};
  cn::Monitor m;
  CHECK(m.stat_clock_time().empty() && m.stat_clock_date_str().empty());
  m.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, status, 9000000));
  CHECK(m.stat_humidification_sp == 50 && m.stat_dehumidification_sp == 0 && m.stat_rh == 47);
  CHECK(m.stat_clock_time() == "Mon 20:12:00");
  CHECK(m.stat_clock_date_str() == "not set (raw y/m/d 00/00/00)");
  // Real time 20:11:58 at the reply, read 2 s later: thermostat is 2 s ahead.
  const int now_s = 20 * 3600 + 12 * 60;
  CHECK(std::fabs(m.stat_clock_offset_min(now_s, 11000000) - 2.0f / 60.0f) < 0.001f);
  // Wraps across midnight: stat 00:01, real 23:59 -> +2 min.
  std::vector<uint8_t> late = status;
  late[2 + 12] = 0; late[2 + 13] = 1;
  late[2 + 25] = 26; late[2 + 26] = 11; late[2 + 27] = 14;
  m.on_frame(mk(0xFF, 0x01, 0x02, 0, 0, 0, 0x01, 0x82, 0x20, late, 20000000));
  CHECK(std::fabs(m.stat_clock_offset_min(23 * 3600 + 59 * 60, 20000000) - 2.0f) < 0.001f);
  CHECK(m.stat_clock_date_str() == "2026-12-14");
  CHECK(std::isnan(m.stat_clock_offset_min(-1, 20000000)));
  printf("thermostat clock ok\n");
}

static void test_log_only_changes() {
  // "Log every frame" OFF: a data frame or decoded line is a repeat only when it
  // matches the last one for the same key; ON: nothing is ever a repeat.
  cn::Monitor m;
  m.log_all = false;
  std::vector<uint8_t> p = {0x00, 0x02, 0x10, 0x84};
  const Frame a = mk(0x01, 0xFF, 0x02, 0, 0, 0, 0x02, 0x87, 0x20, p, 1000000);
  CHECK(!m.repeat_frame_(a));   // first sighting is logged
  CHECK(m.repeat_frame_(a));    // identical payload is suppressed
  p[3] = 0x85;
  const Frame b = mk(0x01, 0xFF, 0x02, 0, 0, 0, 0x02, 0x87, 0x20, p, 2000000);
  CHECK(!m.repeat_frame_(b));   // changed payload is logged
  const Frame other = mk(0x02, 0xFF, 0x02, 0, 0, 0, 0x02, 0x87, 0x20, p, 3000000);
  CHECK(!m.repeat_frame_(other));  // same payload to another address is its own key
  CHECK(!m.repeat_line_(1, "HEAT", "50.0%") && m.repeat_line_(1, "HEAT", "50.0%"));
  CHECK(!m.repeat_line_(1, "HEAT", "0.0% (OFF)") && !m.repeat_line_(2, "HEAT", "0.0% (OFF)"));
  m.log_all = true;
  CHECK(!m.repeat_frame_(b) && !m.repeat_line_(1, "HEAT", "0.0% (OFF)"));
  // Payloads seen while ON are still remembered, so switching OFF compares with current data.
  m.log_all = false;
  CHECK(m.repeat_frame_(b));
  printf("log only changes ok\n");
}

int main() {
  test_log_only_changes();
  test_allow_list();
  test_captured_frames();
  test_silent_when_off();
  test_join_and_poll();
  test_thermostat_settings();
  test_requests();
  test_poll_lists();
  test_furnace_reads_decode();
  test_inter_packet_gap();
  test_join_backoff();
  test_monitor_hint();
  test_stale_request_hint();
  test_user_menu_decode();
  test_user_menu_fetch_expands_titles();
  test_humidification_status();
  test_thermostat_clock();
  test_hold_status();
  printf("DIAG_OK\n");
}
