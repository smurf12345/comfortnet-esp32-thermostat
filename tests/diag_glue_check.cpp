// Compile-only check of the ESP32 glue in comfortnet_diag.h: every ctd:: call
// used by diagnode/goodman-diagnode-atoms3.yaml.
bool g_show_frames = false;
#include "esphome_log.h"
#include <cmath>
#include <string>
#include "../components/comfortnet_diag/comfortnet_diag.h"

void yaml() {
  ctd::start(std::string("auto"));
  ctd::set_enabled(true);
  ctd::set_requests_enabled(false);
  ctd::set_poll_interval_s(60.0f);
  ctd::service(std::string("12:00:00"), true);
  ctd::rejoin();
  ctd::summary();
  const bool j = ctd::joined();
  const std::string s = ctd::status() + ctd::mac_string();
  const float f = ctd::address() + ctd::seconds_since_poll() + ctd::polls_answered() + ctd::reply_time_ms() +
                  ctd::requests_answered() + ctd::requests_failed() + ctd::seconds_since_reply();
  (void)j; (void)s; (void)f;
  cn::monitor().mark("x");
  cn::monitor().summary(0);
}
