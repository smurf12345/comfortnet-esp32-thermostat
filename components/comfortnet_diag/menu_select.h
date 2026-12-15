#pragma once
// Read-only template Selects that mirror one editable user-menu item: the option
// list comes from the menu reply itself instead of being fixed in yaml.
//
// Home Assistant reads a Select's options only when it lists entities at API
// connect, and ESPHome has no way to push a changed list to a connected client.
// So each list learned from a reply is applied on the device at once (logs, web
// UI) and saved to flash; it is restored at boot, before Home Assistant connects.
// A brand-new list therefore reaches Home Assistant at its next reconnect (node
// restart or integration reload) and from then on at every boot.
//
// Builds against ESPHome 2025.5 (options are std::string) and 2026.x (options are
// const char * that must outlive the select; Select::state was removed).

#include <cstring>
#include <map>
#include <string>
#include <type_traits>
#include <vector>

#include "esphome/core/defines.h"
#include "esphome/core/log.h"
#include "esphome/core/optional.h"
#include "esphome/core/preferences.h"

#ifdef USE_SELECT
#include "esphome/components/select/select.h"

namespace ctd {

namespace menu_select_detail {

// Options joined by '\n'. Big enough for every furnace list seen so far
// (HT TRM, 11 choices, is ~45 bytes); a longer list is still shown, just not saved.
struct SavedOptions {
  char text[192];
};

struct SelectState {
  std::vector<std::string> shown;  // owns the strings the select's options point at
  esphome::ESPPreferenceObject pref;
  bool loaded = false;
};

inline std::map<const void *, SelectState> &states() {
  static std::map<const void *, SelectState> m;
  return m;
}

template<typename SelectT> bool options_equal(SelectT *sel, const std::vector<std::string> &shown) {
  const auto &current = sel->traits.get_options();
  if (current.size() != shown.size()) return false;
  for (size_t i = 0; i < shown.size(); ++i)
    if (shown[i] != current[i]) return false;
  return true;
}

// Points the select at state.shown. 2025.5 copies the strings; 2026.x keeps the
// pointers, which stay valid because state.shown is not touched until the next call.
template<typename SelectT> void apply(SelectT *sel, SelectState &state) {
  auto &traits = sel->traits;
  using Options = std::decay_t<decltype(traits.get_options())>;
  using Option = std::decay_t<decltype(traits.get_options()[0])>;
  if constexpr (std::is_same_v<Option, std::string>) {
    traits.set_options(state.shown);
  } else {
    std::vector<const char *> ptrs;
    ptrs.reserve(state.shown.size());
    for (const auto &s : state.shown) ptrs.push_back(s.c_str());
    Options copy;
    copy.assign_copy(ptrs.data(), ptrs.size());
    traits.set_options(copy);
  }
}

}  // namespace menu_select_detail

// For a template select lambda. `value` and `options` are the monitor's parsed menu
// item; `suffix` is appended to each for display (e.g. " kBTU"). Before any reply
// the saved (or yaml) options stay in place and nothing is published.
template<typename SelectT>
esphome::optional<std::string> menu_select(SelectT *sel, const std::string &value,
                                           const std::vector<std::string> &options, const char *suffix = "") {
  using namespace menu_select_detail;
  SelectState &state = states()[sel];

  if (!state.loaded) {  // first update runs right after boot, before the API connects
    state.loaded = true;
    state.pref = esphome::global_preferences->make_preference<SavedOptions>(sel->get_object_id_hash() ^ 0x4D454E55u);
    SavedOptions saved{};
    if (state.pref.load(&saved)) {
      saved.text[sizeof(saved.text) - 1] = '\0';
      std::vector<std::string> restored;
      const char *p = saved.text;
      while (*p) {
        const char *nl = std::strchr(p, '\n');
        const size_t n = nl ? size_t(nl - p) : std::strlen(p);
        if (n) restored.emplace_back(std::string(p, n) + suffix);
        p += n + (nl ? 1 : 0);
      }
      if (!restored.empty() && !options_equal(sel, restored)) {
        state.shown = std::move(restored);
        apply(sel, state);
        ESP_LOGD("diag", "menu select: restored %u saved options", unsigned(state.shown.size()));
      }
    }
  }

  if (options.empty()) return {};

  std::vector<std::string> shown;
  shown.reserve(options.size());
  for (const auto &option : options) shown.push_back(option + suffix);
  if (!options_equal(sel, shown)) {
    state.shown = std::move(shown);
    apply(sel, state);
    SavedOptions saved{};
    std::string joined;
    for (const auto &option : options) {
      if (!joined.empty()) joined.push_back('\n');
      joined += option;
    }
    if (joined.size() < sizeof(saved.text)) {
      std::memcpy(saved.text, joined.data(), joined.size());
      state.pref.save(&saved);
      ESP_LOGI("diag", "menu select: option list changed (%u choices); Home Assistant shows it after it next reconnects",
               unsigned(options.size()));
    } else {
      ESP_LOGW("diag", "menu select: option list too long to save (%u bytes); not kept across reboots",
               unsigned(joined.size()));
    }
  }

  if (value.empty()) return {};
  std::string current = value + suffix;
  if (sel->has_state()) {
    const auto index = sel->active_index();
    if (index.has_value()) {
      const auto shown_now = sel->at(*index);
      if (shown_now.has_value() && *shown_now == current) return {};
    }
  }
  return current;
}

}  // namespace ctd

#endif  // USE_SELECT
