# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ESPHome firmware for Goodman/Amana/Daikin ComfortNet (ClimateTalk CT-485) HVAC buses. This is the
user's fork: `origin` = github.com/smurf12345/comfortnet-esp32-thermostat (push to `main`), and
`upstream` = Fuzzy-Stingray's original. It contains three firmwares:

- `thermostat/`: a full replacement thermostat (node type `0x01`) on an M5Stack Dial. It was
  developed upstream on a heat pump + air handler system.
- `sniffer/`: a receive-only bus monitor (cannot transmit).
- `diagnode/`: the sniffer plus the experimental diagnostic bus node (`0x1E`). It has since moved
  to its own repo, `../comfortnet-bridge`, and **new diag-node work goes there**.

The user's own system is an Amana gas furnace (coordinator FF, node type 02) with a CTK thermostat at
01. Never join as node type `0x01` while the real thermostat is on the bus.

## Layout / architecture

- **Two copies of the monitor.** `components/comfortnet/comfortnet_monitor.h` (namespace `cn::`)
  is the external component used by the sniffer and diagnode YAMLs. `thermostat/comfortnet_monitor.h`
  is a separate, older copy used by the thermostat build and most host tests. Changing one does not
  change the other.
- `thermostat/comfortnet_node.h`: the thermostat network node (join script, ACK timing, rejoin). It
  sends control demands exactly as the CTK02 does (heat 0x64, cool 0x65, fan 0x66, backup 0x67,
  dehum 0x62; 0x60 = 6-minute timeout, refreshed every 5 min). Every frame passes `allowed_out()`.
- `thermostat/comfortnet_control.h` (namespace `ctl::`): pure C++ staging and safety logic. It
  turns ESPHome's `thermostat` climate decision into stage 1/2 demands (30 %/60 %), with changeover
  and sensor-timeout rules.
- `thermostat/goodman-thermostat.yaml` uses `esphome: includes:` (local headers). The sniffer and
  diagnode YAMLs use `external_components` from `github://smurf12345/comfortnet-esp32-thermostat@main`,
  so **local component edits are not built until pushed** (or build a scratch YAML copy with
  `source: {type: local, path: ../components}`). Delete `<yaml dir>/.esphome/external_components`
  to clear ESPHome's clone cache.
- `components/comfortnet_diag/`: the older diag-node copy (`comfortnet_diag.h`, `menu_select.h`
  bridging old and new select APIs, `feedback_number.h`).
- `tools/fake_air_handler.py`: plays the coordinator over a USB RS-485 adapter for bench tests
  (`py tools/fake_air_handler.py COM5 [--control] [--chaos] ...`; needs pyserial and a 1 ms FTDI
  latency timer).
- `docs/PROTOCOL.md` (what was learned from captures), `BRINGUP.md`, `DIAGNODE.md`,
  `USER_MENUS.md`, `HARDWARE.md`.

## Tests

`sh tests/run_tests.sh` builds and runs the host C++17 tests (`tests/stubs/` fakes ESP-IDF, FreeRTOS
and ESPHome logging). It hardcodes `g++`, which this machine doesn't have. Run the same steps with
`zig c++` instead, from `tests/`, for a single test:

```
zig c++ -std=c++17 -O1 -Wall -UNDEBUG -Istubs -include esphome_log.h -o build/stager_test.exe stager_test.cpp && ./build/stager_test.exe
```

`-UNDEBUG` matters, because zig defines NDEBUG at -O1 and `assert`s silently vanish. diag_test uses its
own CHECK macro, which exits on the first failure and prints DIAG_OK on success. `glue_check.cpp` /
`diag_glue_check.cpp` are compile-only checks of the YAML lambda glue. `node_sim.cpp` needs POSIX
`poll.h` and doesn't build on Windows.

ESPHome builds: the user flashes from the Home Assistant ESPHome add-on (much newer than any local
CLI), so a local compile passing doesn't prove the add-on build passes. Avoid APIs that newer ESPHome
deprecated.

## Protocol reference (local only)

`spec-ref/` (gitignored) is an indexed Markdown conversion of the 12 ClimateTalk 2.0 spec PDFs. Start
at `spec-ref/INDEX.md`; `lookup/` has node types, message types, commands, MDIs and table captions.
Use it before guessing protocol details. Don't open the source PDFs in `spec-ref/_build/pdf/`. Missing
figure details go in `_build/overrides/<doc>/figure-N.md`. The source is copyrighted: never commit or
push `spec-ref/`, and never link it from tracked docs. Rebuild with
`spec-ref/_build/.venv/Scripts/python -I spec-ref/_build/build.py`.
