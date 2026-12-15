# Diagnostic bus node: reading and opt-in setting changes without replacing the thermostat

`diagnode/goodman-diagnode-atoms3.yaml` is the sniffer plus an optional **bus node**. The node joins the
ComfortNet network *next to* your real thermostat as a **Diagnostic Device** (ClimateTalk node type `1E`)
and asks the thermostat for its status on a timer. A separate, default-OFF write gate exposes a small
set of thermostat setting commands. The node does not replace the real thermostat:

- room humidity and heat/cool setpoints as the thermostat reports them;
- raw room-temperature status bytes (the scale is not confirmed, so the numeric sensor stays
  unavailable until calibrated against the thermostat display).

Your thermostat keeps running the equipment. Polling is read-only; setting writes require their own
explicit switch and are restricted to narrowly allow-listed commands.

> **Status: experimental.** The network layer is the one the thermostat firmware in this repo uses, and
> it matches the join and poll traffic captured from a live Amana gas furnace byte for byte. What has
> **not** been seen yet on real equipment is how a furnace control treats a node of type `1E`. The
> staged bring-up below finds that out one step at a time, and every step can be undone with a switch.

## What it can and cannot send

Unlike the sniffer, this firmware has a UART TX pin. What it is able to put on the bus:

| Frame | When |
|---|---|
| Discovery reply (`F9`), Set Address acknowledgement (`FA`) | joining, only after the coordinator's own discovery broadcast |
| ACK (class `A0`) | ~105 ms after a poll or a data frame addressed to it |
| Node ID (`FB`), node list echo (`94`), `85`, shared-data echo (`FD`) | only as answers to the coordinator's questions |
| Get config (`01`) / get status (`02`), empty payload, to the coordinator, routed to node type `01` | only with the poll switch ON: once after joining, then status every poll interval and config hourly |
| Set-control command (`03`), to the coordinator, routed to node type `01` | only when **Thermostat: allow setting writes** is ON, and only for the settings below; followed by a get-status (`02`) to check it |
| User-menu fetch (`41`), wildcard or specific Main Menu | read-only; supports thermostat `01`, furnace `02`, air-handler `03`, and heat-pump `05` node types. With the poll switch ON, furnace menus `1`–`6` are read once after joining, the Status Menu (`5`) every poll interval, and the CONFIG and DIAG menus (`1`, `2`) hourly |

**Fetch all user menus** requests the wildcard title list from each supported node type. For every
returned title, the diagnostic node then requests Main Menus `01` through the count of titles found
(up to the protocol's 10-menu limit), probing Sub Menu `00` through `0A` for each one. The scan is
read-only and yields to the scheduled reads, which always go first. A non-existent submenu
may take up to 20 seconds to time out, so a complete scan can take several minutes.

Each `C1` response is decoded and retained in RAM by node type, Main Menu, Sub Menu, and fetch offset.
Select the target, Main Menu, and Sub Menu to view the retained decoded text in **Selected user menu**.
The single-menu button requests exactly those selected values. The capture is not persistent across
reboot. To save/share it, download the ESPHome log and include both `USER MENU ... decoded:` and
`USER MENU RAW ...` lines; the raw line contains the complete response payload in hex and can be used
to refine the parser. Offset-based pagination is not automated. The firmware does not send menu-update
(`42`) commands.

The **Menu > ComfortNet User Menu > Indoor Unit > Diagnostics** screen is furnace
node type `02`, Main Menu `2`, Sub Menu `0`. **Fetch indoor diagnostic faults** requests that page
read-only on demand; its latest decoded response appears in **Indoor unit diagnostic faults**. The
response includes the six fault entries and a clear option, but the diagnostic node does not select
or send that option. The entity is empty until a response arrives and the latest response is retained
in RAM until reboot. This menu fetch is distinct from the passive `0x86` **Fault history** entity.

The next menu, **Menu > ComfortNet User Menu > Indoor Unit > Identification**, is furnace node type
`02`, Main Menu `3`, Sub Menu `0`. **Fetch indoor unit identification** requests that page read-only.
Its `MOD NUM`, `SER NUM`, and `SOFTWARE` values populate the separate **Indoor unit menu model number**,
**Indoor unit menu serial number**, and **Indoor unit menu software version** entities. These are
empty until a menu response arrives and retain the latest values in RAM until another response or
reboot. They are separate from the indoor-unit identity entities populated by the `0x8E`
identification response. Some captures label this returned page as node type `01`; the menu decoder
accepts either `01` or `02` for this identification page so the parsed values still populate the
entities.

**Menu > ComfortNet User Menu > Indoor Unit > Set-Up** is furnace node type `02`, Main Menu `4`,
Sub Menu `0`. **Fetch indoor unit set-up** requests that page read-only. Four template Select
entities report the currently `[selected]` value, and their options are the choices listed in the
menu reply itself (see *Menu-driven select options* below). The `HT TRM` choices explicitly include `%`. The capture does not state
units for `HT ON`, `HT OFF`, or `HT ADJ`, so those values are kept unitless rather than guessed.
Selecting an option in Home Assistant does not send a menu write.

**Menu > ComfortNet User Menu > Indoor Unit > Status** is furnace node type `02`, Main Menu `5`,
Sub Menu `0`. **Fetch indoor unit Status Menu** reads it on demand. **Indoor unit Status Menu mode**
reports the observed `MODE` value (`FAN`), and **Indoor unit Status Menu CFM** reports `CFM` as an
airflow measurement.

**Menu > ComfortNet User Menu > Indoor Unit > Non-CT Air Conditioner** is furnace node type `02`,
Main Menu `6`, Sub Menu `0`. **Fetch Non-CT air conditioner menu** reads it on demand. Five read-only
Select entities expose the selected `CL KBTU`, `CL TRM`, `CL PRFL`, `CL ON`, and `CL OFF` values;
their options are the choices from the menu reply. `CL KBTU` is shown in kBTU and `CL TRM`
in percent. The capture does not identify units for `CL ON` or `CL OFF`, so those remain unitless.
Selecting an option in Home Assistant does not send a menu write.

**Menu-driven select options.** Each editable menu item arrives as its label, every choice, and an
`E8` marker before the configured one. The node takes the Select's options from that list
(`ctd::menu_select()` in `components/comfortnet_diag/menu_select.h`); the `options:` in the yaml are
only the fallback used before any reply. Home Assistant reads a Select's options only when it
connects, and ESPHome cannot push a changed list to a connected client, so a list that differs from
what Home Assistant last saw is applied on the node at once and saved to flash, and reaches Home
Assistant at its next reconnect (restart the node or reload the ESPHome integration). Saved lists
are restored at boot, so after that they are present from startup. Until then Home Assistant shows
a selected value outside its old list as unknown.

For a human-readable inventory of the captured furnace and thermostat menus, decoded payload examples,
and current interpretation caveats, see [USER_MENUS.md](USER_MENUS.md).

Every frame is checked against `allowed_out()` again immediately before transmission. For message `03`,
the allow-list requires the coordinator as destination, routing by node type to the thermostat
(`02 01 00`), this node's source type, the exact three-byte payload `<cmd> 00 <value>` and a valid
value. Equipment demand commands and all other command IDs (including `5E`, which is not a CmdRef
command) are refused. See [PROTOCOL.md](PROTOCOL.md#thermostat-settings) for why the earlier
four-byte, sent-directly-to-the-thermostat form was wrong.

The exposed settings are:

| Home Assistant control | ClimateTalk command | Allowed value |
|---|---|---|
| Heat setpoint | `01` | `55..90 °F`, whole degrees |
| Cool setpoint | `02` | `60..90 °F`, whole degrees |
| System mode | `05` | Off `00`, Cool `01`, Auto `02`, Heat `03` |
| Permanent hold setpoint | `06` | heat limits in heat/auto-heat, cool limits in cool/auto-cool; refused while Off or before the first status |
| button **Thermostat: resume schedule** | `08` | `00` only (hold off); a hold and a resume still waiting to be sent cancel each other, the later one wins |
| Fan mode | `07` | Auto `07 00 00`; On `07 00 01 32` (with the 25 % demand the thermostat itself uses) |

The limits are `HEAT_MIN_F`/`HEAT_MAX_F` and `COOL_MIN_F`/`COOL_MAX_F` in `comfortnet_diag.h` (keep the
YAML number limits in step). The thermostat does **not** apply its installer limits to network commands:
the malformed write of 2026-12-10 set 40 °F although the installer minimum is 55 °F. So the node's
limits must never be looser than the installer settings.

The heat and cool controls start without a value. A fresh
thermostat status report populates them with the current settings; Home Assistant
changes are shown optimistically and reconciled against the next status report.
Periodic template entities continue updating in Home Assistant, but identical
numeric and text states are filtered to avoid repeated state logs. Time-based
metrics can still change while the bus is quiet.
Reported values within the Fahrenheit control ranges populate the entities even
if the thermostat's configuration reply omits its scale byte. If the scale is
unknown, setpoint writes proceed as Fahrenheit only when the write gate is ON,
and log that assumption; a confirmed Celsius scale still blocks them.
The same status report updates the system-mode and fan-mode controls. Auto heat
and auto cool are represented as `Auto`; backup heat and occupied-on fan status
are displayed as read-only options because those values are outside the write
allow-list.

Setpoint writes are rejected if the thermostat reports Celsius. When its scale is unknown, the
operator's Fahrenheit assumption is used only after enabling the write gate. Commands are sent one
at a time in response to a poll, and are not replayed after a rejoin or reboot.

Each setting is checked:

1. The coordinator link-ACKs the `03`.
2. The thermostat's `83` reply is relayed back. It may be an echo, the command code alone, or `AC 06`;
   anything else is logged as a warning.
3. The node then requests thermostat status. It does this even with the poll switch OFF, and also
   10 s after the ACK if no `83` arrives.
4. The status that comes back is compared with the value sent. For `06`, the working setpoint must
   equal the value and the Permanent Hold bit must be set. For `08`, neither the permanent nor the
   temporary hold bit may be set. The log shows
   `thermostat setting 01 = 64 confirmed by its status` or
   `thermostat setting 01: sent 64, but its status reports 40`.
5. No other setting is sent until that check is done or has timed out (60 s, logged as
   "no thermostat status arrived").

**Bus node: log summary** counts `confirmed`, `mismatched` and `unverified`.

More built-in manners:

- **Silent by default.** "Join network", polling, and setting writes are OFF after the first flash.
  The setting-write switch is forced OFF after every reboot. With "join network" OFF the firmware is
  the sniffer.
- **Never the thermostat's address.** If the coordinator offers address `01`, the node refuses it.
- **Never a thermostat.** The node type is fixed at compile time to `1E` (or `1D`, gateway); anything
  else fails to build. It only answers a discovery meant for any node (filter `00`) or for its own type,
  so it stays out of the way while the furnace is looking for its thermostat after a power cycle.
- **Gives up politely.** 8 discovery replies in a row without an address: stops answering discovery
  for 10 minutes. 3 thermostat reads in a row without an answer: stops asking for 10 minutes.
- **One request at a time.** Every read waits for our next poll, and a new one is only sent once
  the previous one is answered or has timed out (20 s).
- **Listens before talking.** Every packet waits until the bus has been quiet for 100 ms (the
  CT-485 minimum inter-packet delay). If that has not happened within 300 ms of the due time, the
  reply is skipped rather than squeezed in.

## Flashing

The yaml uses the same device name as `sniffer/goodman-sniffer-atoms3.yaml`, so installing it over the
air on the same AtomS3 is an in-place upgrade: wiring, secrets and all existing Home Assistant entities
stay. Installing the sniffer yaml again takes you back to a firmware that cannot transmit at all.

After flashing, the log shows once:

```
[diag] ComfortNet diagnostic node (type 1E) on UART2 TX=GPIO6 RX=GPIO5. Silent until switched on; thermostat setting writes require their separate switch.
```

## Staged bring-up

Pick a mild day, with the system idle or in a normal run, and stay near the thermostat. Keep the
ESPHome log open for each stage.

### Stage 0: flash and compare (both switches OFF)

Leave it for 10 minutes. Everything should look exactly like the sniffer: **Bus bad frames** not
climbing, **Thermostat answering polls** ON, **Bus node status** = `off (listening only)`.

### Stage 1: join (turn on "Bus node: join network")

Within about 15 seconds (the furnace broadcasts discovery every ~13 s) expect:

```
[diag] coordinator discovery broadcast, node-type filter 00
[diag] answered discovery, waiting for an address
[diag] JOINED as address 03 subnet 02, session 1E:..
```

Then leave it for 15 minutes and check:

| Check | Good |
|---|---|
| **Bus node joined** | ON, **Bus node address** stable (e.g. 3) |
| **Bus node last polled** | resets every few seconds, never near 30 |
| **Thermostat answering polls** | stays ON |
| **Thermostat polls unanswered**, **Bus bad frames** | not climbing faster than before |
| Thermostat display | no communication error, no "searching" screen |
| Heating / cooling | a call started at the thermostat still starts and stops normally |

Press **Bus node: log summary** for the counters (`polls`, `acks`, `late`, `busy`, `unhandled`).
`late` and `busy` should stay at or near 0.

What else can happen here:

- `no Set Address after discovery reply`, eight times, then `not answering discovery for 10 min`:
  this furnace does not hand out an address to a diagnostic device. Nothing was changed on the bus.
  Turn the switch OFF and open an issue with the log; node type `1D` (`node_type: 0x1D` under
  `comfortnet_diag:`) is the next thing to try.
- `join attempt reset: coordinator offered the thermostat's address 01; refused`: same, turn it OFF
  and report it.
- `message XX (.. bytes) from coordinator: ACKed, no reply known`: the furnace asked the node something
  this firmware has no answer for. It was acknowledged; note the message type and send the log.
- The thermostat shows an error or drops off: **turn the switch OFF** (see "Backing out").

### Stage 2: read (turn on "Bus node: poll thermostat status")

At least 15 seconds after joining (or when the switch is turned ON), the node **primes**: it reads
everything it feeds once, one request at a time, so every entity gets a value:

| Order | Request | Fills |
|---|---|---|
| 1 | thermostat config (`01` / `81`) | display scale |
| 2 | thermostat status (`02` / `82`) | room temperature + humidity, setpoints, system/fan mode, clock |
| 3 | furnace status (`02` / `82`, node type `02`) | blower fan mode, current CFM, heat/cool demand + actual, faults |
| 4 | furnace menu `5` (Status Menu) | Status Menu mode, Status Menu CFM |
| 5 | furnace config (`01` / `81`, node type `02`) | heat / cool stages, furnace BTU output, blower max airflow |
| 6 | furnace menu `2` (DIAG) | Indoor unit diagnostic faults |
| 7 | furnace menu `3` (identification) | menu model / serial number / software version |
| 8 | furnace menu `1` (CONFIG) | input rate, heat stages, fan HP |
| 9 | furnace menu `4` (set-up) | HT trim / ON / OFF / adjustment |
| 10 | furnace menu `6` (Non-CT AC) | CL kBTU / trim / profile / ON / OFF |

After that, every **Bus node: poll interval** it reads the values that change while the system runs:
thermostat status, furnace status and furnace Status Menu. Hourly it re-reads thermostat config,
furnace config and furnace menus `1` and `2`. The thermostat on this bus never asks the furnace for
its own config or status, so without these reads the sniffer never sees them. An unanswered
furnace read is skipped, like a menu: it does not count towards the request pause. There is no blower
RPM entity: the ECM motor is not a bus node here, and no furnace message carries RPM. Identification, set-up and Non-CT AC values only change when someone edits them, so
they are read at priming only (press their **Fetch** button to refresh). The lists are
`PRIME_REQUESTS`, `FAST_REQUESTS` and `SLOW_REQUESTS` in `components/comfortnet_diag/comfortnet_diag.h`.
Example log:

```
[cn.frame] ... <<< FF:03:02:02:01:00:1E:01:20:00:68:A5     configuration request (address 03)
[cn] THERMOSTAT CONFIG: display scale fahrenheit
[cn.frame] ... <<< FF:03:02:02:01:00:1E:02:20:00:64:A8     status request
[cn] THERMOSTAT STATUS: display raw 0x4004 (fahrenheit) rh 41% setpoints heat 68 cool 75 ...
[cn] THERMOSTAT STATUS raw p[8..15]=44:40:04:44:49:02:13:2D display MDI[7..8]=40:04 time MDI[12..13]=13:2D
```

The humidity and setpoint **(via stat)** sensors fill in. The selected display scale and raw display
word are exposed separately; room temperature remains unavailable until its encoding is confirmed
against the thermostat display. In this example `p[14..15]` (`13:2D`) is 19:45, not temperature.
Values expire after two poll intervals and clear immediately when polling is switched off.
**Thermostat read requests answered** counts every answered read (thermostat and furnace menus),
while **Thermostat status age** tracks only thermostat status replies.

Three outcomes are possible, and the node tells them apart:

1. **Answered and relayed to us**: `answered` counts up. Done.
2. **Answered on the bus, not relayed**: the thermostat's `82` goes to the coordinator and stops there.
   The monitor decodes it anyway, so the sensors still work; the log says so once
   (`... the coordinator does not relay the answer to us (values still decoded)`).
3. **Not answered** (`no answer to request 02 for node type 01`, or `coordinator answered our 02 with
   15`): after three in a row the node pauses requests for 10 minutes (then primes again) and the
   status shows `joined as 03 (requests paused)`. Unanswered furnace menus do not count towards this. Turn the poll switch OFF and send the log with
   "Log every frame" ON; the frames around the request show what the furnace did with it.

Once it works, set **Bus node: poll interval** to taste (15 to 600 s, default 60).

### Stage 3: setting writes (optional; test one change at a time)

Keep the thermostat nearby and the logs open. First verify the displayed scale is `fahrenheit`,
the node is joined, and a normal status poll is being answered. Turn on **Thermostat: allow setting
writes**, then change exactly one setting. Start with a no-op: set the heat setpoint to the value the
thermostat already reports. That proves the routing (coordinator ACK, relayed `83`, "confirmed by its
status") without changing anything. Then try a one-degree change. Check the physical thermostat display
before testing another command. The write switch is forced OFF on reboot; turn it OFF immediately if the
log shows a mismatch, or the thermostat does not show the expected setting.

Suggested order, with the result to look for in the log after each step:

| Step | Do | Expect |
|---|---|---|
| 1 | Heat setpoint = current value (no-op) | `thermostat setting 01 = N confirmed by its status` |
| 2 | Heat or cool setpoint ±1 °F | confirmed; the thermostat display changes |
| 3 | System mode, one option at a time | confirmed; `op=` in the status line (Auto shows as 2 or 4) |
| 4 | Fan mode On, then Auto | confirmed; the thermostat sends `FAN mode=manual 25.0%`, then `0.0%`; status shows `fan-manual=on`, then `auto` (`fan-setting` stays 0 on the CTK) |
| 5 | System in Heat or Cool. Permanent hold = current working setpoint | confirmed; **Thermostat hold (via stat)** = `permanent`, `hold=permanent` in the log |
| 6 | **Thermostat: resume schedule** | confirmed; hold = `none`, and the setpoint follows the schedule again |

Do not use the write switch for equipment demands.

## Backing out

In order of preference:

1. **"Thermostat: allow setting writes" OFF**, then **"Bus node: join network" OFF.** The node stops
   transmitting immediately. To the furnace that
   looks like a device that was unplugged: its polls to that address go unanswered, which it
   already lives with for every unused address it probes.
2. **Unplug the AtomS3** (or pull the RS-485 base's A/B wires). Same effect.
3. If the thermostat still shows a communication problem afterwards: **power-cycle the furnace**
   (service switch off, 30 s, on). It rebuilds its node list from scratch and finds only the
   thermostat.
4. To make it impossible again, flash `sniffer/goodman-sniffer-atoms3.yaml`.

The switch states are remembered across restarts of the ESP32 (ESPHome stores them about a minute
after a change), so a node that was joined rejoins after a reboot or an OTA update, and a node that
was switched OFF stays OFF.

## Entities added on top of the sniffer

| Entity | Meaning |
|---|---|
| switch **Bus node: join network** | OFF = silent. ON = join and answer polls |
| switch **Bus node: poll thermostat status** | ON = prime once, then read thermostat status + furnace Status Menu every interval |
| switch **Thermostat: allow setting writes** | default OFF (including after reboot); gates all thermostat settings |
| number **Bus node: poll interval** | seconds between the fast reads (15 to 600) |
| numbers/selects **Thermostat: … command** | heat/cool setpoints, permanent hold setpoint (shows the working setpoint), system/fan modes |
| button **Thermostat: resume schedule** | cancel a hold (`08 00 00`); needs the write switch ON |
| text **Thermostat hold (via stat)** | `permanent` / `temporary` / `startup` / `programmable` / `none`, from status byte 15 |
| button **Bus node: rejoin network** | drop the address and join again (also ends a join pause) |
| button **Bus node: log summary** | one log line with all node counters |
| button **Fetch all user menus** | fetch wildcard titles and then each numbered Main Menu/Sub Menu |
| select **User menu: target**, numbers **User menu: main menu / sub menu**, button **Fetch selected user menu** | request one target's wildcard list (`main=0`, `sub=0`) or a selected Main Menu/Sub Menu (`1..10`) |
| text sensor **Selected user menu** | decoded response retained for the selected target, Main Menu, and Sub Menu |
| button **Fetch indoor diagnostic faults**, text sensor **Indoor unit diagnostic faults** | fetch furnace menu `02/2/0` on demand and show its latest decoded fault entries |
| button **Fetch indoor unit identification** | fetch furnace menu `02/3/0` on demand |
| text sensors **Indoor unit menu model number / serial number / software version** | separate values parsed from furnace menu `02/3/0`; distinct from `0x8E` identity |
| button **Fetch indoor unit set-up** | fetch furnace menu `02/4/0` on demand |
| selects **Indoor unit HT trim / HT ON / HT OFF / HT adjustment** | selected values from furnace menu `02/4/0`; options come from the menu reply (saved in flash) |
| button **Fetch indoor unit Status Menu** | fetch furnace menu `02/5/0` on demand |
| text sensor **Indoor unit Status Menu mode**, sensor **Indoor unit Status Menu CFM** | `MODE` text and CFM from furnace menu `02/5/0` |
| button **Fetch Non-CT air conditioner menu** | fetch furnace menu `02/6/0` on demand |
| selects **Non-CT AC CL KBTU / CL trim / CL profile / CL ON / CL OFF** | selected values from furnace menu `02/6/0`; options come from the menu reply (saved in flash) |
| text sensor **Bus node status** | `off (listening only)`, `answering discovery`, `joined as 03`, `join paused ...` |
| binary sensor **Bus node joined** | has an address and is being polled |
| sensors **Bus node address / last polled / polls answered / reply time (avg)** | health of our own node |
| sensors **Thermostat read requests answered / failed**, **Thermostat status age** | health of the polling |
| sensor **Thermostat display temperature (raw)** and text sensor **Thermostat display scale** | raw MDI word and selected Fahrenheit/Celsius setting; not a calibrated room-temperature value |
| text sensors **Indoor unit model number / serial number** | separate values from the indoor unit's identification response (`0x8E`) |

## Testing without a furnace

`tests/diag_test.cpp` plays the coordinator against the node logic on a PC, using frames captured from
the live bus: join, refusal of address `01`, poll timing, status requests, timeouts/pauses, exact setting
frames, the default-off gate, and allow-list rejection cases. Run it with `sh tests/run_tests.sh` (needs `g++`).
