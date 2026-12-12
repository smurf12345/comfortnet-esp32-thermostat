# ClimateTalk User Menu Capture: Amana Furnace and Thermostat

This reference decodes the ESPHome log captured on 2026-12-12. It is an
inventory of what the equipment returned, not an OEM explanation of every
abbreviation and not permission to change menu values.

## Capture scope and confidence

The node list reports coordinator type `02`, thermostat type `01`, and
diagnostic node type `1E`. The shared-data/identification responses identify
the furnace as `AMVM971205DNAA`, software `1.07`, serial `1612036387`.
No communicating outdoor unit was present.

Wildcard title requests returned these lists:

| Target node type | Returned Main Menu titles |
|---|---|
| `02` furnace/coordinator | `CONFIG`, `DIAG`, `IDENT`, `SETUP`, `STATUS`, `NON COMM` |
| `01` thermostat | `TSTAT MENU 1`, `TSTAT MENU 2` |

The capture contains duplicate menu responses (the same response can be seen
directly and again relayed by the coordinator). It also contains inconsistent
`node-type` labels on some decoded lines: a thermostat title list was also
logged as type `03`, and some furnace/thermostat menu replies are similarly
misattributed. For that reason, use the request target and the echoed Menu
File/Main/Sub fields in the response to interpret a result; do not treat every
`USER MENU node-type=` label as authoritative. Repeated identical responses
are listed once below.

`0456789012345`, `0XXXXXXX`, `0X`, and `0XXXXXXXXXXXX` are literal strings
reported in this capture. Where they conflict with the more complete
identification menu or the `0x8E` identification response, they are marked
uncertain rather than interpreted as actual equipment values.

## Reading the raw payload

A `USER MENU RAW` line is the ClimateTalk User Menu response payload, not the
entire RS-485 frame. Its first six bytes are:

| Byte(s) | Meaning |
|---|---|
| 0 | Menu File (`01` in this capture) |
| 1 | Main Menu number |
| 2 | Sub Menu number |
| 3-4 | Fetch offset, big-endian (`0000` here) |
| 5 | Requested maximum response bytes (`F0` = 240) |

The remaining bytes contain readable ASCII mixed with menu control tags.
The tags confirmed in these responses are:

| Tag | Displayed as | What can be concluded |
|---|---|---|
| `B6` / `B7` | paragraph boundaries | Separates menu title/paragraph text |
| `C2` / `C3` | cluster boundaries | Brackets a group of menu data |
| `E0` | spacing | Separator between text/options |
| `E1` | `[editable]` | Item is marked editable by the device |
| `E2` | `[auto]` | Item is marked automatic/read-only in the menu data |
| `E5` | `[editable concat]` | Editable concatenated option group |
| `E6` | `[auto advanced]` | Device marks this group auto-advanced |
| `E8` | `[selected]` | The following option is marked selected |
| `C5`, then `D5` / `DA` | refresh annotation | Capture decoder renders these as 5 s / 10 s refresh |

Other non-ASCII bytes, including `A0`, `A6`, and `A7` seen in some responses,
are not interpreted in this reference.

### Worked example: thermostat `N_TYPE`

Raw payload:

```text
01:01:00:00:00:F0:B6:54:53:54:41:54:20:4D:45:4E:55:20:31:B7:C2:E1:4E:5F:54:59:50:45:E8:32:E0:33:E0:34:E0:35:C3
```

Decoded:

```text
Menu File 01, Main Menu 01, Sub Menu 00, offset 0000, max 240
Title: "TSTAT MENU 1"
Editable item: "N_TYPE"
Options: 2 [selected], 3, 4, 5
```

`32` is ASCII `"2"`, `33` is `"3"`, etc. The bytes do not tell us what
`N_TYPE` means; in particular, do not assume it is a ClimateTalk node type.

### Worked example: furnace heat trim

Raw body:

```text
C2:E5:48:54:20:54:52:4D:E0:2D:31:35:25:E0:2D:31:32:25:E0:2D:39:25:E0:2D:36:25:E0:2D:33:25:E8:30:25:E0:33:25:E0:36:25:E0:39:25:E0:31:32:25:E0:31:35:25:C3
```

This reads as an editable option group labelled `HT TRM`, with choices
`-15%`, `-12%`, `-9%`, `-6%`, `-3%`, `0%` (selected), `3%`, `6%`, `9%`,
`12%`, and `15%`. `HT` and the exact effect of this trim are not confirmed by
the menu payload alone.

## Furnace menu inventory (target type `02`)

For each row, the menu value is the echoed Main/Sub pair. `AUTO` and `EDIT`
reflect the tags received from the equipment; they do not prove an item is
safe to write.

### Main 1: CONFIG

| Sub | Decoded content |
|---:|---|
| 0 | Title `CONFIG`; `HT STG MOD`, `INPUT RATE 120 KBTU`, `FAN HP 1` |
| 1 | `[auto] HT STG MOD` |
| 2 | `[auto] INPUT RATE 120 KBTU` |
| 3 | `[auto] FAN HP 1` |
| 4 | `[auto] FAULT 1`, followed by `0` and `0456789012345` |
| 5 | `[auto] FAULT 2`, followed by `0` and `0456789012345` |
| 6 | `[auto] FAULT 3`, followed by `0` and `0456789012345` |
| 7 | `[auto] FAULT 4`, followed by `0` and `0456789012345` |
| 8 | `[auto] FAULT 5`, followed by `0` and `0456789012345` |
| 9 | `[auto] FAULT 6`, followed by `0` and `0456789012345` |
| 10 | `[editable concat] CLR`, options `NO` (selected) and `YES` |

Submenus 4-10 look like diagnostic data despite being requested under Main 1
(`CONFIG`). Treat this association as observed but unexplained.

### Main 2: DIAG

This is the **Menu > ComfortNet User Menu > Indoor Unit > Diagnostics** page. It is
furnace node type `02`, Main Menu `2`, Sub Menu `0`; the **Fetch indoor diagnostic faults**
button requests this target and its Home Assistant entity displays the returned page.

| Sub | Decoded content |
|---:|---|
| 0 | Title `DIAG`; six fault rows and a `CLR NO YES` group |
| 1 | `[auto] FAULT 1 B4 MOTOR TRIPS` |
| 2 | `[auto] FAULT 2 B6 MOTOR VOLTS` |
| 3 | `[auto] FAULT 3 B4 MOTOR TRIPS` |
| 4 | `[auto] FAULT 4 B4 MOTOR TRIPS` |
| 5 | `[auto] FAULT 5 B6 MOTOR VOLTS` |
| 6 | `[auto] FAULT 6 B4 MOTOR TRIPS` |
| 7 | `[editable concat] CLR NO YES` (no selected marker in this sub-menu reply) |
| 8 | `[auto] MOD NUM 0456789012345` |
| 9 | `[auto] SER NUM 0456789012345` |
| 10 | `[auto] SOFTWARE 0456789012345` |

The clear option may alter/clear diagnostic history. Do not test its `YES`
option. The `MOD NUM`/`SER NUM`/`SOFTWARE` strings conflict with the explicit
identification data below and should not be used as device identity.

### Main 3: IDENT

This is the furnace identification page at **Menu > ComfortNet User Menu > Indoor Unit >
Identification**. The diagnostic node requests furnace node type `02`, Main Menu `3`, Sub Menu `0`;
the `MOD NUM`, `SER NUM`, and `SOFTWARE` menu values are exposed as separate Home Assistant text
entities. Some received frames report node type `01` for this page; both `01` and `02` responses are
recognized by the identification parser.

| Sub | Decoded content |
|---:|---|
| 0 | Title `IDENT`; model `AMVM971205DNAA`, serial `1612036387`, software `1.07` |
| 1 | `[auto] MOD NUM AMVM971205DNAA` |
| 2 | `[auto] SER NUM 1612036387` |
| 3 | `[auto] SOFTWARE 1.07` |
| 4 | `[editable concat] HT TRM`, `-15%` through `15%`; `-15%` selected |
| 5 | `[editable concat] HT ON`, `5, 10, 15, 20, 25, 30`; `5` selected |
| 6 | `[editable concat] HT OFF`, `30, 60, 90, 120, 150, 180`; `30` selected |
| 7 | `[editable] HT ADJ`, `1, 2, 3, 4`; `1` selected |
| 8 | `[auto] MODE 0XXXXXXX` |
| 9 | `[auto] CFM 0X` |
| 10 | `[editable concat] CL KBTU`, `18, 24, 30, 36, 42, 48, 60`; `18` selected |

Submenus 4-10 look like setup/status values, not identification. This is
another example where the returned sub-menu content does not obviously match
the Main Menu title.

### Main 4: SETUP

This is the furnace **Menu > ComfortNet User Menu > Indoor Unit > Set-Up** page, target node type
`02`, Main Menu `4`, Sub Menu `0`. The diagnostic-node **Fetch indoor unit set-up** button reads it
on demand. Home Assistant Select entities show the selected value and expose the captured choices
as their options. `HT TRM` is explicitly in percent; units for `HT ON`, `HT OFF`, and `HT ADJ` are
not identified by the menu capture.

| Sub | Decoded content |
|---:|---|
| 0 | Title `SETUP`; HT trim `0%`, HT ON `20`, HT OFF `120`, HT ADJ `2` selected |
| 1 | `[editable concat] HT TRM`, `-15%` through `15%`; `0%` selected |
| 2 | `[editable concat] HT ON`, `5, 10, 15, 20, 25, 30`; `20` selected |
| 3 | `[editable concat] HT OFF`, `30, 60, 90, 120, 150, 180`; `120` selected |
| 4 | `[editable] HT ADJ`, `1, 2, 3, 4`; `2` selected |
| 5 | `[auto] MODE 0XXXXXXX` |
| 6 | `[auto] CFM 0X` |
| 7 | `[editable concat] CL KBTU`, `18, 24, 30, 36, 42, 48, 60`; `18` selected |
| 8 | `[editable concat] CL TRM`, `-15%` through `15%`; `0%` selected |
| 9 | `[editable concat] CL PRFL`, `A, B, C, D`; `A` selected |
| 10 | `[editable concat] CL ON`, `5, 10, 20, 30`; `5` selected |

The captured Main 4/Sub 0 overview reports different heat selections from
Main 3/Sub 4-7, and later cooling selections are also reported under more than
one Main Menu. Confirm these values against the physical thermostat and
equipment before using them as settings.

### Main 5: STATUS

This is the furnace **Menu > ComfortNet User Menu > Indoor Unit > Status** page, target node type
`02`, Main Menu `5`, Sub Menu `0`. **Fetch indoor unit Status Menu** reads it on demand. The `MODE`
value is exposed as text and the `CFM` value as a sensor with the `CFM` unit.

| Sub | Decoded content |
|---:|---|
| 0 | Title `STATUS`, refresh 5 s; `[auto] MODE FAN` and `[auto] CFM 550` |
| 1 | `[auto] MODE FAN` |
| 2 | `[auto] CFM 550` |
| 3 | `[editable concat] CL KBTU`, options `18..60`; `18` selected |
| 4 | `[editable concat] CL TRM`, `-15%` through `15%`; `0%` selected |
| 5 | `[editable concat] CL PRFL`, `A, B, C, D`; `A` selected |
| 6 | `[editable concat] CL ON`, `5, 10, 20, 30`; `5` selected |
| 7 | `[editable concat] CL OFF`, `30, 60, 90, 120`; `30` selected |
| 8-10 | Requests are present in the capture; no decoded response appears before it ends |

`MODE FAN` and CFM are a plausible live-status view, but compare them with
furnace `0x82` telemetry before treating them as authoritative sensors.

### Main 6: NON COMM

This is the furnace **Menu > ComfortNet User Menu > Indoor Unit > Non-CT Air Conditioner** page,
target node type `02`, Main Menu `6`, Sub Menu `0`. **Fetch Non-CT air conditioner menu** reads it
on demand. The five selected values are separate read-only Select entities with the captured choices
available in their options. `CL KBTU` is represented in kBTU and `CL TRM` in percent; units for
`CL ON` and `CL OFF` are not present in the capture and are left unspecified.

| Sub | Decoded content |
|---:|---|
| 0 | Title `NON COMM`; CL KBTU `48`, CL TRM `0%`, CL PRFL `A`, CL ON `5`, CL OFF `30` selected |
| 1 | `[editable concat] CL KBTU`, `18, 24, 30, 36, 42, 48, 60`; `48` selected |
| 2 | `[editable concat] CL TRM`, `-15%` through `15%`; `0%` selected |
| 3 | `[editable concat] CL PRFL`, `A, B, C, D`; `A` selected |
| 4 | `[editable concat] CL ON`, `5, 10, 20, 30`; `5` selected |
| 5 | `[editable concat] CL OFF`, `30, 60, 90, 120`; `30` selected |
| 6-10 | Requests are present in the capture; no decoded response appears before it ends |

Cooling-related values repeat across Main Menus 3-6. Their titles and observed
values are recorded literally; the meaning of `NON COMM`, `CL PRFL`, and each
setting's effect needs equipment/manual confirmation.

## Thermostat menu inventory (target type `01`)

### Main 1: TSTAT MENU 1

| Sub | Decoded content |
|---:|---|
| 0 | Title `TSTAT MENU 1`; `[editable] N_TYPE`, options `2, 3, 4, 5`; `2` selected |
| 1 | Same `N_TYPE` options and selected value |
| 2 | `[auto] RUNTIME 0XX MINUTES` |
| 3 | `[auto] NAME 0XXXXXXXXXXXX` |
| 4 | `MM3-SM1`, then three `[auto advanced]` entries named `MM3SM1-CH1CHILD 1` through `CH3CHILD 3` |
| 5 | `MM3-SM2`, then three `[auto advanced]` child entries |
| 6 | `MM3-SM3`, then four `[auto advanced]` child entries |
| 7 | `[editable concat] MM4SM1`, options `CH1, CH2, CH3`; `CH1` selected |
| 8 | `[editable concat] MM4SM2`, options `CH1, CH2, CH3`; `CH1` selected |
| 9 | `[editable concat] MM4SM3`, options `CH1, CH2, CH3`; `CH1` selected |
| 10 | `[editable] MM5-SM1`, options `CH1, CH2, CH3`; `CH1` selected |

The `MMn-SMn-CHn` strings look like internal hierarchy/debug labels. The
capture does not explain what `N_TYPE`, `CH1`, or these `MM`/`SM` labels mean.

### Main 2: TSTAT MENU 2

This is the thermostat's own Main Menu `2` and is distinct from furnace node type `02`
Main Menu `2: DIAG` above. The latter is the Indoor Unit > Diagnostics page.

| Sub | Decoded content |
|---:|---|
| 0 | Title `TSTAT MENU 2`, refresh 10 s; `[auto] RUNTIME 0 MINUTES`, `[auto] NAME INDOOR FURNACE` |
| 1 | `[auto] RUNTIME 0 MINUTES` |
| 2 | `[auto] NAME INDOOR FURNACE` |
| 3 | `MM3-SM1`, then three `[auto advanced]` child entries |
| 4 | `MM3-SM2`, then three `[auto advanced]` child entries |
| 5 | `MM3-SM3`, then four `[auto advanced]` child entries |
| 6 | `[editable concat] MM4SM1`, options `CH1, CH2, CH3`; `CH1` selected |
| 7 | `[editable concat] MM4SM2`, options `CH1, CH2, CH3`; `CH1` selected |
| 8 | `[editable concat] MM4SM3`, options `CH1, CH2, CH3`; `CH1` selected |
| 9 | `[editable] MM5-SM1`, options `CH1, CH2, CH3`; `CH1` selected |
| 10 | `[editable] MM5-SM2`, options `CH1, CH2, CH3`; `CH1` selected |

The menu reports `RUNTIME 0 MINUTES`; this may be a current runtime value, not
a configurable setting. `NAME INDOOR FURNACE` is the current label/value
reported by the thermostat.

## Using this to build the Home Assistant project

### What we can build now

- A **read-only menu browser**: choose target, Main Menu, and Sub Menu; show
  the menu's title, text, option list, and selected marker.
- A dashboard that combines menu/configuration information with existing live
  `0x82` status data (setpoints, humidity, operating mode, fan and demand).
- A readable view of furnace identity and the `STATUS` menu values, provided
  we compare them with the existing status telemetry.

The menu payload contains logical text and menu tags, not pixel coordinates,
fonts, icons, screen transitions, or a full image of the thermostat display.
So Home Assistant can present the same information and choices, but an exact
visual replica is not established by this capture.

### What still needs to be learned

1. **Verify labels and abbreviations.** Compare one menu at a time with the
   physical thermostat screen and the furnace/thermostat installation manuals.
   Record what changes when the physical display navigates to each item.
2. **Resolve duplicate/misattributed replies.** Correlate each `C1` response
   with the outstanding `(target, main, sub, offset)` request and de-duplicate
   direct/relayed copies before presenting a menu tree.
3. **Parse structured CTUM data.** Keep paragraph/cluster boundaries,
   attributes, selected option, refresh tags, and raw bytes rather than
   collapsing everything to one display string.
4. **Compare menu values with live telemetry.** A menu marked `[auto]` is a
   menu attribute, not automatically a reliable live sensor. `STATUS` should
   be checked against `0x82` before using it for automations.
5. **Keep writes disabled while exploring.** The log includes editable
   settings and `CLR NO YES`; the latter could clear fault history. The
   `0x42` menu-update command is not implemented. Do not infer a safe write
   payload from the display text alone.

The payload parser can decode known ASCII and control tags now. Unknown bytes
should be retained and compared across captures; they should not be assigned
meaning solely because they appear near a familiar label.
