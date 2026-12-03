# OBD2 PID selection and vehicle PID lists

**Status.** The supported feature is **generic (universal) OBD2 mode**: plug into any ISO 15765-4 (CAN) vehicle and
the logger finds what the vehicle supports and polls it (README, "OBD2 PID Polling"). Sections 1-3 below describe
that and how its PID selection can be extended. Sections 4-7 are **planning notes for future work: none of it is
implemented in the firmware**, and nothing in the firmware reads the files described there. Section 8 records
measurements of generic mode.

Contents: 1 how selection works; 2 adding a PID; 3 standard PID reference; 4 vehicle-specific PIDs from OBDb;
5 PID definition export; 6 profile upload; 7 other planned extras; 8 measured reference (Nissan Navara).

## 1. How PID selection works today (generic mode)

- The selectable PIDs are one table, `Obd2::DEFAULT_PIDS` in [include/obd2_request.h](include/obd2_request.h): PID,
  name and the size of the PID's value in bytes. Today: RPM `0C`, vehicle speed `0D`, coolant temperature `05`,
  throttle position `11`, intake air temperature `0F`, MAF `10`, intake manifold pressure `0B`, timing advance `0E`.
- `OBD2 PIDS` lists the table, `OBD2 SELECT <n>` / `OBD2 DESELECT <n>` toggle entry *n* (its 1-based position).
  The choice is one EEPROM bitmask byte (byte 68, bit *n*-1), so the table holds at most 8 entries. Byte 69 is
  the multi-PID flag (`OBD2 MULTI`). EEPROM bytes 70-95 are unused; 96-121 and 160-185 hold the filter lists.
- `rebuildObd2Requests()` in [src/USBtoCAN_Datalogger.ino](src/USBtoCAN_Datalogger.ino) turns the bitmask into the
  scanner's wanted list, in table order. The scanner ([include/obd2_scanner.h](include/obd2_scanner.h)) asks the
  vehicle which PIDs it supports (PID `00`, `20`, `40` ... support maps) and polls **wanted and supported**, so
  selecting a PID the vehicle lacks costs nothing. If the vehicle supports none of the wanted PIDs it polls the first
  PIDs it does support instead; if it never answers PID `00` the wanted list is polled unfiltered.
- With `OBD2 MULTI ON` one request carries up to 6 PIDs. Only PIDs whose size is in the table are grouped; a PID
  without a known size is always requested alone.

## 2. Adding or swapping a selectable PID today

1. Edit `DEFAULT_PIDS`: `{0x04, "EngineLoad", 1}` is PID, name, value size in bytes (section 3). At most 8 entries
   (a `static_assert` enforces it). To add a ninth, one has to go.
2. The stored selection is **positional**: bit *n*-1 means "entry *n*". Replacing an entry changes what a saved
   selection means, so check `OBD2 PIDS` afterwards and re-select. Append rather than reorder where possible.
3. Get the size right. Multi-PID requests use it to know how long a complete reply is; a wrong size can make the
   logger judge multi-PID replies incomplete and fall back to one PID per request.
4. Nothing else in the firmware reads the table: `OBD2 PIDS`, `SELECT`/`DESELECT` (range `1..N`), the help text, the
   scanner and multi-PID all follow it. Update the list of selectable PIDs in the README.
5. Run `test/obd2_request_test.cpp` and `test/obd2_scanner_test.cpp` (commands in the README) and a full
   `pio run -e uno_r4_minima`. Checked with 04 swapped in for 0E: both tests pass and the firmware builds with RAM
   and flash unchanged (the table is constants in flash).
6. The logger records raw frames. Turning a logged reply into a value needs the formula for that PID (section 3).

The 8-entry limit comes from the one-byte mask. Lifting it means storing a PID list instead (section 7).

## 3. Standard (SAE J1979) PID reference

`A` is the first data byte of the reply after `41 <PID>`, `B` the second. Sizes and formulas below were checked
against the SAE J1979 definitions in OBDb. A vehicle supports only some of them: `OBD2 SUPPORTED` shows what it
reported.

| PID | Value | Bytes | Formula | Unit |
|---|---|---|---|---|
| `04` | Calculated engine load | 1 | A x 100 / 255 | % |
| `05` | Coolant temperature | 1 | A - 40 | degC |
| `06` / `07` | Short / long term fuel trim, bank 1 | 1 | A x 100 / 128 - 100 | % |
| `0A` | Fuel pressure (gauge) | 1 | A x 3 | kPa |
| `0B` | Intake manifold pressure | 1 | A | kPa |
| `0C` | Engine speed | 2 | (256 A + B) / 4 | rpm |
| `0D` | Vehicle speed | 1 | A | km/h |
| `0E` | Timing advance | 1 | A / 2 - 64 | deg |
| `0F` | Intake air temperature | 1 | A - 40 | degC |
| `10` | Air flow (MAF) | 2 | (256 A + B) / 100 | g/s |
| `11` | Throttle position (absolute) | 1 | A x 100 / 255 | % |
| `1F` | Time since engine start | 2 | 256 A + B | s |
| `21` | Distance travelled with MIL on | 2 | 256 A + B | km |
| `22` | Fuel rail pressure, relative to manifold vacuum | 2 | 0.079 x (256 A + B) | kPa |
| `23` | Fuel rail pressure (gauge) | 2 | 10 x (256 A + B) | kPa |
| `2C` | Commanded EGR | 1 | A x 100 / 255 | % |
| `2D` | EGR error | 1 | A x 100 / 128 - 100 | % |
| `2F` | Fuel tank level | 1 | A x 100 / 255 | % |
| `33` | Barometric pressure | 1 | A | kPa |
| `42` | Control module voltage | 2 | (256 A + B) / 1000 | V |
| `43` | Absolute load value | 2 | (256 A + B) x 100 / 255 | % |
| `45` | Relative throttle position | 1 | A x 100 / 255 | % |
| `46` | Ambient air temperature | 1 | A - 40 | degC |
| `49` / `4A` | Accelerator pedal position D / E | 1 | A x 100 / 255 | % |
| `4C` | Commanded throttle actuator | 1 | A x 100 / 255 | % |
| `59` | Fuel rail pressure (absolute) | 2 | 10 x (256 A + B) | kPa |
| `5C` | Engine oil temperature | 1 | A - 40 | degC |
| `5E` | Engine fuel rate | 2 | (256 A + B) / 20 | L/h |
| `61` / `62` | Driver's demand / actual engine torque | 1 | A - 125 | % |
| `63` | Engine reference torque | 2 | 256 A + B | N m |

## 4. Planning: vehicle-specific PIDs from OBDb

**Not implemented.** Many vehicles keep their useful data (EV battery, transmission, oil temperature) behind
manufacturer-specific requests (service `21` / `22`) that generic mode cannot know. The community
[OBDb](https://github.com/OBDb) documents them per make and model. The firmware already has two fixed vehicle
modes (IONIQ5, BOLT in [include/obd2_vehicles.h](include/obd2_vehicles.h), sourced from Iternio's ev-obd-pids, not
from OBDb); this section is about getting more vehicles without hand-writing each one.

### 4.1 Licence and contact (read before using the data)

- OBDb data is licensed **CC BY-SA 4.0**. Credit it wherever the product credits open source work, with this text:
  *Vehicle signal definitions from the OBDb (https://github.com/OBDb), by OBDb contributors, licensed under CC BY-SA
  4.0 (https://creativecommons.org/licenses/by-sa/4.0/).* If you change the definitions, say so ("adapted from")
  and share the changed definitions under CC BY-SA 4.0. The rest of the code is not affected.
- OBDb asks anyone building a product on its data to get in touch **before launch**: email
  support@clutch.engineering with who you are, what you are building and which vehicles it covers, and join the
  Pelican Discord (link in the OBDb README). The data is written by volunteers and confirmed on real cars, so a
  value can still be wrong on yours: check against the car.
- For these reasons the OBDb data and everything generated from it stays out of git (`notes/` is gitignored).
  Each technician downloads and generates their own copy (4.2). Publishing generated files or shipping them in an
  app is a team decision that needs the steps above first.

### 4.2 Getting the data and the per-vehicle reference

```
python scripts/fetch_obdb.py            # downloads the OBDb vehicle repositories into notes/obdb (about 66 MB)
python scripts/obdb_pid_reference.py    # writes notes/obdb_pids: INDEX.md, vehicles/*.md, json/*.json (about 100 MB, seconds)
python test/obdb_pid_reference_test.py  # tests for the generator and the decode rules
```

Open `notes/obdb_pids/INDEX.md`, find the vehicle and open its page: one table per OBDb file listing every request
(CAN ids, service, PID, how often OBDb suggests asking, model years) and the vehicle values it returns, with a
`Needs` column saying what this firmware cannot do yet for that request. The same data is in `json/<repo>.json`
(section 5). OBDb can also be browsed on the web through its partner Pelican (pelican.clutch.engineering/cars).

Snapshot of the download from 2026-12-02: 888 vehicle and make repositories, 151,703 requests (service `22`:
140,521, `21`: 10,965, `01`: 217) and 250,749 signals. 238 repositories have no commands yet, among them
`Nissan-Navara`. 72 % of the requests need nothing the firmware lacks; the rest need: flow control for reply ids
outside 0x7E8-0x7EF (20,689), 29-bit ids (16,093), a diagnostic session opened first (7,111), extended addressing
(4,077), or K-line (14).

### 4.3 How OBDb builds a vehicle

From OBDb's reference code (`.schemas/python/can/command_registry.py`), a vehicle is a layering:

1. the standard PIDs, repository `SAEJ1979`, always;
2. for Nissan and Infiniti, the shared `NissanInfiniti` repository;
3. the vehicle's own repository (`<Make>-<Model>`): `default.json` plus year files such as `2012-2020.json`
   (`default.json` covers the years no year file covers), and each request may carry its own year filter;
4. if the vehicle's repository has no commands, the make's repository (`<Make>`, e.g. `Nissan`) instead.

Each generated page and export lists its layers. A year filter whose `from` is above its `to` means every year
outside that range.

### 4.4 From an OBDb request to a request on this device

| OBDb | Meaning | Device |
|---|---|---|
| `hdr` `744` | request CAN id (3 digits = 11-bit, 4 = 29-bit) | `Request.id` `0x744` |
| `rax` `74C` | reply CAN id (absent: any ECU) | where the reply is logged |
| `cmd` `{"22": "E001"}` | service 22, 2 byte DID | `03 22 E0 01 00 00 00 00` |
| `cmd` `{"01": "0C"}` / `{"21": "A1"}` | services with a 1 byte PID | `02 01 0C ...` / `02 21 A1 ...` |
| `freq` | seconds between requests | poll scheduling |
| `fcm1` | flow control on (multi-frame reply) | flow-control responder |
| `din` / `dout` | session to open before / return to after | not supported |
| `eax`, `pri`, `tst` | extended address, 29-bit priority, tester address | not supported |

Today a vehicle is a `constexpr Request[]` plus a `VehicleProfile` entry in `include/obd2_vehicles.h` (at most 16
requests, enforced by `static_assert`). The flow-control responder (`serviceObd2FlowControl`) only answers
first frames on 0x7E8-0x7EF, so replies on other ids stall after their first frame; single-frame replies are fine
anywhere. The logger stores raw frames, so decoding is offline (section 5).

## 5. Planning: PID definition export (which CAN message is which vehicle value)

`scripts/obdb_pid_reference.py` writes one JSON file per vehicle so that a datalogger, the planned app or a PC
decoder can read which CAN message carries which vehicle value, without parsing OBDb's own format. Format
`pt-usbtocan-pid-definitions`, version 1:

```
{ "format": "pt-usbtocan-pid-definitions", "format_version": 1,
  "source": { "name": "OBDb", "repo": "...", "url": "...", "license": "CC BY-SA 4.0", "attribution": "..." },
  "vehicle": "Make Model", "layers": ["SAEJ1979"],
  "sets": [ { "file": "default.json", "years": null,            // or {"from": 2005, "to": 2018}
              "ecus": [ {"hdr": "744", "type": "charger"} ], "diagnostic_level": null,
              "requests": [ {
     "hdr": "744", "rax": "74C",                                // OBDb fields, as given (plus eax/pri/tst/din/dout/tmo if set)
     "can_id": "0x744", "reply_id": "0x74C",                    // 11-bit only, else null
     "service": "22", "pid": "E001", "request": "03 22 E0 01 00 00 00 00",   // null for 29-bit / extended address
     "interval_s": 1, "years": {"from": 2021, "to": 2027},      // OBDb's year filter or null
     "flow_control": true, "debug": false, "needs": [],         // what the firmware cannot do yet
     "signals": [ { "id": "...", "name": "...", "unit": "volts", "bit_offset": 88, "bit_length": 16,
                    "little_endian": false, "signed": false, "mul": 1, "div": 100, "add": 0,
                    "min": 0, "max": 655.35 } ] } ] } ] }
```

(Shape only: the `//` comments are not part of the file and the values are illustrative. Optional signal keys:
`null_min`, `null_max`, `map`, `path`, `metric`, `hidden`.) `json/index.json` lists every export. Each file carries the OBDb attribution and falls under
the licence in 4.1.

**Decode rules** (OBDb's reference decoder; `decode()` in the script implements them and is tested):

1. Reassemble the reply (ISO-TP first + consecutive frames), then drop the service byte (`0x40` + service) and the
   PID echo: 1 byte for services `01` and `21`, 2 bytes for `22`. What is left is the data.
2. Bits are numbered from the most significant bit of the first data byte. A signal takes `bit_length` bits from
   `bit_offset`, most significant bit first. If `little_endian` and the field is wider than 8 bits, reverse the bytes
   it covers first. If `signed`, read it as two's complement.
3. `value = raw x mul / div + add`. When `max` is above `min`, clamp to `[min, max]`. A value at or below `null_min`
   or at or above `null_max` means "not available".
4. With a `map`, the unscaled raw number is looked up as a text key; a missing key means no value.

Standard example: reply `41 0C 1A F8` (RPM): data `1A F8`, 16 bits, `/ 4` = 1726 rpm. The request and reply ids come
from the export; `layers` says which other exports to read the same way for the vehicle's full set.

A DBC file (what CAN analysis tools read) could be a second output. It cannot describe ISO-TP multi-frame replies
and OBD2 replies need multiplexing on the service and PID bytes, so it would only cover single-frame replies.
Not planned until something needs it.

## 6. Planning: vehicle profile upload

Idea: the app picks a vehicle from the exports, filters by model year and by `needs` (only what the firmware can
send), lets the user choose requests, and uploads a short request list. Signal definitions stay on the PC side; the
logger only needs the requests. Constraints found so far:

- The earlier decision (comment in `obd2_vehicles.h`) was no generic importer on this small board. RAM is the
  limit: 23,188 of 32,768 bytes are used and the link fails (`.stack_dummy overlaps .heap`) with about 100 bytes
  more. The big users are an 8 KB heap, the 5.8 KB log queue, the 5.6 KB CAN ring and the 4.1 KB console buffer.
  A 16-entry RAM `Request` table (12 bytes each, 192 bytes) does not fit as it is.
- The board has 8 KB of EEPROM (emulated in data flash) and this firmware uses its first 186 bytes. A compact
  request list in EEPROM (about 6 bytes per request: id, service, PID, flags), read when each request is due,
  costs no RAM; a file on the SD card is the alternative. A profile holds at most 16 requests today
  (`Obd2::MAX_ACTIVE_REQUESTS`).
- Each capability in the `Needs` column unlocks a share of the OBDb requests (counts in 4.2): flow control for any
  reply id, session control (`din`/`dout`), extended addressing, 29-bit. They are separate pieces of work.
- Licence steps in 4.1 come before shipping any OBDb-derived data inside the app.

## 7. Other planned extras

- **Any PID, not only eight.** `OBD2 ADD <hex>` / `OBD2 REMOVE <hex>` with a saved list of up to 16 PIDs (the
  scanner already holds 16 wanted PIDs) in the free EEPROM bytes 70-95, instead of the bitmask, and a flash table
  of PID names and sizes (section 3) to look them up. PIDs of unknown size would be polled alone.
- **Per-PID polling rate.** `OBD2 RATE <pid> <Hz|AUTO>`: the scanner asks for whichever PID is most overdue instead
  of cycling; `AUTO` shares what the rated PIDs leave. About 40 bytes of RAM. Worth it once more PIDs are selectable.
- **Flow-control retry.** A first frame whose flow control is refused because the single transmit mailbox is busy
  (ECM and TCM answering together) never gets its consecutive frames: 0.4 % of ECM and 1 % of TCM replies on the
  Navara. A pending bitmask retried each loop would fix it.
- **Physical addressing** to the ECU that owns the PID drops the other ECUs' placeholder replies (about a third
  of the logged rows on the Navara).
- **Lower the 20 ms minimum request gap** (`POLL_MIN_GAP_MS`) for single-PID polling.
- **A decoder script in `scripts/`** that reassembles ISO-TP and applies section 3 (and the exports) to a log.

## 8. Measured reference: 2020+ Nissan Navara, generic mode

One vehicle, logger and vehicle only on the bus, 500 kbit/s. The ECM (0x7E8) supports PIDs `01 04 05 0B 0C 0D 0F 10
11 13 1C 20 21 23 24 30 31 40 41`; the TCM (0x7E9) answers `05 0C 0D 11` with placeholder values. `0E` is not
supported (no reply at all), so it is never polled after discovery.

| Polling | Per PID (7 PIDs) |
|---|---|
| fixed 100 ms pace (first version) | 1.43 Hz |
| closed loop, but an unsupported PID asked every cycle (fixed since) | 4.09 Hz |
| closed loop, single PID per request | 6.8 Hz (one request per 21 ms) |
| `OBD2 MULTI ON`, 6 PIDs per request | 28 Hz (one request per 30 ms, about 200 values a second) |

OBDb has no commands for `Nissan-Navara` itself; it falls back to `Nissan` (495 requests, 50 to the ECM `0x7E0`, 313
with 29-bit ids) plus `NissanInfiniti` (51 requests, all to the ECM and all needing a diagnostic session first).
The two session levels OBDb uses for those (`C0`, returning to `81`) also appear, as `10 C0` and `10 81`, in an
exchange the vehicle itself runs on the bus (0x71D to 0x72D) a few seconds after the engine starts.
