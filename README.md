# PT USB to CAN DL
The PT Motorsport USB2CAN-DL is a CANbus data logger with USB passthrough. In
logging mode, this firmware records received CAN messages directly to an SD card
in CSV or binary format, with optional generic OBD-II polling. In USB-to-CAN mode,
SLCAN provides CAN message send and receive with compatible software such as
SavvyCAN and dingoConfig.

Thank you for your interest in another PT Motorsport Open Source Project! We're so glad you're here and looking forward to seeing what you can do! Make sure you tag us @ptmotorsportau to show off your creations!

Hardware kits are available from the [PT Motorsport product page](https://www.ptmotorsport.com.au/product/pt-motorsport-usb2can-dl-can-datalogger/).
The kit includes the logger and a DB9 connector kit; SD card and USB-C cable
options are also available.

## Thank you!
Projects like these are made possible by your support through purchases on the PT Motorsport AU website.

www.ptmotorsport.com.au

Thank you for your support! We greatly appreciate you spreading the word about our products and services to your fellow motorsport enthusiasts.

Thank you to Tessa who started this project in both hardware and firmware while she was interning at PT Motorsport Au


## Product builds

The same PCB supports two products. Select the matching PlatformIO environment
before building or uploading:

| Product | Environment | Features |
| --- | --- | --- |
| USBtoCAN DL | `uno_r4_minima` (default) | SD logging, RTC, two-button menu and USB-to-CAN |
| USBtoCAN | `usb_to_can` | USB-to-CAN, one-button termination control; no SD, RTC or menu |

For example, `pio run -e usb_to_can` builds the USBtoCAN firmware and
`pio run -e usb_to_can -t upload --upload-port COM7` uploads it. Use the
appropriate port for the connected device. The other `uno_r4_minima_*`
environments are experimental logger builds, not USBtoCAN builds.

On USBtoCAN, press SW1 to toggle termination, including while using SLCAN.
The debounced press changes the setting once even when held. The setting is
saved in EEPROM and restored at startup; uninitialized EEPROM defaults to off.
The five LEDs remain in the physical chain:

| LED | USBtoCAN function |
| --- | --- |
| 1 | Termination: white when enabled, off otherwise |
| 2 | Off (hidden by case) |
| 3 | Power: blue while running (purple during startup) |
| 4 | Off (hidden by case) |
| 5 | CAN: red for initialization/error, green for recent reception, blue when idle |

The USBtoCAN has no vehicle-power sensing; its power LED does not measure the
supply. The USBtoCAN build does not initialize or use the SD card or RTC. The SLCAN
protocol and connection procedure below apply to both products. The logging,
SD, RTC, OBD2 polling and button-menu sections describe the DL product only.

## Digital Pin Assignments

These assignments describe the DL; the USBtoCAN omits SD card and Button 2 hardware.

| Arduino pin | MCU pin | Function |
| --- | --- | --- |
| D0 | P301 | UART RX |
| D1 | P302 | UART TX |
| D2 | P105 | Addressable LED output |
| D3 | P104 | CAN termination control |
| D6 | P106 | Button 1 |
| D7 | P107 | Button 2 |
| D8 | P304 | SD card detect (LOW = inserted, internal pull-up) |
| D10 | P112 | SD card chip select |

## Status LEDs

This section describes the DL LED layout. See Product builds above for USBtoCAN.

LED numbering follows the physical chain, starting with LED 1 at pixel index 0.
The five WS2812-compatible LEDs use FastLED on pin D2 with GRB color order.

| LED | Function | Indication |
| --- | --- | --- |
| 1 | SD card | Off when no card is present; green when available, red when a present card is unavailable or failed |
| 2 | Recording | Off when logging is disabled, no card is present, or in SavvyCAN mode; otherwise green while messages are queued or recently written, white when ready and idle, red for SD/CAN errors or buffer overflow |
| 3 | CAN termination | White when the configured sense input is active, off otherwise |
| 4 | CAN communications | Red on initialization, a reported CAN error, or while the CAN controller is error passive or bus off (nothing is acknowledging the logger's frames, usually a wrong CAN speed or wiring, or the bus is noisy); green for recent received frames; blue when initialized without recent received frames |
| 5 | Power | Green when measured VBATT is greater than 6 V, blue otherwise; off if the ADC read fails |

Settings are in [include/status_config.h](include/status_config.h). `CANTIMEOUT`
defaults to 1000 ms. LEDs refresh every 500 ms, subject to SD operation delays.
Reported CAN errors remain indicated until CAN is reinitialized, for example with
`CANSPEED`; the error passive / bus off indication follows the controller and
clears by itself once it recovers. `CAN` shows the controller's error counters.
Receive activity refers to frames delivered by the controller, so hardware filters
can exclude traffic from this indication.

The analog pin assignments are:

| Arduino pin | MCU pin | Function |
| --- | --- | --- |
| A0 | P014 | VBATT sense |
| A1 | P000 | Analog AV1 |
| A2 | P001 | Analog AV2 |
| A3 | P002 | Analog AV2 |

On the DL, only VBATT is currently sampled by the firmware. It is read from A0 / P014 /
AN009 using the Renesas FSP ADC driver. The divider maps 30 V battery voltage
to 5 V ADC voltage (6:1 ratio). Conversion uses a 12-bit ADC and nominal
5 V AVCC reference: `VBATT = ADC_count * 30 / 4095`. Adjust
`VBATT_ADC_REFERENCE_VOLTS` to the actual AVCC voltage for calibration. The direct
driver owns ADC unit 0; do not add Arduino `analogRead` calls on that unit without
coordinating ADC ownership. `STATUS` reports voltage, raw ADC count and read failure.
VBATT above 6 V takes priority even with USB connected; blue is inferred from
VBATT at or below 6 V, not an independent USB supply measurement.

Termination is driven on D3 (HIGH = on) and stored in EEPROM byte 64 (default off).
Termination sensing remains unconfigured (`TERMINATION_SENSE_PIN = -1`), so LED 3
shows the commanded state (white = on). Parameter-triggered recording is not yet defined: the
existing behavior still records every CAN frame that passes the logging filters.
White currently means ready and waiting for those frames, not a configured trigger.

## Button Menu

Hold either button for one second to enter the menu; hold Button 2 to leave it
(it also exits after 15 seconds without a button press). Press Button 1 to
scroll through CAN speed, termination, logging, then SD log format. Non-selected LEDs are amber;
the selected item's LED displays its setting. Press Button 2 briefly to change it.

| Menu item (in order) | LED that shows it | Colours |
|---|---|---|
| CAN speed | LED 4 (error) | red = 125 kbps, blue = 250 kbps, white = 500 kbps, green = 1000 kbps |
| Termination | LED 3 | green = on, red = off |
| Logging | LED 2 (recording) | red = stopped, green = normal logging, cyan = OBD2 logging |
| SD log format | LED 1 (SD) | green = CSV, blue = binary, red = switch failed |

On the Logging menu item, Button 2 cycles: stopped (red) -> normal logging
(green) -> OBD2 polling (cyan) -> stopped (red). OBD2 uses the currently saved
OBD2 mode and PID selection (`OBD2 MODE` / `OBD2 SELECT` in the CLI). LED 5
remains the vehicle-power indicator and is not changed by OBD2 polling.
Outside the menu, LED 2 remains cyan while OBD2 polling is enabled;
cyan does not indicate an ECU response, and the existing flashing/logging behavior remains
unchanged. Pressing Button 1 on the last item wraps back to CAN speed.

The menu indications take priority over card presence: non-selected LEDs remain
amber even without a card. In the Logging menu item, LED 2 is red when stopped,
green for normal CAN logging, and cyan for OBD2 polling. Outside the menu, the
recording LED is off when logging is disabled, even with a card inserted.
Disabling stops accepting new log frames, drains the queue, syncs and closes the
file using the same graceful-stop path as `LOG STOP`. Wait for the menu LED to
change to red before removing the card. Enabling resumes recording in a new
segment. This setting is not saved to EEPROM: logging defaults to enabled after
a reboot. Outside the menu, the normal recording status colours still apply.

The red menu setting reports disabled logging, not successful SD recovery. If
the card has faulted, draining/closing may have failed; check the SD status rather
than treating red alone as confirmation. The menu is inactive in SLCAN mode.

On the SD format item, the SD LED is **green for CSV** or **blue for binary**.
Press Button 2 briefly to toggle. If switching fails, it turns red until the
selection is changed or retried; use `SD` for diagnostics. The format is saved
to EEPROM byte 65 and survives reboot; unconfigured devices default to CSV.
While recording, a format change drains and closes the old segment and opens
a new one automatically. Capture pauses during this transition and frames can
be lost; stop traffic first if loss matters. If the old segment cannot be safely
closed, the format stays unchanged. If opening the new segment fails, the new
format remains saved and the existing SD recovery policy applies.

## SD Card Diagnostics

Card detect is wired to **D8 / P304** (not D9 / P303). The socket switch pulls
the input LOW when a card is inserted; firmware enables the internal pull-up.
Physical presence does not imply the card has mounted successfully.

Open the serial CLI at 115200 baud and enter `SD`. The read-only report shows
the saved startup result, initialization start time and duration, requested SPI
clock and pins, saved and current SdFat error codes with symbolic names, and
filesystem mount status. It does not reinitialize the card or write a test file.
Startup skips SD initialization when no card is detected. With a card present,
it tries SD initialization up to five times, waiting 500 ms between failed
attempts and stopping immediately on success. Normal logging starts after these
attempts finish. The report includes the attempt count, first failure when retried,
final initialization error, and total elapsed initialization time including waits.
After startup, logger mode retries an unavailable, physically present card every
two seconds while no fault is latched. A ready card is checked once per second, even without
CAN traffic. Once ready, a failed check, card swap, or file open/write/sync/close
failure latches SD access off and turns the SD LED red if a card is present
(SD and recording LEDs are off when absent). The fault handler does
not attempt another close/sync on a suspect file. Recovery requires an observed
removal followed by reinsertion; a fault with the card still inserted does not
cause repeated mount attempts. Inspect or replace suspect media before reinserting
it; reinsertion does not repair filesystem corruption.
Card detect is polled each loop (including SavvyCAN mode), before log flushes,
between written batches, and before sync/close operations. Removal of a mounted
card latches SD access off without attempting to sync or close it. Reinsertion
clears the latch after the detect signal stays present for 100 ms. The stale
file handle is discarded without syncing, the card is remounted, and queued frames
are written to a new, exclusively created file in the selected format. Already attempted rows not
confirmed by sync remain counted as unconfirmed/dropped and are not replayed.
Logging remains disabled if the user previously stopped it. Mounting is deferred
until logger mode if reinsertion happens in SavvyCAN mode.
Any observed absent level while ready is treated as removal immediately for
safety; insertion bounce restarts the 100 ms settling period.
Individual SD operations are synchronous and can briefly
delay CAN processing and removal detection; an operation already in progress
cannot be interrupted by this polling. Automatic mounts and SPI health checks
are paused in SavvyCAN mode, but card detection remains active.

The logger stores up to 288 compact raw frames and formats up to eight CSV rows
or 24 binary records into a 512-byte buffer per synchronous SD write. Attempted rows leave the queue
even on a short or failed write; unattempted rows remain queued. CAN is drained
in bursts of up to 32 frames before and after CLI work and between batches. The
file stays open, with sync approximately once per second and close on rotation,
`LOG STOP`, or entry to adapter mode. `LOG STOP` stops accepting new log frames,
drains queued frames and closes the file; `LOG START` resumes in a new segment.
The next file is created and its header synced as soon as logging and the card
are ready, rather than waiting for the first frame; an empty file may therefore
remain if no frames arrive. `LOG START` acknowledges success after the file is
prepared, or reports an SD error while leaving logging enabled for recovery.
After a latched runtime fault, queued messages remain in RAM; attempted rows
not confirmed by sync are counted separately and are not blindly replayed.
Power loss can lose queued frames and recent unsynced writes. This is a
throughput/durability tradeoff, not a guarantee of a one-second loss limit.

### Selecting the log format

Use `LOG FORMAT` to display the current format, `LOG FORMAT CSV` or
`LOG FORMAT BINARY` to change it, or use the button menu above. The setting is
saved across reboots. Changing it while recording automatically closes the
current segment and resumes in the selected format, with a potential capture
gap. `STATUS`, `CONFIG`, and `SD` report the current format. `SD LIST` and
`SD GET` export both formats after logging stops. Convert a downloaded binary
file without overwriting an existing destination:

```
python scripts/binary_log_to_csv.py 123_1.bin 123_1.csv
```

Binary version 1 starts with the eight bytes `PTCAN 01 11 00` (the first five
are ASCII). Each 17-byte record contains little-endian 32-bit foreground
timestamp in milliseconds, little-endian 32-bit identifier with bit 31 set
for an extended ID, one DLC byte and eight payload bytes (unused bytes are
zero). The timestamp wraps as in CSV. Converter validation rejects invalid
headers, records and incomplete tails rather than silently accepting them.
Power loss or card removal can leave an incomplete tail or other corruption;
this format does not add record checksums or stronger durability guarantees.
In bench testing, binary captured an independently verified 30-second 70% load
without loss, but a longer rotation test lost frames. No lossless bus-load
guarantee is implied.

## Downloading Logs over USB

Leave the card in the device and use the logger's USB serial port, not a
SavvyCAN connection. Close any serial monitor using the same port first. Stop
the CAN test sender before using `--stop`, which sends `LOG STOP` to drain and
close the active file. This leaves logging disabled until you send `LOG START`
or re-enable it with the buttons.

With Python 3.8+ and `pyserial` installed (`python -m pip install pyserial`):

```powershell
python scripts\download_sd_logs.py --port COM22 --stop list
python scripts\download_sd_logs.py --port COM22 pull --output .\bench-logs 96_0.csv 96_1.csv
```

Replace `COM22` with the logger's port. Omit the filenames to download all
matching root-level log CSV and BIN files. The script verifies the byte count and CRC-32
before keeping each download and refuses to overwrite an existing file.
For automated tests, compare pre-run and post-run file listings to select the
new segments. Keep export outside the timed CAN capture.

The firmware commands are `SD LIST` and `SD GET <filename>`. Both require
logging to be stopped, with no pending rows and no open logging file. The
read-only serial protocol starts replies with `SDX LIST` or `SDX GET <size>`;
list entries use `SDX FILE <name>` followed by `SDX END`. File data uses
colon-prefixed hex lines followed by `SDX CRC <crc32-hex>`. Errors use
`SDX ERR <message>`. Transfers are not available in SavvyCAN mode.

## Sudden Vehicle Power Loss

Default-mode logs are ordinary **`.csv` files from the moment they are created**, ready to
open directly in the analyser. There is no preallocation, journal, rename step,
or recovery-tool requirement. Previously synced data does not require the file
to be gracefully closed to be readable, provided the filesystem remains intact.

The header is synced when the file is created. During recording, sync runs
approximately every 1000 ms, flushing SdFat's buffers and updating file metadata.
Segments close and rotate before a row would exceed **4 MiB**, or on the first
written row after **five minutes**. Idle segments need not rotate at exactly
five minutes. `LOG STOP` and adapter entry drain queued rows, sync and close.
After reboot, exclusive filenames prevent overwriting or appending to earlier
logs. A new log checks for existing CSV and binary names and adds a suffix when
needed. Segment rollover skips those preliminary checks and creates the next
file exclusively. If that exact filename already exists, or creation fails for
another reason, logging reports an SD fault rather than overwriting or silently
retrying; use a different name or card before restarting. Earlier `.part` and
`.idx` files do not reserve names. Existing logs are not repaired or rewritten
automatically.

### Expected Tail Loss

**Healthy-operation target: roughly the latest 1 second of writes, plus frames
still queued in RAM.** At an observed 800 frames/second, the 288-frame logging
queue represents up to 0.36 seconds, in addition to frames still in the
256-frame receive ring. These are planning estimates, not measured power-cut
guarantees or proof that the CAN driver lost no frames.

This is not necessarily just the last line: power loss can discard many recent
rows. Sync duration, blocking allocation/SD calls, rotation, stalled processing
and card behaviour can extend the window. The interval runs from the previous
completed sync and is checked after a write step. `SD` reports the last synced
byte position for the current or most recently opened segment and sync duration.
An interrupted file can end with an incomplete final row; analysers that tolerate
that row can load the preceding records directly.

There is **no hard upper bound under arbitrary power failure or hot removal**.
FAT allocation and directory updates are not atomic power-loss transactions.
A card can corrupt older data or filesystem metadata; a later partial-sector
write can damage previously synced bytes. SPI CRC detects transfer errors but
does not guarantee storage integrity after power loss. Power-loss detection,
hold-up energy and a power-loss-resilient card are needed for stronger guarantees.

The intended everyday workflow is power off, remove the card, and open its CSVs
on the laptop without conversion. Hot removal is an expected user action, but
**cannot be guaranteed safe while writes are active**. `LOG STOP` remains an
optional safer maintenance procedure, not a required normal shutdown step.
Removal triggers the existing latched SD fault; reinserting a card after that
fault clears the latch after 100 ms of stable presence and resumes in a new file
without rebooting, if logging is enabled. This recovery is not a safe-eject
protocol and cannot recover unsynced data from the removed card.

### Power-Cut Test Procedure

1. Start with a backed-up, known-good card and record a reference capture on the
	analyser. Run longer than five minutes to exercise rotation, or until 4 MiB.
2. Cut vehicle power while traffic continues, without `LOG STOP`. Vary timing
	across repeated tests, including soon after logging starts and near rotation.
3. Remove the card and open the `.csv` files directly in the analyser. Test
   powered hot removal separately with expendable, backed-up media. Preserve
   original files before any repair if an error occurs.
4. Compare the last readable frame with the reference and measure tail loss.
	Check malformed rows, older segments and filesystem integrity as well as the
	final timestamp. Do not run filesystem repair on the only original copy.
5. Reinsert and cold-boot, confirming it creates a new segment and leaves old
	interrupted segments untouched. Also test `LOG STOP` and adapter handover.

Repeated physical power-cut and hot-removal tests have not yet been performed
on this version. Earlier experimental `.part`/`.idx` files are left untouched;
this version neither creates nor automatically converts them.

The `SD` report separates queue overflow, unconfirmed writes and pending sync,
and includes queue high-water, last/max sync duration, and CLI output overflow.
It also reports the last and maximum synchronous batch-write duration and counts
batch writes taking at least 1 ms and at least 10 ms. The foreground wall-time
profile reports call counts, cumulative milliseconds and maximum microseconds
for CAN drain, batch preparation (including CSV formatting), SD batch write,
sync, file preparation, filename checks, header writes, close and periodic SD health checks. Timings include
interrupt preemption and measurement overhead, not just CPU work. File
preparation includes any filename checks for new logs, but excludes the header write and sync;
filename-check timing is therefore nested within file preparation. Startup and recovery checks are
not included in periodic health timings. They are not a complete breakdown of
elapsed time. Counts saturate at 32 bits; timing totals and maxima persist until
reboot, and the 1 ms and 10 ms thresholds overlap.

During segment creation and closing, the foreground services the CAN receive
ring between individual file operations when queue space is available. Each SD
operation is still synchronous; a single long operation or a full queue can
still cause receive-ring overflow. This reduces neither the durability risks
nor the potential for losses at a rotation boundary.

The project-local Arduino_CAN library is based on the Uno R4 core 1.5.1 library.
Its interrupt-driven receive ring holds 256 frames and reports its high-water
mark, frames rejected when full, and mailbox-loss events. A mailbox event does
not necessarily identify the number of frames lost. These counters saturate at
their maximum and persist until reboot, including across CAN reinitialization.
RAM was rebalanced from the downstream 512-frame queue to the interrupt-fed
ring; the downstream queue now holds 288 frames. This gives the receive
interrupt more headroom during blocking SD calls, at the cost of less buffering
after filtering.
While the card is ready, a full logging queue pauses transfer from the CAN
ring until a slot is freed. The receive ring may then fill and reject frames;
its drop counter includes frames before software filtering. When logging is
stopped, the logger drains the CAN frames already queued at the stop boundary,
along with the downstream queue, before closing the file. Frames arriving later
are not included. Buffered timestamps still reflect foreground dequeue time.
The library ring can still overflow during a long synchronous SD operation.
Receive dequeue is briefly interrupt-protected. Timestamps still represent
foreground dequeue, not interrupt arrival. The larger receive ring improves
short-burst headroom but does not prevent loss if storage cannot sustain the
incoming rate.

The requested SPI maximum is 12 MHz, reduced from 50 MHz as a conservative
signal-integrity precaution, not a proven fix for a faulty card or power supply.
The actual clock depends on the SPI implementation. Runtime read-token errors
can indicate card, power, or SPI communication problems; a successful mount does
not establish that FAT metadata is healthy.

SPI command and data CRC is enabled globally with `-DUSE_SD_CRC=1` in
[platformio.ini](platformio.ini), overriding SdFat's disabled default. The `SD`
report shows whether checking is enabled. CRC checks received blocks and enables
card-side checking of write transfers; detected failures use the existing latched
SD fault policy. This helps detect transfer corruption, but does not validate
application RAM, guarantee card health, or repair existing damaged logs. Keep
the clock at 12 MHz for the next short test and capture the `SD` report if it
fails, before resetting the device.

The experimental `uno_r4_minima_spi24` build requests 24 MHz with byte
transfers and CRC enabled; the default remains 12 MHz. A requested frequency
is not a measured SCK frequency. Higher-speed operation is not qualified for
production: back up the card, check signal integrity and CRC/errors, and test
representative cards before adopting it.

The default `uno_r4_minima` environment uses byte transfers
(`-DUSE_SPI_ARRAY_TRANSFER=0`). The optional `uno_r4_minima_bulk` environment
uses the Renesas core's bulk SPI routine (`-DUSE_SPI_ARRAY_TRANSFER=1`) for
testing. Earlier hardware had a 3.3 V rail fault and encountered
timeouts/corruption; bulk transfer on corrected hardware remains experimental,
not a reliability guarantee. Both environments retain CRC and the 12 MHz
limit. Check `SPI transfer mode` in the `SD` report, back up data before
testing bulk mode, and compare exported CSVs with an independent reference.
If SD faults occur, retain diagnostics and investigate before further writes.

If Windows reports illegal filenames or filesystem errors, stop using the card
for logging. Preserve a sector image before attempting recovery. Do not run
`chkdsk /F` or format the original before preserving important data; repairs can
rename, truncate, or discard damaged entries. Use a separate freshly formatted,
known-good card for validation and check its filesystem after a short test before
attempting another overnight run.

Default-mode segments are direct `.csv` files in SavvyCAN's native CSV format.
The `Time Stamp`
field is microseconds since device boot, represented at millisecond capture
resolution; the RTC date and time are included in the filename when available.
Rows record received frames on bus 0, with hexadecimal IDs and data bytes and
explicit `true`/`false` extended-ID flags. Open the file in SavvyCAN as a GVRET
log if automatic format detection does not select it.

CSV timestamp formatting uses 32-bit millisecond capture values with three zeroes
appended to express microseconds, avoiding `%llu` support requirements in the
embedded C library. The capture value wraps after approximately 49.7 days.
SD service writes at most eight CSV rows or 24 binary records per step. CLI output is queued in a fixed
4096-byte FIFO and drained in bounded chunks only when USB has space. Excess
output is counted rather than blocking capture. CLI commands accept CR, LF,
or CRLF line endings. Individual SD operations remain synchronous.

## USB to CAN (SLCAN)

Connect SavvyCAN using its LAWICEL/SLCAN driver: its `C`, `S0`-`S8`, `O`
initialization sequence hands the serial port exclusively to the adapter. On
the DL it also drains/closes the SD segment. No CLI command is required.
`SAVVYCAN` remains an optional manual service command. Idle CLI banner, prompt
and character echo are suppressed to keep connection detection quiet; human
commands such as `HELP` and `SD` still return responses. There is no CLI
diagnostic output in adapter mode. Then connect the analyser using its SLCAN
driver (not GVRET). Adapter mode starts with its CAN channel closed and defaults
to 1 Mbps. Standard `S0` through `S8` bitrate commands, `O` open, `C` close,
`t`/`T` standard/extended data transmission, `V`, `N`, `F` and `Z0`/`Z1` are
supported. Commands terminate with CR; LF is ignored. For example `S6` then `O`
selects 500 kbps and opens the channel. Success replies are CR; transmission
acceptance replies are `z`/`Z` plus CR. Failed commands return BEL. Transmission
acknowledgment means the CAN driver accepted the request, not proven bus delivery.

Close with `C`, then send `EXIT` to return to the CLI. On the DL the previous
logging enabled/stopped state is restored. Disconnecting USB does not exit adapter mode;
reconnect and close/exit explicitly, or reset. No SD health checks/writes run in
adapter mode. A fixed 1024-byte output queue drops frames rather than blocking
on a slow host, reserves room for command replies, and reports sticky receive
overflow via `F08`. The CLI reports adapter drops after exit. `F` currently
reports adapter output overflow only, not a complete hardware error register.

Listen-only `L`, remote frames `r`/`R`, custom timing and protocol filter commands
are explicitly rejected: the current Arduino_CAN wrapper does not expose all
required functionality. This is a supported SLCAN subset, not GVRET or CAN FD.
Use an isolated test bus to verify transmission before connecting live equipment.

Close the VS Code serial monitor before connecting SavvyCAN: Windows serial-port
ownership is exclusive, and firmware cannot release a port held by another PC
application. Automatic handover only changes the firmware mode. USB disconnect
still does not automatically resume SD logging; close/exit explicitly or reset.
Native USB reception does not require host DTR assertion. The Renesas core's
`dtr()` opt-out enables reads/writes for hosts such as SavvyCAN's Lawicel driver;
TinyUSB mount state, rather than DTR, gates connection handling. The serial
connection check still services USB events. A mounted USB device does not prove
that a PC application currently has its COM port open.

## Logging Filters

Logging filters are numeric software rules; hardware reception stays open.
`FILTERS ON/OFF` and `WHITELIST ON/OFF` take effect immediately without restarting
CAN. Whitelist mode accepts matching rules; blacklist mode excludes them. Empty
whitelists accept nothing. Adapter mode is not restricted by logging filters.

Use `WL SET 1 STD 700` or `BL SET 1 EXT 18DAF110`, slots 1 through 5.
`WL CLEAR 1`/`BL CLEAR 1` deactivate a slot, `WL READ`/`BL READ` display rules,
and `WL SAVE`/`BL SAVE` persist them. Legacy lists are imported if no new-format
list exists. New lists occupy EEPROM bytes 96-121 and 160-185, separate from the
legacy data and termination setting. Interrupted saves invalidate that list's
new-format marker; EEPROM storage is not a transactional database.

## OBD2 PID Polling

`OBD2 ON` starts an extra logging mode that actively requests vehicle data
instead of only passively recording whatever is already on the bus. Two kinds
of request mode are supported, selected with `OBD2 MODE`:

- **Generic** (default): behaves like a scan tool plugged into an unknown
  ISO 15765-4 (CAN) vehicle. On `OBD2 ON` it first discovers what the
  vehicle supports: a SAE J1979 Mode 01 broadcast on `0x7DF` asking for PID
  `00` (and `20`, `40` ... `E0` while the vehicle says more maps exist), with
  the answers from all ECUs on `0x7E8`-`0x7EF` combined. Vehicles that use
  29-bit addressing (request `0x18DB33F1`, replies `0x18DAF1xx`) are found
  too: unanswered attempts take turns between the two formats and the first
  reply fixes the format. It then cycles through the selected PIDs that the
  vehicle reported as supported (PIDs it did not list are never requested; RPM,
  vehicle speed, coolant temperature, throttle position, intake air
  temperature, MAF rate, intake manifold pressure and timing advance are the
  selectable ones). The polling is paced by the vehicle: the next request goes
  out once the ECUs have answered the last one, at most every 20 ms (about 50
  requests a second shared by the selected PIDs), and every 100 ms if nobody
  answers. `OBD2 MULTI ON` makes each request ask for up to six PIDs at once
  (SAE J1979), which multiplies the PID rate. The reply is then an ISO-TP
  multi-frame message: the logger answers the first frame with flow control and
  logs the first and consecutive frames as the raw frames they are, so decode
  the log with ISO-TP reassembly (`41`, then each PID and its value). The first
  requests are a probe: if no ECU returns every PID asked for, in full, three
  times running, the logger drops back to one PID per request by itself
  (`OBD2 SUPPORTED` shows which). It is off by default, saved in EEPROM byte 69,
  and only used with 11-bit IDs. If the vehicle supports none of those (an EV has no RPM)
  it polls the first supported PIDs instead, and if it never answers PID `00`
  (some aftermarket ECUs) the selected PIDs are polled unfiltered, once. That
  unfiltered poll also runs while a sleeping vehicle has not woken up yet; the
  moment the vehicle answers it, PID `00` is asked again (once), so PIDs the
  vehicle does not support drop out of the cycle (each would cost a full reply
  timeout every time round). If nothing answers for 5 seconds (ignition off,
  cable out) discovery restarts.
  A silent vehicle is never given up on: the OBD-II port stays powered with
  the ignition off, so the logger normally starts before the vehicle's bus
  wakes up. PID `00` is asked again about every 0.65 s (11-bit and 29-bit in
  turn) for as long as nobody answers, so the vehicle is found about a second
  after it wakes up.
  `OBD2 SUPPORTED` shows what was discovered and what is being polled. `OBD2 PIDS`
  lists the selectable PIDs; `OBD2 SELECT <1..8>` / `OBD2 DESELECT <1..8>`
  toggle one in or out. Selection is a single EEPROM bitmask byte (byte 68, see
  below) and takes effect immediately. The CAN speed must match the vehicle
  (most ISO 15765-4 vehicles use 500 kbps): transmitting at the wrong speed
  disturbs the bus, so a request that nobody acknowledges within 10 ms is
  withdrawn instead of being retransmitted forever (the CAN default), which
  would flood a bus running at another speed.
- **Vehicle**: a small built-in, fixed list of manufacturer-specific UDS Mode
  22 (`ReadDataByIdentifier`) requests sent to physically-addressed ECUs
  (e.g. `0x7E4`), for vehicles whose useful data isn't exposed over generic
  Mode 01 (common on EVs - battery current/voltage/SOC/temperatures). `OBD2
  VEHICLES` lists the built-in profiles; `OBD2 MODE <name>` switches to one,
  `OBD2 MODE GENERIC` switches back. Vehicle profiles are not individually
  selectable - they're already a short, fixed list (see `include/obd2_vehicles.h`)
  chosen to stay well within the active-request cap below.

Generic mode is the main feature. Anything beyond these two modes - vehicle-specific
PIDs for more vehicles from the OBDb community database, an export of PID
definitions so a logger can map CAN messages to vehicle values, uploading vehicle
profiles - is planning only, written up in [OBD2_PID_SELECTION.md](OBD2_PID_SELECTION.md).

`OBD2 OFF` stops sending requests. `OBD2 MODE` (no argument) shows which mode
is active. Enabled/disabled state is saved to EEPROM byte 66, the active mode
to byte 67, and the generic PID selection bitmask to byte 68; all persist
across reboots. `STATUS` and `CONFIG` report polling state and active mode.

Regardless of mode, no more than `Obd2::MAX_ACTIVE_REQUESTS` (16) requests are
ever cycled at once, so switching modes or selecting PIDs can't make OBD2
polling crowd out normal CAN logging bandwidth - this is a hard cap in
`include/obd2_request.h`, not just a convention.

Responding ECUs reply on `0x7E8`-`0x7EF`; these frames are not treated
specially for logging - they pass through the same logging path, filters and
queue as any other received frame, so enable logging and check
`FILTERS`/`WL`/`BL` rules if those IDs need to reach the log. Some vehicle-mode
responses span multiple CAN frames (ISO 15765-2 multi-frame); while OBD2
polling is enabled, a minimal flow-control responder automatically replies to
a First Frame so the ECU keeps sending the rest, but those frames are **not
reassembled on-device** - they're logged as the individual raw frames they are
for offline decoding, consistent with this firmware being a logger, not a
decoder. Polling only runs while a normal CAN session is active: it is
suspended while in SLCAN/adapter mode and does nothing if CAN is not
initialized. Some vehicles may not respond to functional (broadcast)
addressing for every generic PID.

### Testing generic mode in a vehicle

1. Set the CAN speed to match the vehicle before enabling OBD2: `CANSPEED 500`
   for most ISO 15765-4 vehicles, or the CAN speed item in the button menu.
   The logger cannot detect the speed itself and a wrong speed disturbs the bus.
2. Leave CAN termination off (LED 3 off, or red in the menu): the vehicle's bus
   is already terminated.
3. Plug into the OBD-II port. It is powered with the ignition off, so the
   logger starts first and keeps asking until the vehicle wakes up: turn the
   ignition on whenever you like. LED 4 is red while the CAN controller is
   error passive (nothing is acknowledging the logger's frames: the vehicle
   is asleep, or the CAN speed or wiring is wrong) and turns green once
   frames arrive.
4. Enable OBD2: set the Logging menu item to cyan, or `OBD2 MODE GENERIC` then
   `OBD2 ON`. `STATUS` must show `CAN Filtering: DISABLED` (or the rules must
   allow `0x7E8`-`0x7EF`), otherwise the replies never reach the log.
5. `OBD2 SUPPORTED` should say `vehicle answered PID 00` (and which ID format)
   within a second and list the supported PIDs and the ones being polled.
   `no answer to PID 00` means nothing replied; run `CAN`. A rising `TEC`,
   `Errors seen: ack` and requests `withdrawn` mean nothing acknowledged the
   logger's frames (wrong speed, wiring). A clean controller with requests
   sent but no frames received means the bus accepted them and the vehicle did
   not answer (ignition off, a gateway that has to be woken, or a protocol
   other than ISO 15765-4 CAN). `Frames received` and `last ID` show whatever
   did come back.
6. Only the replies are logged; the `0x7DF` requests the logger sends are not.
   SLCAN mode suspends polling.
7. Turn OBD2 off (`OBD2 OFF`, or the Logging menu item) or unplug the logger
   when leaving the vehicle. A silent vehicle is asked every 0.65 s for as long
   as OBD2 is on, which can keep some vehicles' networks awake and drain the
   battery.

`CAN TEST` is a loopback self-test of the controller and driver for both
request formats; it needs no bus and does not exercise the transceiver or the
wiring.

### Selecting PIDs, and adding more

The selectable PIDs are the table `DEFAULT_PIDS` in `include/obd2_request.h`;
`OBD2 SELECT/DESELECT <n>` toggles the nth entry (saved as a bitmask in EEPROM
byte 68, so the table holds at most 8 entries). To add or swap a PID, edit that
table (PID, name, value size in bytes), keep the order stable, then run the OBD2
tests and a full build. The steps, a table of standard PIDs with their sizes and
formulas, and the planned extras (any PID instead of eight, per-PID polling rates)
are in [OBD2_PID_SELECTION.md](OBD2_PID_SELECTION.md).

### Vehicle signal definitions (OBDb)

`scripts/fetch_obdb.py` downloads the community [OBDb](https://github.com/OBDb)
signal definitions (about 890 makes and models: request headers, Mode 22/21
commands and how to scale the replies) into `notes/obdb`, which is gitignored.
The data is licensed CC BY-SA 4.0 and its maintainers ask to be contacted
before a product ships with it, so it is not committed to this repository.

`scripts/obdb_pid_reference.py` turns that download into a per-vehicle PID
reference (`notes/obdb_pids/INDEX.md`, one page per vehicle: which request returns
which vehicle values) and a JSON export of which CAN message carries which vehicle
value (`notes/obdb_pids/json/`), both also gitignored. Each technician generates
their own copy. The export format, how to decode it, and the licence and contact
steps are in [OBD2_PID_SELECTION.md](OBD2_PID_SELECTION.md).

Choosing a vehicle from this data and uploading its protocol to the logger,
replacing the fixed profiles in `include/obd2_vehicles.h`, is planned but not
implemented. Each OBDb command gives the request header (`hdr`), the response
header (`rax`), the service and identifier (`cmd`) and how to scale each signal
in the reply (`fmt`), which is what an uploaded profile would need.

Vehicle signal definitions from the OBDb (https://github.com/OBDb), by OBDb
contributors, licensed under CC BY-SA 4.0
(https://creativecommons.org/licenses/by-sa/4.0/).



## Regression Tests

Native C++11 tests in `test/` cover CSV and binary batching, filename creation,
format persistence, receive flow, ring ordering/overflow, numeric filter
matching, bounded console output, SLCAN parsing/formatting, mocked USB/CAN
bridge lifecycle, button debouncing, SD card reinsertion settling, OBD2 PID request framing and
polling cadence, and generic-mode discovery with its steady retries for a silent vehicle.
Compile each `*_test.cpp` independently with
`g++ -std=c++11 -Wall -Wextra -Werror -Iinclude`; the USB connection test also
requires `-Itest/support`, and the bridge test additionally links
`src/slcan_bridge.cpp` with `-Itest/support -Iinclude -Isrc`. Run the binary
converter tests with `python -m unittest discover -s test -p binary_log_converter_test.py`.
The OBDb PID reference generator has its own:
`python -m unittest discover -s test -p obdb_pid_reference_test.py`.
These tests do not establish hardware throughput or loss-free capture.

Removing a card during writes can corrupt its filesystem or lose data. Automatic
recovery is not a safe-eject mechanism; stop logging or power down before removal.

For power-related failures, compare reports from separate USB-only and vehicle-power
cold boots using the same card. Connect the CLI after startup without resetting
the board to retrieve the saved failure. Adding USB may change the power conditions,
so note how it was connected. The firmware does not measure the power source or
SD supply voltage. Check the SD socket's 3.3V rail during startup for slow rise,
dips or ripple, along with common ground, SPI signal levels and decoupling.

## Prebuilt Firmware Releases

Pushing a version tag such as `v0.0.1` or `V0.0.1b` builds both product
environments and publishes their versioned `.bin` files in one GitHub Release:
`PT-USB2CAN-DL-<version>.bin` for the data logger and `PT-USB2CAN-<version>.bin`
for the USBtoCAN adapter. Release notes are taken from the annotated tag
message. To rebuild an existing tag that contains both environments, run
**Build and Release Firmware** from the Actions page and enter its tag name.

## Licence
Copyright (c) 2026 - PT Motorsport AU Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
