/*
 * PT Motorsport AU - USB to CAN DL
 *
 * Original firmware developed by Tessa Shea https://github.com/MythicalSheep
 * while working at PT Motorsport AU.
 *
 * Subsequent development and maintenance:
 * Peter @ PT Motorsport AU
 *
 * Copyright (c) 2025-2026 PT Motorsport AU
 */

// Enable external 32.768kHz crystal for RTC accuracy
#ifndef PRODUCT_USB_CAN
#define RTC_CLOCK_SOURCE RTC_CLOCK_SOURCE_SUBCLK
#endif

#include <Arduino_CAN.h>
#include <EEPROM.h>
#ifndef PRODUCT_USB_CAN
#include <SdFat.h>
#include <RTC.h>
#include <SPI.h>
#endif
#include "cli.h"
#ifndef PRODUCT_USB_CAN
#include "log_record.h"
#include "log_policy.h"
#include "frame_queue.h"
#include "csv_batch.h"
#include "binary_log.h"
#include "log_file_creation.h"
#include "receive_flow.h"
#include "timing_stats.h"
#include "sd_card_detect.h"
#include "obd2_request.h"
#include "obd2_scanner.h"
#include "obd2_vehicles.h"
#endif
#include "log_format.h"
#include "can_filter.h"
#include "slcan_bridge.h"
#include "status_config.h"
#include "debounced_press.h"
#ifndef PRODUCT_USB_CAN
#include <analog.h>
#endif
// Keep FastLED after Arduino_CAN to avoid a conflicting min overload in CanMsg.h.
#include <FastLED.h>

// Status LED variables
#ifdef PRODUCT_USB_CAN
int pwrLED = 2;
int terminationLED = 0;
int errorLED = 4;
#else
int pwrLED = 4;
int recordingLED = 1;
int terminationLED = 2;
int errorLED = 3;
int SDLED = 0;
#endif
const uint8_t ledPin = 2;
const int numLEDs = 5;
const unsigned long ledDelay = 500;
const uint8_t ledBrightness = 25;
boolean txDelay = false;
boolean rxDelay = false;
boolean falseInput = false;
CRGB pixels[numLEDs];
bool canReady = false;
bool canMessageReceived = false;
unsigned long lastCANReceiveMillis = 0;
bool logWriteCompleted = false;
unsigned long lastLogWriteMillis = 0;
bool logBufferOverflow = false;
#ifndef PRODUCT_USB_CAN
int vbattRaw = 0;
float vbattVolts = 0.0f;
ADC_Container vbattADC(0, nullptr);
bool vbattADCReady = false;
bool vbattValid = false;
#endif
bool booting = true;
bool terminationEnabled = false;

// Button menu variables
#ifdef PRODUCT_USB_CAN
DebouncedPress terminationButton;
#else
struct Button {
  uint8_t pin;
  bool rawPressed;
  bool pressed;
  bool longHandled;
  unsigned long rawChangedMillis;
  unsigned long pressedMillis;
};
enum ButtonEvent { BUTTON_NONE, BUTTON_SHORT, BUTTON_LONG };
enum MenuItem { MENU_CAN_SPEED, MENU_TERMINATION, MENU_LOGGING, MENU_LOG_FORMAT, MENU_ITEM_COUNT };
ButtonEvent readButton(Button &button);
Button button1 = {StatusConfig::BUTTON1_PIN};
Button button2 = {StatusConfig::BUTTON2_PIN};
bool menuActive = false;
unsigned long menuActivityMillis = 0;
uint8_t menuSelection = MENU_CAN_SPEED;
bool menuFormatError = false;
#endif

// CAN filter variables
static uint32_t const CAN_FILTER_MASK_STANDARD = 0x1FFC0000;
static uint32_t const CAN_FILTER_MASK_EXTENDED = 0x1FFFFFFF;

// Serial input variables
boolean newData = false;
boolean savvyCAN = false;
const byte NUM_CHARS = 32;
char receivedChars[NUM_CHARS];

// White/blacklist variables
byte listState = 0;
byte filterState = 0;
const int NUM_ROWS = 5;
const int NUM_COLS = 4;
char whitelist[NUM_ROWS][NUM_COLS] = {};
char blacklist[NUM_ROWS][NUM_COLS] = {};
FilterRule whitelistRules[5];
FilterRule blacklistRules[5];

// Timer variables
#ifndef PRODUCT_USB_CAN
RTCTime currentTime;
#endif
unsigned long currentMillis = 0;
unsigned long previousMillis = 0;

// SD card variables
#ifndef PRODUCT_USB_CAN
SdFat sd;
int fileCount;
FsFile dataFile;
String segmentBase;
uint32_t sdSyncedBytes = 0;
unsigned long segmentStartedMillis = 0;
int fileNum = 0;
bool nextSegmentIsRollover = false;
extern const int CHIP_SELECT = 10;
#ifndef SD_SPI_CLOCK_MHZ
#define SD_SPI_CLOCK_MHZ 12
#endif
uint32_t sdSpiClockMHz = SD_SPI_CLOCK_MHZ;
bool sdStartupReady = false;
unsigned long sdStartupMillis = 0;
unsigned long sdStartupDurationMillis = 0;
uint8_t sdStartupErrorCode = 0;
uint8_t sdStartupErrorData = 0;
extern const uint8_t SD_STARTUP_MAX_ATTEMPTS = 5;
extern const unsigned long SD_STARTUP_RETRY_DELAY_MS = 500;
uint8_t sdStartupAttempts = 0;
uint8_t sdFirstErrorCode = 0;
uint8_t sdFirstErrorData = 0;
bool sdReady = false;
bool sdFaultLatched = false;
SDCardDetect sdCardDetect;
unsigned long sdLastServiceMillis = 0;
uint32_t sdRuntimeAttempts = 0;
uint32_t sdDroppedMessages = 0;
uint8_t sdLastErrorCode = 0;
uint8_t sdLastErrorData = 0;
const char *sdLastFailure = "None";
cid_t sdCardIdentity;
bool sdCardIdentityValid = false;
const unsigned long SD_HEALTH_INTERVAL_MS = 1000;
const unsigned long SD_RUNTIME_RETRY_MS = 2000;
#endif

// EEPROM variables
int filterIndex = 0;
int fileCountIndex = 1;
int CANSpeedIndex = 2;
int listStateIndex = 3;
int whitelistIndex = 4;
int blacklistIndex = whitelistIndex + NUM_ROWS*NUM_COLS;
// White/blacklists interleave across bytes 4-59
int terminationIndex = 64;
#ifndef PRODUCT_USB_CAN
const int logFormatIndex = 65;
extern const int obd2Index = 66;
// OBD2 mode (0 = generic, else 1-based Obd2::VEHICLE_PROFILES index) and the
// generic-PID selection bitmask (1 bit per Obd2::DEFAULT_PIDS entry).
extern const int obd2ModeIndex = 67;
extern const int obd2PidMaskIndex = 68;
// 1 = generic mode asks for up to six PIDs per request (Obd2::Scanner::setMulti).
extern const int obd2MultiIndex = 69;
LogFormat logFormat = LogFormat::Csv;
bool obd2PollingEnabled = false;
uint8_t obd2Mode = 0;
Obd2::Poller obd2Poller;      // vehicle modes: fixed request list
Obd2::Scanner obd2Scanner;    // generic mode: discover supported PIDs, then poll them
// Bus diagnostics for the CAN and OBD2 SUPPORTED commands: were our requests
// accepted by the controller, and did anything come back?
uint32_t obd2RequestsSent = 0;
uint32_t obd2RequestsRefused = 0;  // refused: the previous request is still unacknowledged
uint32_t obd2RequestsWithdrawn = 0;  // nobody acknowledged them within OBD2_TX_TIMEOUT_MS, so they were taken back
const uint32_t OBD2_TX_TIMEOUT_MS = 10;
uint32_t obd2LastTransmitMillis = 0;
#endif
uint32_t canFramesReceived = 0;
uint32_t canLastReceivedId = 0;    // bit 31 set = 29-bit ID

// CANSpeed variables
byte CANSpeed;
int CANSpeedArray[4] = {125000, 250000, 500000, 1000000};

// SD buffer variables
#ifndef PRODUCT_USB_CAN
int bufferIndex = 0;
extern const int BUFFER_SIZE = 288;
FrameQueue<BUFFER_SIZE> logQueue;
char csvBatchBuffer[512];
bool drainingStoppedFrames = false;
size_t stoppedFramesRemaining = 0;
uint32_t sdQueueOverflows = 0;
uint32_t sdQueueHighWater = 0;
uint32_t sdUnconfirmedMessages = 0;
uint32_t sdPendingMessages = 0;
unsigned long sdLastSyncMillis = 0;
uint32_t sdLastSyncMicros = 0;
uint32_t sdMaxSyncMicros = 0;
uint32_t sdLastWriteMicros = 0;
uint32_t sdMaxWriteMicros = 0;
uint32_t sdWritesAtLeast1ms = 0;
uint32_t sdWritesAtLeast10ms = 0;
TimingStats canDrainTiming;
TimingStats csvFormatTiming;
TimingStats sdWriteTiming;
TimingStats sdSyncTiming;
TimingStats sdOpenTiming;
TimingStats sdCloseTiming;
TimingStats sdHealthTiming;
TimingStats sdNameCheckTiming;
TimingStats sdHeaderTiming;
bool loggingEnabled = true;
bool loggingBeforeBridge = true;
#endif

void setup() {
  FastLED.addLeds<WS2812, ledPin, GRB>(pixels, numLEDs);
  FastLED.clear();
  pixels[pwrLED] = CRGB(ledBrightness, 0, ledBrightness);
  FastLED.show();

  // Read & update values from the EEPROM
#ifndef PRODUCT_USB_CAN
  filterState = EEPROM.read(filterIndex);
  fileCount = EEPROM.read(fileCountIndex) + 1;
#endif
  CANSpeed = EEPROM.read(CANSpeedIndex);
  // Default to 1000 kbps (index 3) if EEPROM is uninitialized (0xFF)
  if (CANSpeed > 3) {
    CANSpeed = 3;  // 1000 kbps
    EEPROM.update(CANSpeedIndex, CANSpeed);
  }
#ifndef PRODUCT_USB_CAN
  listState = EEPROM.read(listStateIndex);
  logFormat = logFormatFromStorage(EEPROM.read(logFormatIndex));
  obd2PollingEnabled = EEPROM.read(obd2Index) == 1;
  obd2Mode = EEPROM.read(obd2ModeIndex);
  if (obd2Mode != 0 && obd2Mode - 1 >= Obd2::VEHICLE_PROFILE_COUNT) obd2Mode = 0;
  rebuildObd2Requests();
  EEPROM.update(fileCountIndex, fileCount);
#endif
  pinMode(StatusConfig::TERMINATION_CONTROL_PIN, OUTPUT);
  setTermination(EEPROM.read(terminationIndex) == 1);
  pinMode(StatusConfig::BUTTON1_PIN, INPUT_PULLUP);
#ifndef PRODUCT_USB_CAN
  pinMode(StatusConfig::BUTTON2_PIN, INPUT_PULLUP);
  pinMode(StatusConfig::SD_CARD_DETECT_PIN, INPUT_PULLUP);
#endif

  // Initialize Serial early for diagnostics
  Serial.begin(115200);
  delay(500);  // Give serial time to initialize

#ifndef PRODUCT_USB_CAN
  // CRITICAL: Initialize external 32.768kHz subclock oscillator BEFORE RTC.begin()
  // According to RA4M1 hardware manual, need to:
  // 1. Configure SOMCR while SOSC is stopped
  // 2. Handle VBTCR1.BPWSWSTP if VBATT not used
  // 3. Clear SOSCCR.SOSTP to enable SOSC
  // 4. Wait stabilization time

  Serial.println(F("\n=== SOSC (32.768kHz Crystal) Initialization ==="));

  // System register base (RA4M1)
  const uint32_t SYSTEM_BASE = 0x4001E000UL;
  const uint32_t SOSCCR_OFFSET = 0x480;  // Subclock Control Register
  const uint32_t SOMCR_OFFSET = 0x481;   // Subclock Mode Control Register
  const uint32_t VBTCR1_OFFSET = 0x41F;  // VBATT Control Register 1

  volatile uint8_t *sosccr = (volatile uint8_t *)(SYSTEM_BASE + SOSCCR_OFFSET);
  volatile uint8_t *somcr = (volatile uint8_t *)(SYSTEM_BASE + SOMCR_OFFSET);
  volatile uint8_t *vbtcr1 = (volatile uint8_t *)(SYSTEM_BASE + VBTCR1_OFFSET);

  // Print initial SOSC status
  Serial.print(F("Initial SOSCCR.SOSTP: "));
  Serial.print((*sosccr & 0x01) ? F("STOPPED (1)") : F("RUNNING (0)"));
  Serial.print(F(" [value=0x"));
  Serial.print(*sosccr, HEX);
  Serial.println(F("]"));

  Serial.print(F("Initial SOMCR.SODRV: 0x"));
  Serial.println((*somcr & 0x03), HEX);

  Serial.print(F("Initial VBTCR1.BPWSWSTP: "));
  Serial.println((*vbtcr1 & 0x01) ? F("STOPPING (1)") : F("OPERATING (0)"));

  // Step 1: Configure SOMCR with appropriate drive strength while SOSC stopped
  // SODRV[1:0]: 00=low, 01=medium-low, 10=medium-high, 11=high
  // For 32.768kHz crystal with typical load, use medium-high (0x2)
  *somcr = 0x02;  // SODRV = 10 (medium-high)
  Serial.println(F("Configured SOMCR.SODRV = 0x02 (medium-high drive)"));

  // Step 2: Handle VBTCR1 if VBATT not used
  // Set BPWSWSTP to indicate power supply switch is stopping VBATT operation
  *vbtcr1 = 0x00;  // BPWSWSTP = 0 (normal operation)
  Serial.println(F("Set VBTCR1.BPWSWSTP = 0 (VBATT operating normally)"));

  // Step 3: Clear SOSCCR.SOSTP to enable the subclock oscillator
  *sosccr = 0x00;  // SOSTP = 0 (enable oscillator)

  // Step 4: Read back to confirm the bit changed
  uint8_t sostp_verify = (*sosccr & 0x01);
  Serial.print(F("Verified SOSCCR.SOSTP after enable: "));
  Serial.println(sostp_verify ? F("FAILED (still 1)") : F("SUCCESS (now 0)"));

  // Step 5: Wait for subclock oscillator stabilization
  // Typical stabilization time for 32.768kHz crystal is ~2.5 seconds
  Serial.println(F("Waiting 2.5s for SOSC stabilization..."));
  delay(2500);

  Serial.println(F("SOSC initialization complete\n"));

  // Start the 'real time' clock + Serial, CAN, & SD communication
  // RTC.begin() will now use the configured SUBCLK source (if RTC.cpp has SUBCLK enabled)
  RTC.begin();
#endif

  cli.begin();
  CAN.clearError();
  canReady = CAN.begin(CANSpeedArray[CANSpeed]);

  if (StatusConfig::TERMINATION_SENSE_PIN >= 0) {
    pinMode(StatusConfig::TERMINATION_SENSE_PIN, INPUT);
  }
#ifndef PRODUCT_USB_CAN
  pinPeripheral(StatusConfig::VBATT_SENSE_PIN, IOPORT_CFG_ANALOG_ENABLE);
  vbattADC.cfg.resolution = ADC_RESOLUTION_12_BIT;
  vbattADC.cfg.mode = ADC_MODE_SINGLE_SCAN;
  vbattADC.cfg_extend.adc_vref_control = ADC_VREF_CONTROL_AVCC0_AVSS0;
  vbattADC.channel_cfg.scan_mask = 1UL << StatusConfig::VBATT_ADC_CHANNEL;
  vbattADCReady = R_ADC_Open(&vbattADC.ctrl, &vbattADC.cfg) == FSP_SUCCESS;
  if (vbattADCReady) {
    vbattADCReady = R_ADC_ScanCfg(&vbattADC.ctrl, &vbattADC.channel_cfg) == FSP_SUCCESS;
  }
  sdStartupMillis = millis();
  for (uint8_t attempt = 1; attempt <= SD_STARTUP_MAX_ATTEMPTS; ++attempt) {
    if (!isSDCardPresent()) {
      sdLastFailure = "No card present";
      Serial.println(F("SD card absent; skipping initialization"));
      break;
    }
    sdStartupAttempts = attempt;
    sdStartupReady = sd.begin(CHIP_SELECT, SD_SCK_MHZ(sdSpiClockMHz));
    sdStartupErrorCode = sd.sdErrorCode();
    sdStartupErrorData = sd.sdErrorData();
    Serial.print(F("SD startup attempt "));
    Serial.print(attempt);
    Serial.print(F("/"));
    Serial.print(SD_STARTUP_MAX_ATTEMPTS);
    Serial.println(sdStartupReady ? F(": OK") : F(": FAILED"));
    if (sdStartupReady) {
      break;
    }
    if (attempt == 1) {
      sdFirstErrorCode = sdStartupErrorCode;
      sdFirstErrorData = sdStartupErrorData;
    }
    sd.initErrorPrint(&Serial);
    if (attempt < SD_STARTUP_MAX_ATTEMPTS) {
      delay(SD_STARTUP_RETRY_DELAY_MS);
    }
  }
  sdStartupDurationMillis = millis() - sdStartupMillis;
  if(sdStartupReady){
    pixels[SDLED] = CRGB(0, ledBrightness, 0);
  } else{
    pixels[SDLED] = isSDCardPresent() ? CRGB(ledBrightness, 0, 0) : CRGB(0, 0, 0);
  }
  Serial.print(F("SD startup: "));
  Serial.println(sdStartupReady ? F("OK") : sdStartupAttempts == 0 ?
      F("SKIPPED (no card present)") : F("FAILED (run SD for diagnostics)"));
  sdReady = sdStartupReady;
  if (sdReady) {
    sdCardIdentityValid = sd.card()->readCID(&sdCardIdentity);
    if (!sdCardIdentityValid) {
      markSDUnavailable("Startup card check");
    }
  }
  sdLastServiceMillis = millis();
#endif

#ifndef PRODUCT_USB_CAN
  // Update white/blacklist from EEPROM
  updateList(whitelist, whitelistIndex);
  updateList(blacklist, blacklistIndex);
  loadLegacyRules();
  loadSavedFilterRules();
#endif

  // Update filter states from EEPROM
  clearFilters();
  booting = false;
  updateStatusLEDs();
}

void loop() {
#ifndef PRODUCT_USB_CAN
  serviceSD();
#endif
  logCAN();
#ifndef PRODUCT_USB_CAN
  serviceObd2Polling();
#endif
  if (savvyCAN) {
    slcanProcess();
  } else {
    cli.process();
  }
  static bool wasBridge = false;
  if (wasBridge && !savvyCAN) {
    canReady = CAN.begin(CANSpeedArray[CANSpeed]);
#ifndef PRODUCT_USB_CAN
    loggingEnabled = loggingBeforeBridge;
    sdLastSyncMillis = millis();
#endif
  }
  wasBridge = savvyCAN;
  logCAN();
#ifndef PRODUCT_USB_CAN
  if (!savvyCAN) {
    flushBufferToSD();
  }
#endif
  currentMillis = millis();
  handleButtons();

  // Update the status LEDs
  if(currentMillis - previousMillis > ledDelay){
    previousMillis = currentMillis;
    updateStatusLEDs();
  }

}

#ifndef PRODUCT_USB_CAN
bool readVBATT() {
  if (!vbattADCReady || R_ADC_ScanStart(&vbattADC.ctrl) != FSP_SUCCESS) {
    return false;
  }
  const unsigned long started = micros();
  adc_status_t status;
  do {
    if (R_ADC_StatusGet(&vbattADC.ctrl, &status) != FSP_SUCCESS || micros() - started >= 2000) {
      return false;
    }
  } while (status.state == ADC_STATE_SCAN_IN_PROGRESS);
  uint16_t raw = 0;
  if (R_ADC_Read(&vbattADC.ctrl, StatusConfig::VBATT_ADC_CHANNEL, &raw) != FSP_SUCCESS) {
    return false;
  }
  vbattRaw = raw;
  vbattVolts = vbattRaw * StatusConfig::VBATT_VOLTS_PER_COUNT;
  return true;
}
#endif

// The driver never reports a frame that nobody acknowledges, but the controller's
// own state does: error passive or bus off means our transmissions are not being
// acknowledged (wrong CAN speed, wiring, no other node) or the bus is noisy.
bool canControllerFaulted() {
  return canReady && (R_CAN0->STR & (R_CAN0_STR_EPST_Msk | R_CAN0_STR_BOST_Msk));
}

void updateStatusLEDs() {
  const unsigned long now = millis();
#ifndef PRODUCT_USB_CAN
  const bool cardPresent = isSDCardPresent();
#endif
  const CRGB off(0, 0, 0);
  const CRGB red(ledBrightness, 0, 0);
  const CRGB green(0, ledBrightness, 0);
  const CRGB blue(0, 0, ledBrightness);
  const CRGB white(ledBrightness, ledBrightness, ledBrightness);
#ifndef PRODUCT_USB_CAN
  const CRGB cyan(0, ledBrightness, ledBrightness);
  const CRGB yellow(ledBrightness, ledBrightness, 0);
#endif
  int canErrorCode = 0;
  const bool canFault = !canReady || CAN.isError(canErrorCode) || canControllerFaulted();
  const bool receiving = canMessageReceived && now - lastCANReceiveMillis < StatusConfig::CANTIMEOUT;
#ifndef PRODUCT_USB_CAN
  const bool recording = bufferIndex > 0 ||
      (logWriteCompleted && now - lastLogWriteMillis < StatusConfig::CANTIMEOUT);
  vbattValid = readVBATT();
#endif

#ifndef PRODUCT_USB_CAN
  if (menuActive) {
    const CRGB amber(ledBrightness / 2, ledBrightness / 6, 0);
    // Selected LED shows the current value: CAN 125k red, 250k blue, 500k white, 1000k green
    const CRGB canSpeedColors[] = {red, blue, white, green};
    for (int i = 0; i < numLEDs; i++) {
      pixels[i] = amber;
    }
    if (menuSelection == MENU_CAN_SPEED) {
      pixels[errorLED] = canSpeedColors[CANSpeed];
    } else if (menuSelection == MENU_TERMINATION) {
      pixels[terminationLED] = terminationEnabled ? green : red;
    } else if (menuSelection == MENU_LOGGING) {
      pixels[recordingLED] = !loggingEnabled ? red : obd2PollingEnabled ? cyan : green;
    } else if (menuSelection == MENU_LOG_FORMAT) {
      pixels[SDLED] = menuFormatError ? red : logFormat == LogFormat::Csv ? green : blue;
    }
    FastLED.show();
    return;
  }

  pixels[SDLED] = !cardPresent ? off : sdReady ? green : red;
  pixels[recordingLED] = !cardPresent || !loggingEnabled || savvyCAN ? off :
      (!sdReady || canFault || logBufferOverflow) ? red :
      obd2PollingEnabled ? cyan : recording ? green : white;
#else
  pixels[1] = off;
  pixels[3] = off;
#endif
  pixels[errorLED] = canFault ? red : receiving ? green : blue;
  pixels[terminationLED] = terminationEnabled ? white : off;
  if (StatusConfig::TERMINATION_SENSE_PIN >= 0) {
    pixels[terminationLED] =
        digitalRead(StatusConfig::TERMINATION_SENSE_PIN) == StatusConfig::TERMINATION_ACTIVE_LEVEL ? white : off;
  }
#ifdef PRODUCT_USB_CAN
  pixels[pwrLED] = booting ? CRGB(ledBrightness, 0, ledBrightness) : blue;
#else
  pixels[pwrLED] = booting ? CRGB(ledBrightness, 0, ledBrightness) : !vbattValid ? off :
      vbattVolts > StatusConfig::VEHICLE_POWER_THRESHOLD_VOLTS ? green : blue;
#endif
  FastLED.show();
}

void setTermination(bool enabled) {
  terminationEnabled = enabled;
  digitalWrite(StatusConfig::TERMINATION_CONTROL_PIN,
      enabled ? StatusConfig::TERMINATION_ON_LEVEL : !StatusConfig::TERMINATION_ON_LEVEL);
}

#ifndef PRODUCT_USB_CAN
ButtonEvent readButton(Button &button) {
  const unsigned long now = millis();
  const bool raw = digitalRead(button.pin) == LOW;
  if (raw != button.rawPressed) {
    button.rawPressed = raw;
    button.rawChangedMillis = now;
  }
  if (raw != button.pressed && now - button.rawChangedMillis >= StatusConfig::BUTTON_DEBOUNCE_MS) {
    button.pressed = raw;
    if (raw) {
      button.pressedMillis = now;
      button.longHandled = false;
    } else if (!button.longHandled) {
      return BUTTON_SHORT;
    }
  }
  if (button.pressed && !button.longHandled && now - button.pressedMillis >= StatusConfig::BUTTON_LONG_PRESS_MS) {
    button.longHandled = true;
    return BUTTON_LONG;
  }
  return BUTTON_NONE;
}
#endif

void handleButtons() {
#ifdef PRODUCT_USB_CAN
  if (terminationButton.update(digitalRead(StatusConfig::BUTTON1_PIN) == LOW,
      millis(), StatusConfig::BUTTON_DEBOUNCE_MS)) {
    setTermination(!terminationEnabled);
    EEPROM.update(terminationIndex, terminationEnabled);
    updateStatusLEDs();
  }
#else
  if (savvyCAN) return;
  const ButtonEvent button1Event = readButton(button1);
  const ButtonEvent button2Event = readButton(button2);
  if (button1Event != BUTTON_NONE || button2Event != BUTTON_NONE) {
    menuActivityMillis = millis();
  }
  if (button2Event == BUTTON_LONG || (!menuActive && button1Event == BUTTON_LONG)) {
    menuActive = !menuActive;
    menuSelection = MENU_CAN_SPEED;
    menuFormatError = false;
    updateStatusLEDs();
    return;
  }
  if (!menuActive) {
    return;
  }
  if (millis() - menuActivityMillis >= StatusConfig::MENU_IDLE_TIMEOUT_MS) {
    menuActive = false;
    updateStatusLEDs();
    return;
  }
  if (button1Event != BUTTON_NONE) {
    menuSelection = (menuSelection + 1) % MENU_ITEM_COUNT;
    menuFormatError = false;
    updateStatusLEDs();
  }
  if (button2Event == BUTTON_SHORT) {
    if (menuSelection == MENU_CAN_SPEED) {
      CANSpeed = (CANSpeed + 1) % 4;
      updateCANSpeed();
    } else if (menuSelection == MENU_TERMINATION) {
      setTermination(!terminationEnabled);
      EEPROM.update(terminationIndex, terminationEnabled);
      updateStatusLEDs();
    } else if (menuSelection == MENU_LOGGING) {
      if (!loggingEnabled) {
        setObd2Polling(false);
        startLogging();
      } else if (!obd2PollingEnabled) {
        setObd2Polling(true);
      } else {
        setObd2Polling(false);
        stopLogging();
      }
      updateStatusLEDs();
    } else if (menuSelection == MENU_LOG_FORMAT) {
      const FormatChangeResult result = setLogFormat(
          logFormat == LogFormat::Csv ? LogFormat::Binary : LogFormat::Csv);
      menuFormatError = result == FormatChangeResult::CannotClose || result == FormatChangeResult::ResumeFailed;
      updateStatusLEDs();
    }
  }
#endif
}

#ifndef PRODUCT_USB_CAN
bool isSDCardPresent() {
  return digitalRead(StatusConfig::SD_CARD_DETECT_PIN) == StatusConfig::SD_CARD_PRESENT_LEVEL;
}

bool checkSDCardPresent() {
  const SDCardDetect::State state = sdCardDetect.update(isSDCardPresent(), millis());
  if (state == SDCardDetect::ABSENT) {
    if (sdReady) {
      markSDUnavailable("Card removed (detect switch)");
    }
    return false;
  }
  if (state == SDCardDetect::SETTLING) return false;
  if (state == SDCardDetect::REINSERTED && sdFaultLatched) {
    // SdFat move discards the old handle without syncing it to the reinserted card.
    FsFile emptyFile;
    dataFile.move(&emptyFile);
    ++fileNum;
    nextSegmentIsRollover = false;
    sdSyncedBytes = 0;
    segmentStartedMillis = 0;
    logWriteCompleted = false;
    sdLastSyncMillis = millis();
    sdFaultLatched = false;
    sdLastServiceMillis = millis() - SD_RUNTIME_RETRY_MS;
  }
  return true;
}

void markSDUnavailable(const char *reason) {
  sdLastFailure = reason;
  sdLastErrorCode = sd.sdErrorCode();
  sdLastErrorData = sd.sdErrorData();
  if (sdReady) {
    sdFaultLatched = true;
  }
  sdReady = false;
  sdCardIdentityValid = false;
  sdUnconfirmedMessages += sdPendingMessages;
  sdDroppedMessages += sdPendingMessages;
  sdPendingMessages = 0;
  sdLastServiceMillis = millis();
  updateStatusLEDs();
}

void serviceSD() {
  if (!checkSDCardPresent() || sdFaultLatched || savvyCAN) {
    return;
  }
  const unsigned long interval = sdReady ? SD_HEALTH_INTERVAL_MS : SD_RUNTIME_RETRY_MS;
  if (millis() - sdLastServiceMillis < interval) {
    return;
  }
  if (!sdReady) {
    ++sdRuntimeAttempts;
    if (!sd.begin(CHIP_SELECT, SD_SCK_MHZ(sdSpiClockMHz))) {
      markSDUnavailable("Runtime mount");
      return;
    }
    if (!sd.card()->readCID(&sdCardIdentity)) {
      markSDUnavailable("Recovery card check");
      return;
    }
    sdCardIdentityValid = true;
    sdReady = true;
    updateStatusLEDs();
  } else {
    cid_t identity;
    const unsigned long healthStarted = micros();
    const bool healthOk = sd.card()->readCID(&identity);
    sdHealthTiming.record(micros() - healthStarted);
    if (!healthOk) {
      markSDUnavailable("Card check (removed or communication failed)");
      return;
    }
    if (sdCardIdentityValid && memcmp(&identity, &sdCardIdentity, sizeof(identity)) != 0) {
      markSDUnavailable("Card changed; remount required");
      return;
    }
    sdCardIdentity = identity;
    sdCardIdentityValid = true;
  }
  sdLastServiceMillis = millis();
}
#endif

void clearFilters(){
  CAN.end();
  CAN.setFilterMask_Extended(0x0);
  CAN.setFilterMask_Standard(0x0);
  CAN.clearError();
  canMessageReceived = false;
  canReady = CAN.begin(CANSpeedArray[CANSpeed]);
  updateStatusLEDs();
}

bool configureBridgeCAN(uint32_t bitrate, bool listenOnly) {
  if (listenOnly) return false;
  CAN.end();
  CAN.setFilterMask_Extended(0);
  CAN.setFilterMask_Standard(0);
  CAN.clearError();
  canReady = CAN.begin(bitrate);
  return canReady;
}

void closeBridgeCAN() {
  CAN.end();
  canReady = false;
}

bool sendBridgeCAN(uint32_t identifier, bool extended, uint8_t length, const uint8_t *data) {
  if (!canReady || length > 8) return false;
  const CanMsg frame(extended ? CanExtendedId(identifier) : CanStandardId(identifier), length, data);
  return CAN.write(frame) > 0;
}

#ifndef PRODUCT_USB_CAN
// A CAN controller retransmits an unacknowledged frame until somebody acknowledges it. For an OBD2
// request that would flood a bus running at another speed (or one nobody is on) with the same
// frame, so a request still pending OBD2_TX_TIMEOUT_MS after it was queued is withdrawn.
void withdrawUnacknowledgedRequest() {
  const uint8_t mailboxes[] = {0, 16};  // transmit mailboxes CAN.write() uses for 11-bit / 29-bit IDs
  for (uint8_t mailbox : mailboxes) {
    if (R_CAN0->MCTL_TX[mailbox] & R_CAN0_MCTL_TX_TRMREQ_Msk) {
      R_CAN0->MCTL_TX[mailbox] = 0;  // writing 0 to TRMREQ asks the controller to abort
      ++obd2RequestsWithdrawn;
    }
  }
}

// Requests the next OBD2 request in the cycle (see include/obd2_request.h
// and include/obd2_vehicles.h) so the vehicle's responses appear on the bus
// for normal CAN logging to capture.
void serviceObd2Polling() {
  if (!obd2PollingEnabled || savvyCAN || !canReady) return;
  Obd2::Request request;
  const uint32_t now = millis();
  if (now - obd2LastTransmitMillis >= OBD2_TX_TIMEOUT_MS) withdrawUnacknowledgedRequest();
  if (obd2Mode == 0 ? obd2Scanner.next(now, &request) : obd2Poller.next(now, &request)) {
    if (sendBridgeCAN(request.id, request.id > 0x7FF, 8, request.data)) {
      ++obd2RequestsSent;
      obd2LastTransmitMillis = now;
    } else {
      ++obd2RequestsRefused;
    }
  }
}

void setObd2Polling(bool enabled) {
  obd2PollingEnabled = enabled;
  EEPROM.update(obd2Index, enabled ? 1 : 0);
  obd2Poller.reset();
  obd2Scanner.reset();
  if (!enabled && canReady) withdrawUnacknowledgedRequest();
}

// Rebuilds the request source from the current mode: generic mode hands the
// selected PIDs to the scanner; a vehicle mode points the poller straight at
// its fixed (flash-resident) request list. Takes effect immediately.
void rebuildObd2Requests() {
  obd2Poller.setRequests(nullptr, 0);
  if (obd2Mode == 0) {
    // Generic mode: the selected PIDs are what the scanner prefers to poll
    // once it has discovered what the vehicle supports.
    const uint8_t mask = EEPROM.read(obd2PidMaskIndex);
    uint8_t wanted[Obd2::DEFAULT_PID_COUNT];
    size_t wantedCount = 0;
    for (size_t i = 0; i < Obd2::DEFAULT_PID_COUNT; ++i) {
      if (mask & (1 << i)) wanted[wantedCount++] = Obd2::DEFAULT_PIDS[i].pid;
    }
    obd2Scanner.setWanted(wanted, wantedCount);
    obd2Scanner.setMulti(EEPROM.read(obd2MultiIndex) == 1);
  } else if (obd2Mode - 1 < Obd2::VEHICLE_PROFILE_COUNT) {
    const Obd2::VehicleProfile &profile = Obd2::VEHICLE_PROFILES[obd2Mode - 1];
    obd2Poller.setRequests(profile.requests, profile.count);
  }
}

// Switches between generic mode (0) and a built-in vehicle profile
// (1-based Obd2::VEHICLE_PROFILES index), persisting the choice.
bool setObd2Mode(uint8_t mode) {
  if (mode != 0 && mode - 1 >= Obd2::VEHICLE_PROFILE_COUNT) return false;
  obd2Mode = mode;
  EEPROM.update(obd2ModeIndex, obd2Mode);
  rebuildObd2Requests();
  return true;
}

// Switches multi-PID requests (generic mode) on or off, persisting the choice.
void setObd2Multi(bool on) {
  EEPROM.update(obd2MultiIndex, on ? 1 : 0);
  obd2Scanner.setMulti(on);
}

// Includes/excludes one generic PID (by Obd2::DEFAULT_PIDS index) from the
// active request cycle; only affects polling while generic mode is active.
void setObd2PidSelected(size_t pidIndex, bool selected) {
  if (pidIndex >= Obd2::DEFAULT_PID_COUNT) return;
  uint8_t mask = EEPROM.read(obd2PidMaskIndex);
  if (selected) mask |= static_cast<uint8_t>(1 << pidIndex);
  else mask &= static_cast<uint8_t>(~(1 << pidIndex));
  EEPROM.update(obd2PidMaskIndex, mask);
  if (obd2Mode == 0) rebuildObd2Requests();
}

// Minimal ISO-TP flow-control responder: when an ECU starts a multi-frame
// OBD2/UDS response (First Frame, PCI high nibble 0x1) this immediately
// sends a "continue to send" Flow Control frame so the ECU keeps sending
// the remaining frames, which normal CAN logging then captures as-is.
//
// ponytail: stateless, no reassembly or per-ECU tracking (assumes at most
// one multi-frame exchange in flight at a time) - this is a raw logger, not
// a decoder. Upgrade path: track per-ECU state if overlapping multi-frame
// requests become a problem.
void serviceObd2FlowControl(const CanMsg &msg) {
  if (!obd2PollingEnabled || savvyCAN || !canReady) return;
  const uint32_t id = msg.isExtendedId() ? msg.getExtendedId() : msg.getStandardId();
  if (obd2Mode == 0) obd2Scanner.onResponse(id, msg.data, msg.data_length, millis());  // knows both ID formats
  if (id < Obd2::RESPONSE_ID_FIRST || id > Obd2::RESPONSE_ID_LAST) return;  // flow control below is 11-bit only
  if (msg.data_length < 1 || (msg.data[0] & 0xF0) != 0x10) return;
  const uint8_t flowControl[8] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  sendBridgeCAN(id - 8, false, 8, flowControl);
  obd2LastTransmitMillis = millis();  // the frame just queued gets its grace period too
}

void stopLogging() {
  noInterrupts();
  stoppedFramesRemaining = loggingEnabled ? CAN.available() : 0;
  interrupts();
  drainingStoppedFrames = stoppedFramesRemaining > 0;
  loggingEnabled = false;
  nextSegmentIsRollover = false;
  while (sdReady && (logQueue.size() || stoppedFramesRemaining)) {
    if (!logQueue.size()) logCAN();
    flushBufferToSD();
  }
  drainingStoppedFrames = false;
  stoppedFramesRemaining = 0;
  if (sdReady && dataFile.isOpen()) {
    finishLogSegment();
  }
}
#endif

void enterBridgeMode() {
#ifndef PRODUCT_USB_CAN
  loggingBeforeBridge = loggingEnabled;
  stopLogging();
  ++fileNum;
#endif
  savvyCAN = true;
  slcanBegin();
}

#ifndef PRODUCT_USB_CAN
void startLogging() {
  if (!loggingEnabled) {
    ++fileNum;
    nextSegmentIsRollover = false;
  }
  loggingEnabled = true;
  flushBufferToSD();
}

FormatChangeResult setLogFormat(LogFormat requested) {
  if (requested == logFormat) return FormatChangeResult::Unchanged;
  const bool wasLogging = loggingEnabled;
  if (wasLogging) {
    if (!sdReady || !checkSDCardPresent()) return FormatChangeResult::CannotClose;
    stopLogging();
    if (!sdReady || dataFile.isOpen() || logQueue.size() || sdPendingMessages) {
      loggingEnabled = true;
      return FormatChangeResult::CannotClose;
    }
  } else if (dataFile.isOpen() || logQueue.size() || sdPendingMessages) {
    return FormatChangeResult::CannotClose;
  }
  logFormat = requested;
  EEPROM.update(logFormatIndex, logFormatToStorage(logFormat));
  if (wasLogging) {
    startLogging();
    if (!sdReady || !dataFile.isOpen()) return FormatChangeResult::ResumeFailed;
  }
  return FormatChangeResult::Changed;
}
#endif

void setFilters(){
  clearFilters();
}

// Read the white/blacklist from the serial monitor
void readList(char list[NUM_ROWS][NUM_COLS]){
  int serialIndex = 0;
  recvWithStartEndMarkers();
  for(int i = 0; i < NUM_ROWS; i++){
    for(int j = 0; j < NUM_COLS; j++){
      list[i][j] = receivedChars[serialIndex];
      serialIndex++;
    }
  }
}

// Write the white/blacklist to the serial monitor
void writeList(char list[NUM_ROWS][NUM_COLS]){
  txDelay = true;
  for(int i = 0; i < NUM_ROWS; i++){
    for(int j = 0; j < NUM_COLS; j++){
      Serial.print(list[i][j]);
    }
    Serial.print("*");
  }
  Serial.print(">");
}

// Burn the white/blacklist to the EEPROM
void burnList(char list[NUM_ROWS][NUM_COLS], int index){
  int originalIndex = index;
  for(int i = 0; i < NUM_ROWS; i++){
    for(int j = 0; j < NUM_COLS; j++){
      EEPROM.update(index, list[i][j]);
      index++;
    }
    index = index + NUM_COLS;
  }
  updateList(list, originalIndex);
}

// Update the white/blacklist from the EEPROM
void updateList(char list[NUM_ROWS][NUM_COLS], int index){
  for(int i = 0; i < NUM_ROWS; i++){
    for(int j = 0; j < NUM_COLS; j++){
      list[i][j] = EEPROM.read(index);
      index++;
    }
    index = index + NUM_COLS;
  }
}

// Update the CANBus speed
void updateCANSpeed(){
  CAN.end();
  CAN.clearError();
  canMessageReceived = false;
  canReady = CAN.begin(CANSpeedArray[CANSpeed]);
  updateStatusLEDs();
  EEPROM.update(CANSpeedIndex, CANSpeed);
}

// Check if the CAN msg passes the blacklist
void loadLegacyRules() {
  for (int row = 0; row < NUM_ROWS; ++row) {
    for (int kind = 0; kind < 2; ++kind) {
      char value[5] = {};
      memcpy(value, kind ? blacklist[row] : whitelist[row], 4);
      const bool standard = value[3] == '-';
      if (standard) value[3] = '\0';
      char *end = nullptr;
      const uint32_t identifier = strtoul(value, &end, 16);
      FilterRule &rule = kind ? blacklistRules[row] : whitelistRules[row];
      rule.identifier = identifier;
      rule.extended = !standard;
      rule.active = end != value && *end == '\0' && identifier <= (standard ? 0x7FFUL : 0x1FFFFFFFUL);
    }
  }
}

void saveFilterRules(bool blacklistList) {
  const FilterRule *rules = blacklistList ? blacklistRules : whitelistRules;
  const int base = blacklistList ? 160 : 96;
  EEPROM.update(base, 0);
  for (int row = 0; row < NUM_ROWS; ++row) {
    const int offset = base + 1 + row * 5;
    for (int octet = 0; octet < 4; ++octet) {
      EEPROM.update(offset + octet, (rules[row].identifier >> (8 * octet)) & 0xFF);
    }
    EEPROM.update(offset + 4, (rules[row].active ? 1 : 0) | (rules[row].extended ? 2 : 0));
  }
  EEPROM.update(base, 0xA5);
}

void loadSavedFilterRules() {
  for (int kind = 0; kind < 2; ++kind) {
    const int base = kind ? 160 : 96;
    if (EEPROM.read(base) != 0xA5) continue;
    FilterRule *rules = kind ? blacklistRules : whitelistRules;
    for (int row = 0; row < NUM_ROWS; ++row) {
      const int offset = base + 1 + row * 5;
      rules[row].identifier = 0;
      for (int octet = 0; octet < 4; ++octet) {
        rules[row].identifier |= static_cast<uint32_t>(EEPROM.read(offset + octet)) << (8 * octet);
      }
      const uint8_t flags = EEPROM.read(offset + 4);
      rules[row].extended = (flags & 2) != 0;
      rules[row].active = (flags & 1) && flags <= 3 &&
          rules[row].identifier <= (rules[row].extended ? 0x1FFFFFFFUL : 0x7FFUL);
    }
  }
}

bool checkBlacklist(CanMsg msg){
  const bool extended = msg.isExtendedId();
  const uint32_t identifier = extended ? msg.getExtendedId() : msg.getStandardId();
  const FilterRule *rules = listState ? whitelistRules : blacklistRules;
  for (int row = 0; row < NUM_ROWS; ++row) {
    if (matchesRule(rules[row], identifier, extended)) return listState != 0;
  }
  return listState == 0;
}

// Drain received CAN messages for logging or the USB bridge.
void logCAN(){
#ifndef PRODUCT_USB_CAN
  const unsigned long drainStarted = micros();
#endif
  for (unsigned int drained = 0; drained < 32; ++drained) {
#ifndef PRODUCT_USB_CAN
    if (drainingStoppedFrames && stoppedFramesRemaining == 0) break;
    if (receiveMustWait(loggingEnabled, drainingStoppedFrames, savvyCAN, sdReady,
        logQueue.size(), BUFFER_SIZE)) break;
#endif
    noInterrupts();
    if (!CAN.available()) {
      interrupts();
      break;
    }
    CanMsg const MSG = CAN.read();
    interrupts();
#ifndef PRODUCT_USB_CAN
    if (drainingStoppedFrames) --stoppedFramesRemaining;
#endif
    lastCANReceiveMillis = millis();
    canMessageReceived = true;
    ++canFramesReceived;
    canLastReceivedId = MSG.isExtendedId() ? (MSG.getExtendedId() | 0x80000000u) : MSG.getStandardId();
#ifndef PRODUCT_USB_CAN
    serviceObd2FlowControl(MSG);

    bool filterPass = true;
    if(filterState == 1 && !savvyCAN){
      filterPass = checkBlacklist(MSG);
    }

    if(filterPass && !savvyCAN && (loggingEnabled || drainingStoppedFrames)){
      LoggedFrame frame = {};
      frame.timestampMillis = lastCANReceiveMillis;
      frame.identifier = MSG.isExtendedId() ? MSG.getExtendedId() : MSG.getStandardId();
      frame.extended = MSG.isExtendedId();
      frame.length = MSG.data_length;
      memcpy(frame.data, MSG.data, sizeof(frame.data));
      if (!logQueue.push(frame)) {
        ++sdDroppedMessages;
        ++sdQueueOverflows;
        logBufferOverflow = true;
        continue;
      }
      bufferIndex = logQueue.size();
      if (logQueue.size() > sdQueueHighWater) sdQueueHighWater = logQueue.size();
    }
#endif
    if (slcanCanRead()) {
      slcanReceive(MSG.isExtendedId() ? MSG.getExtendedId() : MSG.getStandardId(),
          MSG.isExtendedId(), MSG.data_length, MSG.data);
    }
  }
#ifndef PRODUCT_USB_CAN
  canDrainTiming.record(micros() - drainStarted);
#endif
}

#ifndef PRODUCT_USB_CAN
bool syncLogSegment() {
  if (!checkSDCardPresent() || !sdReady) return false;
  const unsigned long started = micros();
  const bool confirmed = LogPolicy::sync(dataFile, sdSyncedBytes);
  sdLastSyncMicros = micros() - started;
  sdSyncTiming.record(sdLastSyncMicros);
  if (sdLastSyncMicros > sdMaxSyncMicros) sdMaxSyncMicros = sdLastSyncMicros;
  if (!confirmed) {
    markSDUnavailable("Log sync (unconfirmed rows)");
    return false;
  }
  sdPendingMessages = 0;
  sdLastSyncMillis = millis();
  logWriteCompleted = true;
  lastLogWriteMillis = millis();
  return true;
}

void serviceCANBetweenFileOperations() {
  for (unsigned int pass = 0; pass < 8; ++pass) {
    if ((!loggingEnabled && !drainingStoppedFrames) || logQueue.size() >= BUFFER_SIZE) break;
    noInterrupts();
    const bool available = CAN.available() > 0;
    interrupts();
    if (!available) break;
    logCAN();
  }
}

bool finishLogSegment() {
  if (!syncLogSegment()) return false;
  serviceCANBetweenFileOperations();
  if (!checkSDCardPresent()) return false;
  const unsigned long closeStarted = micros();
  const bool closed = dataFile.close();
  sdCloseTiming.record(micros() - closeStarted);
  if (!closed) {
    markSDUnavailable("Segment close");
    return false;
  }
  serviceCANBetweenFileOperations();
  return true;
}

bool logNameConflict(const String &base, bool &conflict) {
  const char *extensions[] = {".csv", ".bin"};
  conflict = false;
  for (const char *extension : extensions) {
    if (!checkSDCardPresent() || !sdReady) return false;
    const unsigned long started = micros();
    const bool exists = sd.exists((base + extension).c_str());
    sdNameCheckTiming.record(micros() - started);
    serviceCANBetweenFileOperations();
    if (!checkSDCardPresent() || !sdReady) return false;
    if (sd.sdErrorCode()) {
      markSDUnavailable("Log filename check");
      return false;
    }
    if (exists) {
      conflict = true;
      return true;
    }
  }
  return true;
}

struct LogFileOperations {
  String requestedBase;

  void selectName(uint32_t suffix) {
    segmentBase = requestedBase;
    if (suffix) segmentBase += "_" + String(suffix);
  }

  bool nameConflict(bool &conflict) {
    return logNameConflict(segmentBase, conflict);
  }

  bool openExclusive() {
    if (!checkSDCardPresent() || !sdReady) return false;
    const char *extension = logFormat == LogFormat::Binary ? ".bin" : ".csv";
    if (!dataFile.open((segmentBase + extension).c_str(), O_WRONLY | O_CREAT | O_EXCL)) {
      markSDUnavailable("Log file open (collision or SD error)");
      return false;
    }
    return true;
  }

  void namesExhausted() {
    markSDUnavailable("Log filename suffix exhausted");
  }
};

void flushBufferToSD() {
  if (!checkSDCardPresent() || !sdReady || savvyCAN) {
    return;
  }
  if (bufferIndex == 0 && sdPendingMessages == 0 && (!loggingEnabled || dataFile.isOpen())) {
    return;
  }
  if (!dataFile.isOpen()) {
    const unsigned long openStarted = micros();
    segmentBase = String(fileCount) + "_" + String(fileNum);
    RTCTime logTime;
    if (RTC.isRunning() && RTC.getTime(logTime)) {
      const int year = logTime.getYear();
      const int month = static_cast<int>(logTime.getMonth()) + 1;
      const int day = logTime.getDayOfMonth();
      const int hour = logTime.getHour();
      const int minute = logTime.getMinutes();
      const int second = logTime.getSeconds();
      const int daysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
      const bool leapYear = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
      if (year > 2000 && year <= 2099 && month >= 1 && month <= 12 &&
          day >= 1 && day <= daysInMonth[month - 1] + (month == 2 && leapYear ? 1 : 0) &&
          hour >= 0 && hour <= 23 && minute >= 0 && minute <= 59 && second >= 0 && second <= 59) {
        char timestamp[21];
        snprintf(timestamp, sizeof(timestamp), "_%04d-%02d-%02d_%02d-%02d-%02d",
            year, month, day, hour, minute, second);
        segmentBase += timestamp;
      }
    }
    LogFileOperations operations = {segmentBase};
    const bool opened = LogFileCreation::create(operations, nextSegmentIsRollover);
    sdOpenTiming.record(micros() - openStarted);
    if (!opened) return;
    nextSegmentIsRollover = false;
    serviceCANBetweenFileOperations();
    if (!checkSDCardPresent() || !sdReady) return;
    sdSyncedBytes = 0;
    segmentStartedMillis = millis();
    const char *header = "Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8";
    const unsigned long headerStarted = micros();
    const bool headerWritten = logFormat == LogFormat::Binary ?
        dataFile.write(BinaryLog::Header, BinaryLog::HeaderSize) == BinaryLog::HeaderSize :
        dataFile.println(header) == strlen(header) + 2;
    sdHeaderTiming.record(micros() - headerStarted);
    if (!headerWritten || dataFile.getWriteError()) {
      if (sdReady) markSDUnavailable("Segment header");
      return;
    }
    serviceCANBetweenFileOperations();
    if (!syncLogSegment()) return;
    serviceCANBetweenFileOperations();
  }
  if (logQueue.size()) {
    if (!checkSDCardPresent()) return;
    const unsigned long formatStarted = micros();
    const CsvBatch batch = logFormat == LogFormat::Binary ?
        BinaryLog::prepare(logQueue, csvBatchBuffer, sizeof(csvBatchBuffer),
            dataFile.curPosition(), millis() - segmentStartedMillis, 24) :
        prepareCsvBatch(logQueue, csvBatchBuffer, sizeof(csvBatchBuffer),
            dataFile.curPosition(), millis() - segmentStartedMillis, 8);
    csvFormatTiming.record(micros() - formatStarted);
    if (!batch.rows && batch.stop == BatchStop::Invalid) {
      ++sdDroppedMessages;
      logQueue.pop();
      bufferIndex = logQueue.size();
    } else if (!batch.rows && batch.stop == BatchStop::Rotate) {
      if (finishLogSegment()) {
        ++fileNum;
        nextSegmentIsRollover = loggingEnabled;
      }
      return;
    } else if (!batch.rows && batch.stop == BatchStop::NoSpace) {
      markSDUnavailable("Log batch buffer too small");
      return;
    } else if (batch.rows) {
      if (millis() - segmentStartedMillis >= LogPolicy::SegmentMillis) {
        if (finishLogSegment()) {
          ++fileNum;
          nextSegmentIsRollover = loggingEnabled;
        }
        return;
      }
      sdPendingMessages += batch.rows;
      const unsigned long writeStarted = micros();
      const size_t bytesWritten = dataFile.write(csvBatchBuffer, batch.bytes);
      sdLastWriteMicros = micros() - writeStarted;
      sdWriteTiming.record(sdLastWriteMicros);
      if (sdLastWriteMicros > sdMaxWriteMicros) sdMaxWriteMicros = sdLastWriteMicros;
      if (sdLastWriteMicros >= 1000 && sdWritesAtLeast1ms != UINT32_MAX) ++sdWritesAtLeast1ms;
      if (sdLastWriteMicros >= 10000 && sdWritesAtLeast10ms != UINT32_MAX) ++sdWritesAtLeast10ms;
      removeAttemptedBatch(logQueue, batch.rows);
      bufferIndex = logQueue.size();
      if (bytesWritten != batch.bytes || dataFile.getWriteError()) {
        markSDUnavailable("Log write (unconfirmed rows)");
        return;
      }
      logCAN();
    }
  }
  if (sdPendingMessages && millis() - sdLastSyncMillis >= LogPolicy::SyncMillis) {
    if (!syncLogSegment()) return;
  }
  if (logQueue.size() < BUFFER_SIZE) logBufferOverflow = false;
}
#endif

// Receive data from the serial monitor bracketed by '<>'
// Credit: https://forum.arduino.cc/t/serial-input-basics-updated/382007
void recvWithStartEndMarkers() {
  static boolean recvInProgress = false;
  static byte ndx = 0;
  char startMarker = '<';
  char endMarker = '>';
  char rc;

  while (Serial.available() > 0 && newData == false) {
    rc = Serial.read();
    if (recvInProgress == true) {
      if (rc != endMarker) {
        receivedChars[ndx] = rc;
        ndx++;
        if (ndx >= NUM_CHARS) {
          ndx = NUM_CHARS - 1;
        }
      }
      else {
        receivedChars[ndx] = '\0'; // terminate the string
        recvInProgress = false;
        ndx = 0;
        newData = true;
      }
    }
    else if (rc == startMarker) {
      recvInProgress = true;
    }
  }
  newData = false;
}