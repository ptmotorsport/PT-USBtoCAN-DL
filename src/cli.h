#pragma once

#include <Arduino.h>
#ifndef PRODUCT_USB_CAN
#include <RTC.h>
#endif

// CLI command handler
class CLIHandler {
public:
  CLIHandler();
  void begin();
  void process();

private:
  // Command parsing
  String readLine();
  void handleCommand(const String &line);

  // Menu functions
  void showHelp();
  void showStatus();
  void showConfig();
#ifndef PRODUCT_USB_CAN
  void showRTCDiag();
#endif
  void showCANDiag();
  void runCANSelfTest();
#ifndef PRODUCT_USB_CAN
  void showSDDiag();
#endif

#ifndef PRODUCT_USB_CAN
  // RTC utilities
  String detectRTCClockSource();
  String detectSOSCStatus();

  // RTC functions
  void setRTCTime(const String &arg);
  void syncRTCDateTime(const String &arg);
#endif

  // CAN functions
  void setCANSpeed(const String &arg);
  void setCANMode(const String &arg);
  void enableFilters();
  void disableFilters();
  void enableWhitelist();
  void disableWhitelist();
#ifndef PRODUCT_USB_CAN
  void enableObd2();
  void disableObd2();
  void showObd2Pids();
  void showObd2Supported();
  void selectObd2Pid(const String &arg, bool selected);
  void setObd2MultiCommand(String arg);
  void showObd2Vehicles();
  void setObd2ModeCommand(const String &arg);
  void showObd2ModeCommand();
#endif

  // Filter list functions
  void readWhitelist();
  void writeWhitelist();
  void burnWhitelist();
  void readBlacklist();
  void writeBlacklist();
  void burnBlacklist();

  // SavvyCAN mode
  void toggleSavvyCAN();
#ifndef PRODUCT_USB_CAN
  void resetFileCount();
#endif

  // Configuration print
  void printBanner();
};

extern CLIHandler cli;
