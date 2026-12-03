#pragma once
#include <stddef.h>
#include "obd2_request.h"

// Small built-in catalog of vehicle-specific UDS (Mode 22) PID requests, for
// vehicles whose generic Mode 01 data is sparse (common on EVs - battery
// current/voltage/SOC/temperatures are manufacturer-specific). Each profile
// is a short, fixed list of physically-addressed requests, kept small
// deliberately (see Obd2::MAX_ACTIVE_REQUESTS) so switching to a vehicle
// mode cannot flood the bus or crowd out normal CAN logging.
//
// Request IDs/PIDs sourced from Iternio-Planning-AB/ev-obd-pids
// (github.com/Iternio-Planning-AB/ev-obd-pids, Apache-2.0), which credits
// JejuSoul (github.com/JejuSoul/OBD-PIDs-for-HKMC-EVs) for the Hyundai/Kia
// data and Sean Graham (allev.info) for the Chevrolet Bolt data.
//
// ponytail: only two reference profiles are embedded to keep flash usage
// and poll-cycle time small; add more VehicleProfile entries below (plus a
// *_REQUESTS array) as needed rather than building a generic importer for
// this 8-bit MCU.
namespace Obd2 {

struct VehicleProfile {
  const char *name;
  const Request *requests;
  size_t count;
};

// Hyundai/Kia E-GMP platform (e.g. Ioniq 5/6, EV6): battery ECU on 0x7E4.
constexpr Request IONIQ5_REQUESTS[] = {
    {0x7E4, {0x03, 0x22, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00}},  // current/voltage/SOC/temps
    {0x7E4, {0x03, 0x22, 0x01, 0x05, 0x00, 0x00, 0x00, 0x00}},  // SOC (BMS)/SOH
};

// Chevrolet Bolt: body control (0x7E0), powertrain/current (0x7E1), battery
// ECU (0x7E4).
constexpr Request BOLT_REQUESTS[] = {
    {0x7E0, {0x03, 0x22, 0x00, 0x0D, 0x00, 0x00, 0x00, 0x00}},  // speed
    {0x7E1, {0x03, 0x22, 0x24, 0x14, 0x00, 0x00, 0x00, 0x00}},  // current
    {0x7E1, {0x03, 0x22, 0x28, 0x85, 0x00, 0x00, 0x00, 0x00}},  // voltage
    {0x7E1, {0x03, 0x22, 0x28, 0x89, 0x00, 0x00, 0x00, 0x00}},  // is_parked
    {0x7E4, {0x03, 0x22, 0x80, 0x1F, 0x00, 0x00, 0x00, 0x00}},  // ext_temp
    {0x7E4, {0x03, 0x22, 0x43, 0x4F, 0x00, 0x00, 0x00, 0x00}},  // batt_temp
    {0x7E4, {0x03, 0x22, 0x45, 0x31, 0x00, 0x00, 0x00, 0x00}},  // is_charging/is_dcfc
    {0x7E4, {0x03, 0x22, 0x45, 0xF9, 0x00, 0x00, 0x00, 0x00}},  // capacity
    {0x7E4, {0x03, 0x22, 0x83, 0x34, 0x00, 0x00, 0x00, 0x00}},  // soc
};

constexpr VehicleProfile VEHICLE_PROFILES[] = {
    {"IONIQ5", IONIQ5_REQUESTS, sizeof(IONIQ5_REQUESTS) / sizeof(Request)},
    {"BOLT", BOLT_REQUESTS, sizeof(BOLT_REQUESTS) / sizeof(Request)},
};
constexpr size_t VEHICLE_PROFILE_COUNT = sizeof(VEHICLE_PROFILES) / sizeof(VehicleProfile);

static_assert(sizeof(IONIQ5_REQUESTS) / sizeof(Request) <= MAX_ACTIVE_REQUESTS,
    "vehicle profile exceeds active request cap");
static_assert(sizeof(BOLT_REQUESTS) / sizeof(Request) <= MAX_ACTIVE_REQUESTS,
    "vehicle profile exceeds active request cap");

}  // namespace Obd2
