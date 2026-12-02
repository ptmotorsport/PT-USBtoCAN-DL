#pragma once
#include <stddef.h>
#include <stdint.h>

// SAE J1979 Mode 01 ("generic OBD2") request framing plus a round-robin
// polling scheduler for the OBD2 logging mode: periodically asks the
// vehicle for data so the ECU's responses appear on the bus and are
// captured by the existing CAN logging path. Vehicle-specific UDS (Mode 22)
// requests reuse the same Request/Poller machinery - see obd2_vehicles.h.
//
// ponytail: no multi-frame (ISO-TP) response reassembly on-device - this is
// a raw CAN logger, not a decoder, so multi-frame responses are captured as
// individual frames for offline analysis. A minimal flow-control responder
// (see USBtoCAN_Datalogger.ino) lets ECUs send multi-frame data; it isn't
// reassembled here. Upgrade path: add reassembly if live decoding is ever
// needed.
namespace Obd2 {

// Functional broadcast request ID for generic Mode 01 requests; every ECU
// listens, and responses arrive individually addressed on 0x7E8-0x7EF where
// normal logging picks them up like any other received frame.
constexpr uint32_t REQUEST_ID = 0x7DF;
// ISO 15765-4 also defines 29-bit addressing: the same functional request from
// tester address F1 (ECU replies arrive on 0x18DAF1xx).
constexpr uint32_t REQUEST_ID_29 = 0x18DB33F1;
constexpr uint8_t SERVICE_CURRENT_DATA = 0x01;

// A single CAN request frame: arbitration ID + full 8-byte payload. Generic
// requests target the broadcast ID; vehicle-specific requests are UDS Mode
// 22 (ReadDataByIdentifier) sent to a physically-addressed ECU (0x7E0-0x7E7).
struct Request {
  uint32_t id;
  uint8_t data[8];
};

struct NamedPid {
  uint8_t pid;
  const char *name;
  uint8_t dataBytes;  // size of the PID's value in a Mode 01 reply
};

// The PIDs generic mode can be told to poll: RPM, vehicle speed, coolant temp, throttle position, intake air
// temp, MAF rate, intake manifold pressure, timing advance. `OBD2 SELECT/DESELECT <n>` toggles entry n (its
// 1-based position here) and the choice is a bitmask in EEPROM byte 68 (bit n-1), so there are at most 8
// entries and their order must not change between releases. dataBytes is the PID's value size from SAE
// J1979; multi-PID requests need it. Adding or swapping a PID, and the planned changes: OBD2_PID_SELECTION.md.
constexpr NamedPid DEFAULT_PIDS[] = {
    {0x0C, "RPM", 2},       {0x0D, "Speed", 1}, {0x05, "CoolantTemp", 1}, {0x11, "Throttle", 1},
    {0x0F, "IntakeAir", 1}, {0x10, "MAF", 2},   {0x0B, "MAP", 1},         {0x0E, "TimingAdv", 1},
};
constexpr size_t DEFAULT_PID_COUNT = sizeof(DEFAULT_PIDS) / sizeof(DEFAULT_PIDS[0]);
static_assert(DEFAULT_PID_COUNT <= 8, "generic PID selection is a single EEPROM bitmask byte");

// Size of a PID's value in a Mode 01 reply, 0 if unknown (only the selectable PIDs are known).
inline uint8_t pidDataBytes(uint8_t pid) {
  for (size_t i = 0; i < DEFAULT_PID_COUNT; ++i) {
    if (DEFAULT_PIDS[i].pid == pid) return DEFAULT_PIDS[i].dataBytes;
  }
  return 0;
}

// Upper bound on simultaneously active requests regardless of mode: keeps
// the polling cycle time bounded (<= MAX_ACTIVE_REQUESTS * interval) so
// OBD2 traffic can't crowd out normal CAN logging bandwidth.
constexpr size_t MAX_ACTIVE_REQUESTS = 16;

// Fills an 8-byte CAN payload with a standard Mode 01 PID request:
// length=2, service 01, requested PID, zero-padded.
inline void buildRequest(uint8_t pid, uint8_t data[8]) {
  data[0] = 0x02;
  data[1] = SERVICE_CURRENT_DATA;
  data[2] = pid;
  for (int i = 3; i < 8; ++i) data[i] = 0x00;
}

// Builds a full generic (broadcast) request for one Mode 01 PID, with 11-bit
// or 29-bit addressing.
inline Request genericRequest(uint8_t pid, bool extended = false) {
  Request request;
  request.id = extended ? REQUEST_ID_29 : REQUEST_ID;
  buildRequest(pid, request.data);
  return request;
}

// SAE J1979 lets one Mode 01 request ask for up to six PIDs: length = 1 + count,
// service 01, the PIDs, zero-padded. The reply carries 41 followed by each PID
// and its value (multi-frame once it no longer fits in one CAN frame).
constexpr size_t MULTI_MAX_PIDS = 6;
inline Request multiRequest(const uint8_t *pids, size_t count, bool extended = false) {
  Request request = genericRequest(count ? pids[0] : 0, extended);
  if (count > MULTI_MAX_PIDS) count = MULTI_MAX_PIDS;
  request.data[0] = static_cast<uint8_t>(1 + count);
  for (size_t i = 1; i < count; ++i) request.data[2 + i] = pids[i];
  return request;
}

// Cycles through a request list, indicating when (and which request) to
// send next at a fixed interval. Pure and millis-wraparound safe; the
// caller supplies elapsed milliseconds so this is testable without Arduino.
class Poller {
public:
  explicit Poller(const Request *requests = nullptr, size_t count = 0,
      uint32_t intervalMillis = 100)
      : requests_(requests), count_(count), intervalMillis_(intervalMillis) {}

  // Repoints the cycle at a different request list (e.g. switching between
  // generic and vehicle mode) and restarts it, due immediately.
  void setRequests(const Request *requests, size_t count) {
    requests_ = requests;
    count_ = count;
    reset();
  }

  // Returns true and fills *out when a new request is due, advancing the
  // cycle and the next due time. Returns false (leaving *out untouched) if
  // not due yet or the list is empty.
  bool next(uint32_t nowMillis, Request *out) {
    if (count_ == 0 || requests_ == nullptr) return false;
    if (!started_) {
      started_ = true;
      dueMillis_ = nowMillis;
    }
    if (static_cast<int32_t>(nowMillis - dueMillis_) < 0) return false;
    *out = requests_[index_];
    index_ = (index_ + 1) % count_;
    dueMillis_ = nowMillis + intervalMillis_;
    return true;
  }

  // Restarts the cycle from the first request, due immediately.
  void reset() { started_ = false; index_ = 0; }

private:
  const Request *requests_;
  size_t count_;
  uint32_t intervalMillis_;
  bool started_ = false;
  uint32_t dueMillis_ = 0;
  size_t index_ = 0;
};

}  // namespace Obd2
