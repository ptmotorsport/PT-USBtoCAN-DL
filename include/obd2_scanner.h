#pragma once
#include <stddef.h>
#include <stdint.h>
#include "obd2_request.h"

// Generic-mode scanner for ISO 15765-4 (CAN, 11-bit) / SAE J1979: behaves
// like a scan tool plugged into an unknown vehicle.
//
//   1. Discovery: broadcast Mode 01 PID $00 on 0x7DF; every ECU answers on
//      0x7E8-0x7EF with a 32-bit map of the PIDs it supports ($01-$20). If
//      the last bit is set the next map ($20, $40 ... $E0) is requested too.
//      Maps from different ECUs are OR-ed together.
//   2. Polling: cycle the supported PIDs from the user's wanted list (or, if
//      the vehicle supports none of them, the first supported PIDs), never
//      more than MAX_ACTIVE_REQUESTS. PIDs the vehicle did not list are never
//      requested. Closed loop: the next request goes out once the ECUs have
//      answered the last one, so a fast ECU is polled fast and a slow one is
//      not flooded. POLL_MIN_GAP_MS caps the rate; if nobody answers, the pace
//      falls back to one request per poll interval (100 ms by default).
//      Optionally (setMulti) one request asks for up to six PIDs at once, which
//      multiplies the PID rate; the reply is then a multi-frame ISO-TP message.
//      The first requests are a probe: if the vehicle does not return every PID
//      asked for, in full, single requests are used instead.
//   3. If nothing answers for SILENCE_MS (ignition off, cable unplugged) the
//      scan restarts from discovery.
//
// If the vehicle never answers PID $00 (some aftermarket ECUs skip it) the
// wanted list is polled unfiltered, once, so this is never worse than a fixed
// list. That poll is also what runs while a sleeping vehicle has not woken up
// yet; the moment something answers it, discovery runs again (once), because an
// unsupported PID is never answered and would cost a full reply timeout in
// every cycle. A silent vehicle is never given up on: the OBD2 port is powered with
// the ignition off, so the logger normally starts long before the vehicle's
// bus wakes up. PID $00 is asked again every DISCOVERY_RETRY_MS (plus the
// reply window) for as long as nobody answers, which finds the vehicle about
// a second after it wakes. The price is steady diagnostic traffic, which can
// keep some vehicles' networks awake and flatten the battery: unplug the
// logger or turn OBD2 off when parked.
//
// Both ISO 15765-4 addressing formats are probed: 11-bit (request 0x7DF,
// replies 0x7E8-0x7EF) and 29-bit (request 0x18DB33F1, replies 0x18DAF1xx).
// Unanswered PID $00 attempts take turns between them and the first reply
// fixes the format for everything after it.
//
// Pure logic: the caller supplies millis() and feeds received frames in.
//
// ponytail: the formats take turns instead of both being sent on every
// attempt, so a vehicle that wakes just after its format's turn is found one
// attempt later (about 0.65 s). Upgrade path: send both each attempt. The
// CAN speed is not searched: it is set manually.
namespace Obd2 {

constexpr uint32_t RESPONSE_ID_FIRST = 0x7E8;
constexpr uint32_t RESPONSE_ID_LAST = 0x7EF;
constexpr uint32_t RESPONSE_ID_29_FIRST = 0x18DAF100;  // 29-bit replies: ECU xx to tester F1
constexpr uint32_t RESPONSE_ID_29_LAST = 0x18DAF1FF;
constexpr uint32_t DISCOVERY_WINDOW_MS = 150;   // collect replies to one support-map request
constexpr uint32_t DISCOVERY_RETRY_MS = 500;    // pause before re-asking PID $00 if nobody answered; never grows
constexpr uint8_t DISCOVERY_ATTEMPTS = 3;       // unanswered PID $00 requests before the one-off unfiltered poll
constexpr uint32_t SILENCE_MS = 5000;           // no reply while polling -> rediscover
constexpr uint32_t POLL_MIN_GAP_MS = 20;        // never poll faster than this, however fast the ECUs answer
constexpr uint32_t POLL_QUIET_MS = 10;          // after the newest reply, let the other ECUs finish before asking again
constexpr uint8_t MULTI_MAX_MISSES = 3;         // incomplete answers to multi-PID requests before giving up on them

class Scanner {
public:
  enum class Multi : uint8_t { Off, Probing, Confirmed, Unsupported };

  // pollIntervalMillis: how long to wait for an answer before asking the next PID anyway.
  explicit Scanner(uint32_t pollIntervalMillis = 100) : intervalMillis_(pollIntervalMillis) {
    reset();
  }

  // PIDs the user wants polled, in priority order (copied, capped).
  void setWanted(const uint8_t *pids, size_t count) {
    wantedCount_ = count < MAX_ACTIVE_REQUESTS ? count : MAX_ACTIVE_REQUESTS;
    for (size_t i = 0; i < wantedCount_; ++i) wanted_[i] = pids[i];
    reset();
  }

  // Forget everything (newly enabled, new settings), including the learned
  // addressing, whether the unfiltered poll was used and what the vehicle
  // can do with multi-PID requests.
  void reset() {
    fallbackUsed_ = false;
    fallbackRetried_ = false;
    extended_ = false;
    multiState_ = Multi::Probing;
    multiMisses_ = 0;
    restartDiscovery();
  }

  // Ask for several PIDs per request (generic 11-bit addressing only: the reply's flow
  // control is not answered for 29-bit IDs).
  void setMulti(bool on) { multi_ = on; }
  Multi multi() const { return multi_ ? multiState_ : Multi::Off; }

  // Returns true and fills *out when a request should be sent now.
  bool next(uint32_t now, Request *out) {
    return phase_ == Phase::Discover ? nextDiscover(now, out) : nextPoll(now, out);
  }

  // Feed every received frame. Returns true if it was a Mode 01 reply from
  // an OBD2 ECU (0x7E8-0x7EF); non-OBD2 traffic is ignored.
  bool onResponse(uint32_t id, const uint8_t *data, uint8_t length, uint32_t now) {
    const bool is29Bit = id >= RESPONSE_ID_29_FIRST && id <= RESPONSE_ID_29_LAST;
    if (!is29Bit && (id < RESPONSE_ID_FIRST || id > RESPONSE_ID_LAST)) return false;
    if (length < 3) return false;
    if (data[1] == 0x7F && data[2] == SERVICE_CURRENT_DATA) {  // negative reply: ECU is alive
      markAlive(now);
      markAnswered(now);
      return true;
    }
    const uint8_t pci = data[0] >> 4;  // ISO 15765-2 frame type
    if (pci == 0x2) {  // consecutive frame of the multi-frame reply the pending request started
      if (!replied_) return false;
      markAnswered(now);
      if (id == fullId_ && rxBytes_ < expectLen_) {
        rxBytes_ = static_cast<uint8_t>(rxBytes_ + 7);
        if (rxBytes_ >= expectLen_) gotFull_ = true;
      }
      return true;
    }
    const bool single = pci == 0x0 && data[1] == 0x40 + SERVICE_CURRENT_DATA;
    const bool first = pci == 0x1 && data[2] == 0x40 + SERVICE_CURRENT_DATA;
    if (!single && !first) return false;
    markAlive(now);
    markAnswered(now);
    const uint16_t total = single ? data[0] : ((data[0] & 0x0F) << 8) | data[1];  // bytes in the reply
    if (pendingCount_ > 1 && total == expectLen_) {  // some ECU is returning every PID we asked for
      if (single) {
        gotFull_ = true;
      } else {  // the rest has to arrive too: a first frame carries 6 bytes of the reply
        fullId_ = id;
        rxBytes_ = 6;
      }
    }
    if (single && phase_ == Phase::Discover && awaiting_ && data[2] == base_ && data[0] == 0x06 && length >= 7) {
      const uint32_t map = (static_cast<uint32_t>(data[3]) << 24) | (static_cast<uint32_t>(data[4]) << 16) |
                           (static_cast<uint32_t>(data[5]) << 8) | data[6];
      for (int i = 0; i < 32; ++i) {
        const int pid = base_ + 1 + i;
        if ((map & (0x80000000u >> i)) && pid <= 0xFF) setSupported(static_cast<uint8_t>(pid));
      }
      answered_ = true;
      extended_ = is29Bit;  // the vehicle chose its addressing: keep using it
    }
    return true;
  }

  bool polling() const { return phase_ == Phase::Poll; }
  // True once an ECU has answered the PID $00 support request.
  bool discovered() const { return discovered_; }
  // True when requests use 29-bit addressing (the vehicle's, once discovered).
  bool extended() const { return extended_; }
  bool supported(uint8_t pid) const { return (supported_[pid >> 3] >> (pid & 7)) & 1; }
  size_t pollCount() const { return pollCount_; }
  uint8_t pollPid(size_t index) const { return pollPids_[index]; }

private:
  enum class Phase : uint8_t { Discover, Poll };

  static bool reached(uint32_t now, uint32_t when) { return static_cast<int32_t>(now - when) >= 0; }

  void setSupported(uint8_t pid) { supported_[pid >> 3] |= static_cast<uint8_t>(1u << (pid & 7)); }

  // Any OBD2 reply: the vehicle is awake, so the unfiltered poll is available again.
  void markAlive(uint32_t now) {
    lastReply_ = now;
    fallbackUsed_ = false;
  }

  // An ECU answered the pending poll request. The newest reply wins: further ECUs may still follow.
  void markAnswered(uint32_t now) {
    if (phase_ != Phase::Poll || !sentAny_) return;
    replied_ = true;
    repliedAt_ = now;
  }

  // Closed loop: ask again once the ECUs have answered and gone quiet, never faster than
  // POLL_MIN_GAP_MS, and after intervalMillis_ regardless if nobody answers.
  bool pollReady(uint32_t now) const {
    if (!sentAny_) return true;
    if (!reached(now, sentAt_ + POLL_MIN_GAP_MS)) return false;
    return replied_ ? reached(now, repliedAt_ + POLL_QUIET_MS) : reached(now, sentAt_ + intervalMillis_);
  }

  // How many PIDs the next request carries: as many of the next PIDs in the cycle as have a
  // known value size (up to six) while multi-PID requests are on and not refused by the vehicle.
  size_t groupSize() const {
    if (!multi_ || multiState_ == Multi::Unsupported || extended_) return 1;
    size_t count = 0;
    while (count < MULTI_MAX_PIDS && count < pollCount_ &&
           pidDataBytes(pollPids_[(pollIndex_ + count) % pollCount_]) != 0) {
      ++count;
    }
    return count ? count : 1;
  }

  // Did the last multi-PID request get a complete answer from some ECU? Answers that are never
  // complete, three times running, mean this vehicle cannot do it. Silence proves nothing.
  void judgeMulti() {
    if (!sentAny_ || pendingCount_ < 2) return;
    if (gotFull_) {
      multiState_ = Multi::Confirmed;
      multiMisses_ = 0;
    } else if (replied_ && multiState_ != Multi::Confirmed && ++multiMisses_ >= MULTI_MAX_MISSES) {
      multiState_ = Multi::Unsupported;
    }
  }

  // Start discovery over, keeping the learned addressing and whether the
  // unfiltered poll was used (used after silence).
  void restartDiscovery() {
    phase_ = Phase::Discover;
    started_ = false;
    awaiting_ = false;
    answered_ = false;
    discovered_ = false;
    attempts_ = 0;
    base_ = 0x00;
    for (size_t i = 0; i < sizeof(supported_); ++i) supported_[i] = 0;
    pollCount_ = 0;
    pollIndex_ = 0;
  }

  bool nextDiscover(uint32_t now, Request *out) {
    if (!started_) {
      started_ = true;
      deadline_ = now;
    }
    if (!reached(now, deadline_)) return false;
    if (awaiting_) {  // the collection window for base_ has just ended
      awaiting_ = false;
      if (!answered_) {
        if (base_ != 0x00) return finishDiscovery(now, out, true);
        extended_ = !extended_;  // nobody answered: try the other addressing next
        if (!fallbackUsed_ && ++attempts_ >= DISCOVERY_ATTEMPTS) {
          fallbackUsed_ = true;
          return finishDiscovery(now, out, false);
        }
        deadline_ = now + DISCOVERY_RETRY_MS;
        return false;
      }
      if (base_ == 0xE0 || !supported(base_ + 0x20)) return finishDiscovery(now, out, true);
      base_ = static_cast<uint8_t>(base_ + 0x20);
    }
    *out = genericRequest(base_, extended_);
    awaiting_ = true;
    answered_ = false;
    deadline_ = now + DISCOVERY_WINDOW_MS;
    return true;
  }

  bool finishDiscovery(uint32_t now, Request *out, bool vehicleAnswered) {
    discovered_ = vehicleAnswered;
    if (vehicleAnswered) fallbackRetried_ = false;
    if (!vehicleAnswered) extended_ = false;  // unfiltered polling suits aftermarket ECUs, which use 11-bit IDs
    phase_ = Phase::Poll;
    pollCount_ = 0;
    pollIndex_ = 0;
    if (vehicleAnswered) {
      for (size_t i = 0; i < wantedCount_; ++i) {
        if (supported(wanted_[i])) pollPids_[pollCount_++] = wanted_[i];
      }
      // None of the wanted PIDs exist on this vehicle (e.g. an EV has no
      // RPM): poll whatever it does support instead of staying silent.
      if (pollCount_ == 0) {
        for (int pid = 1; pid <= 0xFF && pollCount_ < MAX_ACTIVE_REQUESTS; ++pid) {
          if (pid % 0x20 != 0 && supported(static_cast<uint8_t>(pid))) {  // support maps are not data
            pollPids_[pollCount_++] = static_cast<uint8_t>(pid);
          }
        }
      }
    }
    if (pollCount_ == 0) {  // no usable discovery result: fall back to the wanted list as-is
      for (size_t i = 0; i < wantedCount_; ++i) pollPids_[pollCount_++] = wanted_[i];
    }
    sentAny_ = false;
    replied_ = false;
    lastReply_ = now;
    return nextPoll(now, out);
  }

  bool nextPoll(uint32_t now, Request *out) {
    if (reached(now, lastReply_ + SILENCE_MS)) {
      restartDiscovery();
      return false;
    }
    // The unfiltered poll was a guess made while nobody answered (typically a vehicle that was still
    // asleep). Once something answers it, ask PID $00 again, once, so that only the PIDs the vehicle
    // supports are polled. Anything that never answers PID $00 simply drops back to the unfiltered poll.
    if (!discovered_ && !fallbackRetried_ && replied_) {
      fallbackRetried_ = true;
      fallbackUsed_ = false;
      restartDiscovery();
      return nextDiscover(now, out);
    }
    if (pollCount_ == 0 || !pollReady(now)) return false;
    judgeMulti();
    const size_t count = groupSize();
    uint8_t pids[MULTI_MAX_PIDS];
    uint8_t expect = 1;  // the reply is 41, then each PID and its value
    for (size_t i = 0; i < count; ++i) {
      pids[i] = pollPids_[(pollIndex_ + i) % pollCount_];
      expect = static_cast<uint8_t>(expect + 1 + pidDataBytes(pids[i]));
    }
    *out = count > 1 ? multiRequest(pids, count, extended_) : genericRequest(pids[0], extended_);
    pendingCount_ = static_cast<uint8_t>(count);
    expectLen_ = expect;
    gotFull_ = false;
    fullId_ = 0;
    pollIndex_ = (pollIndex_ + count) % pollCount_;
    sentAt_ = now;
    sentAny_ = true;
    replied_ = false;
    return true;
  }

  uint32_t intervalMillis_;
  Phase phase_;
  bool started_;
  bool awaiting_;
  bool answered_;
  bool discovered_;
  bool fallbackUsed_;
  bool fallbackRetried_;
  bool extended_;
  uint8_t attempts_;
  uint8_t base_;
  uint32_t deadline_ = 0;
  uint32_t sentAt_ = 0;     // when the last poll request went out
  uint32_t repliedAt_ = 0;  // when the newest reply to it arrived
  bool sentAny_ = false;    // false until the first poll request of this phase
  bool replied_ = false;    // some ECU answered the pending request
  bool multi_ = false;      // multi-PID requests wanted
  Multi multiState_ = Multi::Probing;
  uint8_t multiMisses_ = 0;
  uint8_t pendingCount_ = 1;  // PIDs in the pending request
  uint8_t expectLen_ = 0;     // reply length that answers it in full
  uint8_t rxBytes_ = 0;       // of that reply, received so far (first frame + consecutive frames)
  uint32_t fullId_ = 0;       // the ECU whose first frame announced a complete reply
  bool gotFull_ = false;      // the pending request was answered in full
  uint32_t lastReply_ = 0;
  uint8_t supported_[32];
  uint8_t wanted_[MAX_ACTIVE_REQUESTS];
  size_t wantedCount_ = 0;
  uint8_t pollPids_[MAX_ACTIVE_REQUESTS];
  size_t pollCount_;
  size_t pollIndex_;
};

}  // namespace Obd2
