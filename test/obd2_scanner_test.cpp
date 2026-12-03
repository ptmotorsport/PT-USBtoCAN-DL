#include "../include/obd2_scanner.h"
#include <assert.h>
#include <stdio.h>

// Bit for `pid` inside the support map that covers it (bit31 = first PID of
// the page, bit0 = the next support-map PID).
static uint32_t bit(uint8_t pid) { return 0x80000000u >> ((pid - 1) % 32); }

static void reply(Obd2::Scanner &s, uint32_t id, uint8_t page, uint32_t map, uint32_t now) {
  const uint8_t d[8] = {0x06, 0x41, page, static_cast<uint8_t>(map >> 24), static_cast<uint8_t>(map >> 16),
      static_cast<uint8_t>(map >> 8), static_cast<uint8_t>(map), 0x00};
  assert(s.onResponse(id, d, 8, now));
}

static bool asks(Obd2::Scanner &s, uint32_t now, uint8_t pid, bool extended = false) {
  Obd2::Request r;
  return s.next(now, &r) && r.id == (extended ? Obd2::REQUEST_ID_29 : Obd2::REQUEST_ID) && r.data[0] == 0x02 &&
         r.data[1] == 0x01 && r.data[2] == pid;
}

// A simulated vehicle, one 1 ms tick at a time. ECU i (reply id 0x7E8 + i) answers every Mode 01
// request after delays[i] ms with the PIDs it can serve: in one frame, or as an ISO-TP first frame
// followed by consecutive frames 1 ms apart. An ECU without multi-PID support serves only the
// first PID of a request.
struct SimFrame {
  uint32_t at;
  uint32_t id;
  uint8_t d[8];
  bool used;
};

struct SimRequest {
  uint32_t at;
  Obd2::Request r;
};

static void queueFrame(SimFrame *q, size_t n, uint32_t at, uint32_t id, const uint8_t *d) {
  for (size_t i = 0; i < n; ++i) {
    if (q[i].used) continue;
    q[i].at = at;
    q[i].id = id;
    for (int k = 0; k < 8; ++k) q[i].d[k] = d[k];
    q[i].used = true;
    return;
  }
  assert(!"simulation queue too small");
}

static void answer(SimFrame *q, size_t n, uint32_t t, uint32_t delay, uint32_t id, const Obd2::Request &r,
    bool multiEcu) {
  uint8_t payload[32];
  size_t len = 0;
  payload[len++] = 0x41;
  const size_t asked = r.data[0] - 1u;
  for (size_t i = 0; i < (multiEcu ? asked : 1); ++i) {
    const uint8_t pid = r.data[2 + i];
    payload[len++] = pid;
    for (uint8_t b = 0; b < Obd2::pidDataBytes(pid); ++b) payload[len++] = static_cast<uint8_t>(0x10 * (i + 1) + b);
  }
  uint8_t f[8] = {};
  if (len <= 7) {
    f[0] = static_cast<uint8_t>(len);
    for (size_t i = 0; i < len; ++i) f[1 + i] = payload[i];
    queueFrame(q, n, t + delay, id, f);
    return;
  }
  f[0] = static_cast<uint8_t>(0x10 | (len >> 8));
  f[1] = static_cast<uint8_t>(len);
  for (size_t i = 0; i < 6; ++i) f[2 + i] = payload[i];
  queueFrame(q, n, t + delay, id, f);
  uint8_t sequence = 1;
  for (size_t offset = 6; offset < len; offset += 7, ++sequence) {
    uint8_t c[8] = {};
    c[0] = static_cast<uint8_t>(0x20 | (sequence & 0x0F));
    for (size_t i = 0; i < 7 && offset + i < len; ++i) c[1 + i] = payload[offset + i];
    queueFrame(q, n, t + delay + sequence, id, c);
  }
}

// Runs the poll phase against that vehicle. Returns the number of requests sent in [from, until) and
// records the first `keep` of them.
static size_t runVehicle(Obd2::Scanner &s, uint32_t from, uint32_t until, const uint32_t *delays, size_t ecus,
    SimRequest *log, size_t keep, bool multiEcu = true) {
  SimFrame q[48] = {};
  size_t sent = 0;
  for (uint32_t t = from; t < until; ++t) {
    for (SimFrame &f : q) {
      if (!f.used || f.at != t) continue;
      s.onResponse(f.id, f.d, 8, t);
      f.used = false;
    }
    Obd2::Request r;
    if (!s.next(t, &r)) continue;
    if (sent < keep) {
      log[sent].at = t;
      log[sent].r = r;
    }
    ++sent;
    for (size_t e = 0; e < ecus; ++e) answer(q, 48, t, delays[e], static_cast<uint32_t>(0x7E8 + e), r, multiEcu);
  }
  return sent;
}

// Discovery is answered at t=10; polling starts at t=150. Runs the vehicle until `until`.
static size_t pollVehicle(uint32_t until, const uint32_t *delays, size_t ecus, uint32_t *times) {
  const uint8_t wanted[] = {0x0C, 0x0D, 0x05};
  Obd2::Scanner s;
  s.setWanted(wanted, 3);
  assert(asks(s, 0, 0x00));
  reply(s, 0x7E8, 0x00, bit(0x05) | bit(0x0C) | bit(0x0D), 10);
  SimRequest log[4];
  const size_t sent = runVehicle(s, 150, until, delays, ecus, log, 4);
  for (size_t i = 0; i < 4 && i < sent; ++i) times[i] = log[i].at;
  return sent;
}

// Full discovery then polling, starting at an arbitrary clock value so the
// same scenario also runs across the millis() wraparound.
static void discoveryScenario(uint32_t t0) {
  const uint8_t wanted[] = {0x0C, 0x0D, 0x05};
  Obd2::Scanner s(100);
  s.setWanted(wanted, 3);
  Obd2::Request r;

  assert(asks(s, t0, 0x00));                    // first thing sent is the PID $00 support request
  assert(!s.next(t0 + 50, &r));                 // still collecting replies
  reply(s, 0x7E8, 0x00, bit(0x05) | bit(0x0C) | bit(0x0D) | bit(0x20), t0 + 20);  // engine ECU
  reply(s, 0x7E9, 0x00, bit(0x04) | bit(0x0D), t0 + 30);                           // second ECU
  assert(asks(s, t0 + 150, 0x20));              // $20 bit set -> next map requested
  reply(s, 0x7E8, 0x20, bit(0x21), t0 + 160);   // no continuation bit
  assert(asks(s, t0 + 300, 0x0C));              // discovery over, polling starts with first wanted PID
  assert(s.polling() && s.discovered() && s.pollCount() == 3);
  assert(s.supported(0x04) && s.supported(0x05) && s.supported(0x21) && !s.supported(0x06));
  assert(!s.next(t0 + 350, &r));
  assert(asks(s, t0 + 400, 0x0D));
  assert(asks(s, t0 + 500, 0x05));
  assert(asks(s, t0 + 600, 0x0C));              // round robin
}

int main() {
  discoveryScenario(0);
  discoveryScenario(0xFFFFFF00u);  // clock wraps during the scenario

  Obd2::Request r;
  const uint8_t wantedRpm[] = {0x0C};

  // None of the wanted PIDs are supported: poll what the vehicle does support,
  // numerically, and never the support maps themselves.
  {
    Obd2::Scanner s;
    s.setWanted(wantedRpm, 1);
    assert(asks(s, 0, 0x00));
    reply(s, 0x7E8, 0x00, bit(0x04) | bit(0x11) | bit(0x20), 10);
    assert(asks(s, 150, 0x20));
    reply(s, 0x7E8, 0x20, 0, 160);
    assert(asks(s, 300, 0x04));
    assert(s.pollCount() == 2 && s.pollPid(0) == 0x04 && s.pollPid(1) == 0x11);
  }

  // A vehicle that supports everything is still capped.
  {
    Obd2::Scanner s;
    const uint8_t none[] = {0xFE};
    s.setWanted(none, 1);
    assert(asks(s, 0, 0x00));
    reply(s, 0x7E8, 0x00, 0xFFFFFFFEu, 10);
    assert(asks(s, 150, 0x01));
    assert(s.pollCount() == Obd2::MAX_ACTIVE_REQUESTS && s.pollPid(15) == 0x10);
  }

  // Last support map ($E0) ends discovery even with its continuation bit set.
  {
    Obd2::Scanner s;
    s.setWanted(wantedRpm, 1);
    uint32_t t = 0;
    for (uint8_t page = 0x00;; page = static_cast<uint8_t>(page + 0x20)) {
      assert(asks(s, t, page));
      reply(s, 0x7E8, page, page == 0x00 ? (bit(0x0C) | bit(0x20)) : bit(static_cast<uint8_t>(page + 0x20)), t + 5);
      t += 150;
      if (page == 0xE0) break;
    }
    assert(asks(s, t, 0x0C) && s.polling());
  }

  // Nobody answers PID $00 (a parked vehicle: the OBD2 port is powered, the
  // bus is asleep): ask again after a fixed pause, 11-bit and 29-bit
  // addressing taking turns, and poll the wanted list unfiltered once. The
  // pause never grows, so a vehicle that wakes up later is found about a
  // second after it does.
  {
    Obd2::Scanner s;
    s.setWanted(wantedRpm, 1);
    assert(asks(s, 0, 0x00));
    assert(!s.next(150, &r));            // miss 1: pause 500 ms
    assert(!s.next(649, &r));
    assert(asks(s, 650, 0x00, true));    // 29-bit turn
    assert(!s.next(800, &r));            // miss 2
    assert(!s.next(1299, &r));
    assert(asks(s, 1300, 0x00));
    assert(asks(s, 1450, 0x0C));         // miss 3: fall back
    assert(s.polling() && !s.discovered() && s.pollCount() == 1);
    for (uint32_t t = 1550; t < 6450; t += 100) assert(asks(s, t, 0x0C));
    assert(!s.next(6450, &r) && !s.polling());  // 5 s of silence: rediscover
    // An hour of silence: same pace throughout, formats alternating, and no
    // second unfiltered poll.
    uint32_t t = 6451;
    for (int i = 0; i < 5500; ++i, t += 650) {
      assert(asks(s, t, 0x00, i % 2 == 1));
      assert(!s.next(t + 150, &r) && !s.polling());
      assert(!s.next(t + 649, &r));
    }
    assert(asks(s, t, 0x00));

    // reset() (re-enabled, new PIDs) starts over, with the unfiltered poll available again.
    Obd2::Scanner again = s;
    again.reset();
    assert(asks(again, t + 1, 0x00));
    assert(!again.next(t + 151, &r));
    assert(asks(again, t + 651, 0x00, true));
    assert(!again.next(t + 801, &r));
    assert(asks(again, t + 1301, 0x00));
    assert(asks(again, t + 1451, 0x0C));

    // The vehicle wakes up an hour later: found at once, and its reply
    // re-arms the unfiltered poll for the next quiet spell.
    reply(s, 0x7E8, 0x00, bit(0x0C), t + 20);
    assert(asks(s, t + 150, 0x0C) && s.discovered() && s.polling());
    assert(!s.next(t + 5150, &r) && !s.polling());  // goes quiet again
    assert(asks(s, t + 5151, 0x00));
    assert(!s.next(t + 5301, &r));
    assert(asks(s, t + 5801, 0x00, true));
    assert(!s.next(t + 5951, &r));
    assert(asks(s, t + 6451, 0x00));
    assert(asks(s, t + 6601, 0x0C));     // unfiltered poll available again
  }

  // A 29-bit vehicle: the second PID $00 attempt uses 0x18DB33F1, a reply from
  // 0x18DAF1xx fixes that addressing for polling, and rediscovery after silence
  // starts with it again.
  {
    const uint8_t wanted2[] = {0x0C, 0x0D};
    Obd2::Scanner s;
    s.setWanted(wanted2, 2);
    assert(asks(s, 0, 0x00) && !s.extended());
    assert(!s.next(150, &r));
    assert(asks(s, 650, 0x00, true));
    reply(s, 0x18DAF110, 0x00, bit(0x0C) | bit(0x0D), 660);
    assert(asks(s, 800, 0x0C, true) && s.discovered() && s.extended());
    assert(asks(s, 900, 0x0D, true));
    assert(!s.next(5800, &r) && !s.polling());  // 5 s of silence
    assert(asks(s, 5801, 0x00, true));          // the learned addressing is tried first
  }

  // Silence while polling restarts discovery; replies keep it alive.
  {
    Obd2::Scanner s;
    s.setWanted(wantedRpm, 1);
    assert(asks(s, 0, 0x00));
    reply(s, 0x7E8, 0x00, bit(0x0C), 10);
    assert(asks(s, 150, 0x0C));
    const uint8_t rpmReply[8] = {0x04, 0x41, 0x0C, 0x1A, 0xF8, 0x00, 0x00, 0x00};
    assert(s.onResponse(0x7E8, rpmReply, 8, 4000));
    assert(s.next(8000, &r) && s.polling());  // 4 s after the 4000 reply: still alive
    assert(!s.next(9000, &r));           // 5 s since the last reply
    assert(!s.polling() && s.pollCount() == 0 && !s.supported(0x0C));
    assert(asks(s, 9001, 0x00));
  }

  // A negative reply to Mode 01 proves the ECU is alive; unrelated traffic is ignored.
  {
    Obd2::Scanner s;
    s.setWanted(wantedRpm, 1);
    const uint8_t negative[8] = {0x03, 0x7F, 0x01, 0x12, 0x00, 0x00, 0x00, 0x00};
    const uint8_t uds[8] = {0x03, 0x62, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00};
    const uint8_t dash[8] = {0x06, 0x41, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    assert(s.onResponse(0x7E8, negative, 8, 0));
    assert(!s.onResponse(0x7E8, uds, 8, 0));
    assert(!s.onResponse(0x7DF, dash, 8, 0));  // our own request id
    assert(!s.onResponse(0x7E7, dash, 8, 0));
    assert(!s.onResponse(0x7F0, dash, 8, 0));
    assert(!s.onResponse(0x7E8, dash, 2, 0));  // too short
    assert(s.onResponse(0x18DAF100, dash, 8, 0));  // 29-bit replies: ECU xx to tester F1 only
    assert(s.onResponse(0x18DAF1FF, dash, 8, 0));
    assert(!s.onResponse(0x18DAF0FF, dash, 8, 0));
    assert(!s.onResponse(0x18DAF200, dash, 8, 0));
    assert(!s.onResponse(Obd2::REQUEST_ID_29, dash, 8, 0));  // our own 29-bit request
    assert(asks(s, 0, 0x00));
    assert(!s.onResponse(0x3B6, dash, 8, 0));  // ordinary bus traffic never counts as discovery
    assert(!s.supported(0x01));
  }

  // setWanted() copies at most MAX_ACTIVE_REQUESTS and restarts discovery.
  {
    Obd2::Scanner s;
    uint8_t many[40];
    for (int i = 0; i < 40; ++i) many[i] = static_cast<uint8_t>(i + 1);
    s.setWanted(many, 40);
    assert(asks(s, 0, 0x00));
    assert(!s.next(1, &r));
    s.setWanted(wantedRpm, 1);
    assert(asks(s, 2, 0x00));  // restarted
  }

  // Closed loop: the next request goes out once the ECUs have answered the last one and gone quiet,
  // but never faster than POLL_MIN_GAP_MS. A fast vehicle is polled fast, a slow one at its own
  // pace, one that never answers at the old fixed 100 ms pace.
  {
    uint32_t times[4] = {};
    const uint32_t quick[] = {1};
    assert(pollVehicle(10150, quick, 1, times) == 500);       // answers at once: one request per 20 ms
    assert(times[0] == 150 && times[1] == 170 && times[2] == 190);
    const uint32_t twoEcus[] = {5, 11};
    assert(pollVehicle(10150, twoEcus, 2, times) == 477);     // newest reply at +11, quiet 10 ms: every 21 ms
    assert(times[1] - times[0] == 21 && times[2] - times[1] == 21);
    const uint32_t slow[] = {60};
    assert(pollVehicle(10150, slow, 1, times) == 143);        // 60 ms to answer: every 70 ms
    assert(pollVehicle(5050, nullptr, 0, times) == 49);       // nobody answers: every 100 ms
    assert(times[1] - times[0] == 100);
  }

  // Any ECU reply (or a negative one) counts as the answer, whichever PID it is for.
  {
    const uint8_t wanted[] = {0x0C, 0x0D};
    Obd2::Scanner s;
    s.setWanted(wanted, 2);
    assert(asks(s, 0, 0x00));
    reply(s, 0x7E8, 0x00, bit(0x0C) | bit(0x0D), 10);
    assert(asks(s, 150, 0x0C));
    const uint8_t other[8] = {0x03, 0x41, 0x0D, 0x01, 0x00, 0x00, 0x00, 0x00};
    assert(s.onResponse(0x7E8, other, 8, 160));
    assert(!s.next(169, &r));                                 // answered at 160: quiet 10 ms
    assert(asks(s, 170, 0x0D));
    const uint8_t busy[8] = {0x03, 0x7F, 0x01, 0x22, 0x00, 0x00, 0x00, 0x00};
    assert(s.onResponse(0x7E8, busy, 8, 175));                // a negative reply is an answer too
    assert(!s.next(189, &r));                                 // minimum gap
    assert(asks(s, 190, 0x0C));
  }

  // Multi-PID requests: up to six PIDs in one request, the group rotating through the PID list so
  // every PID is covered equally. The replies are ISO-TP first + consecutive frames.
  {
    const uint8_t wanted[] = {0x0C, 0x0D, 0x05, 0x11, 0x0F, 0x10, 0x0B};
    uint32_t map = 0;
    for (uint8_t pid : wanted) map |= bit(pid);
    const uint32_t ecu[] = {5};
    SimRequest log[8];

    {  // off by default: single requests as ever
      Obd2::Scanner s;
      s.setWanted(wanted, 7);
      assert(s.multi() == Obd2::Scanner::Multi::Off);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, map, 10);
      runVehicle(s, 150, 400, ecu, 1, log, 3);
      assert(log[0].r.data[0] == 0x02 && log[0].r.data[2] == 0x0C && log[1].r.data[2] == 0x0D);
    }

    {  // a vehicle that can do it: six PIDs per request, rotating, one request per 20 ms
      Obd2::Scanner s;
      s.setWanted(wanted, 7);
      s.setMulti(true);
      assert(s.multi() == Obd2::Scanner::Multi::Probing);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, map, 10);
      assert(runVehicle(s, 150, 1150, ecu, 1, log, 3) == 50);
      const uint8_t g0[] = {0x0C, 0x0D, 0x05, 0x11, 0x0F, 0x10};
      const uint8_t g1[] = {0x0B, 0x0C, 0x0D, 0x05, 0x11, 0x0F};
      const uint8_t g2[] = {0x10, 0x0B, 0x0C, 0x0D, 0x05, 0x11};
      const uint8_t *groups[] = {g0, g1, g2};
      for (int g = 0; g < 3; ++g) {
        assert(log[g].r.id == Obd2::REQUEST_ID && log[g].r.data[0] == 7 && log[g].r.data[1] == 0x01);
        for (int i = 0; i < 6; ++i) assert(log[g].r.data[2 + i] == groups[g][i]);
      }
      assert(log[1].at - log[0].at == 20);                    // the last consecutive frame is at +7: gap-limited
      assert(s.multi() == Obd2::Scanner::Multi::Confirmed);
    }

    {  // an ECU that serves only the first PID: three incomplete answers, then single requests
      Obd2::Scanner s;
      s.setWanted(wanted, 7);
      s.setMulti(true);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, map, 10);
      runVehicle(s, 150, 500, ecu, 1, log, 5, false);
      assert(log[0].r.data[0] == 7 && log[1].r.data[0] == 7 && log[2].r.data[0] == 7);
      assert(log[3].r.data[0] == 2 && log[4].r.data[0] == 2);
      assert(s.multi() == Obd2::Scanner::Multi::Unsupported);
      s.reset();                                               // a new session probes again
      assert(s.multi() == Obd2::Scanner::Multi::Probing);
    }

    {  // silence proves nothing: still probing, still asking in groups
      Obd2::Scanner s;
      s.setWanted(wanted, 7);
      s.setMulti(true);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, map, 10);
      assert(runVehicle(s, 150, 1000, nullptr, 0, log, 8) == 9);
      assert(log[0].r.data[0] == 7 && log[7].r.data[0] == 7);
      assert(s.multi() == Obd2::Scanner::Multi::Probing);
    }

    {  // a first frame without its consecutive frames is not a complete answer (no flow control)
      const uint8_t three[] = {0x0C, 0x10, 0x0D};
      Obd2::Scanner s;
      s.setWanted(three, 3);
      s.setMulti(true);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, bit(0x0C) | bit(0x10) | bit(0x0D), 10);
      const uint8_t firstFrame[8] = {0x10, 0x09, 0x41, 0x0C, 0x11, 0x12, 0x10, 0x13};
      uint32_t t = 150;
      for (int i = 0; i < 3; ++i, t += 20) {
        assert(s.next(t, &r) && r.data[0] == 4 && r.data[2] == 0x0C && r.data[3] == 0x10 && r.data[4] == 0x0D);
        assert(s.onResponse(0x7E8, firstFrame, 8, t + 5));
      }
      assert(s.next(t, &r) && r.data[0] == 2);
      assert(s.multi() == Obd2::Scanner::Multi::Unsupported);
    }

    {  // PIDs of unknown size and 29-bit addressing are asked for one at a time
      const uint8_t unknown[] = {0x04, 0x1C};
      Obd2::Scanner s;
      s.setWanted(unknown, 2);
      s.setMulti(true);
      assert(asks(s, 0, 0x00));
      reply(s, 0x7E8, 0x00, bit(0x04) | bit(0x1C), 10);
      assert(asks(s, 150, 0x04));
      assert(asks(s, 250, 0x1C));
      Obd2::Scanner e;
      e.setWanted(wanted, 7);
      e.setMulti(true);
      assert(asks(e, 0, 0x00));
      assert(!e.next(150, &r));
      assert(asks(e, 650, 0x00, true));
      reply(e, 0x18DAF110, 0x00, map, 660);
      assert(asks(e, 800, 0x0C, true));                       // not grouped: no flow control for 29-bit
    }
  }

  // The vehicle was asleep when the logger started: PID $00 goes unanswered, so the wanted list is polled
  // unfiltered, including a PID the vehicle does not support (it never answers it). The moment the vehicle
  // answers, discovery runs again and the unsupported PID is dropped.
  {
    const uint8_t wanted[] = {0x0C, 0x0D, 0x0E};
    const uint8_t rpm[8] = {0x04, 0x41, 0x0C, 0x1A, 0xF8, 0x00, 0x00, 0x00};
    Obd2::Scanner s;
    s.setWanted(wanted, 3);
    assert(asks(s, 0, 0x00));
    assert(!s.next(150, &r));
    assert(asks(s, 650, 0x00, true));
    assert(!s.next(800, &r));
    assert(asks(s, 1300, 0x00));
    assert(asks(s, 1450, 0x0C));                              // unfiltered poll: every wanted PID
    assert(s.polling() && !s.discovered() && s.pollCount() == 3);
    assert(s.onResponse(0x7E8, rpm, 8, 1460));                // the vehicle wakes up and answers
    assert(asks(s, 1461, 0x00));                              // so ask what it supports
    reply(s, 0x7E8, 0x00, bit(0x0C) | bit(0x0D), 1470);
    assert(asks(s, 1611, 0x0C));
    assert(s.discovered() && s.pollCount() == 2 && !s.supported(0x0E));
    assert(asks(s, 1711, 0x0D) && asks(s, 1811, 0x0C));       // 0E is gone from the cycle
  }

  // A vehicle that answers specific PIDs but never PID $00 (an aftermarket ECU) is asked once more, then
  // stays on the unfiltered poll: its replies do not start another round of discovery.
  {
    const uint8_t wanted[] = {0x0C, 0x0D, 0x0E};
    const uint8_t rpm[8] = {0x04, 0x41, 0x0C, 0x1A, 0xF8, 0x00, 0x00, 0x00};
    Obd2::Scanner s;
    s.setWanted(wanted, 3);
    assert(asks(s, 0, 0x00));
    assert(!s.next(150, &r));
    assert(asks(s, 650, 0x00, true));
    assert(!s.next(800, &r));
    assert(asks(s, 1300, 0x00));
    assert(asks(s, 1450, 0x0C));
    assert(s.onResponse(0x7E8, rpm, 8, 1460));
    assert(asks(s, 1461, 0x00));                              // the one retry
    assert(!s.next(1611, &r));
    assert(asks(s, 2111, 0x00, true));
    assert(!s.next(2261, &r));
    assert(asks(s, 2761, 0x00));
    assert(asks(s, 2911, 0x0C));                              // back to the unfiltered poll
    assert(s.polling() && !s.discovered() && s.pollCount() == 3);
    assert(s.onResponse(0x7E8, rpm, 8, 2920));
    assert(s.next(2931, &r) && s.polling() && !s.discovered() && r.data[2] == 0x0D);  // no second retry
  }

  puts("PASS: OBD2 scanner discovery, ECU union, 11/29-bit addressing, fallbacks, rediscovery when a sleeping vehicle wakes, steady retries for a silent vehicle, closed-loop polling, multi-PID requests, cap, silence recovery, wraparound");
}
