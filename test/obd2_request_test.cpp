#include "../include/obd2_request.h"
#include "../include/obd2_vehicles.h"
#include <assert.h>
#include <stdio.h>

int main() {
  // Request payload framing.
  uint8_t data[8];
  Obd2::buildRequest(0x0C, data);
  const uint8_t expected[8] = {0x02, 0x01, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00};
  for (int i = 0; i < 8; ++i) assert(data[i] == expected[i]);

  const Obd2::Request generic = Obd2::genericRequest(0x0C);
  assert(generic.id == Obd2::REQUEST_ID);
  for (int i = 0; i < 8; ++i) assert(generic.data[i] == expected[i]);

  // One request for up to six PIDs: length 1 + count, service 01, the PIDs, zero padding.
  const uint8_t six[] = {0x0C, 0x0D, 0x05, 0x11, 0x0F, 0x10};
  const Obd2::Request multi = Obd2::multiRequest(six, 6);
  const uint8_t expectedMulti[8] = {0x07, 0x01, 0x0C, 0x0D, 0x05, 0x11, 0x0F, 0x10};
  assert(multi.id == Obd2::REQUEST_ID);
  for (int i = 0; i < 8; ++i) assert(multi.data[i] == expectedMulti[i]);
  const Obd2::Request two = Obd2::multiRequest(six, 2, true);
  assert(two.id == Obd2::REQUEST_ID_29 && two.data[0] == 3 && two.data[2] == 0x0C && two.data[3] == 0x0D &&
         two.data[4] == 0x00);
  assert(Obd2::multiRequest(six, 9).data[0] == 7);               // capped at six
  assert(Obd2::pidDataBytes(0x0C) == 2 && Obd2::pidDataBytes(0x10) == 2 && Obd2::pidDataBytes(0x0D) == 1);
  assert(Obd2::pidDataBytes(0xFE) == 0);                         // not in the table: unknown size

  // First call at time 0 is due immediately and cycles through every
  // request before repeating, at the configured interval.
  const Obd2::Request requests[] = {Obd2::genericRequest(0x0C), Obd2::genericRequest(0x0D),
      Obd2::genericRequest(0x05)};
  Obd2::Poller poller(requests, 3, 100);
  Obd2::Request req;
  assert(poller.next(0, &req) && req.data[2] == 0x0C);
  assert(!poller.next(50, &req));
  assert(poller.next(100, &req) && req.data[2] == 0x0D);
  assert(!poller.next(150, &req));
  assert(poller.next(200, &req) && req.data[2] == 0x05);
  assert(poller.next(300, &req) && req.data[2] == 0x0C);

  // millis() wraparound: due time computed just before UINT32_MAX still
  // fires once the clock wraps past zero. Starting at 0xFFFFFFF0 (16 ms
  // before wraparound), a 100 ms interval is due at (0xFFFFFFF0 + 100) mod
  // 2^32 == 84, reached 16 ms after the clock wraps to 0.
  Obd2::Poller wrapPoller(requests, 3, 100);
  assert(wrapPoller.next(0xFFFFFFF0u, &req) && req.data[2] == 0x0C);
  assert(!wrapPoller.next(0xFFFFFFF5u, &req));
  assert(!wrapPoller.next(20u, &req));
  assert(wrapPoller.next(84u, &req) && req.data[2] == 0x0D);

  // Empty list never fires; reset restarts the cycle from the first request.
  Obd2::Poller emptyPoller(nullptr, 0, 100);
  assert(!emptyPoller.next(0, &req));
  Obd2::Poller resettable(requests, 3, 100);
  resettable.next(0, &req);
  resettable.next(100, &req);
  resettable.reset();
  assert(resettable.next(500, &req) && req.data[2] == 0x0C);

  // setRequests() repoints and restarts the cycle (e.g. switching modes).
  Obd2::Poller switching(requests, 3, 100);
  switching.next(0, &req);
  switching.setRequests(Obd2::VEHICLE_PROFILES[0].requests, Obd2::VEHICLE_PROFILES[0].count);
  assert(switching.next(0, &req) && req.id == Obd2::VEHICLE_PROFILES[0].requests[0].id);

  // Vehicle profiles are non-empty and stay within the active-request cap.
  for (size_t i = 0; i < Obd2::VEHICLE_PROFILE_COUNT; ++i) {
    assert(Obd2::VEHICLE_PROFILES[i].count > 0);
    assert(Obd2::VEHICLE_PROFILES[i].count <= Obd2::MAX_ACTIVE_REQUESTS);
  }

  puts("PASS: OBD2 request framing, request cycling cadence, millis wraparound, reset and vehicle profiles");
}

