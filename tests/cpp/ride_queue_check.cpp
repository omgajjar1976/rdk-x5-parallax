// Rules of the dashboard's ride queue (tools/dashboard_cpp/ride_queue.hpp). Prints "ride queue ok".
#include <cstdio>
#include <cstdlib>

#include "ride_queue.hpp"

#define CHECK(c)                                         \
  do {                                                   \
    if (!(c)) {                                          \
      std::printf("FAILED line %d: %s\n", __LINE__, #c); \
      std::exit(1);                                      \
    }                                                    \
  } while (0)

int main() {
  RideQueue q;
  CHECK(q.request({"A", 10}, false, false));  // idle: sent at once
  CHECK(!q.request({"B", 20}, true, false));  // on a ride: queued
  CHECK(!q.request({"C", 30}, true, false));
  CHECK(q.waiting().size() == 2);
  CHECK(!q.next(false, 100.0));  // still driving
  CHECK(!q.next(true, 101.0));   // arrived: waits for the dwell
  CHECK(!q.next(true, 101.0 + RideQueue::kDwellS - 0.1));
  const auto b = q.next(true, 101.0 + RideQueue::kDwellS);  // then the next ride goes
  CHECK(b && b->first == "B");
  CHECK(!q.next(true, 130.0));  // new ride not under way yet: the clock restarts at the next arrival
  CHECK(!q.next(false, 131.0));
  CHECK(!q.next(true, 140.0));
  const auto c = q.next(true, 140.0 + RideQueue::kDwellS);
  CHECK(c && c->first == "C" && q.waiting().empty());
  CHECK(!q.next(true, 200.0));  // nothing left
  q.request({"D", 1}, true, false);
  const auto now = q.request({"E", 2}, true, true);  // right click: go now, the queue is dropped
  CHECK(now && now->first == "E" && q.waiting().empty());
  std::printf("ride queue ok\n");
}
