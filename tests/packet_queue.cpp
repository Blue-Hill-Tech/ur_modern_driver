#include <cerrno>
#include <chrono>
#include <ctime>
#include <memory>
#include <semaphore.h>
#include <gtest/gtest.h>
#include "ur_modern_driver/queue/readerwriterqueue.h"

namespace
{
using Packet = std::unique_ptr<int>;
using Queue = moodycamel::BlockingReaderWriterQueue<Packet>;
const auto timeout = std::chrono::milliseconds(8);
long start_nsec = -1;
timespec deadline;
bool fail_wait = false;
}  // namespace

extern "C" int __real_clock_gettime(clockid_t, timespec*);
extern "C" int __wrap_clock_gettime(clockid_t clock, timespec* ts)
{
  if (clock != CLOCK_REALTIME || start_nsec < 0)
    return __real_clock_gettime(clock, ts);
  // A past deadline exercises the real POSIX timeout without sleeping.
  *ts = timespec{ 100, start_nsec };
  return 0;
}

extern "C" int __real_sem_timedwait(sem_t*, const timespec*);
extern "C" int __wrap_sem_timedwait(sem_t* sem, const timespec* ts)
{
  deadline = *ts;
  if (fail_wait)
  {
    errno = EINVAL;
    return -1;
  }
  return __real_sem_timedwait(sem, ts);
}

TEST(PacketQueue, NormalizesEightMillisecondDeadline)
{
  for (long ns : { 991999999L, 992000000L, 992000001L })
  {
    SCOPED_TRACE(ns);
    Queue queue(32);
    Packet packet;
    start_nsec = ns;
    const bool received = queue.wait_dequeue_timed(packet, timeout);
    start_nsec = -1;
    EXPECT_EQ(ns < 992000000L ? 100 : 101, deadline.tv_sec);
    EXPECT_EQ((ns + 8000000L) % 1000000000L, deadline.tv_nsec);
    EXPECT_FALSE(received);
    EXPECT_FALSE(packet);
  }
}

TEST(PacketQueue, FailedWaitDoesNotDeliverAnEmptyPacketOrLoseTheNextOne)
{
  moodycamel::spsc_sema::Semaphore semaphore(0);
  Queue queue(32);
  Packet packet;
  fail_wait = true;
  const bool acquired = semaphore.timed_wait(8000);
  const bool received = queue.wait_dequeue_timed(packet, timeout);
  fail_wait = false;
  EXPECT_FALSE(acquired);
  ASSERT_FALSE(received);
  ASSERT_TRUE(queue.try_enqueue(Packet(new int(42))));
  ASSERT_TRUE(queue.wait_dequeue_timed(packet, timeout));
  ASSERT_TRUE(packet);
  EXPECT_EQ(42, *packet);
}
