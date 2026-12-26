#include <array>
#include <bit>
#include <cassert>
#include <cstdio>

#ifdef NDEBUG
#error "Replay requires assertions"
#endif

#include "gpio.hpp"
#include "imu_common.hpp"
#include "uart.hpp"

// Drive worker steps with a simulated clock in this translation unit only.
#define private public
#include "imu_rs485.hpp"
#undef private
using Driver = DMimuRS485;
using Clock = LibXR::Timebase;
using UART = LibXR::UART;
Driver::Param ActiveParams(unsigned ms)
{
  Driver::Param p;
  p.enable_active_pair = true;
  p.enable_auto_cycle = false;
  p.auto_cycle_gap_ms = ms;
  return p;
}
void Feed(Driver& driver, Driver::Frame frame)
{
  auto bytes = Driver::BuildFrame(frame);
  for (size_t i = 0; i < bytes.size(); ++i) driver.Feed(bytes[i], i + 1 == bytes.size());
}
void PairAt(Driver& driver, uint64_t us)
{
  Driver::Frame frame;
  frame.rid = 1;
  frame.ack = Driver::Ack::GROUP_FRAME;
  Clock::us = us - 120;
  Feed(driver, frame);
  frame.rid = 2;
  frame.ack = Driver::Ack::GROUP_LAST;
  Clock::us = us;
  Feed(driver, frame);
}
void CheckPeriod(int ms)
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(ms));
  Clock::us = 2000001;
  const int rids[] = {0x20, 0x2a, 0x29, 0x20, 6};
  const unsigned values[] = {1, unsigned(ms), 6, 0, 1};
  for (int i = 0; i < 5; i++)
  {
    driver.Poll();
    Driver::Frame frame;
    assert(uart.writes == i + 1 &&
           Driver::ParseFrame(uart.frame, 1, frame) == Driver::Error::OK);
    assert(frame.rid == rids[i] && Driver::ResultU32(frame) == values[i] &&
           frame.op == Driver::Op::WRITE);
    Feed(driver, frame);
  }
  assert(driver.GetActiveStats().state == Driver::State::VERIFY);
  for (int i = 0; i < 10; i++) PairAt(driver, Clock::us + 1000 * ms);
  assert(driver.GetActiveStats().state == Driver::State::STREAM &&
         driver.GetActiveStats().valid_groups == 7);
  assert(driver.GetActiveStats().gyro_published == 7 &&
         driver.GetActiveStats().euler_published == 7);
  auto last = Clock::us;
  Clock::us = last + std::max(250, 2 * ms) * 1000 - 1;
  driver.Poll();
  assert(driver.IsOnline());
  ++Clock::us;
  driver.Poll();
  assert(!driver.IsOnline() && driver.GetActiveStats().fault == Driver::Fault::OFFLINE);
#ifdef DMIMU_BENCH
  Driver::Bench bench;
  Driver::ActiveStats a;
  a.valid_groups = 2000;
  bench.Record(1000, a, 0, ms * 1000);
  bench.Record(1000 + ms * 1000, a, 0, ms * 1000);
  bench.Record(1000 + ms * 3000, a, 0, ms * 1000);
  assert(bench.bins[501] == 1 && bench.estimated_missed == 1);
#endif
  printf("PASS %dms writes, ACK, cadence, publish, offline\n", ms);
}
void QueuePair(UART& uart)
{
  Driver::Frame frame;
  for (int rid : {1, 2})
  {
    frame.rid = rid;
    frame.ack = rid == 1 ? Driver::Ack::GROUP_FRAME : Driver::Ack::GROUP_LAST;
    const auto bytes = Driver::BuildFrame(frame);
    auto& queue = uart.port.queued;
    queue.insert(queue.end(), bytes.begin(), bytes.end());
  }
}

void CheckBacklog()
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
  for (int i = 0; i < 10; ++i) QueuePair(uart);
  Clock::us = 14000;
  Driver::OnReady(true, &driver, Driver::Error::OK);
  driver.Drain();
  assert(driver.GetActiveStats().state == Driver::State::STREAM);
  assert(driver.GetActiveStats().valid_groups == 11 && uart.writes == 0);
  for (int i = 15; i <= 19; ++i) PairAt(driver, i * 1000);
  assert(driver.GetActiveStats().fault == Driver::Fault::NONE);
}

void CheckStopAndReconfigure()
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(2));
  // An existing 1 ms stream must be stopped before writing a 2 ms interval.
  for (int i = 1; i <= 4; i++) PairAt(driver, i * 1000);
  assert(driver.GetActiveStats().state == Driver::State::STOP && uart.writes == 0);
  for (bool stale : {true, false})
  {
    QueuePair(uart);
    Clock::us += 1000;
    Driver::OnReady(false, &driver, Driver::Error::OK);
    driver.Drain(stale);
    if (stale) assert(uart.writes == 0);
  }
  Driver::Frame stop;
  assert(uart.writes == 1 &&
         Driver::ParseFrame(uart.frame, 1, stop) == Driver::Error::OK);
  assert(stop.rid == 6 && stop.op == Driver::Op::WRITE && Driver::ResultU32(stop) == 0);
  Clock::us += 100000;
  driver.Poll();
  assert(driver.GetActiveStats().fault == Driver::Fault::STOP_TIMEOUT);
  Clock::us += 1899000;
  driver.Poll();
  assert(uart.writes == 1);
  Clock::us += 1000;
  driver.Poll();
  assert(uart.writes == 2 && uart.frame == Driver::BuildFrame(stop));
  Feed(driver, stop);
  assert(driver.GetActiveStats().state == Driver::State::CONFIGURE);
  driver.Poll();
  assert(uart.writes == 3 && uart.frame[3] == 0x20);
  Clock::us += 16000;
  driver.Poll();
  assert(driver.GetActiveStats().fault == Driver::Fault::ACK_TIMEOUT);
}

int main()
{
  CheckBacklog();
  CheckStopAndReconfigure();
  for (int ms : {1, 2, 5, 10, 250, 500, 1000}) CheckPeriod(ms);
  for (int ms : {0, 1001})
  {
    UART uart;
    try
    {
      Driver driver(uart, ActiveParams(ms));
      assert(false);
    }
    catch (const std::invalid_argument&)
    {
      assert(uart.writes == 0);
    }
  }
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(2));
  Clock::us = 2000000;
  driver.Poll();
  Driver::Frame frame;
  assert(Driver::ParseFrame(uart.frame, 1, frame) == Driver::Error::OK);
  Feed(driver, frame);
  driver.Poll();
  assert(Driver::ParseFrame(uart.frame, 1, frame) == Driver::Error::OK);
  frame.data[0] = 1;
  Feed(driver, frame);
  assert(driver.GetActiveStats().fault == Driver::Fault::BAD_ACK);
  for (int delta : {-351, -350, 350, 351, -1000})
  {
    UART bus;
    Driver driver(bus, ActiveParams(2));
    for (int i = 0; i < 4; i++) PairAt(driver, Clock::us + 2000 + delta);
    assert((driver.GetActiveStats().state == Driver::State::STREAM) ==
           (std::abs(delta) <= 350));
  }
  Clock::us = 0;
  UART passive_uart;
  Driver::Param p;
  p.auto_cycle_gap_ms = 5;
  Driver poll(passive_uart, p);
  Clock::us = 4999;
  poll.Poll();
  assert(!passive_uart.writes);
  Clock::us = 5000;
  poll.Poll();
  assert(passive_uart.writes == 1 && passive_uart.frame[1] == 13);
  puts(
      "PASS invalid periods, wrong ACK, tolerance boundaries, wrong cadence, passive "
      "gap");
}
