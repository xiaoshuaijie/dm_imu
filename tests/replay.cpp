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

// Exercise the UART queue with variable groups and 64-byte Drain() chunks.
void Report(Driver& driver, UART& uart, std::initializer_list<int> rids,
            int corrupt = -1, bool split = false)
{
  int index = 0;
  auto drain = [&] {
    Driver::OnReady(true, &driver, Driver::Error::OK);
    driver.Drain();
    driver.WorkerPoll();
  };
  for (int rid : rids)
  {
    Driver::Frame f;
    f.rid = uint8_t(rid);
    f.ack = ++index == int(rids.size()) ? Driver::Ack::GROUP_LAST : Driver::Ack::GROUP_FRAME;
    constexpr float values[] = {9.80665f, 0.75f, 90.0f, 1.0f};
    std::memcpy(f.data.data() + (rid == 3 ? 0 : 8), &values[rid], sizeof(float));
    auto bytes = Driver::BuildFrame(f);
    if (rid == corrupt) bytes[Driver::CRC_OFFSET] ^= 1;
    for (auto b : bytes)
    {
      uart.port.queued.push_back(b);
      if (split && uart.port.Size() == 64)
      {
        const auto remaining_us = (rids.size() * Driver::FRAME_LEN - 64) * 5;
        Clock::us -= remaining_us;  // 2 Mbps 8N1.
        drain();
        Clock::us += remaining_us;
      }
    }
  }
  drain();
}

// The mock thread does not run automatically. Stop at the first empty UART read.
void StartWorker(Driver& driver)
{
  try
  {
    Driver::ThreadFunc(&driver);
  }
  catch (const UART::Idle&)
  {
    assert(!driver.inflight_ && !driver.pending_ && !driver.tx_busy_);
  }
}

void CheckStartupReboot()
{
  for (bool managed : {false, true})
  {
    Clock::us = 0;
    UART uart;
    Driver::Param p = managed ? ActiveParams(1) : Driver::Param{};
    p.slave_id = 7;
    Driver driver(uart, p);
    StartWorker(driver);
    assert(Clock::us == 0 && uart.writes == 1);
    assert(uart.frame ==
           Driver::BuildFrame({Driver::DataType::CMD, 7, uint8_t(Driver::CmdRid::REBOOT),
                               Driver::Op::WRITE}));
  }

  for (auto result : {Driver::Error::OK, Driver::Error::BUSY, Driver::Error::TIMEOUT})
  {
    Clock::us = 0;
    UART uart;
    LibXR::GPIO de;
    Driver::Param p;
    p.active_rx_only = true;
    p.de_baudrate = 2000000;
    uart.on_write = [&](LibXR::WriteOperation& op)
    {
      assert(de.high && op.callback);
      if (result == Driver::Error::BUSY) return result;
      if (result == Driver::Error::OK) op.callback->run(true, result);
      return Driver::Error::OK;
    };
    Driver driver(uart, p, &de);
    StartWorker(driver);
    const bool timeout = result == Driver::Error::TIMEOUT;
    assert(!de.high && driver.GetStats().de_fault == timeout);
    assert(Clock::us == (timeout ? 100000u : result == Driver::Error::OK ? 120u : 0u));
    assert(driver.GetStats().tx_err == unsigned(result != Driver::Error::OK));
    for (int i = 0; i < 4; ++i) PairAt(driver, Clock::us + 2000);
    assert(driver.IsOnline() && uart.writes == 1);
  }
}

void CheckListenOnly(bool split)
{
  UART uart;
  if (split) uart.write_port_ = nullptr;
  Clock::us = 0;
  Driver::Param p;
  p.active_rx_only = true;
  p.auto_cycle_gap_ms = 1;
  p.enable_zero_reboot_recovery = false;
  p.accl_topic_name = nullptr;  // Still capture acceleration in the snapshot.
  Driver driver(uart, p);
  StartWorker(driver);
  const int startup_writes = split ? 0 : 1;
  assert(uart.writes == startup_writes);
  if (!split)
    assert(uart.frame ==
           Driver::BuildFrame({Driver::DataType::CMD, 1, uint8_t(Driver::CmdRid::REBOOT),
                               Driver::Op::WRITE}));
  driver.EnableAutoCycle(true);
  assert(!driver.GetStats().auto_cycle);
  assert(driver.Request(Driver::DataRid::GYRO) == Driver::Error::BUSY);
  assert(driver.CmdSetActiveReport(true) == Driver::Error::BUSY);
  assert(driver.CmdReboot() == Driver::Error::BUSY);
  assert(driver.SetActiveRx(false) == Driver::Error::BUSY);
  // No polling, configuration or further reboots, even with the default retries.
  const auto boot = split ? 41000000ULL : 0ULL;
  for (Clock::us = 0; Clock::us <= boot; Clock::us += 10000) driver.WorkerPoll();
  assert(uart.writes == startup_writes && !driver.IsOnline());
  for (int i = 1; i <= 4; ++i)
  {
    Clock::us = boot + 1000 * i;
    Report(driver, uart, {0, 1, 2}, -1, split);
    assert(driver.IsOnline() == (i == 4));
  }
  const auto s = driver.GetSnapshot();
  assert(s.valid_mask == 7 && s.accl_us == Clock::us && s.gyro_us == Clock::us &&
         s.euler_us == Clock::us && std::abs(s.accl.z() - 1.0f) < 1e-5f);
  assert(s.gyro.z() == 0.75f && std::abs(s.euler.Yaw() - 1.5707963f) < 1e-5f);
  const auto start = driver.GetActiveStats();
  assert(start.state == Driver::State::STREAM && start.first_stream_ms == boot / 1000 + 4);
  assert(start.last_group_frames == 3 && start.valid_groups == 1);
  assert(start.gyro_published == 1 && start.euler_published == 1);
  assert(driver.ActiveRequestStop() == Driver::Error::BUSY);
  assert(driver.RunCommand(Driver::CmdRid::SAVE) == Driver::Error::BUSY);

  Clock::us += 1000;
  Report(driver, uart, {0, 1, 2}, 1);
  assert(driver.GetStats().rx_crc_err == 1);
  Clock::us += 1000;
  Report(driver, uart, {0, 1, 1, 2});
  Clock::us += 1000;
  Report(driver, uart, {1, 2, 2});
  Clock::us += 1000;
  Report(driver, uart, {0, 0, 2});
  assert(driver.GetActiveStats().valid_groups == 1);
  assert(driver.GetSnapshot().gyro_us == s.gyro_us);
  Clock::us += 1000;
  Report(driver, uart, {1, 2, 0});  // Accept each RID exactly once, in any order.
  assert(driver.GetActiveStats().valid_groups == 2);
  Clock::us += 250000;
  driver.WorkerPoll();
  assert(driver.GetActiveStats().fault == Driver::Fault::OFFLINE && !driver.IsOnline());
  Clock::us += 60000000;
  driver.WorkerPoll();
  for (int i = 0; i < 4; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {0, 1, 2});
    assert(driver.IsOnline() == (i == 3));
  }
  const auto end = driver.GetActiveStats();
  assert(end.first_stream_ms == start.first_stream_ms && driver.GetStats().recoveries == 1);
  assert(uart.writes == startup_writes && !end.stop_sent && !end.config_attempts);
  for (int i = 0; i < 1000; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {0, 1, 2}, -1, split);
  }
  const auto sustained = driver.GetActiveStats();
  assert(sustained.valid_groups == end.valid_groups + 1000 &&
         uart.writes == startup_writes);
  assert(sustained.gyro_published == end.gyro_published + 1000 &&
         sustained.euler_published == end.euler_published + 1000);
}

void CheckListenOnlyPairs()
{
  UART uart;
  Clock::us = 0;
  Driver::Param p;
  p.active_rx_only = true;
  p.auto_cycle_gap_ms = 1;
  Driver driver(uart, p);
  for (int i = 0; i < 4; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {1, 2});
  }
  assert(driver.IsOnline() && driver.GetSnapshot().valid_mask == 6 && !uart.writes);
}

void CheckChangingReports(bool all_topics)
{
  Clock::us = 0;
  UART uart;
  Driver::Param p;
  p.active_rx_only = true;
  p.auto_cycle_gap_ms = 1;
  p.accl_topic_name = all_topics ? "dmimu_accl" : nullptr;
  p.quat_topic_name = all_topics ? "dmimu_quat" : nullptr;
  Driver driver(uart, p);
  const char* names[] = {"dmimu_accl", "dmimu_gyro", "dmimu_euler", "dmimu_quat"};
  uint8_t published = 0;
  LibXR::Topic::on_publish = [&](const char* name, uint64_t time)
  {
    assert(time == Clock::us);
    for (unsigned rid = 0; rid < 4; ++rid)
    {
      if (std::strcmp(name, names[rid])) continue;
      assert(!(published & (1u << rid)));
      published |= 1u << rid;
      return;
    }
    assert(false);
  };
  for (int i = 0; i < 3; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {0, 1, 2, 3}, -1, true);
    assert(!published);
  }
  unsigned gyros = 0, eulers = 0;
  auto check = [&](std::initializer_list<int> rids, bool split = false)
  {
    const auto before = driver.GetSnapshot();
    uint8_t mask = 0;
    for (int rid : rids) mask |= 1u << rid;
    published = 0;
    Clock::us += 1000;
    Report(driver, uart, rids, -1, split);
    assert(published == (mask & (all_topics ? 0x0f : 0x06)));
    const auto s = driver.GetSnapshot();
    assert(s.accl_us == ((mask & 1) ? Clock::us : before.accl_us));
    assert(s.gyro_us == ((mask & 2) ? Clock::us : before.gyro_us));
    assert(s.euler_us == ((mask & 4) ? Clock::us : before.euler_us));
    assert(s.quat_us == ((mask & 8) ? Clock::us : before.quat_us));
    if (mask & 8) assert(std::abs(s.quat.w() - 1.0f) < 1e-5f);
    const auto stats = driver.GetActiveStats();
    gyros += (mask & 2) != 0;
    eulers += (mask & 4) != 0;
    assert(stats.gyro_published == gyros && stats.euler_published == eulers);
    assert(stats.last_valid_mask == mask && stats.state == Driver::State::STREAM);
    assert(!uart.writes && !stats.config_attempts && !stats.stop_sent);
  };
  check({0, 1, 2, 3}, true);
  check({1, 2});
  check({0, 1, 2}, true);
  check({3, 2, 1});
  check({0});
  check({1});
  check({2});
  check({3});
  check({0, 1});
  check({0, 2});
  check({0, 3});
  check({1, 3});
  check({2, 3});
  check({0, 1, 3});
  check({0, 2, 3});
  check({2, 1});
  check({3, 1, 0, 2});
  LibXR::Topic::on_publish = {};
}

void CheckWrongListenOnlyStream()
{
  UART uart;
  Clock::us = 0;
  auto p = ActiveParams(1);
  p.active_rx_only = true;  // Receive-only wins even if auto-configuration is set.
  Driver driver(uart, p);
  for (int i = 0; i < 8; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {1, 1, 2});
  }
  assert(driver.GetActiveStats().fault == Driver::Fault::WRONG_STREAM);
  for (int i = 0; i < 10; ++i)
  {
    Clock::us += 2000;
    Report(driver, uart, {0, 1, 2});
  }
  assert(!driver.IsOnline() && !uart.writes);
  for (int i = 0; i < 4; ++i)
  {
    Clock::us += 1000;
    Report(driver, uart, {0, 1, 2});
  }
  assert(driver.IsOnline() && !uart.writes && !driver.GetActiveStats().config_attempts);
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
  Clock::on_delay = [&] { assert(!driver.mutex_.locked); };
  for (bool stale : {true, false})
  {
    QueuePair(uart);
    Clock::us += 1000;
    Driver::OnReady(false, &driver, Driver::Error::OK);
    driver.Drain(stale);
    if (stale) assert(uart.writes == 0);
  }
  Clock::on_delay = {};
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

void CheckManualStop(bool resume)
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
  assert(driver.ActiveRequestStop() == Driver::Error::OK);
  QueuePair(uart);
  Clock::us += 1000;
  Driver::OnReady(true, &driver, Driver::Error::OK);
  driver.Drain();
  assert(uart.writes == 1 && uart.frame[3] == 6);
  Clock::us += 100000;
  driver.Poll();
  assert(driver.GetCmdStatus() == Driver::Error::TIMEOUT);
  if (resume)
  {
    for (int i = 0; i < 4; ++i) PairAt(driver, Clock::us + 1000);
    assert(driver.GetActiveStats().state == Driver::State::STREAM);
    Clock::us += 250000;
    driver.Poll();
    assert(driver.GetActiveStats().fault == Driver::Fault::OFFLINE);
  }
  Clock::us += 2000000;
  driver.Poll();
  Driver::Frame reply;
  assert(uart.writes == 2 &&
         Driver::ParseFrame(uart.frame, 1, reply) == Driver::Error::OK);
  Feed(driver, reply);
  assert(driver.GetActiveStats().state ==
         (resume ? Driver::State::CONFIGURE : Driver::State::PAUSED));
  assert(reply.rid == (resume ? 0x20 : 6));
}

void CheckQueuedDeadline(bool stream)
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  if (stream)
  {
    for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
    QueuePair(uart);
    Clock::us += 250000;
  }
  else
  {
    Clock::us = 2000000;
    driver.Poll();
    uart.port.queued.insert(uart.port.queued.end(), uart.frame.begin(), uart.frame.end());
    Clock::us += 15000;
  }
  try
  {
    driver.PairWorker();
  }
  catch (const UART::Idle&)
  {
    // Stop at the next empty probe.
  }
  assert(!driver.ready_.count && !uart.port.Size());
  assert(driver.GetActiveStats().fault == Driver::Fault::NONE);
  if (stream)
    assert(driver.GetActiveStats().valid_groups == 2);
  else
    assert(driver.step_ == 1 && !driver.GetStats().tx_timeout);
}

void CheckSoftwareDe()
{
  UART uart;
  Clock::us = 0;
  LibXR::GPIO de;
  Driver::Param p;
  p.enable_auto_cycle = false;
  p.retry = 0;
  Driver driver(uart, p, &de);
  Clock::on_delay = [&] { assert(de.high && !driver.mutex_.locked); };
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    assert(de.high && !driver.mutex_.locked);
    assert(driver.GetStats().tx_err == 0);
    assert(driver.SetActiveRx(true) == Driver::Error::BUSY);
    late = op.callback;
    return Driver::Error::OK;
  };
  assert(driver.CmdReadActiveReport() == Driver::Error::OK);
  driver.Poll();
  assert(driver.GetCmdStatus() == Driver::Error::TIMEOUT && de.high && late);
  assert(driver.GetStats().tx_err == 1);
  assert(driver.CmdReadActiveReport() == Driver::Error::BUSY);
  assert(de.high && uart.writes == 1);
  Clock::us += 2000;
  late->run(true, Driver::Error::OK);
  const auto staged = Clock::us;
  driver.WorkerPoll();
  assert(!de.high && de.changed_us == staged + 261 && uart.writes == 1);
  uart.on_write = [](LibXR::WriteOperation& op)
  {
    op.callback->run(false, Driver::Error::OK);
    return Driver::Error::OK;
  };
  assert(driver.CmdReadActiveReport() == Driver::Error::OK);
  driver.Poll();
  assert(!de.high && de.changed_us == staged + 522);
  Clock::on_delay = {};

  // A rejected submission has no completion and must release DE immediately.
  Clock::us += 15000;
  driver.Poll();
  uart.on_write = [](LibXR::WriteOperation&) { return Driver::Error::BUSY; };
  assert(driver.CmdReadActiveReport() == Driver::Error::OK);
  const auto before = Clock::us;
  driver.Poll();
  assert(driver.GetCmdStatus() == Driver::Error::BUSY && !de.high);
  assert(Clock::us == before && driver.GetStats().tx_err == 2);
}

void CheckDeLockout(bool active)
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver::Param p = active ? ActiveParams(1) : Driver::Param{};
  Driver driver(uart, p, &de);
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    assert(de.high && !driver.mutex_.locked);
    late = op.callback;
    Clock::us += 3001;  // Include non-integral milliseconds in the hold budget.
    return Driver::Error::OK;
  };
  if (!active)
  {
    // Exercise the real blocking API with a simulated worker.
    driver.completed_.on_wait = [&](uint32_t) { driver.Poll(); };
    assert(driver.RunCommand(Driver::CmdRid::YAW_ZERO) == Driver::Error::TIMEOUT);
    assert(driver.completed_.count == 0);
  }
  else
  {
    Clock::us = 2000000;
    driver.Poll();
  }
  const auto start = de.changed_us;
  assert(de.high && late && driver.GetStats().de_timeout == 1);
  driver.WorkerPoll();
  assert(!de.high && de.changed_us == start + 100000);
  assert(driver.GetStats().de_fault && driver.GetStats().de_forced_release == 1);
  late->run(true, Driver::Error::OK);
  driver.EnableAutoCycle(true);
  assert(!driver.GetStats().auto_cycle);
  assert(driver.CmdReadActiveReport() == Driver::Error::BUSY);
  assert(driver.ActiveRequestStop() == Driver::Error::BUSY);
  assert(driver.SetActiveRx(true) == Driver::Error::BUSY);
  Clock::us += 60000000;
  driver.WorkerPoll();
  assert(!de.high && uart.writes == 1 && driver.GetStats().de_fault);
  assert(!driver.completed_.count && driver.GetStats().de_forced_release == 1);
}

void CheckShortWireBudget()
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver driver(uart, Driver::Param{}, &de);
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    late = op.callback;
    return Driver::Error::OK;
  };
  assert(driver.CmdReadActiveReport() == Driver::Error::OK);
  driver.Poll();
  assert(late && de.high);
  Clock::us = 99800;  // Only 200 us remain for a 261 us frame.
  late->run(false, Driver::Error::OK);
  driver.WorkerPoll();
  assert(!de.high && de.changed_us == 100000 && driver.GetStats().de_fault);
  assert(driver.GetStats().de_forced_release == 1);
}

void CheckNormalQueue()
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver driver(uart, Driver::Param{}, &de);
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    if (uart.writes == 1) assert(driver.CmdReadActiveReport() == Driver::Error::OK);
    op.callback->run(false, Driver::Error::OK);
    return Driver::Error::OK;
  };
  Clock::us = 2000;
  driver.WorkerPoll();
  Driver::Frame reply;
  assert(Driver::ParseFrame(uart.frame, 1, reply) == Driver::Error::OK);
  assert(reply.data_type == Driver::DataType::DATA);
  reply.data[2] = 0x80;
  reply.data[3] = 0x3f;
  Feed(driver, reply);
  driver.WorkerPoll();
  assert(Driver::ParseFrame(uart.frame, 1, reply) == Driver::Error::OK);
  assert(uart.writes == 2 && reply.data_type == Driver::DataType::CMD && reply.rid == 6);
  Feed(driver, reply);
  assert(driver.GetCmdStatus() == Driver::Error::OK && !driver.GetStats().de_timeout);
}

void CheckQueuedCommand(bool late_completion)
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver driver(uart, Driver::Param{}, &de);
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    assert(!driver.mutex_.locked &&
           driver.inflight_->frame.data_type == Driver::DataType::DATA);
    // A terminal task enters RunCommand during the unlocked DATA write.
    assert(driver.Submit({Driver::DataType::CMD, 1, uint8_t(Driver::CmdRid::YAW_ZERO),
                          Driver::Op::WRITE},
                         false, true) == Driver::Error::OK);
    late = op.callback;
    return Driver::Error::OK;
  };
  Clock::us = 2000;
  driver.Poll();
  assert(late && de.high && driver.completed_.count == 1 && !driver.pending_);
  assert(driver.GetCmdStatus() == Driver::Error::TIMEOUT);
  assert(driver.completed_.Wait(0) == Driver::Error::OK);
  driver.waiting_ = false;
  driver.EnableAutoCycle(false);
  if (late_completion) late->run(true, Driver::Error::OK);
  driver.WorkerPoll();
  assert(driver.GetStats().de_fault == !late_completion);
  if (!late_completion) assert(de.changed_us == 102000);
  Clock::us += 60000000;
  driver.WorkerPoll();
  assert(!de.high && uart.writes == 1 && !driver.completed_.count);
}

void CheckLateStop(bool complete, bool detected)
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver::Param p;
  p.offline_timeout_ms = 10;
  Driver driver(uart, p, &de);
  if (detected)
    PairAt(driver, 1000);
  else
    assert(driver.SetActiveRx(true) == Driver::Error::OK);
  assert(driver.ActiveRequestStop() == Driver::Error::OK);
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    late = op.callback;
    return Driver::Error::OK;
  };
  driver.staged_.on_wait = [&](uint32_t timeout)
  {
    assert(!driver.mutex_.locked);
    if (complete && timeout > 15)
    {
      Clock::us += 2000;
      late->run(true, Driver::Error::OK);
    }
  };
  PairAt(driver, 2000);
  assert(!de.high && driver.GetStats().de_timeout == 1);
  if (complete)
  {
    uart.port.queued.insert(uart.port.queued.end(), uart.frame.begin(), uart.frame.end());
    driver.WorkerPoll();
    driver.Drain();
    assert(driver.GetCmdStatus() == Driver::Error::OK);
    assert(driver.GetActiveStats().stop_ack == 1 && !driver.GetActiveStats().running);
  }
  else
  {
    assert(driver.GetStats().de_fault);
    assert(driver.GetCmdStatus() == Driver::Error::TIMEOUT);
  }
  assert(!driver.GetActiveStats().stop_armed);
}

void CheckLateRecovery()
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver driver(uart, Driver::Param{}, &de);
  driver.zero_streak_ = 6;
  LibXR::WriteOperation::Callback* late = nullptr;
  uart.on_write = [&](LibXR::WriteOperation& op)
  {
    late = op.callback;
    return Driver::Error::OK;
  };
  driver.Poll();
  assert(late && uart.frame[3] == uint8_t(Driver::CmdRid::REBOOT));
  late->run(true, Driver::Error::OK);
  driver.WorkerPoll();
  assert(!de.high && driver.recovering_ && driver.GetStats().recoveries == 1);
}

void CheckIdlePreemption(bool stop)
{
  UART uart;
  LibXR::GPIO de;
  Clock::us = 0;
  Driver driver(uart, stop ? Driver::Param{} : ActiveParams(1), &de);
  driver.mutex_.after_unlock = [&]
  {
    if (driver.tx_busy_) QueuePair(uart);
  };
  if (stop)
  {
    assert(driver.SetActiveRx(true) == Driver::Error::OK);
    assert(driver.ActiveRequestStop() == Driver::Error::OK);
    PairAt(driver, 1000);
    assert(driver.GetActiveStats().stop_armed);
  }
  else
  {
    Clock::us = 2000000;
    driver.WorkerPoll();
    assert(!driver.inflight_ && driver.step_ == 0);
  }
  assert(de.changed_us == 0 && !uart.writes && !driver.GetStats().tx_err);
}

void CheckQuietRetryPreemption()
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
  assert(driver.ActiveRequestStop() == Driver::Error::OK);
  QueuePair(uart);
  Driver::OnReady(true, &driver, Driver::Error::OK);
  driver.Drain();
  Clock::us += 100000;
  driver.Poll();
  Clock::us += 2000000;
  driver.mutex_.after_unlock = [&]
  {
    if (driver.tx_busy_) QueuePair(uart);
  };
  driver.WorkerPoll();
  assert(uart.writes == 1 && driver.GetActiveStats().state == Driver::State::LISTEN);
  assert(driver.stop_unconfirmed_ && !driver.GetActiveStats().stop_armed);
}

void CheckStopPreemption(bool new_rx)
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
  assert(driver.ActiveRequestStop() == Driver::Error::OK);
  QueuePair(uart);
  Clock::us = 5000;
  Driver::OnReady(true, &driver, Driver::Error::OK);
  driver.mutex_.after_unlock = [&]
  {
    if (!driver.tx_busy_) return;
    if (new_rx)
      QueuePair(uart);
    else
      Clock::us += 1000;
  };
  driver.Drain();
  driver.mutex_.after_unlock = {};
  assert(!uart.writes && driver.GetActiveStats().missed_windows == 1);
  assert(driver.GetActiveStats().stop_armed && !driver.GetStats().tx_err);
  if (!new_rx) QueuePair(uart);
  Clock::us += 1000;
  Driver::OnReady(true, &driver, Driver::Error::OK);
  driver.Drain();
  assert(uart.writes == 1 && driver.GetActiveStats().stop_delay_us == 20);
}

void CheckBusyRxDeadline(bool stopping)
{
  UART uart;
  Clock::us = 0;
  Driver driver(uart, ActiveParams(1));
  for (int i = 1; i <= 4; ++i) PairAt(driver, i * 1000);
  if (stopping)
  {
    assert(driver.ActiveRequestStop() == Driver::Error::OK);
    QueuePair(uart);
    Driver::OnReady(true, &driver, Driver::Error::OK);
    driver.Drain();
  }
  for (int i = 0; i < (stopping ? 100 : 250); ++i)
  {
    Clock::us += 1000;
    driver.Drain(true);
    uart.port.queued.push_back(0x55);
    driver.WorkerPoll();
  }
  assert(driver.GetActiveStats().state == Driver::State::LISTEN);
  assert(driver.GetActiveStats().fault ==
         (stopping ? Driver::Fault::STOP_TIMEOUT : Driver::Fault::OFFLINE));
  assert(uart.writes == int(stopping));
}

#ifdef DMIMU_BENCH
void CheckGyroHistory()
{
  UART first, second;
  Clock::us = 0;
  Driver active(first, ActiveParams(1)), passive(second);
  for (unsigned i = 1; i <= 65; ++i)
  {
    PairAt(active, 1000 * i);
    PairAt(passive, 1000 * i);
    for (auto* driver : {&active, &passive})
    {
      assert(driver->gyro_frame_count_ == i);
      assert(driver->gyro_history_us_[(i - 1) % 64] == 1000 * i - 120);
    }
  }
}
#endif

int main()
{
  CheckStartupReboot();
  CheckListenOnly(false);
  CheckListenOnly(true);
  puts("PASS one startup reboot, RX-only UART, software DE, TX rejection and recovery");
  CheckListenOnlyPairs();
  CheckChangingReports(false);
  CheckChangingReports(true);
  CheckWrongListenOnlyStream();
  puts(
      "PASS all 15 RX-only field sets, topic filtering, split DMA, invalid groups, "
      "recovery, no runtime TX");
#ifdef DMIMU_BENCH
  CheckGyroHistory();
#endif
  CheckManualStop(false);
  CheckManualStop(true);
  CheckQueuedDeadline(false);
  CheckQueuedDeadline(true);
  CheckSoftwareDe();
  CheckShortWireBudget();
  CheckNormalQueue();
  CheckLateRecovery();
  CheckQuietRetryPreemption();
  for (bool variant : {false, true})
  {
    CheckDeLockout(variant);
    CheckQueuedCommand(variant);
    CheckLateStop(variant, false);
    CheckLateStop(variant, true);
    CheckIdlePreemption(variant);
    CheckStopPreemption(variant);
    CheckBusyRxDeadline(variant);
  }
  puts("PASS DE lockout, command cancellation, late STOP, preemption, busy RX");
  puts("PASS manual stop recovery, queued deadlines, software DE");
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
