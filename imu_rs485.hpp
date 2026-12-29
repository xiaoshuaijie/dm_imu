#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstring>

#include "gpio.hpp"
#include "imu_common.hpp"
#include "uart.hpp"

/// DM-IMU-L1 v2.1.0.0+，每个 UART 只允许一个实例独占。
/// DM-IMU-L1 v2.1.0.0+ driver for an exclusively owned UART.
class DMimuRS485 : public DMimuOutput
{
 public:
  static constexpr size_t FRAME_LEN = 24, DATA_OFFSET = 5, DATA_LEN = 16, ACK_OFFSET = 21,
                          CRC_OFFSET = 22, CRC_START = 1, CRC_LEN = 21;
  static constexpr uint8_t HEADER = 0xA5, TAIL = 0x5A;
  enum class DataType : uint8_t
  {
    CMD = 0x0C,
    DATA = 0x0D
  };
  enum class Op : uint8_t
  {
    READ,
    WRITE
  };
  enum class Ack : uint8_t
  {
    SUCCESS,
    ERROR,
    DATA_TYPE_ERR,
    OPERATE_ERR,
    REG_NOT_EXIST,
    REG_UNREADABLE,
    REG_UNWRITABLE,
    GROUP_FRAME = 0x80,
    GROUP_LAST = 0x81
  };
  enum class DataRid : uint8_t
  {
    ACCEL,
    GYRO,
    EULER,
    QUAT
  };
  enum class CmdRid : uint8_t
  {
    REBOOT,
    SAVE,
    YAW_ZERO,
    GYRO_CAL,
    ACCEL_CAL,
    FACTORY_RESET,
    ACTIVE_MODE,
    BAUD_INDEX,
    INTERVAL,
    COM_TYPE
  };
  enum class ExtReg : uint8_t
  {
    MODE = 0x20,
    SENSOR_RANGE,
    ORIENTATION,
    ACCEL_LPF,
    GYRO_LPF,
    ACCEL_NOTCH,
    ACCEL_NOTCH_EN,
    TEMP_CTRL,
    TEMP_TARGET,
    OUTPUT_BITMAP,
    REPORT_INTERVAL,
    CONFIG_STATUS,
    SLAVE_ID,
    MASTER_ID,
    CAN_BAUD_INDEX,
    RS485_BAUD_INDEX,
    TEMPERATURE = 0x31,
    CAN_RECOVERY = 0x3B
  };
  enum class ComType : uint8_t
  {
    USB,
    RS485,
    CAN
  };
  enum class OutputBit : uint8_t
  {
    QUAT = 1,
    EULER = 2,
    GYRO = 4,
    ACCEL_TEMP = 8
  };

  using Bytes = std::array<uint8_t, FRAME_LEN>;
  using Payload = std::array<uint8_t, DATA_LEN>;
  struct Frame
  {
    DataType data_type = DataType::DATA;
    uint8_t slave_id = 1;
    uint8_t rid = 0;
    Op op = Op::READ;
    Payload data{};
    Ack ack = Ack::SUCCESS;
  };
  struct Param
  {
    uint8_t slave_id = 1;
    uint8_t retry = 2;
    uint16_t timeout_ms = 15;
    /// 被动轮询的事务间隔，或主动双帧上报周期（1–1000 ms）。
    /// Gap after a poll, or active pair report period (1–1000 ms).
    uint16_t auto_cycle_gap_ms = 2;
    uint16_t active_stop_timeout_ms = 100;
    uint32_t offline_timeout_ms = 250;
    uint32_t baudrate = 0;
    uint32_t de_baudrate = 921600;
    bool enable_auto_cycle = true;
    bool enable_zero_reboot_recovery = true;
    bool accel_in_g = true;
    LibXR::Quaternion<float> rotation = {1.0f, 0.0f, 0.0f, 0.0f};
    const char* accl_topic_name = "dmimu_accl";
    const char* gyro_topic_name = "dmimu_gyro";
    const char* euler_topic_name = "dmimu_euler";
    const char* quat_topic_name = "dmimu_quat";
    size_t task_stack_depth = 2560;
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;
    const char* cmd_name = "dmimu";
    // Bit n selects DataRid n for passive polling. Manual requests are independent.
    uint8_t poll_mask = VALID_ALL;
    // Dedicated single-device bus. Never fall back to polling, even on failure.
    bool enable_active_pair = false;
    // Preconfigured sensor. No runtime TX after the startup reboot.
    bool active_rx_only = false;
  };
  struct Stats
  {
    uint32_t rx_ok = 0, rx_bad = 0, rx_crc_err = 0, rx_dropped = 0;
    uint32_t tx_timeout = 0, tx_retry = 0, tx_err = 0, recoveries = 0;
    bool auto_cycle = false;
    uint32_t de_timeout = 0, de_forced_release = 0;
    bool de_fault = false;
  };
  enum class State : uint8_t
  {
    DISABLED,
    LISTEN,
    STOP,
    CONFIGURE,
    VERIFY,
    STREAM,
    PAUSED
  };
  enum class Fault : uint8_t
  {
    NONE,
    LINK,
    WRONG_STREAM,
    STOP_TIMEOUT,
    TX,
    ACK_TIMEOUT,
    BAD_ACK,
    VERIFY,
    OFFLINE
  };
  struct ActiveStats
  {
    uint32_t frames = 0, groups = 0, last_group_frames = 0, last_group_ms = 0;
    uint32_t stop_sent = 0, stop_ack = 0, stop_timeout = 0;
    bool running = false, stop_armed = false, auto_detected = false;
    State state = State::DISABLED;
    Fault fault = Fault::NONE;
    uint8_t failed_rid = 0, failed_ack = 0;
    uint8_t last_valid_mask = 0;  // RIDs in the last accepted group, not cumulative.
    uint32_t valid_groups = 0, invalid_groups = 0, pair_timeouts = 0, stream_timeouts = 0;
    uint32_t gyro_published = 0, euler_published = 0, config_attempts = 0;
    uint32_t missed_windows = 0, stop_delay_us = 0, recovery_ms = 0;
    uint32_t first_stream_ms = 0;  // Uptime when the first group qualified.
    Timestamp gyro_rx_us{}, euler_rx_us{}, last_valid_us{};
  };

  explicit DMimuRS485(LibXR::UART& uart, LibXR::GPIO* de_pin = nullptr)
      : DMimuRS485(uart, Param{}, de_pin)
  {
  }

  /// baudrate 为 0 时保留 BSP 配置。de_pin 非空时由线程控制高有效 DE。
  /// Zero baudrate preserves BSP setup. An optional active-high DE is driven in task
  /// context.
  DMimuRS485(LibXR::UART& uart, const Param& param, LibXR::GPIO* de_pin = nullptr)
      : DMimuOutput(param, (param.enable_active_pair || param.active_rx_only)
                               ? 2u * param.auto_cycle_gap_ms
                               : 0u),
        uart_(uart),
        de_(de_pin),
        cfg_(param)
  {
    REQUIRE(uart_.read_port_ && uart_.read_port_->Readable());
    if (!cfg_.active_rx_only)
    {
      REQUIRE(CanWriteFrame());
      REQUIRE(cfg_.timeout_ms && cfg_.active_stop_timeout_ms);
    }
    if (de_) de_->Write(false);
    if (de_ && CanWriteFrame())
    {
      staged_callback_ = LibXR::WriteOperation::Callback::Create(OnStaged, this);
      const uint32_t baud = cfg_.baudrate ? cfg_.baudrate : cfg_.de_baudrate;
      wire_us_ = (FRAME_LEN * 10ULL * 1000000 + baud - 1) / baud;
      // Leave at least one extra tick for slow links or long staging waits.
      de_limit_us_ =
          std::max<uint32_t>(100000, 1000u * (cfg_.timeout_ms + 1u) + wire_us_);
    }
    if (cfg_.baudrate)
    {
      const Error result =
          uart_.SetConfig({cfg_.baudrate, LibXR::UART::Parity::NO_PARITY, 8, 1});
      REQUIRE(result == Error::OK);
    }
    stats_.auto_cycle = cfg_.enable_auto_cycle && !GroupedRx();
    last_done_ = Now();
    if (GroupedRx())
    {
      REQUIRE(cfg_.auto_cycle_gap_ms >= 1 && cfg_.auto_cycle_gap_ms <= 1000);
      active_.state = State::LISTEN;
      last_rx_ms_ = phase_ms_ = last_done_;
    }
    worker_.Create(this, ThreadFunc, "dmimu_485", cfg_.task_stack_depth,
                   cfg_.thread_priority);
  }

  /// CRC-8/SAE-J1850，覆盖字节 1 至 21。 Covers wire bytes 1 through 21.
  static uint8_t Crc8J1850(const uint8_t* data, size_t len)
  {
    uint8_t crc = 0xff;
    for (size_t i = 0; i < len; ++i)
    {
      crc ^= data[i];
      for (int n = 0; n < 8; ++n) crc = (crc << 1) ^ ((crc & 0x80) ? 0x1D : 0);
    }
    return crc ^ 0xff;
  }
  static Bytes BuildFrame(const Frame& frame)
  {
    Bytes bytes{HEADER, static_cast<uint8_t>(frame.data_type), frame.slave_id, frame.rid,
                static_cast<uint8_t>(frame.op)};
    std::copy(frame.data.begin(), frame.data.end(), bytes.begin() + DATA_OFFSET);
    bytes[ACK_OFFSET] = static_cast<uint8_t>(frame.ack);
    bytes[CRC_OFFSET] = Crc8J1850(bytes.data() + CRC_START, CRC_LEN);
    bytes.back() = TAIL;
    return bytes;
  }
  static Bytes BuildReq(uint8_t slave_id, DataRid rid)
  {
    return BuildFrame({DataType::DATA, slave_id, static_cast<uint8_t>(rid)});
  }
  static Error ParseFrame(const Bytes& bytes, uint8_t slave_id, Frame& out)
  {
    if (bytes[0] != HEADER || bytes.back() != TAIL || bytes[2] != slave_id)
      return Error::FAILED;
    if (Crc8J1850(bytes.data() + CRC_START, CRC_LEN) != bytes[CRC_OFFSET])
      return Error::CHECK_ERR;
    const auto type = static_cast<DataType>(bytes[1]);
    if ((type != DataType::CMD && type != DataType::DATA) || bytes[4] > 1)
      return Error::FAILED;
    out = {type, slave_id, bytes[3], static_cast<Op>(bytes[4])};
    std::copy_n(bytes.begin() + DATA_OFFSET, DATA_LEN, out.data.begin());
    out.ack = static_cast<Ack>(bytes[ACK_OFFSET]);
    return Error::OK;
  }
  static Error ParseRsp(const Bytes& bytes, uint8_t slave_id, DataRid rid,
                        std::array<float, 4>& out)
  {
    Frame f;
    auto rc = ParseFrame(bytes, slave_id, f);
    if (rc != Error::OK) return rc;
    if (f.ack != Ack::SUCCESS || f.rid != static_cast<uint8_t>(rid))
      return Error::STATE_ERR;
    return Extract(f, out) ? Error::OK : Error::FAILED;
  }
  static Error ParseActiveFrame(const Bytes& bytes, uint8_t slave_id, Frame& out,
                                bool& last)
  {
    const auto rc = ParseFrame(bytes, slave_id, out);
    if (rc != Error::OK) return rc;
    if (!IsGroup(out)) return Error::FAILED;
    last = out.ack == Ack::GROUP_LAST;
    return Error::OK;
  }
  static uint32_t ResultU32(const Frame& f) { return U32(f.data.data()); }
  static float ResultF32(const Frame& f) { return std::bit_cast<float>(ResultU32(f)); }
  static Error ActiveResult(const Frame& f, bool& enable)
  {
    if (f.data_type != DataType::CMD ||
        f.rid != static_cast<uint8_t>(CmdRid::ACTIVE_MODE) || f.op != Op::READ ||
        f.ack != Ack::SUCCESS)
      return Error::STATE_ERR;
    enable = f.data[0] != 0;
    return Error::OK;
  }

  /// 线程接口。只接受一笔待发事务，等待当前轮询结束后优先发送。
  /// Task API. A single queued transaction takes priority after the current poll.
  void EnableAutoCycle(bool enable)
  {
    Guard guard(mutex_);
    stats_.auto_cycle = enable && !GroupedRx() && !stats_.de_fault;
  }
  Error Request(DataRid rid)
  {
    if (rid > DataRid::QUAT) return Error::ARG_ERR;
    return Submit({DataType::DATA, cfg_.slave_id, static_cast<uint8_t>(rid)}, true);
  }
  Error SendCmd(uint8_t rid, Op op, const Payload& data = {}, bool allow_retry = false)
  {
    if ((rid > 9 && !Extended(rid)) || op > Op::WRITE) return Error::ARG_ERR;
    return Submit({DataType::CMD, cfg_.slave_id, rid, op, data}, allow_retry);
  }
  /// 取出最近一次匹配应答，包括设备错误码。
  /// Consume the latest matching reply, including device errors.
  bool GetCmdResult(Frame& out)
  {
    Guard guard(mutex_);
    if (!result_ || waiting_) return false;
    out = *result_;
    result_.reset();
    return true;
  }
  /// 异步命令超时时没有应答帧，通过此状态区分等待与失败。
  /// Distinguish a pending command from a timeout without a reply frame.
  Error GetCmdStatus() const
  {
    Guard guard(mutex_);
    return command_status_;
  }
  Error CmdReboot() { return Write(CmdRid::REBOOT); }
  Error CmdSave() { return Write(CmdRid::SAVE); }
  Error CmdYawZero() { return Write(CmdRid::YAW_ZERO); }
  Error CmdGyroCal() { return Write(CmdRid::GYRO_CAL); }
  Error CmdAccelCal() { return Write(CmdRid::ACCEL_CAL); }
  Error CmdFactoryReset() { return Write(CmdRid::FACTORY_RESET); }
  Error CmdSetBaudIndex(uint8_t index)
  {
    return index <= 12 ? Write(CmdRid::BAUD_INDEX, index) : Error::ARG_ERR;
  }
  Error CmdSetIntervalMs(uint16_t ms)
  {
    return ms >= 1 && ms <= 1000 ? Write(CmdRid::INTERVAL, ms) : Error::ARG_ERR;
  }
  Error CmdSetComType(ComType type)
  {
    return type <= ComType::CAN ? Write(CmdRid::COM_TYPE, static_cast<uint8_t>(type))
                                : Error::ARG_ERR;
  }
  Error CmdReadReg(uint8_t rid)
  {
    return rid >= 6 && rid <= 9 ? SendCmd(rid, Op::READ, {}, true) : Error::ARG_ERR;
  }
  Error CmdSetActiveReport(bool enable) { return Write(CmdRid::ACTIVE_MODE, enable); }
  Error CmdReadActiveReport()
  {
    return CmdReadReg(static_cast<uint8_t>(CmdRid::ACTIVE_MODE));
  }
  Error EnterSetting() { return WriteReg32(ExtReg::MODE, 1); }
  Error ExitSetting() { return WriteReg32(ExtReg::MODE, 0); }
  Error ReadReg32(ExtReg reg) { return ReadReg32(static_cast<uint8_t>(reg)); }
  Error WriteReg32(ExtReg reg, uint32_t value)
  {
    return WriteReg32(static_cast<uint8_t>(reg), value);
  }
  Error ReadReg32(uint8_t reg)
  {
    return Extended(reg) ? SendCmd(reg, Op::READ, {}, true) : Error::ARG_ERR;
  }
  Error WriteReg32(uint8_t reg, uint32_t value)
  {
    return Extended(reg) ? SendCmd(reg, Op::WRITE, Encode(value)) : Error::ARG_ERR;
  }

  Error SetActiveRx(bool enable)
  {
    Guard guard(mutex_);
    if (GroupedRx() || stats_.de_fault) return Error::BUSY;
    if (pending_ || inflight_ || waiting_ || recovering_ || tx_busy_) return Error::BUSY;
    if (active_.stop_armed) command_status_ = Error::STATE_ERR;
    SetActive(enable, false);
    if (enable) stats_.auto_cycle = false;
    return Error::OK;
  }
  Error ActiveRequestStop()
  {
    Guard guard(mutex_);
    if (cfg_.active_rx_only) return Error::BUSY;
    if (cfg_.enable_active_pair && active_.state != State::STREAM) return Error::BUSY;
    return ArmStop(true);
  }

 private:
  static constexpr uint8_t PAIR_MASK = VALID_GYRO | VALID_EULER;
  bool GroupedRx() const { return cfg_.enable_active_pair || cfg_.active_rx_only; }

  Error ArmStop(bool manual)
  {
    if (stats_.de_fault || tx_busy_) return Error::BUSY;
    if (!active_.running) return Error::STATE_ERR;
    if (active_.stop_armed || waiting_) return Error::BUSY;
    result_.reset();
    command_status_ = Error::PENDING;
    active_.stop_armed = true;
    if (cfg_.enable_active_pair)
    {
      pause_on_stop_ = manual;
      active_.state = State::STOP;
      phase_ms_ = Now();
    }
    return Error::OK;
  }

 public:
  ActiveStats GetActiveStats() const
  {
    Guard guard(mutex_);
    return active_;
  }
  Stats GetStats() const
  {
    Guard guard(mutex_);
    return stats_;
  }
  void OnMonitor()
  {
    const auto s = GetStats();
    Monitor("RS485", s.rx_bad + s.rx_crc_err + s.tx_timeout + s.tx_err + s.recoveries +
                         GetActiveStats().stop_timeout);
  }

  /// 终端线程独占应答，禁止在接收线程或 Topic 回调中调用。
  /// Reserve a reply for a terminal task. Never call from the RX worker or its
  /// subscribers.
  Error RunCommand(CmdRid cmd)
  {
    if (cmd > CmdRid::FACTORY_RESET) return Error::ARG_ERR;
    const Error rc =
        Submit({DataType::CMD, cfg_.slave_id, static_cast<uint8_t>(cmd), Op::WRITE},
               false, true);
    if (rc != Error::OK) return rc;
    completed_.Wait();
    Guard guard(mutex_);
    waiting_ = false;
    result_.reset();
    return command_status_;
  }

 private:
  using Guard = LibXR::Mutex::LockGuard;
  struct Transaction
  {
    Frame frame;
    uint8_t retries;
  };
  static uint32_t U32(const uint8_t* p)
  {
    return p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24);
  }
  static Payload Encode(uint32_t value)
  {
    Payload data{};
    for (unsigned i = 0; i < 4; ++i) data[i] = static_cast<uint8_t>(value >> (8 * i));
    return data;
  }
  static bool Extended(uint8_t reg) { return reg >= 0x20 && reg <= 0x3B; }
  static bool IsGroup(const Frame& f)
  {
    return f.data_type == DataType::DATA && f.op == Op::READ && f.rid <= 3 &&
           (f.ack == Ack::GROUP_FRAME || f.ack == Ack::GROUP_LAST);
  }
  static bool Sane(float value)
  {
    return std::isfinite(value) && std::abs(value) <= 1e4f;
  }
  static bool Extract(const Frame& f, std::array<float, 4>& v)
  {
    if (f.data_type != DataType::DATA || f.op != Op::READ || f.rid > 3) return false;
    v.fill(0);
    for (int i = 0; i < (f.rid == 3 ? 4 : 3); ++i)
    {
      v[i] = std::bit_cast<float>(U32(f.data.data() + 4 * i));
      if (!Sane(v[i])) return false;
    }
    return true;
  }
  Error Write(CmdRid cmd, uint32_t value = 0)
  {
    return SendCmd(static_cast<uint8_t>(cmd), Op::WRITE, Encode(value));
  }
  Error Submit(const Frame& frame, bool retry, bool wait = false)
  {
    Guard guard(mutex_);
    if (GroupedRx() || stats_.de_fault || active_.running || recovering_ ||
        waiting_ || pending_ || (tx_busy_ && !inflight_) ||
        (inflight_ && inflight_->frame.data_type == DataType::CMD))
      return Error::BUSY;
    if (frame.data_type == DataType::CMD)
    {
      result_.reset();
      command_status_ = Error::PENDING;
    }
    waiting_ = wait;
    pending_ = Transaction{frame, static_cast<uint8_t>(retry ? cfg_.retry : 0)};
    return Error::OK;
  }

  static void OnStaged(bool in_isr, DMimuRS485* self, Error result)
  {
    self->staged_result_ = result;
    self->staged_.PostFromCallback(in_isr);
  }

  uint32_t DeRemainingUs() const
  {
    const uint64_t age = LibXR::Timebase::GetMicroseconds() - de_start_us_;
    return age >= de_limit_us_ ? 0 : de_limit_us_ - age;
  }

  // The completion semaphore owns the handoff of staged_result_. Never read
  // the result after a failed wait. Reserve time for the last stop bit.
  bool ReleaseDe(bool completed)
  {
    const uint32_t left = DeRemainingUs();
    const uint32_t hold = completed && staged_result_ == Error::OK ? wire_us_ : 0;
    if (hold && left) LibXR::Timebase::DelayMicroseconds(std::min(left, hold));
    de_->Write(false);
    return completed && left && left >= hold &&
           LibXR::Timebase::GetMicroseconds() - de_start_us_ <= de_limit_us_;
  }

  // Called under mutex_. Only a controller restart can discard both the
  // outstanding UART request and its callback safely on all backends.
  void LockOutDe()
  {
    ++stats_.de_forced_release;
    stats_.de_fault = true;
    stats_.auto_cycle = false;
    if (active_.stop_armed)
    {
      command_status_ = Error::TIMEOUT;
      active_.stop_armed = stop_sent_ = false;
    }
    stop_unconfirmed_ = pause_on_stop_ = false;
  }

  // The first timeout has already completed any terminal transaction. The
  // second deadline is absolute, including time spent inside Write().
  void RetireLateTx()
  {
    bool completed = false;
    while (const auto left = DeRemainingUs())
    {
      if (staged_.Wait(left / 1000) == Error::OK)
      {
        completed = true;
        break;
      }
      // Only a sub-tick tail remains. Keep checking for a late callback.
      if (left < 1000) LibXR::Timebase::DelayMicroseconds(std::min<uint32_t>(left, 20));
    }
    const bool released = ReleaseDe(completed);
    Guard guard(mutex_);
    tx_busy_ = false;
    if (recovering_)
    {
      recovering_ = released && staged_result_ == Error::OK;
      if (recovering_) ++stats_.recoveries;
    }
    if (!released)
      LockOutDe();
    else if (!cfg_.enable_active_pair && active_.stop_armed)
    {
      if (staged_result_ == Error::OK)
        MarkStopSent();
      else
        command_status_ = staged_result_;
    }
  }

  uint64_t StopAgeUs() const { return LibXR::Timebase::GetMicroseconds() - rx_event_us_; }

  bool CanWriteFrame() const
  {
    return (!de_ || cfg_.baudrate || cfg_.de_baudrate) && uart_.write_port_ &&
           uart_.write_port_->Writable() && uart_.write_port_->Capacity() >= FRAME_LEN;
  }

  // Only the worker transmits. Runtime commands stay disabled in RX-only mode.
  Error Transmit(const Frame& frame, bool fresh_stop = false)
  {
    if (cfg_.active_rx_only || stats_.de_fault) return Error::BUSY;
    return WriteFrame(frame, cfg_.enable_active_pair || active_.running, fresh_stop);
  }

  // Reserve the bus under mutex_, then perform GPIO, driver calls and waits
  // outside the lock.
  Error WriteFrame(const Frame& frame, bool require_idle = false, bool fresh_stop = false)
  {
    const Bytes bytes = BuildFrame(frame);
    tx_busy_ = true;
    mutex_.Unlock();
    LibXR::WriteOperation op =
        de_ ? LibXR::WriteOperation(staged_callback_) : LibXR::WriteOperation();
    if (fresh_stop)
    {
      const auto age = StopAgeUs();
      if (age < 20) LibXR::Timebase::DelayMicroseconds(20 - age);
    }
    const bool skip_de = de_ && require_idle &&
                         ((fresh_stop && StopAgeUs() > 70) || uart_.read_port_->Size());
    if (de_ && !skip_de)
    {
      de_start_us_ = LibXR::Timebase::GetMicroseconds();
      de_->Write(true);
    }
    // Unlocking can wake a higher priority task. Check again immediately
    // before admission, including any delay in the GPIO backend.
    const uint64_t age = fresh_stop ? StopAgeUs() : 0;
    if (skip_de || age > 70 || (require_idle && uart_.read_port_->Size()))
    {
      if (de_ && !skip_de) de_->Write(false);
      mutex_.Lock();
      tx_busy_ = false;
      if (active_.running) ++active_.missed_windows;
      return Error::PENDING;  // Deferred before admission, no callback expected.
    }
    Error rc = uart_.Write({bytes.data(), bytes.size()}, op);
    bool late = false;
    bool forced = false;
    if (de_ && rc == Error::OK)
    {
      const uint32_t left = DeRemainingUs();
      rc = staged_.Wait(std::min<uint32_t>(cfg_.timeout_ms, left / 1000));
      late = rc != Error::OK;
      if (!late)
      {
        rc = staged_result_;
        forced = !ReleaseDe(true);
        if (forced) rc = Error::TIMEOUT;
      }
    }
    else if (de_)
    {
      de_->Write(false);
    }
    mutex_.Lock();
    tx_busy_ = late;
    if (fresh_stop) active_.stop_delay_us = age;
    if (late || forced)
    {
      ++stats_.de_timeout;
      if (forced) LockOutDe();
      // An automatic DATA write can admit a command while mutex_ is released.
      // Never execute it after an unbounded delay or leave RunCommand waiting.
      if (pending_ && pending_->frame.data_type == DataType::CMD)
        CompleteCommand(Error::TIMEOUT);
      pending_.reset();
    }
    if (rc != Error::OK) ++stats_.tx_err;
    return rc;
  }

  void CompleteCommand(Error status)
  {
    command_status_ = status;
    if (waiting_) completed_.Post();
  }
  void Finish(Error status)
  {
    if (inflight_->frame.data_type == DataType::CMD) CompleteCommand(status);
    inflight_.reset();
    last_done_ = Now();
  }
  Error Start(Transaction tx)
  {
    inflight_ = tx;
    echo_seen_ = false;
    const Error rc = Transmit(tx.frame);
    if (rc == Error::PENDING)
      inflight_.reset();
    else if (rc != Error::OK)
      Finish(rc);
    else
      sent_ = Now();
    return rc;
  }

  void SetActive(bool running, bool detected)
  {
    active_.running = running;
    active_.auto_detected = detected;
    active_.stop_armed = false;
    stop_sent_ = false;
    group_size_ = 0;
    last_active_ = last_done_ = Now();
  }

  void Group(const Frame& f, bool at_end)
  {
    if (!active_.running)
    {
      if (inflight_) Finish(Error::BUSY);
      if (pending_ && pending_->frame.data_type == DataType::CMD)
        CompleteCommand(Error::BUSY);
      pending_.reset();
      SetActive(true, true);
    }
    last_active_ = Now();
    ++active_.frames;
    ++group_size_;
    if (f.ack != Ack::GROUP_LAST) return;
    ++active_.groups;
    active_.last_group_frames = group_size_;
    active_.last_group_ms = last_active_;
    group_size_ = 0;
    // 后续字节已到达时，当前组尾的停发窗口已过。
    // Skip a stale stop window when more bytes have already arrived.
    if (active_.stop_armed && !stop_sent_ && at_end && !uart_.read_port_->Size())
    {
      const Frame stop{DataType::CMD, cfg_.slave_id,
                       static_cast<uint8_t>(CmdRid::ACTIVE_MODE), Op::WRITE};
      const auto rc = Transmit(stop);
      if (rc == Error::OK)
        MarkStopSent();
      else if (rc != Error::PENDING)
        command_status_ = rc;
    }
  }

  bool Matches(const Frame& f) const
  {
    return inflight_ && inflight_->frame.data_type == f.data_type &&
           inflight_->frame.rid == f.rid && inflight_->frame.op == f.op;
  }

  void Reply(const Frame& f, Timestamp time)
  {
    if (active_.running)
    {
      if (!stop_sent_ || f.rid != static_cast<uint8_t>(CmdRid::ACTIVE_MODE) ||
          f.op != Op::WRITE)
      {
        ++stats_.rx_dropped;
        return;
      }
      stop_sent_ = false;
      if (f.ack == Ack::SUCCESS)
      {
        command_status_ = Error::OK;
        ++active_.stop_ack;
        SetActive(false, false);
      }
    }
    else
    {
      if (!Matches(f))
      {
        ++stats_.rx_dropped;
        return;
      }
      if (f.ack == Ack::SUCCESS && f.op == Op::WRITE &&
          f.rid == static_cast<uint8_t>(CmdRid::ACTIVE_MODE) && inflight_->frame.data[0])
      {
        SetActive(true, true);
      }
      if (f.ack == Ack::SUCCESS && f.op == Op::READ &&
          f.rid == static_cast<uint8_t>(ExtReg::TEMPERATURE) && Sane(ResultF32(f)))
        StoreTemperature(ResultF32(f), time);
      Finish(f.ack == Ack::SUCCESS ? Error::OK : Error::STATE_ERR);
    }
    result_ = f;
    if (f.ack == Ack::SUCCESS)
      ++stats_.rx_ok;
    else
      ++stats_.rx_bad;
  }

  // DM-IMU-L1 V1.4, appendices D/F. No SAVE, no change to the bus or sensor ranges.
  // An enable ACK may precede actual output by >10 s during thermal stabilization.
  static constexpr uint32_t QUIET_MS = 2000, RETRY_MS = 1500, VERIFY_MS = 15000;
  static constexpr uint32_t PAIR_US = 600, PERIOD_TOLERANCE_US = 350;
  uint32_t ReportPeriodUs() const { return 1000u * cfg_.auto_cycle_gap_ms; }
  struct Setting
  {
    uint8_t rid;
    uint32_t value;
  };
  static constexpr Setting SETTINGS[] = {
      {uint8_t(ExtReg::MODE), 1},
      {uint8_t(ExtReg::REPORT_INTERVAL), 0},  // Filled per instance in PollPair().
      {uint8_t(ExtReg::OUTPUT_BITMAP),
       uint8_t(OutputBit::GYRO) | uint8_t(OutputBit::EULER)},
      {uint8_t(ExtReg::MODE), 0},
      {uint8_t(CmdRid::ACTIVE_MODE), 1},
  };

  void ResetPair()
  {
    group_size_ = 0;
    received_mask_ = 0;
    discard_group_ = false;
  }

  void Listen(Fault reason)
  {
    if (reason == Fault::OFFLINE)
    {
      ++active_.stream_timeouts;
      lost_ms_ = Now();
      disconnected_ = true;
    }
    if (inflight_)
    {
      active_.failed_rid = inflight_->frame.rid;
      Finish(Error::FAILED);
    }
    if (active_.stop_armed)
      command_status_ = reason == Fault::STOP_TIMEOUT ? Error::TIMEOUT : Error::FAILED;
    SetActive(false, false);
    active_.state = State::LISTEN;
    active_.fault = reason;
    phase_ms_ = Now();
    good_ = wrong_ = 0;
    previous_complete_ = false;
    ResetPair();
    used_ = 0;
  }

  void Configure()
  {
    active_.state = State::CONFIGURE;
    ++active_.config_attempts;
    phase_ms_ = Now();
    step_ = 0;
    ResetPair();
    used_ = 0;
  }

  void CheckReply(const Frame& f)
  {
    const bool stop = (active_.state == State::STOP && stop_sent_) ||
                      (active_.state == State::LISTEN && stop_unconfirmed_);
    if (stop ? (f.rid != uint8_t(CmdRid::ACTIVE_MODE) || f.op != Op::WRITE)
             : (active_.state != State::CONFIGURE || !Matches(f)))
    {
      ++stats_.rx_dropped;
      return;
    }
    // Extended writes return the value actually applied.
    if (f.ack != Ack::SUCCESS ||
        (Extended(f.rid) && ResultU32(f) != ResultU32(inflight_->frame)))
    {
      ++stats_.rx_bad;
      active_.failed_ack = uint8_t(f.ack);
      active_.failed_rid = f.rid;
      Listen(Fault::BAD_ACK);
      return;
    }
    ++stats_.rx_ok;
    if (stop)
    {
      ++active_.stop_ack;
      stop_unconfirmed_ = false;
      command_status_ = Error::OK;
      SetActive(false, false);
      if (pause_on_stop_)
        active_.state = State::PAUSED;
      else
        Configure();
      return;
    }
    Finish(Error::OK);
    if (++step_ == std::size(SETTINGS))
    {
      active_.state = State::VERIFY;
      phase_ms_ = Now();
      good_ = wrong_ = 0;
      previous_complete_ = false;
    }
  }

  uint32_t PollPair(uint32_t now)
  {
    // Drain() has already consumed one snapshot. New arrivals must not
    // postpone deadlines indefinitely. Only bus access requires silence.
    const auto time = LibXR::Timebase::GetMicroseconds();
    if (active_.state == State::STREAM &&
        time - active_.last_valid_us >= uint64_t(offline_ms_) * 1000)
      Listen(Fault::OFFLINE);
    ExpirePair(time);
    // The UART callback wakes the worker on arrival. Silence and link loss
    // never authorize the host to change an externally configured sensor.
    if (cfg_.active_rx_only)
      return (active_.state == State::STREAM || group_size_) ? 1 : 10;
    switch (active_.state)
    {
      case State::STREAM:
        return 1;
      case State::LISTEN:
        // Cover the longest previous period (1000 ms) and power-up. Any byte,
        // including junk or an incomplete header, restarts the silence timer.
        if (stats_.de_fault || uart_.read_port_->Size() || now - last_rx_ms_ < QUIET_MS ||
            now - phase_ms_ < RETRY_MS)
          return 10;
        if (stop_unconfirmed_)
        {
          // The sensor may have stopped but its ACK was lost. After silence
          // retry only the idempotent stop, never configure without its ACK.
          active_.state = State::STOP;
          active_.stop_armed = true;
          phase_ms_ = now;
          used_ = 0;
          SendStop();
          return 10;
        }
        Configure();
        break;
      case State::STOP:
        if ((stop_sent_ && now - sent_ >= cfg_.active_stop_timeout_ms) ||
            now - phase_ms_ >= QUIET_MS)
        {
          ++active_.stop_timeout;
          Listen(Fault::STOP_TIMEOUT);
        }
        return 10;
      case State::VERIFY:
        if (now - phase_ms_ >= VERIFY_MS) Listen(Fault::VERIFY);
        return 10;
      case State::CONFIGURE:
        break;
      default:
        return 20;
    }

    if (now - phase_ms_ >= 500 || (inflight_ && now - sent_ >= cfg_.timeout_ms))
    {
      ++stats_.tx_timeout;
      Listen(Fault::ACK_TIMEOUT);
      return 10;
    }
    if (inflight_ || uart_.read_port_->Size() || used_) return 1;
    auto setting = SETTINGS[step_];
    if (setting.rid == uint8_t(ExtReg::REPORT_INTERVAL))
      setting.value = cfg_.auto_cycle_gap_ms;
    const auto rc = Start(
        {{DataType::CMD, cfg_.slave_id, setting.rid, Op::WRITE, Encode(setting.value)},
         0});
    if (rc != Error::PENDING && rc != Error::OK)
    {
      active_.failed_rid = setting.rid;
      Listen(Fault::TX);
    }
    return 1;
  }

  void ExpirePair(Timestamp time)
  {
    if (discard_group_ && time - group_start_ > PAIR_US) ResetPair();
    if (group_size_ && time - group_start_ > PAIR_US)
    {
      ++active_.pair_timeouts;
      ++active_.invalid_groups;
      good_ = 0;
      previous_complete_ = false;
      ResetPair();
    }
  }

  void BadInput()
  {
    if (group_size_) ++active_.invalid_groups;
    ResetPair();
    if (cfg_.active_rx_only)
    {
      // A valid suffix of a damaged group must not look like a smaller report.
      discard_group_ = true;
      group_start_ = LibXR::Timebase::GetMicroseconds();
    }
    good_ = wrong_ = 0;
    previous_complete_ = false;
    if (active_.state == State::CONFIGURE) Listen(Fault::LINK);
    if (active_.state == State::LISTEN && Now() - phase_ms_ >= 250 && !stop_unconfirmed_)
      active_.fault = Fault::LINK;
  }

  // Stop only on a fresh, validated group end. The interrupt timestamp follows
  // UART IDLE (one character) or a DMA boundary. Leave margin for TX setup.
  void TryStop(bool at_end)
  {
    if (stop_sent_ || !at_end || !fresh_rx_ || uart_.read_port_->Size()) return;
    SendStop(true);
  }

  void MarkStopSent()
  {
    stop_sent_ = true;
    sent_ = Now();
    ++active_.stop_sent;
  }

  void SendStop(bool fresh_stop = false)
  {
    const Frame stop{DataType::CMD, cfg_.slave_id, uint8_t(CmdRid::ACTIVE_MODE),
                     Op::WRITE};
    const auto rc = Transmit(stop, fresh_stop);
    if (rc == Error::PENDING)
    {
      if (!fresh_stop)
      {
        active_.state = State::LISTEN;
        active_.stop_armed = false;
      }
      return;
    }
    if (rc != Error::OK)
    {
      if (tx_busy_) stop_unconfirmed_ = true;
      Listen(Fault::TX);
      return;
    }
    MarkStopSent();
    stop_unconfirmed_ = true;
  }

  bool AcceptGroup(const Frame& f, const std::array<float, 4>& v, Timestamp time,
                   bool at_end)
  {
    if (discard_group_)
    {
      if (f.ack == Ack::GROUP_LAST) ResetPair();
      return false;
    }
    if (active_.state == State::CONFIGURE)
    {
      // The device can start transmitting even if its enable ACK was lost.
      const bool enabling =
          inflight_ && inflight_->frame.rid == uint8_t(CmdRid::ACTIVE_MODE);
      Listen(enabling ? Fault::ACK_TIMEOUT : Fault::LINK);
      if (enabling) ++stats_.tx_timeout;
    }
    if (!active_.running) SetActive(true, true);
    ++active_.frames;
    if (!group_size_) group_start_ = time;
    ++group_size_;
    received_mask_ |= uint8_t(1u << f.rid);
    if (f.rid == uint8_t(DataRid::ACCEL))
    {
      group_.accel = Vector(v[0], v[1], v[2]);
    }
    else if (f.rid == uint8_t(DataRid::GYRO))
    {
      group_.gyro = Vector(v[0], v[1], v[2]);
      active_.gyro_rx_us = time;
#ifdef DMIMU_BENCH
      RecordGyro(time);
#endif
    }
    else if (f.rid == uint8_t(DataRid::EULER))
    {
      group_.euler = Euler(v[0], v[1], v[2]);
      active_.euler_rx_us = time;
    }
    else if (f.rid == uint8_t(DataRid::QUAT))
    {
      group_.quat = Quaternion(v[0], v[1], v[2], v[3]);
    }
    if (f.ack == Ack::GROUP_FRAME) return false;

    ++active_.groups;
    active_.last_group_frames = group_size_;
    active_.last_group_ms = Now();
    // GROUP_LAST closes a variable-length report. Reject duplicate RIDs.
    // Keep the existing strict gyro -> Euler contract in managed mode.
    const uint8_t mask = received_mask_;
    const bool complete = cfg_.active_rx_only
                              ? group_size_ == unsigned(std::popcount(mask))
                              : group_size_ == 2 && mask == PAIR_MASK &&
                                    f.rid == uint8_t(DataRid::EULER);
    ResetPair();
    if (!complete) ++active_.invalid_groups;
    if (active_.state == State::STOP)
    {
      TryStop(at_end);
      return false;
    }

    // Qualify the cadence before accepting a pre-existing or newly enabled stream.
    const auto period = time - previous_tail_;
    previous_tail_ = time;
    const uint32_t target = ReportPeriodUs();
    const bool on_time = previous_complete_ && period >= target - PERIOD_TOLERANCE_US &&
                         period <= target + PERIOD_TOLERANCE_US;
    // Multiple buffered pairs have parse-time spacing, not wire spacing.
    // Keep publishing in STREAM but require fresh pairs to judge cadence.
    previous_complete_ = complete && at_end && !backlogged_;
    if (complete && !previous_complete_)
    {
      good_ = wrong_ = 0;
    }
    else if (complete && on_time)
    {
      wrong_ = 0;
      if (good_ < 3) ++good_;
    }
    else
    {
      good_ = 0;
      if (!complete && active_.state == State::STREAM)
        wrong_ = 0;
      else if (wrong_ < 4)
        ++wrong_;
    }
    if (active_.state == State::STREAM && complete && wrong_ >= 4)
    {
      Listen(Fault::WRONG_STREAM);
      return false;
    }
    if (active_.state != State::STREAM)
    {
      if (wrong_ >= 4 && cfg_.active_rx_only)
      {
        active_.fault = Fault::WRONG_STREAM;
      }
      else if (wrong_ >= 4 &&
               (active_.fault == Fault::NONE || Now() - phase_ms_ >= RETRY_MS))
      {
        if (ArmStop(false) == Error::OK)
        {
          active_.fault = Fault::WRONG_STREAM;
          TryStop(at_end);
        }
      }
      if (good_ < 3) return false;
      // A qualified stream supersedes any earlier unacknowledged stop.
      stop_unconfirmed_ = pause_on_stop_ = false;
      active_.state = State::STREAM;
      if (!active_.first_stream_ms) active_.first_stream_ms = Now();
      if (disconnected_)
      {
        ++stats_.recoveries;
        active_.recovery_ms = Now() - lost_ms_;
        disconnected_ = false;
      }
    }
    if (!complete) return false;
    ++active_.valid_groups;
    active_.last_valid_mask = mask;
    active_.last_valid_us = time;
    return true;
  }

  void ReceiveGroup(const Frame& f, Timestamp time, bool at_end)
  {
    std::array<float, 4> v{};
    uint8_t mask;
    {
      Guard guard(mutex_);
      if (active_.state == State::PAUSED) return;
      ExpirePair(time);
      if (f.data_type == DataType::CMD)
      {
        if (group_size_) BadInput();
        CheckReply(f);
        return;
      }
      if (!IsGroup(f) || !Extract(f, v) ||
          (f.rid == uint8_t(DataRid::QUAT) &&
           Quaternion(v[0], v[1], v[2], v[3]).squaredNorm() <= 1e-6f))
      {
        ++stats_.rx_bad;
        BadInput();
        return;
      }
      ++stats_.rx_ok;
      if (!AcceptGroup(f, v, time, at_end)) return;
      mask = active_.last_valid_mask;
    }
    StoreGroup(group_, mask, time);
    Guard guard(mutex_);
    if ((mask & VALID_GYRO) && cfg_.gyro_topic_name && *cfg_.gyro_topic_name)
      ++active_.gyro_published;
    if ((mask & VALID_EULER) && cfg_.euler_topic_name && *cfg_.euler_topic_name)
      ++active_.euler_published;
#ifdef DMIMU_BENCH
    bench_.Record(time, active_, stats_.rx_crc_err, ReportPeriodUs());
#endif
  }

  void Receive(const Frame& f, Timestamp time, bool at_end)
  {
    if (GroupedRx()) return ReceiveGroup(f, time, at_end);
    std::array<float, 4> v{};
    {
      Guard guard(mutex_);
      if (f.data_type == DataType::CMD)
      {
        Reply(f, time);
        return;
      }
      const bool group = IsGroup(f);
      const bool match = Matches(f);
      if (!group && (active_.running || !match))
      {
        ++stats_.rx_dropped;
        return;
      }
      if (!group && f.ack == Ack::SUCCESS && f.data == Payload{})
      {
        // 回环与全零应答相同，继续等待真实数据。
        // An all-zero reply is indistinguishable from a request echo.
        ++stats_.rx_dropped;
        if (!echo_seen_ && zero_streak_ < 6) ++zero_streak_;
        echo_seen_ = true;
        return;
      }
      if ((!group && f.ack != Ack::SUCCESS) || !Extract(f, v) ||
          (f.rid == 3 && Quaternion(v[0], v[1], v[2], v[3]).squaredNorm() <= 1e-6f))
      {
        ++stats_.rx_bad;
        if (match && !group) Finish(Error::FAILED);
        return;
      }
      zero_streak_ = 0;
      if (group)
        Group(f, at_end);
      else
        Finish(Error::OK);
      ++stats_.rx_ok;
    }
    // A synchronous subscriber must not delay the DE deadline.
    if (tx_busy_) RetireLateTx();
    switch (static_cast<DataRid>(f.rid))
    {
      case DataRid::ACCEL:
        StoreAccel({v[0], v[1], v[2]}, time);
        break;
      case DataRid::GYRO:
#ifdef DMIMU_BENCH
        RecordGyro(time);
#endif
        StoreGyro({v[0], v[1], v[2]}, time);
        break;
      case DataRid::EULER:
        StoreEuler({v[0], v[1], v[2]}, time);
        break;
      case DataRid::QUAT:
        StoreQuat({v[0], v[1], v[2], v[3]}, time);
        break;
    }
  }

  void Feed(uint8_t byte, bool at_end)
  {
    if (used_ == 0 && byte != HEADER)
    {
      if (GroupedRx())
      {
        Guard guard(mutex_);
        ++stats_.rx_dropped;
        BadInput();
      }
      return;
    }
    rx_[used_++] = byte;
    if (used_ != FRAME_LEN) return;
    const Timestamp time = LibXR::Timebase::GetMicroseconds();
    Frame f;
    const Error rc = ParseFrame(rx_, cfg_.slave_id, f);
    if (rc == Error::OK)
    {
      used_ = 0;
      Receive(f, time, at_end);
      return;
    }
    // 保留从下一个候选帧头开始的全部字节。
    // A false header may have consumed the beginning of a valid frame.
    auto next = std::find(rx_.begin() + 1, rx_.end(), HEADER);
    used_ = rx_.end() - next;
    std::memmove(rx_.data(), rx_.data() + (FRAME_LEN - used_), used_);
    Guard guard(mutex_);
    if (GroupedRx()) BadInput();
    if (rc == Error::CHECK_ERR)
      ++stats_.rx_crc_err;
    else
      ++stats_.rx_bad;
  }
  void Drain(bool queued_before_probe = false)
  {
    if (tx_busy_) return;
    uint8_t buf[64];
    size_t remaining = uart_.read_port_->Size();
    if (GroupedRx() && remaining)
    {
      last_rx_ms_ = Now();
      fresh_rx_ = !queued_before_probe && event_size_ == remaining;
      const size_t max_frames = cfg_.active_rx_only ? 4u : 2u;
      backlogged_ = !fresh_rx_ || remaining + used_ > max_frames * FRAME_LEN;
    }
    while (remaining)
    {
      const size_t n = std::min(remaining, sizeof(buf));
      LibXR::ReadOperation op;
      if (uart_.Read({buf, n}, op) != Error::OK) break;
      remaining -= n;
      for (size_t i = 0; i < n; ++i) Feed(buf[i], i + 1 == n && remaining == 0);
    }
  }

  static uint32_t Until(uint32_t now, uint32_t start, uint32_t period)
  {
    const uint32_t elapsed = now - start;
    return elapsed >= period ? 0 : period - elapsed;
  }
  uint32_t Poll()
  {
    Guard guard(mutex_);
    const uint32_t now = Now();
    if (GroupedRx()) return PollPair(now);
    uint32_t wait = 20;
    if (active_.running)
    {
      if (stop_sent_)
      {
        wait = std::min(wait, Until(now, sent_, cfg_.active_stop_timeout_ms));
        if (!wait)
        {
          ++active_.stop_timeout;
          stop_sent_ = false;
        }
      }
      if (active_.auto_detected && !stop_sent_)
      {
        const auto left = Until(now, last_active_, offline_ms_);
        if (!left)
        {
          if (active_.stop_armed) command_status_ = Error::TIMEOUT;
          SetActive(false, false);
        }
        wait = std::min(wait, left);
      }
      return wait;
    }
    if (inflight_)
    {
      const auto left = Until(now, sent_, cfg_.timeout_ms);
      if (left) return std::min(wait, left);
      if (inflight_->retries && !pending_)
      {
        --inflight_->retries;
        ++stats_.tx_retry;
        Start(*inflight_);
        return 0;
      }
      ++stats_.tx_timeout;
      Finish(Error::TIMEOUT);
    }
    if (pending_)
    {
      const auto tx = *pending_;
      pending_.reset();
      Start(tx);
      return 0;
    }
    const uint8_t mask = cfg_.poll_mask & VALID_ALL;
    if (!stats_.auto_cycle || !mask) return wait;
    if (cfg_.enable_zero_reboot_recovery && zero_streak_ >= 6 && !IsOnline() &&
        (!reboot_tried_ || now - last_reboot_ >= 2000))
    {
      zero_streak_ = 0;
      last_reboot_ = now;
      reboot_tried_ = true;
      const auto rc = Transmit({DataType::CMD, cfg_.slave_id,
                                static_cast<uint8_t>(CmdRid::REBOOT), Op::WRITE});
      recovering_ = rc == Error::OK || tx_busy_;
      if (rc == Error::OK) ++stats_.recoveries;
      return 0;
    }
    const auto gap = Until(Now(), last_done_, cfg_.auto_cycle_gap_ms);
    if (gap) return std::min(wait, gap);
    while (!(mask & (1u << next_))) next_ = (next_ + 1) % 4;
    Start({{DataType::DATA, cfg_.slave_id, next_}, cfg_.retry});
    if (inflight_) next_ = (next_ + 1) % 4;
    return inflight_ ? 0 : 1;
  }
  static void OnReady(bool in_isr, DMimuRS485* self, Error)
  {
    self->rx_event_us_ = LibXR::Timebase::GetMicroseconds();
    self->event_size_ = self->uart_.read_port_->Size();
    self->ready_.PostFromCallback(in_isr);
  }

  uint32_t WorkerPoll()
  {
    // Either Drain() or Poll() can submit a write. Only the worker clears
    // tx_busy_ after a timeout. A late notification belongs to that write.
    const auto wait = tx_busy_ ? 0 : Poll();
    if (!tx_busy_) return wait;
    RetireLateTx();
    return 0;
  }

  void PairWorker()
  {
    auto callback = LibXR::ReadOperation::Callback::Create(OnReady, this);
    LibXR::ReadOperation probe(callback);
    uint32_t wait = 0;
    while (true)
    {
      // A timed-out semaphore wait leaves the zero-length read armed.
      // A probe on queued bytes may call OnReady inline with a stale tail.
      const bool queued = uart_.read_port_->Size() != 0;
      if (uart_.Read({nullptr, 0}, probe) != Error::OK)
      {
        LibXR::Thread::Sleep(1);
        continue;
      }
      // Consume an inline notification before evaluating any deadline.
      while (ready_.Wait(wait) != Error::OK)
      {
        // An arrival can race a wait timeout. Consume its notification and
        // drain that batch once before running the timeout checks below.
        wait = uart_.read_port_->Size() ? 1 : WorkerPoll();
      }
      Drain(queued);
      wait = WorkerPoll();
    }
  }

  static void ThreadFunc(DMimuRS485* self)
  {
    // First action after initialization, before polling or listening. Reboot
    // may not produce an ACK, so never queue retries or wait for a reply.
    if (self->CanWriteFrame())
    {
      Guard guard(self->mutex_);
      self->WriteFrame({DataType::CMD, self->cfg_.slave_id, uint8_t(CmdRid::REBOOT),
                        Op::WRITE});
    }
    if (self->tx_busy_) self->RetireLateTx();
    if (self->GroupedRx()) return self->PairWorker();
    while (true)
    {
      self->Drain();
      const auto wait = self->WorkerPoll();
      if (self->recovering_)
      {
        LibXR::Thread::Sleep(800);
        const auto cleared = self->uart_.read_port_->ClearQueuedData();
        self->used_ = 0;
        Guard guard(self->mutex_);
        if (cleared != Error::OK) ++self->stats_.rx_bad;
        self->last_done_ = Now();
        self->recovering_ = false;
      }
      else if (wait)
      {
        LibXR::ReadOperation probe(self->ready_, wait);
        self->uart_.Read({nullptr, 0}, probe);
      }
    }
  }

  LibXR::UART& uart_;
  LibXR::GPIO* de_;
  const Param cfg_;
  uint32_t wire_us_ = 0;
  uint32_t de_limit_us_ = 0;
  Timestamp de_start_us_{};
  mutable LibXR::Mutex mutex_;
  LibXR::Semaphore ready_, completed_, staged_;
  LibXR::WriteOperation::Callback staged_callback_;
  Error staged_result_ = Error::PENDING;
  bool tx_busy_ = false;
  LibXR::Thread worker_;
  Bytes rx_{};
  size_t used_ = 0;
  Stats stats_;
  ActiveStats active_;
#ifdef DMIMU_BENCH
  static constexpr uint32_t kGyroHistorySize = 64;
  volatile uint64_t gyro_history_us_[kGyroHistorySize]{};
  volatile uint32_t gyro_frame_count_ = 0;
  void RecordGyro(Timestamp time)
  {
    const uint32_t count = gyro_frame_count_;
    gyro_history_us_[count % kGyroHistorySize] = time;
    gyro_frame_count_ = count + 1;
  }

  // Read only after done == 1. One 60 s window, 1 us bins with under/overflow.
  struct Bench
  {
    Timestamp start{}, previous{};
    uint32_t groups = 0, gyro = 0, euler = 0, crc = 0, invalid = 0;
    uint32_t max_us = 0, estimated_missed = 0, done = 0;
    uint16_t bins[1003]{};

    void Record(Timestamp now, const ActiveStats& a, uint32_t errors, uint32_t period_us)
    {
      if (done || a.valid_groups < 2000) return;
      if (!start)
      {
        start = previous = now;
        groups = a.valid_groups;
        gyro = a.gyro_published;
        euler = a.euler_published;
        crc = errors;
        invalid = a.invalid_groups;
        return;
      }
      const uint32_t dt = now - previous;
      previous = now;
      const uint32_t first = period_us - 501;
      ++bins[std::clamp(dt, first, period_us + 501) - first];
      max_us = std::max(max_us, dt);
      if (dt >= period_us + period_us / 2)
        estimated_missed += (dt - period_us / 2) / period_us;
      if (now - start >= 60000000)
      {
        groups = a.valid_groups - groups;
        gyro = a.gyro_published - gyro;
        euler = a.euler_published - euler;
        crc = errors - crc;
        invalid = a.invalid_groups - invalid;
        done = 1;
      }
    }
  } bench_;
#endif
  MotionGroup group_{};
  Timestamp group_start_{}, previous_tail_{}, rx_event_us_{};
  size_t event_size_ = 0;
  uint32_t phase_ms_ = 0, last_rx_ms_ = 0, lost_ms_ = 0;
  uint8_t step_ = 0, good_ = 0, wrong_ = 0, received_mask_ = 0;
  bool discard_group_ = false;
  bool disconnected_ = false, fresh_rx_ = false, backlogged_ = false;
  bool previous_complete_ = false, stop_unconfirmed_ = false, pause_on_stop_ = false;
  std::optional<Transaction> pending_, inflight_;
  std::optional<Frame> result_;
  Error command_status_ = Error::EMPTY;
  bool echo_seen_ = false;
  bool waiting_ = false, stop_sent_ = false, recovering_ = false, reboot_tried_ = false;
  uint8_t next_ = 0, zero_streak_ = 0;
  uint32_t group_size_ = 0, last_active_ = 0, sent_ = 0, last_done_ = 0, last_reboot_ = 0;
};
