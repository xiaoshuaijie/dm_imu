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
  };
  struct Stats
  {
    uint32_t rx_ok = 0, rx_bad = 0, rx_crc_err = 0, rx_dropped = 0;
    uint32_t tx_timeout = 0, tx_retry = 0, tx_err = 0, recoveries = 0;
    bool auto_cycle = false;
  };
  struct ActiveStats
  {
    uint32_t frames = 0, groups = 0, last_group_frames = 0, last_group_ms = 0;
    uint32_t stop_sent = 0, stop_ack = 0, stop_timeout = 0;
    bool running = false, stop_armed = false, auto_detected = false;
  };

  explicit DMimuRS485(LibXR::UART& uart, LibXR::GPIO* de_pin = nullptr)
      : DMimuRS485(uart, Param{}, de_pin)
  {
  }

  /// baudrate 为 0 时保留 BSP 配置。de_pin 非空时由线程控制高有效 DE。
  /// Zero baudrate preserves BSP setup. An optional active-high DE is driven in task
  /// context.
  DMimuRS485(LibXR::UART& uart, const Param& param, LibXR::GPIO* de_pin = nullptr)
      : DMimuOutput(param), uart_(uart), de_(de_pin), cfg_(param)
  {
    REQUIRE(uart_.read_port_ && uart_.read_port_->Readable());
    REQUIRE(uart_.write_port_ && uart_.write_port_->Writable());
    REQUIRE(uart_.write_port_->Capacity() >= FRAME_LEN);
    REQUIRE(cfg_.timeout_ms && cfg_.active_stop_timeout_ms);
    if (de_)
    {
      de_->Write(false);
      const uint32_t baud = cfg_.baudrate ? cfg_.baudrate : cfg_.de_baudrate;
      REQUIRE(baud != 0);
      wire_us_ = (FRAME_LEN * 10ULL * 1000000 + baud - 1) / baud;
    }
    if (cfg_.baudrate)
    {
      const Error result =
          uart_.SetConfig({cfg_.baudrate, LibXR::UART::Parity::NO_PARITY, 8, 1});
      REQUIRE(result == Error::OK);
    }
    stats_.auto_cycle = cfg_.enable_auto_cycle;
    last_done_ = Now();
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
    stats_.auto_cycle = enable;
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
    if (pending_ || inflight_ || waiting_ || recovering_) return Error::BUSY;
    if (active_.stop_armed) command_status_ = Error::STATE_ERR;
    SetActive(enable, false);
    if (enable) stats_.auto_cycle = false;
    return Error::OK;
  }
  Error ActiveRequestStop()
  {
    Guard guard(mutex_);
    if (!active_.running) return Error::STATE_ERR;
    if (active_.stop_armed || waiting_) return Error::BUSY;
    result_.reset();
    command_status_ = Error::PENDING;
    active_.stop_armed = true;
    return Error::OK;
  }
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
    if (active_.running || recovering_ || waiting_ || pending_ ||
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

  // 下面的状态迁移只由接收线程在持锁时执行，发布 Topic 时已解锁。
  // Only the worker advances transactions under the lock. Publish outside it.
  Error Transmit(const Frame& frame)
  {
    const Bytes bytes = BuildFrame(frame);
    LibXR::WriteOperation op =
        de_ ? LibXR::WriteOperation(staged_, cfg_.timeout_ms) : LibXR::WriteOperation();
    if (de_) de_->Write(true);
    const Error rc = uart_.Write({bytes.data(), bytes.size()}, op);
    if (de_)
    {
      // 阻塞写只等到驱动接收数据，随后按独占串口 8N1 线速保持 DE。
      // A staged write can precede the last stop bit. Hold DE for one 8N1 frame.
      if (rc == Error::OK) LibXR::Timebase::DelayMicroseconds(wire_us_);
      de_->Write(false);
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
  void Start(Transaction tx)
  {
    inflight_ = tx;
    echo_seen_ = false;
    const Error rc = Transmit(tx.frame);
    if (rc != Error::OK)
      Finish(rc);
    else
      sent_ = Now();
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
      if (Transmit(stop) == Error::OK)
      {
        stop_sent_ = true;
        sent_ = Now();
        ++active_.stop_sent;
      }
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

  void Receive(const Frame& f, Timestamp time, bool at_end)
  {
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
    switch (static_cast<DataRid>(f.rid))
    {
      case DataRid::ACCEL:
        StoreAccel({v[0], v[1], v[2]}, time);
        break;
      case DataRid::GYRO:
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
    if (used_ == 0 && byte != HEADER) return;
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
    if (rc == Error::CHECK_ERR)
      ++stats_.rx_crc_err;
    else
      ++stats_.rx_bad;
  }
  void Drain()
  {
    uint8_t buf[64];
    size_t remaining = uart_.read_port_->Size();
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
      if (active_.auto_detected)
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
      Start(*pending_);
      pending_.reset();
      return 0;
    }
    if (!stats_.auto_cycle) return wait;
    if (cfg_.enable_zero_reboot_recovery && zero_streak_ >= 6 && !IsOnline() &&
        (!reboot_tried_ || now - last_reboot_ >= 2000))
    {
      zero_streak_ = 0;
      last_reboot_ = now;
      reboot_tried_ = true;
      if (Transmit({DataType::CMD, cfg_.slave_id, static_cast<uint8_t>(CmdRid::REBOOT),
                    Op::WRITE}) == Error::OK)
      {
        recovering_ = true;
        ++stats_.recoveries;
      }
      return 0;
    }
    const auto gap = Until(Now(), last_done_, cfg_.auto_cycle_gap_ms);
    if (gap) return std::min(wait, gap);
    Start({{DataType::DATA, cfg_.slave_id, next_}, cfg_.retry});
    if (inflight_) next_ = (next_ + 1) % 4;
    return inflight_ ? 0 : 1;
  }
  static void ThreadFunc(DMimuRS485* self)
  {
    while (true)
    {
      self->Drain();
      const auto wait = self->Poll();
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
  mutable LibXR::Mutex mutex_;
  LibXR::Semaphore ready_, completed_, staged_;
  LibXR::Thread worker_;
  Bytes rx_{};
  size_t used_ = 0;
  Stats stats_;
  ActiveStats active_;
  std::optional<Transaction> pending_, inflight_;
  std::optional<Frame> result_;
  Error command_status_ = Error::EMPTY;
  bool echo_seen_ = false;
  bool waiting_ = false, stop_sent_ = false, recovering_ = false, reboot_tried_ = false;
  uint8_t next_ = 0, zero_streak_ = 0;
  uint32_t group_size_ = 0, last_active_ = 0, sent_ = 0, last_done_ = 0, last_reboot_ = 0;
};
