#pragma once

#include <algorithm>
#include <atomic>

#include "can.hpp"
#include "imu_common.hpp"

/// 达妙标准 CAN 驱动，注册后与总线同寿命。
/// DM-IMU classic CAN driver. Keep alive for the lifetime of the bus.
class DMimuCAN : public DMimuOutput
{
 public:
  static constexpr float ACCEL_CAN_MIN = -235.2f, ACCEL_CAN_MAX = 235.2f,
                         GYRO_CAN_MIN = -34.88f, GYRO_CAN_MAX = 34.88f,
                         PITCH_CAN_MIN = -90, PITCH_CAN_MAX = 90, ROLL_CAN_MIN = -180,
                         ROLL_CAN_MAX = 180, YAW_CAN_MIN = -180, YAW_CAN_MAX = 180,
                         QUATERNION_MIN = -1, QUATERNION_MAX = 1;

  enum class ComPort : uint8_t
  {
    COM_USB,
    COM_RS485,
    COM_CAN,
    COM_VOFA
  };
  enum class BaudRate : uint8_t
  {
    CAN_BAUD_1M,
    CAN_BAUD_500K,
    CAN_BAUD_400K,
    CAN_BAUD_250K,
    CAN_BAUD_200K,
    CAN_BAUD_100K,
    CAN_BAUD_50K,
    CAN_BAUD_25K
  };
  enum class RegId : uint8_t
  {
    REBOOT_IMU,
    ACCEL_DATA,
    GYRO_DATA,
    EULER_DATA,
    QUAT_DATA,
    SET_ZERO,
    ACCEL_CALI,
    GYRO_CALI,
    MAG_CALI,
    CHANGE_COM,
    SET_DELAY,
    CHANGE_ACTIVE,
    SET_BAUD,
    SET_CAN_ID,
    SET_MST_ID,
    DATA_OUTPUT_SELECTION,
    SAVE_PARAM = 254,
    RESTORE_SETTING = 255
  };
  enum class Access : uint8_t
  {
    CMD_READ,
    CMD_WRITE
  };

  struct Param
  {
    uint16_t can_id = 0x01;
    uint16_t mst_id = 0x11;
    bool active_mode = true;
    uint8_t poll_mask = 0x0F;
    uint32_t poll_interval_ms = 2;
    uint32_t offline_timeout_ms = 250;
    bool accel_in_g = true;
    LibXR::Quaternion<float> rotation = {1.0f, 0.0f, 0.0f, 0.0f};
    const char* accl_topic_name = "dmimu_accl";
    const char* gyro_topic_name = "dmimu_gyro";
    const char* euler_topic_name = "dmimu_euler";
    const char* quat_topic_name = "dmimu_quat";
    size_t task_stack_depth = 2048;
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;
    const char* cmd_name = "dmimu";
  };
  struct Stats
  {
    uint32_t rx_ok, rx_bad, rx_overflow, tx_err;
    bool active_mode;
  };

  explicit DMimuCAN(LibXR::CAN& can_bus) : DMimuCAN(can_bus, Param{}) {}
  DMimuCAN(LibXR::CAN& can_bus, const Param& param)
      : DMimuOutput(param),
        bus_(can_bus),
        id_(param.can_id),
        active_(param.active_mode),
        mask_(param.poll_mask & VALID_ALL),
        interval_(std::max<uint32_t>(1, param.poll_interval_ms))
  {
    REQUIRE(id_ <= 0x7ff && param.mst_id <= 0x7ff);
    bus_.Register(LibXR::CAN::Callback::Create(RxCallback, this),
                  LibXR::CAN::Type::STANDARD, LibXR::CAN::FilterMode::ID_RANGE,
                  param.mst_id, param.mst_id);
    Reboot();
    worker_.Create(this, ThreadFunc, "dmimu_can", param.task_stack_depth,
                   param.thread_priority);
  }

  /// 输入为完整八字节反馈。欧拉角解包结果为度。
  /// Decode an eight-byte feedback frame. Euler angles here are in degrees.
  static float UintToFloat(uint16_t v, float lo, float hi, unsigned bits)
  {
    if (bits == 0 || bits > 16) return lo;
    return lo + (hi - lo) * (static_cast<float>(v) / ((1u << bits) - 1));
  }
  static Vector DecodeAccel(const uint8_t* p)
  {
    return DecodeVector(p, ACCEL_CAN_MIN, ACCEL_CAN_MAX);
  }
  static Vector DecodeGyro(const uint8_t* p)
  {
    return DecodeVector(p, GYRO_CAN_MIN, GYRO_CAN_MAX);
  }
  static Euler DecodeEuler(const uint8_t* p)
  {
    return {UintToFloat(U16(p + 6), ROLL_CAN_MIN, ROLL_CAN_MAX, 16),
            UintToFloat(U16(p + 2), PITCH_CAN_MIN, PITCH_CAN_MAX, 16),
            UintToFloat(U16(p + 4), YAW_CAN_MIN, YAW_CAN_MAX, 16)};
  }
  static Quaternion DecodeQuaternion(const uint8_t* p)
  {
    // 56 位连续打包，p[2] 的 bit 2 是 w 的最低位。
    // Bits 7..2 of p[2] include the least significant bit of w.
    auto component = [](uint16_t v)
    { return UintToFloat(v, QUATERNION_MIN, QUATERNION_MAX, 14); };
    return {component((p[1] << 6) | ((p[2] & 0xFCu) >> 2)),
            component(((p[2] & 3) << 12) | (p[3] << 4) | (p[4] >> 4)),
            component(((p[4] & 15) << 10) | (p[5] << 2) | (p[6] >> 6)),
            component(((p[6] & 63) << 8) | p[7])};
  }

  /// 返回值表示总线提交结果。 Return status reflects bus submission.
  Error SendCommand(RegId reg, Access access, uint32_t value = 0)
  {
    LibXR::CAN::ClassicPack pack{
        id_,
        LibXR::CAN::Type::STANDARD,
        8,
        {0xCC, static_cast<uint8_t>(reg), static_cast<uint8_t>(access), 0xDD}};
    for (unsigned i = 0; i < 4; ++i)
      pack.data[i + 4] = static_cast<uint8_t>(value >> (8 * i));
    const Error result = bus_.AddMessage(pack);
    if (result != Error::OK) ++tx_err_;
    return result;
  }

  Error WriteReg(RegId reg, uint32_t value = 0)
  {
    return SendCommand(reg, Access::CMD_WRITE, value);
  }
  Error ReadReg(RegId reg) { return SendCommand(reg, Access::CMD_READ); }
  Error Reboot() { return WriteReg(RegId::REBOOT_IMU); }
  Error AccelCalibration() { return WriteReg(RegId::ACCEL_CALI); }
  Error GyroCalibration() { return WriteReg(RegId::GYRO_CALI); }
  Error SetZero() { return WriteReg(RegId::SET_ZERO); }
  Error ChangeComPort(ComPort port)
  {
    return WriteReg(RegId::CHANGE_COM, static_cast<uint8_t>(port));
  }
  Error SetActiveModeDelay(uint32_t delay) { return WriteReg(RegId::SET_DELAY, delay); }
  Error ChangeToActive() { return ChangeMode(true); }
  Error ChangeToRequest() { return ChangeMode(false); }
  Error SetBaud(BaudRate baud)
  {
    return WriteReg(RegId::SET_BAUD, static_cast<uint8_t>(baud));
  }
  Error SetCanId(uint8_t id) { return WriteReg(RegId::SET_CAN_ID, id); }
  Error SetMstId(uint8_t id) { return WriteReg(RegId::SET_MST_ID, id); }
  Error SaveParameters() { return WriteReg(RegId::SAVE_PARAM); }
  Error RestoreSettings() { return WriteReg(RegId::RESTORE_SETTING); }
  Error RequestAccel() { return ReadReg(RegId::ACCEL_DATA); }
  Error RequestGyro() { return ReadReg(RegId::GYRO_DATA); }
  Error RequestEuler() { return ReadReg(RegId::EULER_DATA); }
  Error RequestQuat() { return ReadReg(RegId::QUAT_DATA); }

  Stats GetStats() const { return {rx_ok_, rx_bad_, overflow_, tx_err_, active_}; }
  void OnMonitor() { Monitor("CAN", rx_bad_ + overflow_ + tx_err_); }

 private:
  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack;
    Timestamp rx_us;
  };
  static uint16_t U16(const uint8_t* p) { return p[0] | (p[1] << 8); }
  static Vector DecodeVector(const uint8_t* p, float lo, float hi)
  {
    return {UintToFloat(U16(p + 2), lo, hi, 16), UintToFloat(U16(p + 4), lo, hi, 16),
            UintToFloat(U16(p + 6), lo, hi, 16)};
  }
  Error ChangeMode(bool active)
  {
    const auto rc = WriteReg(RegId::CHANGE_ACTIVE, active);
    if (rc == Error::OK)
    {
      active_ = active;
      ready_.Post();
    }
    return rc;
  }
  static void RxCallback(bool in_isr, DMimuCAN* self, const LibXR::CAN::ClassicPack& pack)
  {
    if (pack.dlc != 8)
    {
      ++self->rx_bad_;
      return;
    }
    if (self->pool_.Put({pack, LibXR::Timebase::GetMicroseconds()}) != Error::OK)
    {
      ++self->overflow_;
      return;
    }
    self->ready_.PostFromCallback(in_isr);
  }
  void Process(const TimedPack& frame)
  {
    const auto* p = frame.pack.data;
    const auto time = frame.rx_us;
    switch (static_cast<RegId>(p[0]))
    {
      case RegId::ACCEL_DATA:
        StoreAccel(DecodeAccel(p), time);
        break;
      case RegId::GYRO_DATA:
        StoreGyro(DecodeGyro(p), time);
        break;
      case RegId::EULER_DATA:
        StoreEuler(DecodeEuler(p), time);
        break;
      case RegId::QUAT_DATA:
        if (!StoreQuat(DecodeQuaternion(p), time))
        {
          ++rx_bad_;
          return;
        }
        break;
      default:
        return;
    }
    ++rx_ok_;
  }

  static void ThreadFunc(DMimuCAN* self)
  {
    uint32_t last = Now();
    uint8_t next = 0;
    while (true)
    {
      TimedPack frame;
      // 限制单轮排空数量，持续接收时也要检查轮询截止时间。
      // Recheck the poll deadline even under continuous reception.
      for (size_t i = 0; i < self->pool_.Size(); ++i)
      {
        if (self->pool_.Get(frame) != Error::OK) break;
        self->Process(frame);
        if (i > 0) self->ready_.Wait(0);
      }
      uint32_t wait = UINT32_MAX;
      if (!self->active_ && self->mask_)
      {
        const uint32_t elapsed = Now() - last;
        if (elapsed >= self->interval_)
        {
          while (!(self->mask_ & (1u << next))) next = (next + 1) % 4;
          self->ReadReg(static_cast<RegId>(next + 1));
          next = (next + 1) % 4;
          last = Now();
          wait = self->interval_;
        }
        else
          wait = self->interval_ - elapsed;
      }
      self->ready_.Wait(wait);
    }
  }
  LibXR::CAN& bus_;
  const uint16_t id_;
  std::atomic<bool> active_;
  const uint8_t mask_;
  const uint32_t interval_;
  std::atomic<uint32_t> rx_ok_{0}, rx_bad_{0}, overflow_{0}, tx_err_{0};
  LibXR::SlotPool<TimedPack> pool_{16};
  LibXR::Semaphore ready_;
  LibXR::Thread worker_;
};
