#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 达妙 DM-IMU 六轴惯性传感器驱动（CAN / RS485） / Damiao DM-IMU six-axis driver over CAN or RS485
depends: []
=== END MANIFEST === */
// clang-format on

#include <cstdlib>
#include <variant>

#include "imu_can.hpp"
#include "imu_rs485.hpp"

class DMimu
{
 public:
  using CanParam = DMimuCAN::Param;
  using RS485Param = DMimuRS485::Param;
  using Snapshot = DMimuOutput::Snapshot;
  enum class Transport : uint8_t
  {
    CAN,
    RS485
  };

  /// 每个实例原地构造一个后端，空 RamFS 跳过注册。
  /// Construct one backend in place. A null RamFS skips command registration.
  DMimu(LibXR::CAN& can_bus, LibXR::RamFS* ramfs,
        const CanParam& param = {.can_id = 0x01,
                                 .mst_id = 0x11,
                                 .active_mode = true,
                                 .poll_mask = 0x0F,
                                 .poll_interval_ms = 2,
                                 .offline_timeout_ms = 250,
                                 .accel_in_g = true,
                                 .rotation = {1.0f, 0.0f, 0.0f, 0.0f},
                                 .accl_topic_name = "dmimu_accl",
                                 .gyro_topic_name = "dmimu_gyro",
                                 .euler_topic_name = "dmimu_euler",
                                 .quat_topic_name = "dmimu_quat",
                                 .task_stack_depth = 2048,
                                 .thread_priority = LibXR::Thread::Priority::HIGH,
                                 .cmd_name = "dmimu"})
      : backend_(std::in_place_type<DMimuCAN>, can_bus, param)
  {
    Register(ramfs, param.cmd_name);
  }

  DMimu(LibXR::UART& uart, LibXR::RamFS* ramfs, LibXR::GPIO* de_pin = nullptr,
        const RS485Param& param = {.slave_id = 1,
                                   .retry = 2,
                                   .timeout_ms = 15,
                                   .auto_cycle_gap_ms = 2,
                                   .active_stop_timeout_ms = 100,
                                   .offline_timeout_ms = 250,
                                   .baudrate = 0,
                                   .de_baudrate = 921600,
                                   .enable_auto_cycle = true,
                                   .enable_zero_reboot_recovery = true,
                                   .accel_in_g = true,
                                   .rotation = {1.0f, 0.0f, 0.0f, 0.0f},
                                   .accl_topic_name = "dmimu_accl",
                                   .gyro_topic_name = "dmimu_gyro",
                                   .euler_topic_name = "dmimu_euler",
                                   .quat_topic_name = "dmimu_quat",
                                   .task_stack_depth = 2560,
                                   .thread_priority = LibXR::Thread::Priority::HIGH,
                                   .cmd_name = "dmimu",
                                   .poll_mask = 0x0F,
                                   .enable_active_pair = false,
                                   .active_rx_only = false})
      : backend_(std::in_place_type<DMimuRS485>, uart, param, de_pin)
  {
    Register(ramfs, param.cmd_name);
  }

  Transport GetTransport() const
  {
    return std::holds_alternative<DMimuCAN>(backend_) ? Transport::CAN : Transport::RS485;
  }
  DMimuCAN* GetCan() { return std::get_if<DMimuCAN>(&backend_); }
  DMimuRS485* GetRS485() { return std::get_if<DMimuRS485>(&backend_); }
  Snapshot GetSnapshot() const
  {
    return std::visit([](const auto& device) { return device.GetSnapshot(); }, backend_);
  }
  bool IsOnline() const
  {
    return std::visit([](const auto& device) { return device.IsOnline(); }, backend_);
  }
  void OnMonitor()
  {
    std::visit([](auto& device) { device.OnMonitor(); }, backend_);
  }

 private:
  using Console = LibXR::STDIO;
  using Error = LibXR::ErrorCode;
  using Command = DMimuRS485::CmdRid;

  void Register(LibXR::RamFS* fs, const char* name)
  {
    if (!fs || !name || !*name) return;
    if (fs->FindFile(name))
    {
      XR_LOG_WARN("DMimu command already registered: %s", name);
      return;
    }
    command_.emplace(LibXR::RamFS::CreateFile(name, CommandFunc, this));
    fs->Add(*command_);
  }

  void Status()
  {
    const auto s = GetSnapshot();
    Console::Printf<"online=%d valid=0x%02X ">(int(s.online), unsigned(s.valid_mask));
    if (auto* can = GetCan())
    {
      const auto stats = can->GetStats();
      Console::Printf<"CAN %s rx_ok=%u bad=%u overflow=%u tx_err=%u\r\n">(
          stats.active_mode ? "active" : "poll", unsigned(stats.rx_ok),
          unsigned(stats.rx_bad), unsigned(stats.rx_overflow), unsigned(stats.tx_err));
    }
    else
    {
      const auto stats = GetRS485()->GetStats();
      const auto active = GetRS485()->GetActiveStats();
      Console::Printf<
          "RS485 %s rx_ok=%u bad=%u crc_err=%u timeout=%u retry=%u tx_err=%u "
          "active_groups=%u recoveries=%u\r\n">(
          active.running ? "active" : (stats.auto_cycle ? "poll" : "idle"),
          unsigned(stats.rx_ok), unsigned(stats.rx_bad), unsigned(stats.rx_crc_err),
          unsigned(stats.tx_timeout), unsigned(stats.tx_retry), unsigned(stats.tx_err),
          unsigned(active.groups), unsigned(stats.recoveries));
      if (stats.de_timeout || stats.de_fault)
      {
        Console::Printf<"de_timeout=%u de_forced_release=%u de_fault=%d\r\n">(
            unsigned(stats.de_timeout), unsigned(stats.de_forced_release),
            int(stats.de_fault));
      }
      if (active.state != DMimuRS485::State::DISABLED)
      {
        Console::Printf<
            "state=%u fault=%u valid=%u invalid=%u expired=%u offline=%u "
            "gyro=%u euler=%u stop_ack=%u config_attempts=%u first_stream_ms=%u "
            "last_mask=0x%02X\r\n">(
            unsigned(active.state), unsigned(active.fault), unsigned(active.valid_groups),
            unsigned(active.invalid_groups), unsigned(active.pair_timeouts),
            unsigned(active.stream_timeouts), unsigned(active.gyro_published),
            unsigned(active.euler_published), unsigned(active.stop_ack),
            unsigned(active.config_attempts), unsigned(active.first_stream_ms),
            unsigned(active.last_valid_mask));
      }
    }
  }

  void Show(int duration, int interval)
  {
    do
    {
      const Snapshot s = GetSnapshot();
      Console::Printf<"online=%d accl=%.4f %.4f %.4f gyro=%.4f %.4f %.4f ">(
          int(s.online), s.accl.x(), s.accl.y(), s.accl.z(), s.gyro.x(), s.gyro.y(),
          s.gyro.z());
      constexpr float RAD_TO_DEG = 1.0f / DMimuOutput::DEG_TO_RAD;
      Console::Printf<"rpy(deg)=%.2f %.2f %.2f quat=%.5f %.5f %.5f %.5f\r\n">(
          s.euler.Roll() * RAD_TO_DEG, s.euler.Pitch() * RAD_TO_DEG,
          s.euler.Yaw() * RAD_TO_DEG, s.quat.w(), s.quat.x(), s.quat.y(), s.quat.z());
      if (duration <= interval) break;
      LibXR::Thread::Sleep(interval);
      duration -= interval;
    } while (duration > 0);
  }

  Error Control(Command action)
  {
    if (auto* rs = GetRS485()) return rs->RunCommand(action);
    auto* can = GetCan();
    switch (action)
    {
      case Command::REBOOT:
        return can->Reboot();
      case Command::SAVE:
        return can->SaveParameters();
      case Command::YAW_ZERO:
        return can->SetZero();
      case Command::GYRO_CAL:
        return can->GyroCalibration();
      case Command::ACCEL_CAL:
        return can->AccelCalibration();
      default:
        return Error::ARG_ERR;
    }
  }
  static int CommandFunc(DMimu* self, int argc, char** argv)
  {
    if (argc >= 2 && argc <= 4 && std::strcmp(argv[1], "show") == 0)
    {
      const int ms = argc >= 3 ? std::atoi(argv[2]) : 0;
      const int interval = argc == 4 ? std::atoi(argv[3]) : 100;
      self->Show(ms, std::clamp(interval, 2, 10000));
      return 0;
    }
    if (argc == 2)
    {
      if (std::strcmp(argv[1], "status") == 0)
      {
        self->Status();
        return 0;
      }
      if (auto* rs = self->GetRS485();
          rs && std::strcmp(argv[1], "stop") == 0 &&
          rs->GetActiveStats().state != DMimuRS485::State::DISABLED)
      {
        const auto rc = rs->ActiveRequestStop();
        Console::Printf<"stop request=%d; check status for state=6 (paused)\r\n">(
            int(rc));
        return int(rc);
      }
      constexpr struct
      {
        const char* name;
        Command action;
      } COMMANDS[] = {{"reboot", Command::REBOOT},
                      {"save", Command::SAVE},
                      {"yaw_zero", Command::YAW_ZERO},
                      {"cali_gyro", Command::GYRO_CAL},
                      {"cali_accel", Command::ACCEL_CAL}};
      for (const auto& cmd : COMMANDS)
      {
        if (std::strcmp(argv[1], cmd.name) != 0) continue;
        const Error result = self->Control(cmd.action);
        Console::Printf<"%s result=%d\r\n">(self->GetCan() ? "CAN submit" : "RS485 ACK",
                                            int(result));
        return static_cast<int>(result);
      }
    }
    Console::Printf<
        "show [time_ms] [interval_ms] | status | reboot | yaw_zero | cali_gyro | "
        "cali_accel | save\r\n">();
    return argc == 1 ? 0 : -1;
  }

  std::variant<DMimuCAN, DMimuRS485> backend_;
  std::optional<LibXR::RamFS::File> command_;
};
