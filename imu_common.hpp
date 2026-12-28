#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "libxr.hpp"

/// 两种传输共用的坐标变换与发布器。每个实例仅有一个写线程。
/// Shared transforms and publishers with one writer per instance.
class DMimuOutput
{
 public:
  using Vector = Eigen::Matrix<float, 3, 1>;
  using Euler = LibXR::EulerAngle<float>;
  using Quaternion = LibXR::Quaternion<float>;
  using Timestamp = LibXR::MicrosecondTimestamp;
  using Error = LibXR::ErrorCode;
  static constexpr float DEG_TO_RAD = 0.017453292519943295f;
  static constexpr uint8_t VALID_ACCEL = 1, VALID_GYRO = 2, VALID_EULER = 4,
                           VALID_QUAT = 8, VALID_ALL = 15;

  /// 有效位表示曾收到该数据，各分量可独立判断新鲜度。
  /// Valid bits indicate samples received. Check individual timestamps for age.
  struct Snapshot
  {
    Vector accl = Vector::Zero();
    Vector gyro = Vector::Zero();
    Euler euler{};
    Quaternion quat{};
    float temperature = 0;
    Timestamp accl_us{}, gyro_us{}, euler_us{}, quat_us{}, temperature_us{};
    uint8_t valid_mask = 0;
    bool online = false;
  };

  Snapshot GetSnapshot() const
  {
    LibXR::Mutex::LockGuard guard(snapshot_mutex_);
    Snapshot result = snapshot_;
    result.online = OnlineLocked();
    return result;
  }

  bool IsOnline() const
  {
    LibXR::Mutex::LockGuard guard(snapshot_mutex_);
    return OnlineLocked();
  }

  DMimuOutput(const DMimuOutput&) = delete;
  DMimuOutput& operator=(const DMimuOutput&) = delete;

 protected:
  template <typename Param>
  explicit DMimuOutput(const Param& param, uint32_t min_offline_ms = 0)
      : offline_ms_(std::max(param.offline_timeout_ms, min_offline_ms)),
        name_(param.cmd_name && *param.cmd_name ? param.cmd_name : "dmimu"),
        accel_in_g_(param.accel_in_g),
        rotation_(param.rotation)
  {
    const float norm = rotation_.norm();
    REQUIRE(param.offline_timeout_ms && std::isfinite(norm) && norm > 1e-6f);
    rotation_.normalize();
    if (rotation_.vec().isZero(0))
    {
      rotation_.setIdentity();
    }
    Create<Vector>(accl_, param.accl_topic_name);
    Create<Vector>(gyro_, param.gyro_topic_name);
    Create<Euler>(euler_, param.euler_topic_name);
    Create<Quaternion>(quat_, param.quat_topic_name);
  }

  static uint32_t Now() { return LibXR::Timebase::GetMilliseconds(); }

  Vector TransformAccel(const Vector& raw) const
  {
    Vector value = rotation_ * raw;
    if (accel_in_g_) value /= 9.80665f;
    return value;
  }

  void StoreAccel(const Vector& raw, Timestamp time)
  {
    Store(TransformAccel(raw), time, VALID_ACCEL, snapshot_.accl, snapshot_.accl_us, accl_);
  }

  void StoreGyro(const Vector& raw, Timestamp time)
  {
    Store<Vector>(rotation_ * raw, time, VALID_GYRO, snapshot_.gyro, snapshot_.gyro_us,
                  gyro_);
  }

  Euler TransformEuler(const Euler& degrees) const
  {
    Euler value(degrees.Roll() * DEG_TO_RAD, degrees.Pitch() * DEG_TO_RAD,
                degrees.Yaw() * DEG_TO_RAD);
    if (!rotation_.vec().isZero(0))
    {
      const Quaternion q = (value.ToQuaternionZYX() * rotation_.conjugate()).normalized();
      value = q.ToEulerAngleZYX();
      // 在俯仰奇点处避免 asin 因浮点舍入越界。
      // Resolve the pitch singularity even if rounding put asin outside its domain.
      if (!std::isfinite(value.Pitch()) || std::abs(value.Pitch()) >= 1.5707963f)
      {
        value = Euler(0, std::copysign(1.5707963f, q.w() * q.y() - q.x() * q.z()),
                      2 * std::atan2(q.z(), q.w()));
      }
    }
    return value;
  }

  void StoreEuler(const Euler& degrees, Timestamp time)
  {
    Store(TransformEuler(degrees), time, VALID_EULER, snapshot_.euler, snapshot_.euler_us,
          euler_);
  }

  struct MotionGroup
  {
    Vector accel, gyro;
    Euler euler;
    Quaternion quat;
  };

  // The worker owns the group. Only transform fields received this cycle,
  // and commit all of them before any synchronous subscriber runs.
  void StoreGroup(MotionGroup& group, uint8_t mask, Timestamp time)
  {
    if (mask & VALID_ACCEL) group.accel = TransformAccel(group.accel);
    if (mask & VALID_GYRO) group.gyro = rotation_ * group.gyro;
    if (mask & VALID_EULER) group.euler = TransformEuler(group.euler);
    if (mask & VALID_QUAT) group.quat = TransformQuat(group.quat);
    {
      LibXR::Mutex::LockGuard guard(snapshot_mutex_);
      auto update = [&](uint8_t bit, const auto& value, auto& dest, Timestamp& stamp)
      {
        if (!(mask & bit)) return;
        dest = value;
        stamp = time;
      };
      update(VALID_ACCEL, group.accel, snapshot_.accl, snapshot_.accl_us);
      update(VALID_GYRO, group.gyro, snapshot_.gyro, snapshot_.gyro_us);
      update(VALID_EULER, group.euler, snapshot_.euler, snapshot_.euler_us);
      update(VALID_QUAT, group.quat, snapshot_.quat, snapshot_.quat_us);
      last_us_ = time;
      snapshot_.valid_mask |= mask;
    }
    if ((mask & VALID_GYRO) && gyro_) gyro_->Publish(group.gyro, time);
    if ((mask & VALID_EULER) && euler_) euler_->Publish(group.euler, time);
    if ((mask & VALID_ACCEL) && accl_) accl_->Publish(group.accel, time);
    if ((mask & VALID_QUAT) && quat_) quat_->Publish(group.quat, time);
  }

  Quaternion TransformQuat(Quaternion value) const
  {
    value = value * rotation_.conjugate();
    value.normalize();
    return value;
  }

  bool StoreQuat(Quaternion value, Timestamp time)
  {
    if (!(value.squaredNorm() > 1e-6f)) return false;
    Store(TransformQuat(value), time, VALID_QUAT, snapshot_.quat, snapshot_.quat_us, quat_);
    return true;
  }

  void StoreTemperature(float value, Timestamp time)
  {
    LibXR::Mutex::LockGuard guard(snapshot_mutex_);
    snapshot_.temperature = value;
    snapshot_.temperature_us = time;
  }

  void Monitor(const char* link, uint32_t errors)
  {
    const Snapshot s = GetSnapshot();
    if (!s.online && !offline_reported_)
    {
      XR_LOG_WARN("%s %s offline", name_, link);
    }
    offline_reported_ = !s.online;
    if (!s.accl.allFinite() || !s.gyro.allFinite() || !s.quat.coeffs().allFinite() ||
        !std::isfinite(s.euler.Roll()) || !std::isfinite(s.euler.Pitch()) ||
        !std::isfinite(s.euler.Yaw()) || !std::isfinite(s.temperature))
    {
      XR_LOG_WARN("%s %s invalid sample", name_, link);
    }
    if (errors != last_errors_)
    {
      XR_LOG_WARN("%s %s errors=%u", name_, link, static_cast<unsigned>(errors));
      last_errors_ = errors;
    }
  }

  const uint32_t offline_ms_;

 private:
  using Topic = std::optional<LibXR::Topic>;
  template <typename T>
  static void Create(Topic& topic, const char* name)
  {
    if (name && *name) topic.emplace(LibXR::Topic::CreateTopic<T>(name));
  }

  bool OnlineLocked() const
  {
    return snapshot_.valid_mask && (LibXR::Timebase::GetMicroseconds() - last_us_) <
                                       static_cast<uint64_t>(offline_ms_) * 1000;
  }

  template <typename T>
  void Store(T value, Timestamp time, uint8_t bit, T& dest, Timestamp& stamp,
             Topic& topic)
  {
    {
      LibXR::Mutex::LockGuard guard(snapshot_mutex_);
      dest = value;
      last_us_ = stamp = time;
      snapshot_.valid_mask |= bit;
    }
    // 订阅回调可以读取快照。 Subscribers may read the snapshot synchronously.
    if (topic) topic->Publish(value, time);
  }

  const char* const name_;
  const bool accel_in_g_;
  Quaternion rotation_;
  Topic accl_, gyro_, euler_, quat_;
  mutable LibXR::Mutex snapshot_mutex_;
  Snapshot snapshot_;
  Timestamp last_us_{};
  bool offline_reported_ = false;
  uint32_t last_errors_ = 0;
};
