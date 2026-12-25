# DMimu

## 1. 模块作用 / Purpose

`DMimu.hpp` 是 XRobot 入口。每个静态实例通过 `std::variant` 原地构造一个后端，启动独立接收线程，发布运动数据。直接使用 `imu_can.hpp` 的 `DMimuCAN` 或 `imu_rs485.hpp` 的 `DMimuRS485` 也可完成采集。两者都需要同目录的 `imu_common.hpp`。

Each static instance runs one CAN or RS485 worker. Both drivers can also be included separately. Keep the driver, hardware objects and name strings alive for the lifetime of the application.

| RamFS 命令 / Command | 用途 / Action |
| --- | --- |
| `dmimu` | 显示帮助 / Show usage |
| `dmimu status` | 链路、在线状态、有效位、错误计数 / Link, liveness, valid bits and counters |
| `dmimu show [time_ms] [interval_ms]` | 默认单次，例 `dmimu show 3000 100` / Print once by default or periodically, with angles in degrees |
| `dmimu reboot` / `dmimu yaw_zero` | 重启 / Reboot, 航向归零 / Zero yaw |
| `dmimu cali_gyro` / `dmimu cali_accel` | 启动陀螺仪或加速度计标定 / Start gyro or accelerometer calibration |
| `dmimu save` | 保存设备参数 / Persist device settings |

CAN 控制返回总线提交状态。RS485 终端命令在当前事务结束后优先发送，等待匹配的 ACK 或超时，随后继续轮询。主动上报期间普通命令返回 `BUSY`，需先通过 `ActiveRequestStop()` 关闭上报。

CAN reports submission status. RS485 terminal commands wait for a matching ACK or timeout before polling resumes. Stop active reporting before issuing regular commands. A result of zero indicates success at the corresponding stage.

## 2. 协议与时间戳约定 / Protocol and Timestamp Convention

### CAN

标准 8 字节命令为 `CC RID access DD value[4]`，数值为小端，读写分别为 0 和 1。反馈的第 0 字节为 RID。加速度、角速度、欧拉角从第 2 字节起为三个小端 uint16，欧拉角线上顺序为 pitch、yaw、roll。四元数从第 1 字节起连续打包四个 14 位分量，高位在前。

Classic CAN uses standard IDs and eight-byte frames. Feedback RIDs 1–4 carry acceleration (±235.2 m/s²), gyro (±34.88 rad/s), Euler angles (pitch ±90°, yaw and roll ±180°), and four 14-bit quaternion components (±1, wxyz). The RX callback timestamps each frame before the 16-slot handoff. Overflow drops the new frame. Changing device IDs requires updating host IDs and the receiver filter on the next initialization.

### RS485 · DM-IMU-L1 v2.1.0.0+

| 偏移 / Offset | 内容 / Field |
| --- | --- |
| 0, 23 | 帧头、帧尾 / Header `A5`, tail `5A` |
| 1–4 | 类型、从机地址、RID、操作 / Type (CMD `0C`, DATA `0D`), slave, RID, operation (read 0, write 1) |
| 5–20 | 16 字节小端数据 / 16-byte little-endian payload, three or four IEEE-754 floats for motion |
| 21 | 应答或分组 / ACK 0 success, 1–6 error, `80` group, `81` last in group |
| 22 | CRC-8/SAE-J1850 [1..21], poly `1D`, init / xorout `FF`, no reflection |

- 被动模式依次读取 RID 0–3，分别为加速度、角速度、欧拉角（roll、pitch、yaw，度）、四元数（wxyz）。与请求完全相同的全零应答按回环丢弃。离线且连续六次回环时可自动重启，冷却 2 秒，重启后静默 800 ms 并清空接收缓存。
- Passive polling cycles through acceleration, gyro, Euler angles and quaternion. An exact echo cannot be distinguished from an all-zero reply. Recovery requires six such requests while offline with polling enabled. It waits 800 ms after reboot and limits restarts to one per two seconds.
- 单机主动上报会暂停轮询。自动侦测到的主动模式在数据超时后回退。`SetActiveRx(true)` 显式锁定主动接收并关闭轮询。`ActiveRequestStop()` 只在最新 `0x81` 组尾尝试发送，等待 ACK 超时后重新武装。显式模式停止后用 `EnableAutoCycle(true)` 恢复轮询。
- Active reports suspend polling. Auto-detected mode falls back after silence. Explicit active RX stays enabled until stopped. Stop requests use the latest group boundary and rearm on timeout. Re-enable polling after leaving explicit active RX.
- 配置命令和扩展寄存器 `0x20–0x3B` 通过同一命令槽提交。按需依次调用 `EnterSetting()`、`ReadReg32()` / `WriteReg32()`、`ExitSetting()`，每次等待应答。温度来自主动读取 `ExtReg::TEMPERATURE` 的成功应答。
- Asynchronous commands share one pending slot. Check `GetCmdStatus()` for completion, then consume the matching frame with `GetCmdResult(frame)`. Check `frame.ack` before decoding with `ResultU32` or `ResultF32`. Read register `0x31` to update temperature.

CAN 使用接收回调时刻，RS485 使用工作线程收齐 24 字节时刻。快照与对应 Topic 沿用同一微秒时间戳。有效位 0–3 表示各项曾收到过数据，在线状态按最后一条有效运动数据计算。

CAN timestamps come from the callback. RS485 timestamps mark frame assembly in the worker. Snapshot fields and Topics share the same microsecond timestamps. Valid bits persist across outages. Check `accl_us`, `gyro_us`, `euler_us` and `quat_us` for individual freshness.

## 3. 构造接口 / Constructor

```cpp
DMimu(LibXR::CAN& can_bus, LibXR::RamFS* ramfs, const CanParam& param = {});
DMimu(LibXR::UART& uart, LibXR::RamFS* ramfs, LibXR::GPIO* de_pin = nullptr,
      const RS485Param& param = {});
```

`CanParam` 和 `RS485Param` 分别是两个后端 `Param` 的别名。下列独立后端示例与主入口二选一。 / The parameter aliases reuse the backend definitions. Use these standalone examples as alternatives to the wrapper.

```cpp
static DMimuCAN imu_can(can2);
static DMimuRS485 imu_uart(usart2, {.accl_topic_name = "aux_a",
                                   .gyro_topic_name = "aux_g",
                                   .euler_topic_name = "aux_e",
                                   .quat_topic_name = "aux_q"}, nullptr);
```

| 参数 / Argument | 默认 / Default | 含义 / Meaning |
| --- | --- | --- |
| `can_bus` / `uart` | 必选其一 / Choose one | 标准 CAN 或独占的双向 UART / Classic CAN or a dedicated duplex UART |
| `ramfs` | 显式传入 / Explicit | `nullptr` 跳过命令注册 / Pass null to skip command registration |
| `de_pin` | `nullptr` | 硬件控制或高有效 GPIO / Hardware direction or active-high GPIO |
| `cmd_name` | `dmimu` | 主入口命令名，空值禁用 / Unique wrapper command name, empty disables it |
| `offline_timeout_ms` | 250 | 离线阈值，正值 / Positive sample timeout |
| `accel_in_g` | true | 为 false 时保留 m/s² / False preserves m/s² |
| `rotation` | `{1,0,0,0}` | 传感器系到机体系，wxyz / Sensor-to-body quaternion |
| `task_stack_depth` / `thread_priority` | 2048 CAN, 2560 RS485 / HIGH | 线程栈字节数及优先级 / Stack bytes and priority |
| `can_id` / `mst_id` | 0x01 / 0x11 | 下行、上行标准 ID / Request and feedback IDs |
| `active_mode` | true | CAN 监听设备上报，false 开启请求 / Listen for reports or poll when false |
| `poll_mask` / `poll_interval_ms` | 0x0F / 2 | CAN 轮询位图及帧间隔 / Valid bits to poll and request spacing |
| `slave_id` | 1 | RS485 从机地址 / Slave address |
| `retry` / `timeout_ms` | 2 / 15 | 可重试读事务的重试次数、每次超时 / Read retries and per-attempt timeout |
| `enable_auto_cycle` / `auto_cycle_gap_ms` | true / 2 | 自动轮询及完成后的间隔 / Auto-poll and inter-transaction gap |
| `active_stop_timeout_ms` | 100 | 等停止 ACK 的时限 / Stop ACK deadline |
| `enable_zero_reboot_recovery` | true | 全零应答恢复 / Reboot on repeated zero replies |
| `baudrate` | 0 | 保留 BSP 配置，正值配置 8N1 / Preserve BSP settings or explicitly set 8N1 |
| `de_baudrate` | 921600 | 仅在软件 DE 且 baudrate 为 0 时估时 / Timing only for software DE with inherited settings |

## 4. Topic

| 参数 / Parameter | 默认名 / Name | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- | --- |
| `accl_topic_name` | `dmimu_accl` | 发布 / Publish | `Eigen::Matrix<float,3,1>` | 加速度 / Acceleration, g or m/s² |
| `gyro_topic_name` | `dmimu_gyro` | 发布 / Publish | `Eigen::Matrix<float,3,1>` | 角速度 / Gyro, rad/s |
| `euler_topic_name` | `dmimu_euler` | 发布 / Publish | `LibXR::EulerAngle<float>` | 欧拉角 / Roll, pitch, yaw in rad |
| `quat_topic_name` | `dmimu_quat` | 发布 / Publish | `LibXR::Quaternion<float>` | 单位四元数 / Unit quaternion, wxyz |

名称为空字符串或 `nullptr` 时仅更新快照。多实例须区分 Topic 名称，订阅者应排在发布者之后。向量按 `q_BS` 旋转，姿态按 `q_WB = q_WS * conjugate(q_BS)` 变换，欧拉角使用 ZYX。

An empty or null name disables that publisher. Use distinct names and construct subscribers later. Vectors rotate from sensor to body. Attitude uses the inverse mounting rotation on the right, with ZYX Euler angles.

## 5. 配置示例 / Configuration Example

在 BSP 根目录执行以下命令。已配置 jie-modules 源时跳过第一行。 / Run these commands in the BSP root. Skip the first line if the index is already configured.

```sh
xrobot source add-source https://xiaoshuaijie.github.io/jie-modules/index.yaml
xrobot module add xiaoshuaijie/DMimu@same-or-dev
xrobot setup
```

索引将仓库 [dm_imu](https://github.com/xiaoshuaijie/dm_imu) 映射为 `xiaoshuaijie/DMimu`。在 `User/xrobot.yaml` 中按需选用以下实例，再运行 `xrobot gen`。 / The index maps the dm_imu repository to `xiaoshuaijie/DMimu`. Add either or both instances to `User/xrobot.yaml`, then run `xrobot gen`.

```yaml
modules:
  - module: xiaoshuaijie/DMimu
    id: imu_can
    args:
      - can_bus: can2
      - ramfs: '&ramfs'
      - param:
          can_id: 0x01
          mst_id: 0x11
          active_mode: true
          poll_mask: 0x0F
          poll_interval_ms: 2
          offline_timeout_ms: 250
          accel_in_g: true
          rotation: '{1.0f, 0.0f, 0.0f, 0.0f}'
          accl_topic_name: "dmimu_accl"
          gyro_topic_name: "dmimu_gyro"
          euler_topic_name: "dmimu_euler"
          quat_topic_name: "dmimu_quat"
          task_stack_depth: 2048
          thread_priority: LibXR::Thread::Priority::HIGH
          cmd_name: "dmimu"
  - module: xiaoshuaijie/DMimu
    id: imu_485
    args:
      - uart: usart2
      - ramfs: nullptr
      - de_pin: nullptr
      - param:
          slave_id: 1
          retry: 2
          timeout_ms: 15
          auto_cycle_gap_ms: 2
          active_stop_timeout_ms: 100
          offline_timeout_ms: 250
          baudrate: 0
          de_baudrate: 921600
          enable_auto_cycle: true
          enable_zero_reboot_recovery: true
          accel_in_g: true
          rotation: '{1.0f, 0.0f, 0.0f, 0.0f}'
          accl_topic_name: "imu485_accl"
          gyro_topic_name: "imu485_gyro"
          euler_topic_name: "imu485_euler"
          quat_topic_name: "imu485_quat"
          task_stack_depth: 2560
          thread_priority: LibXR::Thread::Priority::HIGH
          cmd_name: "imu485"
```

## 6. 依赖与硬件 / Dependencies and Hardware

需要 LibXR、Eigen 和 C++20，无其他 XRobot 模块依赖。UART TX 每次至少容纳 24 字节，RX 建议至少 128 字节。确保设备和 BSP 的串口参数一致。

Requires LibXR, Eigen and C++20. Provide at least 24 bytes of TX capacity and preferably 128 bytes or more for RX. Match the sensor and host serial settings.

**硬件 DE / Hardware DE**
若 BSP 已通过 `HAL_RS485Ex_Init` 配置硬件 DE，保留 `baudrate: 0` 和 `de_pin: nullptr`，模块不会调用 `SetConfig()` 或操作 GPIO。

Use `baudrate: 0` and `de_pin: nullptr` to preserve the BSP's hardware DE and baud rate. A positive baudrate explicitly requests UART reconfiguration.

**软件 DE / Software DE**
为普通 UART 单独配置高有效推挽输出，传入 `de_pin: '&RS485_DE'`，名称需与实际注册的 GPIO 一致。关闭此链路的硬件 DE。保留 BSP 波特率时将 `de_baudrate` 设为真实线速。写入前拉高 DE，驱动接收数据后按 8N1 保持 `ceil(240000000 / baud)` 微秒，再拉低。921600 时约 261 µs。写入失败立即拉低。

Use a dedicated UART with hardware DE disabled and a registered, active-high GPIO output. Set `de_baudrate` to the actual inherited baudrate when `baudrate` is zero. Software DE waits for driver staging and then busy-waits one estimated frame duration. LibXR exposes no wire-complete flag through UART. DMA start latency and preemption affect turnaround. Verify the last stop bit, DE release and the first reply byte on a logic analyzer before deployment.
