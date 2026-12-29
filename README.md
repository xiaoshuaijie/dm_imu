# DMimu

## 1. 模块作用 / Purpose

`DMimu.hpp` 是 XRobot 入口。每个静态实例通过 `std::variant` 原地构造一个后端，启动独立接收线程，发布运动数据。直接使用 `imu_can.hpp` 的 `DMimuCAN` 或 `imu_rs485.hpp` 的 `DMimuRS485` 也可完成采集。两者都需要同目录的 `imu_common.hpp`。

Each static instance runs one CAN or RS485 worker. Both drivers can also be included separately. Keep the driver, hardware objects and name strings alive for the lifetime of the application.

每个实例启动时向配置的 IMU 发送一次重启指令，不等设备应答、不重试。CAN 在启动线程前提交，RS485 在线程开始时提交。RS485 只收模式也会发送这一帧，若串口没有可用的发送端口则跳过。该行为独立于全零应答恢复开关。

Each instance sends one reboot to the configured IMU at startup, without waiting for an ACK or retrying. CAN submits it before starting the worker. RS485 submits it as the worker's first action, including in receive-only mode when TX is available. This is independent of zero-reply recovery.

| RamFS 命令 / Command | 用途 / Action |
| --- | --- |
| `dmimu` | 显示帮助 / Show usage |
| `dmimu status` | 链路、在线状态、有效位、错误计数 / Link, liveness, valid bits and counters |
| `dmimu stop` | 主动双帧模式下请求停发，等待 state=6 / Request a pause in active pair mode and check for state 6 |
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
- Passive polling defaults to acceleration, gyro, Euler angles and quaternion. An exact echo cannot be distinguished from an all-zero reply. Recovery requires six such requests while offline with polling enabled. It waits 800 ms after reboot and limits restarts to one per two seconds.
- RS485 被动轮询由 `poll_mask` 的低四位选择，位号对应 RID，0 跳过自动请求，`0x06` 只轮询角速度和欧拉角。手动请求与主动上报不受影响。
- RS485 passive polling uses one bit per RID. A zero mask skips auto requests and `0x06` selects gyro and Euler only. Manual requests and active reports are independent.
- 当 `active_rx_only=false` 且 `enable_active_pair=false` 时，自动侦测到主动上报会暂停轮询，数据超时后恢复原有策略。`SetActiveRx(true)` 显式锁定主动接收并关闭轮询。`ActiveRequestStop()` 只在最新 `0x81` 组尾尝试发送，等待 ACK 超时后重新武装。显式模式停止后用 `EnableAutoCycle(true)` 恢复轮询。
- With `active_rx_only=false` and `enable_active_pair=false`, detected reports suspend polling until silence. Explicit active RX stays enabled until stopped. Stop requests use the latest group boundary and rearm on timeout. Re-enable polling after leaving explicit active RX.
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
| `enable_auto_cycle` / `auto_cycle_gap_ms` | true / 2 | 被动轮询开关和事务间隔，主动双帧模式复用间隔作为上报周期 / Auto-poll and gap after each transaction, or active pair period in ms |
| `enable_active_pair` | false | 独占 RS485，主动上报角速度和欧拉角 / Dedicated RS485 gyro and Euler stream |
| `active_rx_only` | false | 只接收设备实际发送的数据组，优先于自动配置和轮询 / Receive variable-length reports without configuring or polling |
| `poll_mask` (RS485) | 0x0F | 位 0 至 3 依次为加速度、角速度、欧拉角、四元数 / Bits 0–3 select acceleration, gyro, Euler and quaternion |
| `active_stop_timeout_ms` | 100 | 等停止 ACK 的时限 / Stop ACK deadline |
| `enable_zero_reboot_recovery` | true | 全零应答恢复 / Reboot on repeated zero replies |
| `baudrate` | 0 | 保留 BSP 配置，正值配置 8N1 / Preserve BSP settings or explicitly set 8N1 |
| `de_baudrate` | 921600 | 仅在软件 DE 且 baudrate 为 0 时估时 / Timing only for software DE with inherited settings |

### RS485 已配置设备只收模式 / Preconfigured RS485 sensors

Helm 使用 `active_rx_only: true`，从机 1、2 Mbps、1000 Hz。在 IMU 端增减上报项即可，
主控根据每帧的 RID 和组尾标志 `0x81` 识别每组 1–4 项，顺序不限。每个 RID 每组只能
出现一次，整组须在 600 µs 内收齐。启动重启帧发出后立即监听，连续 4 组通过周期验证后发布。
运行期间读写寄存器、停发和手动重启请求均返回 BUSY，断流后只监听，不再发送重启指令。

同组各项共用组尾时间戳。只有本组实际收到且 Topic 名称非空的项才发布。
`nullptr` 关闭该 Topic，仍可从快照读取收到的值。缺失项保留旧值和原时间戳。
Helm 云台需要角速度和欧拉角持续更新，可自由增减加速度和四元数。

Set `active_rx_only: true` for a preconfigured sensor. Each group ends at `0x81` and
can contain any combination of the four motion RIDs. Only newly received fields with
a configured topic are published. The worker checks four consecutive groups at the
expected interval before publishing. After the startup reboot it sends nothing further,
including after a dropout.
The managed configuration procedure below applies only with `active_rx_only: false`.

### RS485 单机主动双帧模式 / Active gyro and Euler pairs

仅在单机直连、2 Mbps 及以上、设备通信类型为 RS485 时使用。将 `enable_active_pair`
设为 `true`、`enable_auto_cycle` 设为 `false`，关闭不使用的加速度和四元数 Topic。
默认关闭此功能。启用后接收线程独占总线，普通命令返回 BUSY，`poll_mask` 不参与主动配置。

#### 选择周期 / Choosing the interval

同一个 `auto_cycle_gap_ms` 在两种模式下的计时起点不同。主动模式每个周期接收一组角速度和欧拉角。被动模式在一笔事务完成后等待指定时间，再请求下一项。若轮询两项，每一项的刷新时间还包括另一项的请求、应答及两次等待。

Active mode sends both measurements once per period. In polling mode the gap starts after each transaction. A two-item poll takes two gaps plus both request and response times.

| `auto_cycle_gap_ms` | 主动模式各 Topic 目标频率 / Target per topic | 验证时相邻组尾间隔 / Accepted interval |
| --- | --- | --- |
| 1 | 1000 Hz | 650–1350 µs |
| 2 | 500 Hz | 1650–2350 µs |
| 4 | 250 Hz | 3650–4350 µs |
| 5 | 200 Hz | 4650–5350 µs |
| 10 | 100 Hz | 9650–10350 µs |

主动模式要求整数 1–1000，超出范围会触发初始化检查。模块参数默认值为 2 ms。要从 1000 Hz 改为 500 Hz，只需把所选 YAML 中的 `auto_cycle_gap_ms` 从 1 改为 2，再重新生成、编译和烧录。控制线程的执行周期独立设置。不要把 `dmimu show` 的打印间隔当作 IMU 的上报周期。

For 500 Hz, set `auto_cycle_gap_ms: 2`, regenerate, build and flash the selected product. The module defaults to 2 ms. Control loop and terminal printing rates are independent of the report rate.

#### 启动与恢复 / Startup and recovery

- `auto_cycle_gap_ms` 为主动上报周期 T，取整数 1–1000 ms。例如 1、2、5 分别对应
  1000、500、200 Hz。主动模式的有效离线超时至少为两个周期，避免慢速上报时误判离线。
  In active pair mode, `auto_cycle_gap_ms` sets the report period T (1–1000 ms).
  The offline timeout is at least 2T. The receiver checks each interval against T ±350 µs.
- 发送启动重启帧后开始监听。连续 4 组完整数据、相邻组尾间隔在目标周期 ±350 µs 内后开始发布。连续 2 s
  没有字节才尝试设置。依次写入 0x20=1、0x2A=T、0x29=6、0x20=0、0x06=1，
  检查 ACK 和扩展寄存器返回值。不发 SAVE。共享输出周期及位图会影响同一设备的其他接口。
- 检测到其他上报配置时，只在校验通过的最新组尾请求停发。串口回调到提交停发的时间
  保留在 `stop_delay_us`，它不含中断延迟及实际 TX 启动时间。释放互斥锁后在提交前复查
  20–70 µs 窗口和接收队列，错过窗口则等待下一组。未收到停发 ACK 时不发配置。
  若设备已停发但应答丢失，连续静默 2 s 后只重发停发命令，确认后才继续配置或进入手动暂停。
  若手动停发超时后重新确认连续 4 组符合目标周期的双帧，恢复发布并撤销旧停发请求。
  此时如需暂停，请重新执行 `dmimu stop`。
  已积压的双帧不参与周期判定，已进入接收状态时仍按顺序发布有效组。
  每次先处理一批已排队字节，再检查超时，期间新到的字节留到下一批。
  设置事务合计限时 500 ms，开启后给设备最多 15 s 等待输出，失败后重新监听。
- 仅接受角速度 RID 1 / 0x80 后接欧拉角 RID 2 / 0x81，收齐间隔不超过 600 µs。
  两条 Topic 共用第二帧收齐时的本地时间戳。无组序号，无法证明传感器内部同时采样，
  也无法从积压字节还原线上的到达时间。丢帧不补发。离线只触发通信恢复，不控制电机。
- 回退时保持电机无法出力。在 state=5 时执行 `dmimu stop`，确认 stop_ack 增加、
  state=6 且设备停发后，再刷入被动固件。手动暂停只维持到主控重启。被动配置为
  `enable_active_pair=false`、`enable_auto_cycle=true`、`auto_cycle_gap_ms=1`、
  `poll_mask=0x06`。

Use a dedicated RS485 link at 2 Mbps or above. Set `enable_active_pair: true` and
`enable_auto_cycle: false`. The worker accepts four consecutive pairs before publishing.
If the existing stream differs, it waits for a stop ACK before reconfiguration.
After a lost ACK and two seconds of silence it retries only the stop command.
If four consecutive pairs confirm the target cadence after a manual stop timeout,
publishing resumes and the old stop request expires. Run `dmimu stop` again to pause.
Buffered pairs cannot trigger a rate change based on their parsing timestamps.
The worker checks deadlines after each bounded RX batch. Before submitting a stop
at a group tail, it rechecks the 20–70 µs window and the RX queue after unlocking.
No settings are saved. Regular commands return BUSY. Disable motor output before
using `dmimu stop` and check for state 6 before switching to polling firmware.

#### 终端验收与排查 / Terminal checks and troubleshooting

以下输出仅演示 500 Hz 配置的字段。使用 `ramfs: '&ramfs'` 注册终端命令，执行两次 `dmimu status`，记录两次查询相隔的实际秒数。该命令只读取本地快照和计数器，不停发，不查询温度。

Example output for a 500 Hz configuration. Run `dmimu status` twice and measure the elapsed time. It reads local state without interrupting the bus.

```text
online=1 valid=0x06 RS485 active rx_ok=1006 bad=0 crc_err=0 timeout=0 retry=0 tx_err=0 active_groups=503 recoveries=0
state=5 fault=0 valid=500 invalid=0 expired=0 offline=0 gyro=500 euler=500 stop_ack=0
```

- 第一行的 `valid=0x06` 表示角速度和欧拉角都曾收到。`online` 表示最近收到了有效运动数据。`active_groups` 只统计组尾，不能单独证明双帧有效。
- 第二行的 `valid` 是累计有效组数。两个 Topic 都启用时，`gyro`、`euler` 应随有效组数增长。用两次 `valid` 之差除以间隔秒数估算组率。例如 2 秒内增加 1000 组，约为 500 Hz。
- `state` 表示当前阶段，`fault` 保留最近故障。`state=5` 且计数持续增加时，历史故障码仍可能非零。若无法恢复，可在调试器中查看 `GetActiveStats()` 的 `failed_rid`、`failed_ack`、`missed_windows`。
- `first_stream_ms` 是首次通过验证时的主控运行毫秒数。`config_attempts` 是自动配置次数，只收模式应始终为 0。`last_mask` 表示最近有效组的 RID 位图，位 0–3 依次为加速度、角速度、欧拉角、四元数。第一行的 `valid` 是历史累计位图。

The first `valid` is a bitmask. The second counts validated pairs. Divide its increase by elapsed seconds to estimate the rate. Both enabled Topic counters should advance together. A previous fault can remain visible after recovery.

| `state` | 阶段 / Phase | 检查项 / What to check |
| --- | --- | --- |
| 1 | 监听 / Listen | 持续杂字节会重置 2 s 静默计时。检查地址、波特率、布线。Check address, baud rate and line noise. |
| 2 | 停发 / Stop | 等待有效组尾及应答。Check the group tail, DE timing and `stop_ack`. |
| 3 | 配置 / Configure | 等待设备确认寄存器值。Check the returned register value and ACK. |
| 4 | 验证 / Verify | 检查温控放行、输出项及周期。Check sensor readiness, frame selection and timing. |
| 5 | 接收 / Stream | 核对有效组率并观察错误增量。Check rate and changes in error counters. |
| 6 | 暂停 / Paused | 手动停发已确认。Manual stop acknowledged. Restart the controller to run startup again. |

| `fault` | 含义 / Meaning | 优先检查 / First check |
| --- | --- | --- |
| 0 | 无 / None | 观察计数增量 / Counter deltas |
| 1 / 2 | 链路异常或上报不符 / Link or stream mismatch | CRC、帧顺序、组尾标志、周期 / CRC, order, last-frame flag, interval |
| 3 / 4 | 停发超时或发送失败 / Stop timeout or TX failure | 总线独占、DE、TX 容量 / Bus ownership, DE, TX capacity |
| 5 / 6 | 应答超时或异常 / ACK timeout or rejection | 地址、固件、寄存器及返回值 / Address, firmware, RID and reply |
| 7 / 8 | 验证超时或断流 / Verification timeout or offline | 设备供电、输出条件和接收积压 / Power, output conditions and RX backlog |

#### 主机回放和台架统计 / Host replay and bench counters

在 helm 工程根目录运行主机回放（C++20）。Run the C++20 replay from the helm root.

```sh
mod=Modules/xiaoshuaijie/DMimu
lib=Middlewares/Third_Party/LibXR
g++ -std=c++20 -O1 -DDMIMU_BENCH=1 -I"$mod/tests/mock" -I"$mod" -I"$lib/src/utils" \
  -isystem "$lib/lib/Eigen" "$mod/tests/replay.cpp" -o /tmp/dmimu-replay
/tmp/dmimu-replay
```

回放使用模拟串口和时钟，覆盖七档周期、配置应答、停发窗口抢占、持续积压、两级 DE 超时、命令取消、迟到通知与停发 ACK。去掉 `-DDMIMU_BENCH=1` 可验证普通构建。实际 DE 波形、DMA 中断延迟和长期丢帧率需上板验证。

The simulated replay covers configuration, stop-window preemption, sustained backlog, both DE deadlines, command cancellation, late callbacks and stop ACKs. Omit `-DDMIMU_BENCH=1` for a normal build. Measure DE, DMA latency and sustained losses on hardware.

仅定义 `DMIMU_BENCH=1` 时，主动和被动路径才记录最近 64 个有效角速度帧的收齐时间（微秒）。先写时间戳再更新计数。收到至少一帧后，可暂停调试器读取 `gyro_history_us_[(gyro_frame_count_ - 1) % 64]`。

Only bench builds retain the last 64 valid gyro timestamps in both modes. After the first frame, halt the target and read `gyro_history_us_[(gyro_frame_count_ - 1) % 64]` for the latest timestamp in microseconds.

仅台架编译定义 `DMIMU_BENCH=1` 时，`bench_` 从第 2000 次发布开始统计 60 秒。
使用匹配 ELF 读取，等 `done=1` 后取 `previous-start` 为实测微秒数。间隔直方图
`bins[i]` 对应 (1000 × T − 501 + i) µs，两端分别包含下溢和上溢。漏组数按周期倍数四舍五入估计。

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

### 已有工程升级 / Updating an existing project

已有 `xrobot.lock` 时，普通 `xrobot setup` 沿用锁定版本。升级本模块前先检查模块目录内的本地改动。以下命令只重新解析 DMimu，但 XRobot 会同步所有产品配置的参数，执行后请核对配置差异。

An existing lock keeps the selected commit. Check for local edits before updating. The named update resolves DMimu and synchronizes parameters across all product configurations.

```sh
xrobot setup --update xiaoshuaijie/DMimu
git diff -- xrobot.lock User
```

### RS485 主动双帧 / Active RS485 pairs

下面的示例使用硬件 DE 和 BSP 已配置的 2 Mbps 串口，目标频率为 500 Hz。若已有 `modules:`，只复制列表项，放在订阅角速度和欧拉角的模块之前。请按实际安装方向设置 `rotation`，示例为单位四元数。

This example uses hardware DE and an existing 2 Mbps UART at a target of 500 Hz. Insert the list item before subscribers. Set the rotation for the actual mounting orientation.

```yaml
modules:
  - module: xiaoshuaijie/DMimu
    id: dmimu
    args:
      - uart: usart2
      - ramfs: '&ramfs'
      - de_pin: nullptr
      - param:
          slave_id: 1
          retry: 2
          timeout_ms: 15
          auto_cycle_gap_ms: 2
          active_stop_timeout_ms: 100
          offline_timeout_ms: 250
          baudrate: 0
          de_baudrate: 2000000
          enable_auto_cycle: false
          enable_zero_reboot_recovery: true
          accel_in_g: true
          rotation: '{1.0f, 0.0f, 0.0f, 0.0f}'
          accl_topic_name: nullptr
          gyro_topic_name: "dmimu_gyro"
          euler_topic_name: "dmimu_euler"
          quat_topic_name: nullptr
          task_stack_depth: 2560
          thread_priority: LibXR::Thread::Priority::HIGH
          cmd_name: "dmimu"
          poll_mask: 0x06
          enable_active_pair: true
```

以 helm 工程的 Debug 配置为例。其他工程请替换产品配置路径和 CMake 预设名。生成文件 `User/xrobot_main.hpp` 由 XRobot 管理。

For the helm Debug build, run the following from the BSP root. Substitute the product path and preset for other boards. XRobot owns the generated header.

```sh
xrobot gen -c User/helm.yaml
cmake --preset Debug
cmake --build --preset Debug
```

### CAN 和 RS485 被动轮询 / CAN and RS485 polling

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
          poll_mask: 0x0F
          enable_active_pair: false
```

## 6. 依赖与硬件 / Dependencies and Hardware

需要 LibXR、Eigen 和 C++20，无其他 XRobot 模块依赖。UART TX 每次至少容纳 24 字节，RX 建议至少 128 字节。确保设备和 BSP 的串口参数一致。

Requires LibXR, Eigen and C++20. Provide at least 24 bytes of TX capacity and preferably 128 bytes or more for RX. Match the sensor and host serial settings.

**硬件 DE / Hardware DE**
若 BSP 已通过 `HAL_RS485Ex_Init` 配置硬件 DE，保留 `baudrate: 0` 和 `de_pin: nullptr`，模块不会调用 `SetConfig()` 或操作 GPIO。

Use `baudrate: 0` and `de_pin: nullptr` to preserve the BSP's hardware DE and baud rate. A positive baudrate explicitly requests UART reconfiguration.

**软件 DE / Software DE**
为普通 UART 单独配置高有效推挽输出，传入 `de_pin: '&RS485_DE'`，名称需与实际注册的 GPIO 一致。关闭此链路的硬件 DE。保留 BSP 波特率时将 `de_baudrate` 设为真实线速。写入前拉高 DE，驱动接收数据后按 8N1 保持 `ceil(240000000 / baud)` 微秒，再拉低。921600 时约 261 µs。

驱动拒绝写入时立即拉低 DE。已接纳的写入无法通过等待超时撤销。软件 DE 使用两级保护。

1. 等待驱动通知超过 `timeout_ms`（默认 15 ms）时，`de_timeout` 加一，取消尚未发送的排队请求。等待中的终端命令收到一次 `TIMEOUT`。在总时限内收到迟到通知时，失败立即释放，成功保持一帧后释放。普通主动接收模式从成功释放时开始等待停发 ACK。
2. 从拉高 DE 开始计算总时限，取 100 ms 与一级时限加一帧线时再加 1 ms 中的较大值。未收到通知或剩余时间不足以发送完整一帧时，工作线程在到期时强制拉低 DE，可能截断该帧。计数 `de_forced_release` 加一并锁定发送，`dmimu status` 显示 `de_fault=1`。

锁定后仍可读取状态和接收数据。新命令、停发和接收模式切换返回 `BUSY`，迟到回调不会解锁。请排查 UART、DMA 和中断，复位主控并重新初始化串口后恢复。时限依赖驱动提交能够返回且工作线程得到调度，实际 GPIO 时序受系统节拍和抢占影响。硬件 DE 不使用这些时限。

Use a dedicated UART with hardware DE disabled and a registered, active-high GPIO output. Set `de_baudrate` to the actual inherited baudrate when `baudrate` is zero. A rejected submission releases DE immediately.

1. A staging wait exceeding `timeout_ms` increments `de_timeout`, cancels unsent requests and wakes a blocked terminal command once with `TIMEOUT`. A late success still gets one frame of hold time within the total limit. In ordinary active RX, the stop ACK timer starts on successful release.
2. The total limit starts at DE assertion. It is the greater of 100 ms and the staging timeout plus one frame and 1 ms. If completion is missing or a full frame no longer fits, the worker forces DE low at the deadline. This can truncate a frame. The driver increments `de_forced_release` and reports `de_fault=1` in `dmimu status`.

The fault disables transmission. Commands, stop requests and RX mode changes return `BUSY`. Reception and diagnostics remain available. Late callbacks cannot unlock TX. Check UART, DMA and interrupts, then restart the controller to reinitialize the UART. Deadlines assume submission returns and the worker runs. RTOS ticks and preemption affect the physical release time. Hardware DE is unaffected.

LibXR exposes no wire-complete flag through UART. DMA start latency and preemption affect turnaround. Verify the last stop bit, DE release and the first reply byte on a logic analyzer before deployment.
