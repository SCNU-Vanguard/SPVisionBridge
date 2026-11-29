# SPVisionBridge

## 1. 模块作用 / Purpose

`SPVisionBridge` 在 USB CDC（或 UART）接口上实现 43 字节上行遥测与 29 字节下行控制帧的 SP 自瞄通信协议。模块内置 `'S''P'` 帧头滑窗同步、CRC16 校验与有界数值检查，在 `state_mutex_` 保护下原子调用 `CMD::FeedAI()`，并在链路超时或脖子缩起时立即清除 AI 控制权。

`SPVisionBridge` implements the bidirectional SP auto-aim binary protocol (43-byte telemetry TX / 29-byte control RX) over a `LibXR::UART` / USB CDC port. It performs `'S''P'` framing, CRC16 verification, finite/range guards, and serialized `CMD::FeedAI()` updates with timeout and neck-retract gating.

## 2. 通信协议 / Wire Protocol

| 方向 / Direction | 长度 / Size | 布局（紧密打包 + 末尾 CRC16）/ Packed Layout |
| --- | --- | --- |
| TX (MCU → 视觉) | `43 B` | `head[2] ("SP")` \| `mode (uint8)` \| `q[4] (w,x,y,z float)` \| `yaw` \| `yaw_vel` \| `pitch` \| `pitch_vel` \| `bullet_speed` \| `bullet_count (uint16)` \| `crc16 (uint16)` |
| RX (视觉 → MCU) | `29 B` | `head[2] ("SP")` \| `mode (0=空闲, 1=瞄准, 2=开火)` \| `yaw` \| `yaw_vel` \| `yaw_acc` \| `pitch` \| `pitch_vel` \| `pitch_acc` \| `crc16 (uint16)` |

## 3. 构造接口 / Constructor

```cpp
SPVisionBridge(LibXR::UART& uart, CMD& cmd, uint32_t task_stack_depth = 2048U,
               const Param& param = Param{})
```

### 依赖参数 / Dependencies

- `uart` (`LibXR::UART&`)：BSP 注册的独立串口或第二个 USB CDC 实例（例如 `usb_otg_hs_cdc2`）。 / Bound `LibXR::UART` or USB CDC interface (e.g., `usb_otg_hs_cdc2`).
- `cmd` (`CMD&`)：`QDU-Robomaster/CMD` 指令仲裁模块引用。 / `QDU-Robomaster/CMD` command arbitrator reference.

### 配置参数 / Configuration Parameters (`Param` / `SPVisionBridgeParam`)

- `task_stack_depth` (`uint32_t`, 默认 `2048U`)：接收与发送双线程各自的栈深度 (bytes)。 / Stack depth for each RX/TX thread (bytes).
- `bullet_speed` (`float`, 默认 `22.9f`)：上行默认弹速 (m/s)。 / Default muzzle bullet speed telemetry (m/s).
- `yaw_offset_rad` (`float`, 默认 `0.0f`)：上行减、下行加的 Yaw 零偏补偿 (rad)。 / Yaw zero-offset compensation (rad).
- `yaw_abs_max` / `pitch_abs_max` (`float`, 默认 `2π` / `π/2`)：下行目标角绝对值安全门限 (rad)。 / Maximum allowed absolute target angles (rad).
- `tx_period_ms` / `link_timeout_ms` (`uint32_t`, 默认 `5U` / `100U`)：上行发送周期（200 Hz）及视觉断联清除超时 (ms)。 / TX period and link timeout (ms).
- `quat_topic` / `euler_topic` / `gyro_topic` / `bullet_count_topic` / `neck_ext_topic`：订阅 Topic 名称。 / Subscribed Topic names.

## 4. Topic

| Topic（默认名） | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `gimbal_quat` | Subscribe | `LibXR::Quaternion<float>` | AHRS 姿态四元数 (`w,x,y,z`) / AHRS orientation quaternion |
| `gimbal_euler` | Subscribe | `LibXR::EulerAngle<float>` | AHRS 欧拉角 (rad) / AHRS Euler angles (rad) |
| `gimbal_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | IMU 角速度 (rad/s) / IMU angular velocity (rad/s) |
| `launcher_bullet_count` | Subscribe | `uint16_t` | 发射模块上报的累计发弹数 / Cumulative shot count from launcher |
| `neck_extended` | Subscribe | `bool` | 脖子伸出允许标志（未伸出时屏蔽 AI 上线）/ Neck-extended gate for AI activation |

## 5. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/SPVisionBridge
    id: vision
    args:
      - uart: usb_otg_hs_cdc2
      - cmd: cmd
      - task_stack_depth: 2048
      - param: '{}'
```

## 6. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/CMD@same-or-dev`、`LibXR`；需在 `MadgwickAHRS`、`CMD`、`NeckGimbal` 与 `TriFricLauncher` 之后构造，以确保订阅 Topic 均已创建。
- **硬件要求 / Hardware requirements**：专用 `LibXR::UART` 或第二路 USB CDC 端口（需配正发送队列长度并已在 BSP 注册）。
