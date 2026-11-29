#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: SP 视觉 USB CDC 协议桥接模块：43B 上行 / 29B 下行 CRC16 解包并原子写入 CMD::FeedAI / SP vision USB CDC protocol bridge module
depends:
- QDU-Robomaster/CMD@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "CMD.hpp"
#include "crc.hpp"
#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"
#include "uart.hpp"

/// SPVisionBridge 配置参数 / Configuration parameters for SPVisionBridge
struct SPVisionBridgeParam
{
  float bullet_speed =
      22.9f;  ///< 默认弹速上行值 (m/s) / Default muzzle bullet speed telemetry (m/s)
  float yaw_offset_rad = 0.0f;  ///< Yaw 零偏补偿 (rad)；IMU 已旋正时保持 0 / Yaw zero
                                ///< offset (rad); 0 if IMU is aligned
  float yaw_abs_max = 6.28318530718f;  ///< 下行 Yaw 目标限幅绝对值 (rad) / Max allowed
                                       ///< |yaw| in RX frames (rad)
  float pitch_abs_max = 1.57079632679f;  ///< 下行 Pitch 目标限幅绝对值 (rad) / Max
                                         ///< allowed |pitch| in RX frames (rad)
  uint32_t tx_period_ms = 5U;  ///< 上行发送周期 (ms) / Telemetry TX period (ms)
  uint32_t link_timeout_ms =
      100U;  ///< 下行控制帧超时清除时间 (ms) / Vision RX command timeout (ms)

  const char* quat_topic =
      "gimbal_quat";  ///< 订阅四元数 Topic / Subscribed quaternion topic
  const char* euler_topic =
      "gimbal_euler";  ///< 订阅欧拉角 Topic / Subscribed Euler angle topic
  const char* gyro_topic = "gimbal_gyro";  ///< 订阅陀螺仪 Topic / Subscribed gyro topic
  const char* bullet_count_topic =
      "launcher_bullet_count";  ///< 订阅发弹计数 Topic / Subscribed bullet count topic
  const char* neck_ext_topic =
      "neck_extended";  ///< 订阅脖子伸出标志 Topic / Subscribed neck-extended topic

  LibXR::Thread::Priority rx_priority =
      LibXR::Thread::Priority::HIGH;  ///< 接收解析线程优先级 / RX parser thread priority
  LibXR::Thread::Priority tx_priority =
      LibXR::Thread::Priority::MEDIUM;  ///< 上行发送线程优先级 / TX telemetry thread
                                        ///< priority
};

/**
 * @brief SP 视觉 USB CDC 双向协议桥接模块
 *        SP vision USB CDC bidirectional protocol bridge module
 * @note 替代 SharedTopic + HostData，使用 CRC16 校验并加锁串行化调用 CMD::FeedAI()，
 *       避免零值离线误判及超时清除与新包提交的竞态。
 *       Replaces SharedTopic + HostData using CRC16 framing and serialized CMD::FeedAI()
 * updates.
 */
class SPVisionBridge
{
 public:
  /// 模块参数结构体别名 / Module parameter struct alias
  using Param = SPVisionBridgeParam;

  LIBXR_PACKED_BEGIN
  /// 43 字节 MCU -> 视觉上行遥测帧 / 43-byte MCU-to-vision telemetry frame
  struct LIBXR_PACKED TxPacket
  {
    uint8_t head[2];        ///< 帧头 'S','P' / Frame header 'S','P'
    uint8_t mode;           ///< 自瞄状态标志 (0/1) / Auto-aim active flag (0/1)
    float q[4];             ///< 归一化四元数 (w,x,y,z) / Normalized quaternion (w,x,y,z)
    float yaw;              ///< Yaw 角度 (rad) / Yaw angle (rad)
    float yaw_velocity;     ///< Yaw 角速度 (rad/s) / Yaw angular rate (rad/s)
    float pitch;            ///< Pitch 角度 (rad) / Pitch angle (rad)
    float pitch_velocity;   ///< Pitch 角速度 (rad/s) / Pitch angular rate (rad/s)
    float bullet_speed;     ///< 弹速 (m/s) / Bullet speed (m/s)
    uint16_t bullet_count;  ///< 累计发弹计数 / Cumulative shot count
    uint16_t crc16;         ///< CRC16 校验码 / CRC16 checksum
  };

  /// 29 字节 视觉 -> MCU 下行控制帧 / 29-byte vision-to-MCU control frame
  struct LIBXR_PACKED RxPacket
  {
    uint8_t head[2];  ///< 帧头 'S','P' / Frame header 'S','P'
    uint8_t mode;  ///< 指令模式 (0=空闲, 1=瞄准, 2=开火) / Command mode (0=idle, 1=aim,
                   ///< 2=fire)
    float yaw;           ///< 目标 Yaw (rad) / Target yaw (rad)
    float yaw_velocity;  ///< Yaw 前馈角速度 (rad/s) / Yaw feedforward rate (rad/s)
    float yaw_acceleration;  ///< Yaw 前馈角加速度 (rad/s²) / Yaw feedforward acceleration
                             ///< (rad/s^2)
    float pitch;           ///< 目标 Pitch (rad) / Target pitch (rad)
    float pitch_velocity;  ///< Pitch 前馈角速度 (rad/s) / Pitch feedforward rate (rad/s)
    float pitch_acceleration;  ///< Pitch 前馈角加速度 (rad/s²) / Pitch feedforward
                               ///< acceleration (rad/s^2)
    uint16_t crc16;            ///< CRC16 校验码 / CRC16 checksum
  };
  LIBXR_PACKED_END

  static_assert(sizeof(TxPacket) == 43U, "SP TxPacket size must be 43 bytes");
  static_assert(sizeof(RxPacket) == 29U, "SP RxPacket size must be 29 bytes");

  /**
   * @brief 构造 SPVisionBridge 并启动收发双线程
   *        Construct SPVisionBridge and start the RX/TX worker threads
   * @param uart 用于 SP 视觉通信的串口/CDC 引用 / UART or USB CDC interface reference
   * @param cmd 指令仲裁模块引用 / CMD arbitration module reference
   * @param task_stack_depth 收发线程各自栈深度 (bytes) / Stack depth for each thread
   * (bytes)
   * @param param 协议桥接参数配置 / Protocol bridge parameter configuration
   */
  SPVisionBridge(LibXR::UART& uart, CMD& cmd, uint32_t task_stack_depth = 2048U,
                 const Param& param = Param{})
      : uart_(uart), cmd_(cmd), param_(param)
  {
    // 兼容 LibXR v2.0.1 懒初始化查表与 dev 编译期 constexpr
    // 表，同时在起线程前完成查表初始化
    const uint8_t crc_init = 0U;
    static_cast<void>(LibXR::CRC16::Calculate(&crc_init, 0U));

    rx_thread_.Create(this, RxThreadFunc, "SPVisionRx", task_stack_depth,
                      param_.rx_priority);
    tx_thread_.Create(this, TxThreadFunc, "SPVisionTx", task_stack_depth,
                      param_.tx_priority);
  }

  /// 获取有效接收帧计数 / Get count of valid RX frames decoded
  uint32_t GetRxValidCount() const { return rx_valid_count_; }

  /// 获取 CRC16 校验错误帧计数 / Get count of RX frames failing CRC16 check
  uint32_t GetRxCrcErrorCount() const { return rx_crc_err_count_; }

  /// 获取成功发送帧计数 / Get count of transmitted telemetry frames
  uint32_t GetTxSentCount() const { return tx_sent_count_; }

  /// 获取端口忙碌或失败丢弃帧计数 / Get count of dropped TX frames when port is busy
  uint32_t GetTxDropCount() const { return tx_drop_count_; }

  /// 监控周期空钩子 / Periodic monitor hook
  void OnMonitor() {}

 private:
  static constexpr uint8_t HEAD_0 = static_cast<uint8_t>('S');
  static constexpr uint8_t HEAD_1 = static_cast<uint8_t>('P');
  static constexpr uint8_t RX_MODE_IDLE = 0U;
  static constexpr uint8_t RX_MODE_AIM = 1U;
  static constexpr uint8_t RX_MODE_FIRE = 2U;
  static constexpr size_t RX_CACHE_CAP = sizeof(RxPacket) * 4U;

  static void RxThreadFunc(SPVisionBridge* self) { self->RunRxLoop(); }
  static void TxThreadFunc(SPVisionBridge* self) { self->RunTxLoop(); }

  void ConsumeCache(size_t len)
  {
    if (len >= rx_cache_len_)
    {
      rx_cache_len_ = 0U;
      return;
    }
    std::memmove(rx_cache_.data(), rx_cache_.data() + len, rx_cache_len_ - len);
    rx_cache_len_ -= len;
  }

  void DiscardNoiseWithoutHeader()
  {
    const bool keep_s = (rx_cache_len_ > 0U) && (rx_cache_[rx_cache_len_ - 1U] == HEAD_0);
    rx_cache_len_ = keep_s ? 1U : 0U;
    if (keep_s)
    {
      rx_cache_[0] = HEAD_0;
    }
  }

  void PublishOfflineToCmd()
  {
    CMD::Data offline{};
    offline.ctrl_source = CMD::ControlSource::CTRL_SOURCE_AI;
    offline.gimbal_online = false;
    offline.chassis_online = false;
    offline.launcher.isfire = false;
    cmd_.FeedAI(offline);
  }

  void HandleDecodedFrame(const RxPacket& pkt)
  {
    ++rx_valid_count_;
    const bool mode_active = (pkt.mode == RX_MODE_AIM) || (pkt.mode == RX_MODE_FIRE);
    const bool values_valid =
        std::isfinite(pkt.yaw) && std::isfinite(pkt.pitch) &&
        std::isfinite(pkt.yaw_velocity) && std::isfinite(pkt.pitch_velocity) &&
        std::isfinite(pkt.yaw_acceleration) && std::isfinite(pkt.pitch_acceleration) &&
        (std::fabs(pkt.yaw) <= param_.yaw_abs_max) &&
        (std::fabs(pkt.pitch) <= param_.pitch_abs_max);

    LibXR::Mutex::LockGuard lock(state_mutex_);
    if (mode_active && values_valid)
    {
      last_valid_rx_ms_ = LibXR::Timebase::GetMilliseconds();
      has_valid_target_ = true;
    }
    else
    {
      has_valid_target_ = false;
    }

    if (mode_active && values_valid && neck_extended_)
    {
      CMD::Data ai_cmd{};
      ai_cmd.ctrl_source = CMD::ControlSource::CTRL_SOURCE_AI;
      ai_cmd.gimbal_online = true;
      ai_cmd.chassis_online = false;
      ai_cmd.gimbal.yaw = std::remainderf(pkt.yaw + param_.yaw_offset_rad,
                                          static_cast<float>(LibXR::TWO_PI));
      ai_cmd.gimbal.pit = pkt.pitch;
      ai_cmd.gimbal.yaw_dot = pkt.yaw_velocity;
      ai_cmd.gimbal.yaw_ddot = pkt.yaw_acceleration;
      ai_cmd.gimbal.pit_dot = pkt.pitch_velocity;
      ai_cmd.gimbal.pit_ddot = pkt.pitch_acceleration;
      ai_cmd.launcher.isfire = (pkt.mode == RX_MODE_FIRE);
      cmd_.FeedAI(ai_cmd);
    }
    else
    {
      PublishOfflineToCmd();
    }
  }

  void ParseCache()
  {
    for (;;)
    {
      if (rx_cache_len_ < 2U)
      {
        return;
      }

      size_t head_idx = 0U;
      for (; head_idx + 1U < rx_cache_len_; ++head_idx)
      {
        if (rx_cache_[head_idx] == HEAD_0 && rx_cache_[head_idx + 1U] == HEAD_1)
        {
          break;
        }
      }

      if (head_idx + 1U >= rx_cache_len_)
      {
        DiscardNoiseWithoutHeader();
        return;
      }

      if (head_idx > 0U)
      {
        ConsumeCache(head_idx);
        continue;
      }

      if (rx_cache_len_ < sizeof(RxPacket))
      {
        return;
      }

      if (!LibXR::CRC16::Verify(rx_cache_.data(), sizeof(RxPacket)))
      {
        ++rx_crc_err_count_;
        ConsumeCache(1U);
        continue;
      }

      RxPacket pkt{};
      std::memcpy(&pkt, rx_cache_.data(), sizeof(RxPacket));
      ConsumeCache(sizeof(RxPacket));
      HandleDecodedFrame(pkt);
    }
  }

  void RunRxLoop()
  {
    LibXR::ReadOperation wait_op(rx_sem_);
    LibXR::ReadOperation read_op;
    std::array<uint8_t, 64U> chunk{};

    while (true)
    {
      if (uart_.Read({nullptr, 0U}, wait_op) != LibXR::ErrorCode::OK)
      {
        continue;
      }

      while (uart_.read_port_ != nullptr && uart_.read_port_->Size() > 0U)
      {
        const size_t avail = std::min(uart_.read_port_->Size(), chunk.size());
        if (uart_.Read(LibXR::RawData{chunk.data(), avail}, read_op) !=
            LibXR::ErrorCode::OK)
        {
          break;
        }

        size_t offset = 0U;
        while (offset < avail)
        {
          if (rx_cache_len_ == RX_CACHE_CAP)
          {
            rx_cache_[0] = rx_cache_[rx_cache_len_ - 1U];
            rx_cache_len_ = 1U;
          }
          const size_t copy_len = std::min(avail - offset, RX_CACHE_CAP - rx_cache_len_);
          std::memcpy(rx_cache_.data() + rx_cache_len_, chunk.data() + offset, copy_len);
          rx_cache_len_ += copy_len;
          offset += copy_len;
          ParseCache();
        }
      }
    }
  }

  void RunTxLoop()
  {
    LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>> quat_suber(param_.quat_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        param_.euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        param_.gyro_topic);
    LibXR::Topic::ASyncSubscriber<uint16_t> bullet_suber(param_.bullet_count_topic);
    LibXR::Topic::ASyncSubscriber<bool> neck_suber(param_.neck_ext_topic);

    quat_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();
    bullet_suber.StartWaiting();
    neck_suber.StartWaiting();

    LibXR::Quaternion<float> quat{1.0f, 0.0f, 0.0f, 0.0f};
    LibXR::EulerAngle<float> euler{};
    Eigen::Matrix<float, 3, 1> gyro{0.0f, 0.0f, 0.0f};
    uint16_t bullet_count = 0U;
    bool has_imu = false;

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    LibXR::WriteOperation write_op;

    while (true)
    {
      if (quat_suber.Available())
      {
        quat = quat_suber.GetData();
        has_imu = true;
        quat_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        euler = euler_suber.GetData();
        has_imu = true;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        gyro = gyro_suber.GetData();
        gyro_suber.StartWaiting();
      }
      if (bullet_suber.Available())
      {
        bullet_count = bullet_suber.GetData();
        bullet_suber.StartWaiting();
      }
      if (neck_suber.Available())
      {
        const bool ext = neck_suber.GetData();
        LibXR::Mutex::LockGuard lock(state_mutex_);
        neck_extended_ = ext;
        neck_suber.StartWaiting();
      }

      // 接收超时或缩头时立即清除 AI 命令（持锁串行化 FeedAI，避免与 RX 乱序）
      {
        LibXR::Mutex::LockGuard lock(state_mutex_);
        const auto now_ms = LibXR::Timebase::GetMilliseconds();
        const bool timed_out =
            has_valid_target_ &&
            ((now_ms - last_valid_rx_ms_).ToMillisecond() > param_.link_timeout_ms);
        if (timed_out || (has_valid_target_ && !neck_extended_))
        {
          has_valid_target_ = false;
          PublishOfflineToCmd();
        }
      }

      if (has_imu)
      {
        const float n2 = quat.w() * quat.w() + quat.x() * quat.x() + quat.y() * quat.y() +
                         quat.z() * quat.z();
        if (std::isfinite(n2) && n2 > 1.0e-12f && std::isfinite(euler.Yaw()) &&
            std::isfinite(euler.Pitch()) && std::isfinite(gyro.y()) &&
            std::isfinite(gyro.z()))
        {
          const float inv_n = 1.0f / std::sqrt(n2);
          TxPacket pkt{};
          pkt.head[0] = HEAD_0;
          pkt.head[1] = HEAD_1;
          pkt.mode = ((cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                      cmd_.GetAIGimbalStatus())
                         ? 1U
                         : 0U;
          pkt.q[0] = quat.w() * inv_n;
          pkt.q[1] = quat.x() * inv_n;
          pkt.q[2] = quat.y() * inv_n;
          pkt.q[3] = quat.z() * inv_n;
          pkt.yaw = std::remainderf(euler.Yaw() - param_.yaw_offset_rad,
                                    static_cast<float>(LibXR::TWO_PI));
          pkt.yaw_velocity = gyro.z();
          pkt.pitch = euler.Pitch();
          pkt.pitch_velocity = gyro.y();
          pkt.bullet_speed = param_.bullet_speed;
          pkt.bullet_count = bullet_count;
          pkt.crc16 = LibXR::CRC16::Calculate(&pkt, sizeof(TxPacket) - 2U);

          if (uart_.write_port_ != nullptr && uart_.write_port_->Writable())
          {
            if (uart_.Write({&pkt, sizeof(TxPacket)}, write_op) == LibXR::ErrorCode::OK)
            {
              ++tx_sent_count_;
            }
            else
            {
              ++tx_drop_count_;
            }
          }
          else
          {
            ++tx_drop_count_;
          }
        }
      }

      LibXR::Thread::SleepUntil(last_wake, param_.tx_period_ms);
    }
  }

  LibXR::UART& uart_;
  CMD& cmd_;
  Param param_;

  LibXR::Mutex state_mutex_;
  bool neck_extended_ = false;
  bool has_valid_target_ = false;
  LibXR::MillisecondTimestamp last_valid_rx_ms_ = 0;

  std::array<uint8_t, RX_CACHE_CAP> rx_cache_{};
  size_t rx_cache_len_ = 0U;

  uint32_t rx_valid_count_ = 0U;
  uint32_t rx_crc_err_count_ = 0U;
  uint32_t tx_sent_count_ = 0U;
  uint32_t tx_drop_count_ = 0U;

  LibXR::Semaphore rx_sem_;
  LibXR::Thread rx_thread_;
  LibXR::Thread tx_thread_;
};
