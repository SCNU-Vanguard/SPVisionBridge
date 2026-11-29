#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: SP 视觉 USB CDC 协议桥接模块：43B 上行 / 29B 下行 CRC16 解包并原子写入 CMD::FeedAI / SP vision USB CDC protocol bridge Module
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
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

struct SPVisionBridgeParam
{
  float bullet_speed = 22.9f;
  float yaw_offset_rad = 0.0f;  ///< BMI088 已通过 rotation 旋正时保持 0
  float yaw_abs_max = 6.28318530718f;
  float pitch_abs_max = 1.57079632679f;
  uint32_t tx_period_ms = 5U;
  uint32_t link_timeout_ms = 100U;

  const char* quat_topic = "gimbal_quat";
  const char* euler_topic = "gimbal_euler";
  const char* gyro_topic = "gimbal_gyro";
  const char* bullet_count_topic = "launcher_bullet_count";
  const char* neck_ext_topic = "neck_extended";

  LibXR::Thread::Priority rx_priority = LibXR::Thread::Priority::HIGH;
  LibXR::Thread::Priority tx_priority = LibXR::Thread::Priority::MEDIUM;
};

/**
 * @brief SP 视觉 USB CDC 双向协议桥接模块。
 *        替代 SharedTopic + SharedTopicClient，规避 HostData 零值离线判定缺陷。
 */
class SPVisionBridge
{
 public:
  using Param = SPVisionBridgeParam;

  struct __attribute__((packed)) TxPacket
  {
    uint8_t head[2];
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_velocity;
    float pitch;
    float pitch_velocity;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t crc16;
  };

  struct __attribute__((packed)) RxPacket
  {
    uint8_t head[2];
    uint8_t mode;
    float yaw;
    float yaw_velocity;
    float yaw_acceleration;
    float pitch;
    float pitch_velocity;
    float pitch_acceleration;
    uint16_t crc16;
  };

  static_assert(sizeof(TxPacket) == 43U, "SP TxPacket size must be 43 bytes");
  static_assert(sizeof(RxPacket) == 29U, "SP RxPacket size must be 29 bytes");

  SPVisionBridge(LibXR::UART& uart, CMD& cmd, uint32_t task_stack_depth = 2048U,
                 const Param& param = Param{})
      : uart_(uart), cmd_(cmd), param_(param)
  {
    const uint8_t crc_init = 0U;
    static_cast<void>(LibXR::CRC16::Calculate(&crc_init, 0U));

    rx_thread_.Create(this, RxThreadFunc, "SPVisionRx", task_stack_depth,
                      param_.rx_priority);
    tx_thread_.Create(this, TxThreadFunc, "SPVisionTx", task_stack_depth,
                      param_.tx_priority);
  }

  uint32_t GetRxValidCount() const { return rx_valid_count_; }
  uint32_t GetRxCrcErrorCount() const { return rx_crc_err_count_; }
  uint32_t GetTxSentCount() const { return tx_sent_count_; }
  uint32_t GetTxDropCount() const { return tx_drop_count_; }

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
    const bool keep_s =
        (rx_cache_len_ > 0U) && (rx_cache_[rx_cache_len_ - 1U] == HEAD_0);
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
    const bool mode_active =
        (pkt.mode == RX_MODE_AIM) || (pkt.mode == RX_MODE_FIRE);
    const bool values_valid =
        std::isfinite(pkt.yaw) && std::isfinite(pkt.pitch) &&
        std::isfinite(pkt.yaw_velocity) && std::isfinite(pkt.pitch_velocity) &&
        std::isfinite(pkt.yaw_acceleration) &&
        std::isfinite(pkt.pitch_acceleration) &&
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
      ai_cmd.gimbal.yaw = std::remainderf(
          pkt.yaw + param_.yaw_offset_rad, static_cast<float>(LibXR::TWO_PI));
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
        if (rx_cache_[head_idx] == HEAD_0 &&
            rx_cache_[head_idx + 1U] == HEAD_1)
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
          const size_t copy_len =
              std::min(avail - offset, RX_CACHE_CAP - rx_cache_len_);
          std::memcpy(rx_cache_.data() + rx_cache_len_, chunk.data() + offset,
                      copy_len);
          rx_cache_len_ += copy_len;
          offset += copy_len;
          ParseCache();
        }
      }
    }
  }

  void RunTxLoop()
  {
    LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>> quat_suber(
        param_.quat_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        param_.euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        param_.gyro_topic);
    LibXR::Topic::ASyncSubscriber<uint16_t> bullet_suber(
        param_.bullet_count_topic);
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
            ((now_ms - last_valid_rx_ms_).ToMillisecond() >
             param_.link_timeout_ms);
        if (timed_out || (has_valid_target_ && !neck_extended_))
        {
          has_valid_target_ = false;
          PublishOfflineToCmd();
        }
      }

      if (has_imu)
      {
        const float n2 = quat.w() * quat.w() + quat.x() * quat.x() +
                         quat.y() * quat.y() + quat.z() * quat.z();
        if (std::isfinite(n2) && n2 > 1.0e-12f && std::isfinite(euler.Yaw()) &&
            std::isfinite(euler.Pitch()) && std::isfinite(gyro.y()) &&
            std::isfinite(gyro.z()))
        {
          const float inv_n = 1.0f / std::sqrt(n2);
          TxPacket pkt{};
          pkt.head[0] = HEAD_0;
          pkt.head[1] = HEAD_1;
          pkt.mode =
              ((cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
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
            if (uart_.Write({&pkt, sizeof(TxPacket)}, write_op) ==
                LibXR::ErrorCode::OK)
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
