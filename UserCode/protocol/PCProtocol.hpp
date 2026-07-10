/**
 * @file    PCProtocol.hpp
 * @author  syhanjin
 * @date    2026-04-10
 */
#pragma once

#include "PCCommandDef.hpp"
#include "IChassisDef.hpp"
#include "RingBuffer.hpp"
#include "UartRxSync.hpp"
#include "cmsis_os2.h"
#include "sync/Clock.hpp"
#include "watchdog.hpp"
#include <array>

namespace Protocol
{

class PCProtocol;

struct Frame
{
    PCProtocol*                protocol{};
    bool                       from_main_protocol{ false };
    uint32_t                   rx_timestamp{};
    PCCommand                  cmd{};
    std::array<uint8_t, 2 * 6> data{};
    uint32_t                   tx_timestamp{};
    uint16_t                   crc16{};
};

constexpr uint32_t MaxPCProtocolCount = 2;

class PCProtocol final : public protocol::UartRxSync<HeaderLen, FrameLen>
{
public:
    explicit PCProtocol(UART_HandleTypeDef* huart, bool is_main_protocol = false);

    [[nodiscard]] float transitionDelayMS() const
    {
        return static_cast<float>(FrameLen) * 10.0f * 1000.0f /
               static_cast<float>(huart()->Init.BaudRate);
    }

    [[nodiscard]] bool isMainProtocol() const { return is_main_protocol_; }

    bool transmitFeedbackFrame(const std::array<uint8_t, FeedbackFrameLen>& frame);
    void transmitIdentifyByte();
    void transmitTaskStep(const std::array<uint8_t, FeedbackFrameLen>& feedback_frame);
    void queuePriorityFeedbackFrame(const std::array<uint8_t, FeedbackFrameLen>& frame);

    void transmitCallback();

    bool startTransmit();

    void errorHandler();

protected:
    static constexpr std::array<uint8_t, HeaderLen> HEADER = { 0xAA, 0xBB };

    [[nodiscard]] const std::array<uint8_t, HeaderLen>& header() const override { return HEADER; }

    bool decode(const uint8_t data[PayloadLen]) override;

    [[nodiscard]] uint32_t timeout() const override { return 500; }

private:
    enum class TxState
    {
        Stopped,
        DMAActive,
        Idle,
    };

    using FeedbackFrame = std::array<uint8_t, FeedbackFrameLen>;

    static constexpr uint32_t PriorityFeedbackQueueCapacity        = 16U;
    static constexpr uint32_t PriorityFeedbackQueueStorageCapacity = PriorityFeedbackQueueCapacity + 1U;

    bool transmitPendingPriorityFeedbackFrame();

    volatile TxState tx_state_{ TxState::Stopped };

    bool is_main_protocol_{ false };

    libs::RingBuffer<FeedbackFrame, PriorityFeedbackQueueStorageCapacity> priority_feedback_queue_{};
    FeedbackFrame priority_feedback_tx_frame_{};

    std::array<uint8_t, 1> identify_tx_buffer_{ IdentifyInitByte };

    osMutexId_t priority_feedback_lock_{};

    static constexpr uint32_t TxTimeoutTicks = 5;
    service::Watchdog tx_watchdog_{};
#ifdef DEBUG
    uint32_t tx_timeout_cnt_{0};
    uint32_t tx_fail_cnt_{0};
#endif
};

/// 当前工程的 Main PCProtocol。
/// 兼容旧入口名：`pc_rx` 始终指向 main protocol。
inline PCProtocol* pc_rx{};

[[nodiscard]] const Sync::Clock& clock();

bool isPcLocalizationConnected();
bool isUpperHostIdentified();
bool latestLidarPosture(chassis::Posture& posture, uint32_t& timestamp);

void init();

} // namespace Protocol
