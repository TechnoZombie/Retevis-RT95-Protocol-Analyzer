#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/rmt_rx.h"
#include "esp_err.h"

namespace rt95 {

inline constexpr size_t KSymbolBufferSize = 128;
inline constexpr size_t KCaptureBufferCount = 4;

struct CaptureBuffer {
    rmt_symbol_word_t symbols[KSymbolBufferSize]{};
    size_t count = 0;
    int64_t completedAtUs = 0;
    uint32_t session = 0;
};

struct CaptureStatus {
    bool armed = false;
    bool running = false;
    bool active = false;
    esp_err_t error = ESP_OK;
    uint32_t packets = 0;
    uint32_t dropped = 0;
    uint32_t totalDropped = 0;
    uint32_t full = 0;
    size_t symbols = 0;
};

class CaptureController {
public:
    CaptureController();

    esp_err_t begin();
    void stop();
    bool start(uint32_t durationMs);
    bool updateSessionDeadline();
    void processCompleted();

    CaptureStatus status();

private:
    struct ReceiveEvent {
        size_t count = 0;
        int64_t completedAtUs = 0;
        uint32_t session = 0;
    };

    static bool IRAM_ATTR onReceiveDone(
        rmt_channel_handle_t channel,
        const rmt_rx_done_event_data_t* eventData,
        void* userData);
    static void receiverTask(void* parameter);

    bool armReceiver(size_t bufferIndex);
    void printCapture(const CaptureBuffer& capture) const;

    rmt_channel_handle_t rxChannel_ = nullptr;
    CaptureBuffer captureBuffers_[KCaptureBufferCount]{};
    QueueHandle_t freeBuffers_ = nullptr;
    QueueHandle_t completedBuffers_ = nullptr;
    QueueHandle_t receiverReady_ = nullptr;
    TaskHandle_t receiverTaskHandle_ = nullptr;
    portMUX_TYPE captureMux_ = portMUX_INITIALIZER_UNLOCKED;

    ReceiveEvent receiveEvent_{};
    bool rxArmed_ = false;
    bool receiverRunning_ = false;
    esp_err_t receiverError_ = ESP_OK;
    bool capturing_ = false;
    int64_t captureDeadlineUs_ = 0;
    uint32_t captureSession_ = 0;
    uint32_t capturedPackets_ = 0;
    uint32_t droppedPackets_ = 0;
    uint32_t totalDroppedPackets_ = 0;
    uint32_t fullBuffers_ = 0;
    size_t capturedSymbols_ = 0;
};

} // namespace rt95
