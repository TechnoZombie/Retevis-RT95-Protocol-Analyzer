#include "capture.h"

#include <Arduino.h>
#include <cstring>

#include "config.h"
#include "esp_timer.h"

namespace rt95 {

CaptureController::CaptureController() = default;

esp_err_t CaptureController::begin() {
    rmt_rx_channel_config_t channelConfig = {};
    channelConfig.gpio_num = config::CaptureGpio;
    channelConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    channelConfig.resolution_hz = config::RmtResolutionHz;
    channelConfig.mem_block_symbols = config::SymbolBufferSize;
    channelConfig.flags.invert_in = false;
    channelConfig.flags.with_dma = false;

    esp_err_t result = rmt_new_rx_channel(&channelConfig, &rxChannel_);
    if (result != ESP_OK) {
        receiverError_ = result;
        return result;
    }

    rmt_rx_event_callbacks_t callbacks = {};
    callbacks.on_recv_done = onReceiveDone;
    result = rmt_rx_register_event_callbacks(
        rxChannel_,
        &callbacks,
        this);
    if (result != ESP_OK) {
        receiverError_ = result;
        rmt_del_channel(rxChannel_);
        rxChannel_ = nullptr;
        return result;
    }

    result = rmt_enable(rxChannel_);
    if (result != ESP_OK) {
        receiverError_ = result;
        rmt_del_channel(rxChannel_);
        rxChannel_ = nullptr;
        return result;
    }

    freeBuffers_ = xQueueCreate(
        config::CaptureBufferCount - 1,
        sizeof(size_t));
    completedBuffers_ = xQueueCreate(
        config::CaptureBufferCount - 1,
        sizeof(size_t));
    receiverReady_ = xQueueCreate(1, sizeof(bool));

    if (freeBuffers_ == nullptr ||
        completedBuffers_ == nullptr ||
        receiverReady_ == nullptr) {
        if (freeBuffers_ != nullptr) {
            vQueueDelete(freeBuffers_);
            freeBuffers_ = nullptr;
        }
        if (completedBuffers_ != nullptr) {
            vQueueDelete(completedBuffers_);
            completedBuffers_ = nullptr;
        }
        if (receiverReady_ != nullptr) {
            vQueueDelete(receiverReady_);
            receiverReady_ = nullptr;
        }
        rmt_disable(rxChannel_);
        rmt_del_channel(rxChannel_);
        rxChannel_ = nullptr;
        return ESP_ERR_NO_MEM;
    }

    for (size_t i = 1; i < config::CaptureBufferCount; ++i) {
        xQueueSend(freeBuffers_, &i, 0);
    }

    portENTER_CRITICAL(&captureMux_);
    receiverRunning_ = true;
    portEXIT_CRITICAL(&captureMux_);

    if (xTaskCreate(
            receiverTask,
            "rmt_receiver",
            4096,
            this,
            2,
            nullptr) != pdPASS) {
        portENTER_CRITICAL(&captureMux_);
        receiverRunning_ = false;
        portEXIT_CRITICAL(&captureMux_);

        vQueueDelete(receiverReady_);
        receiverReady_ = nullptr;
        vQueueDelete(freeBuffers_);
        freeBuffers_ = nullptr;
        vQueueDelete(completedBuffers_);
        completedBuffers_ = nullptr;
        rmt_disable(rxChannel_);
        rmt_del_channel(rxChannel_);
        rxChannel_ = nullptr;
        return ESP_ERR_NO_MEM;
    }

    bool ready = false;
    xQueueReceive(receiverReady_, &ready, portMAX_DELAY);
    if (!ready) {
        portENTER_CRITICAL(&captureMux_);
        receiverRunning_ = false;
        portEXIT_CRITICAL(&captureMux_);
        return receiverError_;
    }

    return ESP_OK;
}

bool CaptureController::start(uint32_t durationMs) {
    const int64_t now = esp_timer_get_time();

    portENTER_CRITICAL(&captureMux_);
    const bool alreadyCapturing =
        capturing_ && now < captureDeadlineUs_;
    const bool running = receiverRunning_;
    if (!alreadyCapturing && running) {
        ++captureSession_;
        if (captureSession_ == 0) {
            ++captureSession_;
        }
        capturing_ = true;
        capturedPackets_ = 0;
        droppedPackets_ = 0;
        fullBuffers_ = 0;
        capturedSymbols_ = 0;
        captureDeadlineUs_ =
            now + static_cast<int64_t>(durationMs) * 1000;
    }
    const uint32_t session = captureSession_;
    portEXIT_CRITICAL(&captureMux_);

    if (alreadyCapturing) {
        Serial.println("A capture session is already running.");
        return false;
    }
    if (!running) {
        Serial.println(
            "Cannot start capture: RMT receiver is not running.");
        return false;
    }

    Serial.printf(
        "\nCapture session %lu started for %lu ms\n",
        static_cast<unsigned long>(session),
        static_cast<unsigned long>(durationMs));
    return true;
}

void CaptureController::stop() {
    portENTER_CRITICAL(&captureMux_);
    capturing_ = false;
    portEXIT_CRITICAL(&captureMux_);
}

bool CaptureController::updateSessionDeadline() {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&captureMux_);
    const bool sessionComplete =
        capturing_ && now >= captureDeadlineUs_;
    if (sessionComplete) {
        capturing_ = false;
    }
    portEXIT_CRITICAL(&captureMux_);
    return sessionComplete;
}

CaptureStatus CaptureController::status() {
    portENTER_CRITICAL(&captureMux_);
    CaptureStatus status = {
        rxArmed_,
        receiverRunning_,
        capturing_,
        receiverError_,
        capturedPackets_,
        droppedPackets_,
        totalDroppedPackets_,
        fullBuffers_,
        capturedSymbols_
    };
    portEXIT_CRITICAL(&captureMux_);
    return status;
}

bool CaptureController::armReceiver(size_t bufferIndex) {
    rmt_receive_config_t receiveConfig = {};
    receiveConfig.signal_range_min_ns = config::MinPulseNs;
    receiveConfig.signal_range_max_ns = config::MaxIdleNs;

    portENTER_CRITICAL(&captureMux_);
    rxArmed_ = true;
    portEXIT_CRITICAL(&captureMux_);

    const esp_err_t result = rmt_receive(
        rxChannel_,
        captureBuffers_[bufferIndex].symbols,
        sizeof(captureBuffers_[bufferIndex].symbols),
        &receiveConfig);

    if (result != ESP_OK) {
        portENTER_CRITICAL(&captureMux_);
        rxArmed_ = false;
        receiverRunning_ = false;
        receiverError_ = result;
        capturing_ = false;
        portEXIT_CRITICAL(&captureMux_);
        return false;
    }

    return true;
}

bool IRAM_ATTR CaptureController::onReceiveDone(
    rmt_channel_handle_t,
    const rmt_rx_done_event_data_t* eventData,
    void* userData) {
    auto* controller =
        static_cast<CaptureController*>(userData);
    if (controller == nullptr) {
        return false;
    }

    portENTER_CRITICAL_ISR(&controller->captureMux_);
    const int64_t completedAtUs = esp_timer_get_time();
    controller->receiveEvent_.count = eventData->num_symbols;
    controller->receiveEvent_.completedAtUs = completedAtUs;
    controller->receiveEvent_.session =
        controller->capturing_ &&
                completedAtUs < controller->captureDeadlineUs_
            ? controller->captureSession_
            : 0;
    controller->rxArmed_ = false;
    portEXIT_CRITICAL_ISR(&controller->captureMux_);

    BaseType_t taskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(
        controller->receiverTaskHandle_,
        &taskWoken);
    return taskWoken == pdTRUE;
}

void CaptureController::receiverTask(void* parameter) {
    auto* controller =
        static_cast<CaptureController*>(parameter);
    size_t activeBuffer = 0;
    controller->receiverTaskHandle_ =
        xTaskGetCurrentTaskHandle();

    bool ready = controller->armReceiver(activeBuffer);
    xQueueSend(
        controller->receiverReady_,
        &ready,
        portMAX_DELAY);
    if (!ready) {
        vTaskDelete(nullptr);
        return;
    }

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        portENTER_CRITICAL(&controller->captureMux_);
        ReceiveEvent event = controller->receiveEvent_;
        portEXIT_CRITICAL(&controller->captureMux_);

        if (event.session != 0 && event.count > 0) {
            size_t nextBuffer;
            bool queued = false;

            if (xQueueReceive(
                    controller->freeBuffers_,
                    &nextBuffer,
                    0) == pdTRUE) {
                CaptureBuffer& buffer =
                    controller->captureBuffers_[activeBuffer];
                buffer.count = event.count;
                buffer.completedAtUs = event.completedAtUs;
                buffer.session = event.session;

                if (xQueueSend(
                        controller->completedBuffers_,
                        &activeBuffer,
                        0) == pdTRUE) {
                    activeBuffer = nextBuffer;
                    queued = true;
                } else {
                    xQueueSend(
                        controller->freeBuffers_,
                        &nextBuffer,
                        0);
                }
            }

            portENTER_CRITICAL(&controller->captureMux_);
            if (!queued) {
                ++controller->totalDroppedPackets_;
            }
            if (event.session == controller->captureSession_) {
                controller->capturedSymbols_ = event.count;
                if (queued) {
                    ++controller->capturedPackets_;
                    if (event.count >= config::SymbolBufferSize) {
                        ++controller->fullBuffers_;
                    }
                } else {
                    ++controller->droppedPackets_;
                }
            }
            portEXIT_CRITICAL(&controller->captureMux_);
        }

        if (!controller->armReceiver(activeBuffer)) {
            vTaskDelete(nullptr);
            return;
        }
    }
}

void CaptureController::printCapture(
    const CaptureBuffer& capture) const {
    Serial.printf(
        "\n--- Session %lu: %u symbols, completed at %lld us%s ---\n",
        static_cast<unsigned long>(capture.session),
        static_cast<unsigned>(capture.count),
        static_cast<long long>(capture.completedAtUs),
        capture.count >= config::SymbolBufferSize
            ? ", possibly truncated"
            : "");

    for (size_t i = 0; i < capture.count; ++i) {
        const rmt_symbol_word_t& symbol =
            capture.symbols[i];
        Serial.printf(
            "%03u | %s %lu us | %s %lu us\n",
            static_cast<unsigned>(i),
            symbol.level0 ? "HIGH" : "LOW",
            static_cast<unsigned long>(symbol.duration0),
            symbol.level1 ? "HIGH" : "LOW",
            static_cast<unsigned long>(symbol.duration1));
    }

    Serial.println("--- End capture ---\n");
}

void CaptureController::processCompleted() {
    size_t bufferIndex;
    if (completedBuffers_ == nullptr ||
        xQueueReceive(
            completedBuffers_,
            &bufferIndex,
            0) != pdTRUE) {
        return;
    }

    printCapture(captureBuffers_[bufferIndex]);
    if (xQueueSend(freeBuffers_, &bufferIndex, 0) != pdTRUE) {
        Serial.println(
            "ERROR: Could not return capture buffer.");
    }
}

} // namespace rt95
