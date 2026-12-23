#include "application.h"

#include <Arduino.h>

#include "config.h"
#include "esp_sleep.h"

namespace rt95 {

void Application::setup() {
    power_.begin();

    display_.begin();

    Serial.begin(115200);
    Serial.setTimeout(50);
    delay(1500);

    Serial.println();
    Serial.println("==============================");
    Serial.println(" RT95 Protocol Analyzer");
    Serial.println(" Heltec WiFi LoRa 32 V3");
    Serial.println("==============================");

    const uint32_t wakeupCauses =
        esp_sleep_get_wakeup_causes();
    if ((wakeupCauses &
         static_cast<uint32_t>(ESP_SLEEP_WAKEUP_EXT0)) != 0) {
        Serial.println("Wake-up detected: PRG button.");
    }

    systemStatus_ = "INITIALISING";
    display_.update(
        capture_.status(),
        systemStatus_,
        lastError_);

    Serial.println("Initialising RMT receiver...");

    const esp_err_t result = capture_.begin();
    if (result != ESP_OK) {
        Serial.printf(
            "RMT receiver initialization failed: %s\n",
            esp_err_to_name(result));
        snprintf(
            lastError_,
            sizeof(lastError_),
            "RMT FAILED");
        systemStatus_ = "ERROR";
        display_.update(
            capture_.status(),
            systemStatus_,
            lastError_);
        return;
    }

    systemStatus_ = "READY";

    Serial.println("RMT receiver ready.");
    Serial.printf(
        "Capture GPIO: GPIO%u\n",
        static_cast<unsigned>(config::CaptureGpio));
    Serial.println("Resolution: 1 MHz (1 us)");
    Serial.println();
    Serial.println("Type HELP for available commands.");

    display_.update(
        capture_.status(),
        systemStatus_,
        lastError_);
}

void Application::loop() {
    power_.update(capture_, display_);

    if (capture_.updateSessionDeadline()) {
        Serial.println(
            "Capture session complete. Queued frames may follow.");
    }

    const CaptureStatus status = capture_.status();
    if (status.error != ESP_OK &&
        !receiverErrorReported_) {
        Serial.printf(
            "RMT receive error: %s\n",
            esp_err_to_name(status.error));
        snprintf(lastError_, sizeof(lastError_), "RX FAILED");
        systemStatus_ = "ERROR";
        receiverErrorReported_ = true;
    }

    if (status.totalDropped != reportedDropped_) {
        Serial.printf(
            "WARNING: %lu captured frame(s) dropped: output buffers full.\n",
            static_cast<unsigned long>(
                status.totalDropped - reportedDropped_));
        reportedDropped_ = status.totalDropped;
    }

    commands_.process(
        capture_,
        power_,
        display_,
        systemStatus_);
    capture_.processCompleted();
    const CaptureStatus updatedStatus = capture_.status();
    display_.update(
        updatedStatus,
        systemStatus_,
        lastError_);

    delay(1);
}

} // namespace rt95
