#include "power.h"

#include <Arduino.h>

#include "config.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"

namespace rt95 {

void PowerController::begin() {
    gpio_deep_sleep_hold_dis();
    gpio_hold_dis(config::VextControlGpio);
    rtc_gpio_deinit(config::PrgGpio);

    pinMode(
        static_cast<int>(config::PrgGpio),
        INPUT_PULLUP);
    buttonArmed_ =
        digitalRead(static_cast<int>(config::PrgGpio)) == HIGH;
}

void PowerController::update(
    CaptureController& capture,
    Display& display) {
    const bool pressed =
        digitalRead(static_cast<int>(config::PrgGpio)) == LOW;

    if (!buttonArmed_) {
        if (!pressed) {
            buttonArmed_ = true;
        }
        return;
    }

    if (pressed) {
        if (!buttonPressed_) {
            buttonPressed_ = true;
            buttonPressStartMs_ = millis();
        } else if (
            millis() - buttonPressStartMs_ >= config::PrgHoldMs) {
            buttonArmed_ = false;
            buttonPressed_ = false;

            Serial.println(
                "PRG long press detected. Release button to sleep.");

            while (digitalRead(
                       static_cast<int>(config::PrgGpio)) == LOW) {
                delay(10);
            }

            enterDeepSleep(capture, display);
        }
    } else {
        buttonPressed_ = false;
    }
}

void PowerController::enterDeepSleep(
    CaptureController& capture,
    Display& display) {
    Serial.println();
    Serial.println("Preparing to enter deep sleep...");

    capture.stop();

    rtc_gpio_init(config::PrgGpio);
    rtc_gpio_set_direction(
        config::PrgGpio,
        RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(config::PrgGpio);
    rtc_gpio_pulldown_dis(config::PrgGpio);

    const esp_err_t result =
        esp_sleep_enable_ext0_wakeup(
            config::PrgGpio,
            0);
    if (result != ESP_OK) {
        Serial.printf(
            "Could not configure wake-up: %s\n",
            esp_err_to_name(result));
        rtc_gpio_deinit(config::PrgGpio);
        return;
    }

    Serial.println("Wake-up source: PRG button (GPIO0)");
    Serial.println("OLED and Vext power will be disabled.");
    Serial.println("Entering deep sleep...");

    display.powerSave();
    delay(50);

    digitalWrite(
        static_cast<int>(config::VextControlGpio),
        HIGH);
    gpio_hold_en(config::VextControlGpio);
    gpio_deep_sleep_hold_en();

    Serial.flush();
    delay(50);
    esp_deep_sleep_start();

    while (true) {
        delay(1000);
    }
}

} // namespace rt95
