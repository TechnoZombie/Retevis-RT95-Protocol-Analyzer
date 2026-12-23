#include "display.h"

#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <cstring>

#include "config.h"

namespace rt95 {

namespace {

U8G2_SSD1306_128X64_NONAME_F_HW_I2C Oled(
    U8G2_R0,
    U8X8_PIN_NONE);

} // namespace

void Display::begin() {
    pinMode(
        static_cast<int>(config::VextControlGpio),
        OUTPUT);
    digitalWrite(
        static_cast<int>(config::VextControlGpio),
        LOW);
    delay(50);

    pinMode(config::OledRst, OUTPUT);
    digitalWrite(config::OledRst, LOW);
    delay(20);
    digitalWrite(config::OledRst, HIGH);
    delay(20);

    Wire.begin(config::OledSda, config::OledScl);
    Oled.setI2CAddress(0x3C * 2);
    Oled.begin();

    Oled.clearBuffer();
    Oled.setFont(u8g2_font_6x10_tf);
    Oled.drawStr(0, 15, "RT95 ANALYZER");
    Oled.drawStr(0, 32, "Display started");
    Oled.sendBuffer();

    ready_ = true;
}

void Display::update(
    const CaptureStatus& captureStatus,
    const char* systemStatus,
    const char* lastError) {
    if (!ready_) {
        return;
    }

    if (millis() - lastUpdateMs_ < config::DisplayUpdateMs) {
        return;
    }
    lastUpdateMs_ = millis();

    Oled.clearBuffer();
    char line[32];

    Oled.setFont(u8g2_font_6x10_tf);
    Oled.drawStr(0, 10, "RT95 ANALYZER");
    Oled.drawHLine(0, 13, 128);

    Oled.setFont(u8g2_font_5x7_tf);

    snprintf(line, sizeof(line), "SYS: %s", systemStatus);
    Oled.drawStr(0, 22, line);

    snprintf(
        line,
        sizeof(line),
        "RMT: %s",
        captureStatus.armed ? "ARMED" : "IDLE");
    Oled.drawStr(0, 32, line);

    snprintf(
        line,
        sizeof(line),
        "CAP: %s",
        captureStatus.active ? "ACTIVE" : "IDLE");
    Oled.drawStr(0, 42, line);

    if (strcmp(lastError, "NONE") != 0) {
        snprintf(line, sizeof(line), "ERR: %s", lastError);
    } else {
        snprintf(
            line,
            sizeof(line),
            "PKT: %lu SYM: %u",
            static_cast<unsigned long>(captureStatus.packets),
            static_cast<unsigned>(captureStatus.symbols));
    }
    Oled.drawStr(0, 52, line);

    const uint32_t uptime = millis() / 1000;
    const uint32_t hours = uptime / 3600;
    const uint32_t minutes = (uptime / 60) % 60;
    const uint32_t seconds = uptime % 60;

    snprintf(
        line,
        sizeof(line),
        "UP: %02lu:%02lu:%02lu",
        static_cast<unsigned long>(hours),
        static_cast<unsigned long>(minutes),
        static_cast<unsigned long>(seconds));
    Oled.drawStr(0, 62, line);

    Oled.sendBuffer();
}

void Display::powerSave() {
    if (ready_) {
        Oled.setPowerSave(1);
    }
}

bool Display::ready() const {
    return ready_;
}

} // namespace rt95
