#include "serial_commands.h"

#include <Arduino.h>

#include "config.h"

namespace rt95 {

void SerialCommands::process(
    CaptureController& capture,
    PowerController& power,
    Display& display,
    const char* systemStatus) {
    if (!Serial.available()) {
        return;
    }

    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();

    if (command.length() == 0) {
        return;
    }

    if (command == "CAPTURE") {
        capture.start(config::DefaultCaptureMs);
    } else if (command.startsWith("CAPTURE ")) {
        const char* value = command.c_str() + 8;
        char* end = nullptr;
        const unsigned long duration =
            strtoul(value, &end, 10);

        if (*value >= '0' && *value <= '9' &&
            *end == '\0' &&
            duration > 0 &&
            duration <= 60000) {
            capture.start(static_cast<uint32_t>(duration));
        } else {
            Serial.println("Duration must be 1-60000 ms.");
        }
    } else if (command == "STOP") {
        capture.stop();
        Serial.println(
            "Capture session stopped. Queued frames may follow.");
    } else if (command == "STATUS") {
        const CaptureStatus status = capture.status();
        Serial.printf(
            "System: %s | Capturing: %s | Receiver running: %s "
            "| Armed: %s | Frames queued: %lu | Dropped: %lu "
            "| Full buffers: %lu | Last symbols: %u\n",
            systemStatus,
            status.active ? "YES" : "NO",
            status.running ? "YES" : "NO",
            status.armed ? "YES" : "NO",
            static_cast<unsigned long>(status.packets),
            static_cast<unsigned long>(status.dropped),
            static_cast<unsigned long>(status.full),
            static_cast<unsigned>(status.symbols));
    } else if (command == "HELP") {
        Serial.println("Available commands:");
        Serial.println("  CAPTURE       - Capture for 5 seconds");
        Serial.println("  CAPTURE 10000 - Capture for 10 seconds");
        Serial.println("  STOP          - Stop capture session");
        Serial.println("  STATUS        - Show system status");
        Serial.println("  SLEEP         - Enter deep sleep");
        Serial.println("  HELP          - Show commands");
    } else if (command == "SLEEP") {
        power.enterDeepSleep(capture, display);
    } else {
        Serial.println("Unknown command. Type HELP.");
    }
}

} // namespace rt95
