
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

#include "driver/rmt_rx.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"

// ==================================================
// RT95 Protocol Analyzer
// Hardware: Heltec WiFi LoRa 32 V3 (ESP32-S3)
// Framework: Arduino / ESP32 Core 3.x
// ==================================================

// --------------------------------------------------
// RMT configuration
// --------------------------------------------------

static constexpr gpio_num_t CAPTURE_GPIO = GPIO_NUM_4;

static constexpr uint32_t RMT_RESOLUTION_HZ = 1000000;
static constexpr uint32_t MIN_PULSE_NS = 1000;
static constexpr uint32_t MAX_IDLE_NS = 2000000;

static constexpr size_t SYMBOL_BUFFER_SIZE = 128;

static constexpr uint32_t DEFAULT_CAPTURE_MS = 5000;

static rmt_channel_handle_t rxChannel = nullptr;

static rmt_symbol_word_t symbolBuffer[SYMBOL_BUFFER_SIZE];

// --------------------------------------------------
// Capture state
// --------------------------------------------------

static volatile bool captureComplete = false;
static volatile size_t capturedSymbols = 0;
static volatile bool rxArmed = false;

static bool capturing = false;

static uint32_t captureDeadline = 0;
static uint32_t capturedPackets = 0;

// --------------------------------------------------
// Heltec V3 hardware pins
// --------------------------------------------------

static constexpr int OLED_SDA = 17;
static constexpr int OLED_SCL = 18;
static constexpr int OLED_RST = 21;

static constexpr gpio_num_t VEXT_CTRL_GPIO = GPIO_NUM_36;
static constexpr gpio_num_t PRG_GPIO = GPIO_NUM_0;

// Vext is active LOW:
// LOW  = external power ON
// HIGH = external power OFF

// --------------------------------------------------
// OLED configuration
// --------------------------------------------------

static constexpr uint32_t DISPLAY_UPDATE_MS = 250;

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0,
    U8X8_PIN_NONE
);

static bool displayReady = false;
static uint32_t lastDisplayUpdate = 0;

static const char* systemStatus = "BOOTING";
static char lastError[24] = "NONE";

static constexpr uint32_t PRG_HOLD_MS = 2000;

// --------------------------------------------------
// Physical buttons
// --------------------------------------------------
static bool prgButtonArmed = false;
static bool prgButtonPressed = false;
static uint32_t prgButtonPressStart = 0;

// --------------------------------------------------
// Function declarations
// --------------------------------------------------

void initDisplay();
void updateDisplay();

bool armReceiver();

void printCapture(size_t count);
void startCapture(uint32_t durationMs);

void processCommands();
void processCapture();

void enterDeepSleep();

// ==================================================
// OLED DISPLAY
// ==================================================

void initDisplay() {

    // Enable Heltec V3 external power rail.
    pinMode(static_cast<int>(VEXT_CTRL_GPIO), OUTPUT);
    digitalWrite(static_cast<int>(VEXT_CTRL_GPIO), LOW);

    delay(50);

    // Reset OLED.
    pinMode(OLED_RST, OUTPUT);
    digitalWrite(OLED_RST, LOW);
    delay(20);
    digitalWrite(OLED_RST, HIGH);
    delay(20);

    // Initialise I2C.
    Wire.begin(OLED_SDA, OLED_SCL);

    // Initialise SSD1306 OLED at address 0x3C.
    oled.setI2CAddress(0x3C * 2);
    oled.begin();

    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 15, "RT95 ANALYZER");
    oled.drawStr(0, 32, "Display started");
    oled.sendBuffer();

    // Mark display as operational.
    displayReady = true;
}

// --------------------------------------------------
// Update OLED information
// --------------------------------------------------

void updateDisplay() {

    if (!displayReady) {
        return;
    }

    if (millis() - lastDisplayUpdate < DISPLAY_UPDATE_MS) {
        return;
    }

    lastDisplayUpdate = millis();

    oled.clearBuffer();

    char line[32];

    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 10, "RT95 ANALYZER");
    oled.drawHLine(0, 13, 128);

    oled.setFont(u8g2_font_5x7_tf);

    // System status.
    snprintf(
        line,
        sizeof(line),
        "SYS: %s",
        systemStatus
    );

    oled.drawStr(0, 22, line);

    // RMT receiver status.
    snprintf(
        line,
        sizeof(line),
        "RMT: %s",
        rxArmed ? "ARMED" : "IDLE"
    );

    oled.drawStr(0, 32, line);

    // Capture status.
    snprintf(
        line,
        sizeof(line),
        "CAP: %s",
        capturing ? "ACTIVE" : "IDLE"
    );

    oled.drawStr(0, 42, line);

    // Statistics or error.
    if (strcmp(lastError, "NONE") != 0) {

        snprintf(
            line,
            sizeof(line),
            "ERR: %s",
            lastError
        );

    } else {

        snprintf(
            line,
            sizeof(line),
            "PKT: %lu SYM: %u",
            static_cast<unsigned long>(capturedPackets),
            static_cast<unsigned>(capturedSymbols)
        );
    }

    oled.drawStr(0, 52, line);

    // Uptime.
    uint32_t uptime = millis() / 1000;

    uint32_t hours = uptime / 3600;
    uint32_t minutes = (uptime / 60) % 60;
    uint32_t seconds = uptime % 60;

    snprintf(
        line,
        sizeof(line),
        "UP: %02lu:%02lu:%02lu",
        static_cast<unsigned long>(hours),
        static_cast<unsigned long>(minutes),
        static_cast<unsigned long>(seconds)
    );

    oled.drawStr(0, 62, line);

    oled.sendBuffer();
}

// ==================================================
// RMT RECEIVE CALLBACK
// Runs in interrupt context.
// Do not use Serial or OLED here.
// ==================================================

static bool IRAM_ATTR onReceiveDone(
    rmt_channel_handle_t channel,
    const rmt_rx_done_event_data_t *eventData,
    void *userData
) {

    capturedSymbols = eventData->num_symbols;

    captureComplete = true;
    rxArmed = false;

    return false;
}

// ==================================================
// ARM RMT RECEIVER
// ==================================================

bool armReceiver() {

    if (rxArmed || rxChannel == nullptr) {
        return false;
    }

    rmt_receive_config_t receiveConfig = {};

    receiveConfig.signal_range_min_ns = MIN_PULSE_NS;
    receiveConfig.signal_range_max_ns = MAX_IDLE_NS;

    esp_err_t result = rmt_receive(
        rxChannel,
        symbolBuffer,
        sizeof(symbolBuffer),
        &receiveConfig
    );

    if (result != ESP_OK) {

        Serial.printf(
            "RMT receive error: %s\n",
            esp_err_to_name(result)
        );

        snprintf(
            lastError,
            sizeof(lastError),
            "RX FAILED"
        );

        systemStatus = "ERROR";

        return false;
    }

    rxArmed = true;

    return true;
}

// ==================================================
// PRINT CAPTURED DATA
// ==================================================

void printCapture(size_t count) {

    Serial.printf(
        "\n--- Capture: %u symbols ---\n",
        static_cast<unsigned>(count)
    );

    for (size_t i = 0; i < count; i++) {

        const auto &symbol = symbolBuffer[i];

        Serial.printf(
            "%03u | %s %lu us | %s %lu us\n",

            static_cast<unsigned>(i),

            symbol.level0 ? "HIGH" : "LOW",

            static_cast<unsigned long>(symbol.duration0),

            symbol.level1 ? "HIGH" : "LOW",

            static_cast<unsigned long>(symbol.duration1)
        );
    }

    Serial.println("--- End capture ---\n");
}

// ==================================================
// PROCESS COMPLETED RMT RECEPTION
// ==================================================

void processCapture() {

    if (!captureComplete) {
        return;
    }

    captureComplete = false;

    size_t count = capturedSymbols;

    // Count only non-empty receptions.
    if (count > 0) {

        capturedPackets++;

        if (capturing) {
            printCapture(count);
        }
    }

    // Always re-arm receiver.
    armReceiver();
}

// ==================================================
// START CAPTURE SESSION
// ==================================================

void startCapture(uint32_t durationMs) {

    if (capturing) {

        Serial.println(
            "A capture session is already running."
        );

        return;
    }

    capturing = true;

    capturedPackets = 0;
    capturedSymbols = 0;

    captureDeadline = millis() + durationMs;

    Serial.printf(
        "\nCapture started for %lu ms\n",
        static_cast<unsigned long>(durationMs)
    );

    if (!rxArmed) {
        armReceiver();
    }
}

// ==================================================
// DEEP SLEEP
// ==================================================

void enterDeepSleep() {

    Serial.println();
    Serial.println("Preparing to enter deep sleep...");

    // Stop any active capture session.
    capturing = false;

    // Ensure the PRG button is released before
    // configuring it as a wake-up source.
    rtc_gpio_init(PRG_GPIO);
    rtc_gpio_set_direction(
        PRG_GPIO,
        RTC_GPIO_MODE_INPUT_ONLY
    );

    rtc_gpio_pullup_en(PRG_GPIO);
    rtc_gpio_pulldown_dis(PRG_GPIO);

    // Wake when PRG pulls GPIO0 LOW.
    esp_err_t result = esp_sleep_enable_ext0_wakeup(
        PRG_GPIO,
        0
    );

    if (result != ESP_OK) {

        Serial.printf(
            "Could not configure wake-up: %s\n",
            esp_err_to_name(result)
        );

        rtc_gpio_deinit(PRG_GPIO);
        return;
    }

    Serial.println("Wake-up source: PRG button (GPIO0)");
    Serial.println("OLED and Vext power will be disabled.");
    Serial.println("Entering deep sleep...");

    // Turn off OLED controller.
    if (displayReady) {
        oled.setPowerSave(1);
    }

    delay(50);

    // Disable Vext power rail.
    digitalWrite(
        static_cast<int>(VEXT_CTRL_GPIO),
        HIGH
    );

    // Keep Vext OFF throughout deep sleep.
    gpio_hold_en(VEXT_CTRL_GPIO);
    gpio_deep_sleep_hold_en();

    // Make sure messages have been transmitted.
    Serial.flush();

    delay(50);

    // Enter deep sleep.
    esp_deep_sleep_start();

    // Execution should never reach this point.
    while (true) {
        delay(1000);
    }
}

// ==================================================
// PROCESS SERIAL COMMANDS
// ==================================================

// ==================================================
// PRG BUTTON HANDLING
// Long press (2 seconds) enters deep sleep.
// ==================================================

void processPrgButton() {

    bool pressed = digitalRead(
        static_cast<int>(PRG_GPIO)
    ) == LOW;

    // Don't arm until the button has been released.
    if (!prgButtonArmed) {

        if (!pressed) {
            prgButtonArmed = true;
        }

        return;
    }

    if (pressed) {

        if (!prgButtonPressed) {

            prgButtonPressed = true;
            prgButtonPressStart = millis();

         } else if (millis() - prgButtonPressStart >= PRG_HOLD_MS) {
            prgButtonArmed = false;
            prgButtonPressed = false;

            Serial.println("PRG long press detected. Release button to sleep.");

            // Wait until PRG is released.
            while (digitalRead(static_cast<int>(PRG_GPIO)) == LOW) {
                delay(10);
            }

            enterDeepSleep();
        }

    } else {

        prgButtonPressed = false;
    }
}

void processCommands() {

    if (!Serial.available()) {
        return;
    }

    String command = Serial.readStringUntil('\n');

    command.trim();
    command.toUpperCase();

    // Ignore empty input.
    if (command.length() == 0) {
        return;
    }

    if (command == "CAPTURE") {

        startCapture(DEFAULT_CAPTURE_MS);
    }

    else if (command.startsWith("CAPTURE ")) {

        uint32_t duration = command.substring(8).toInt();

        if (duration > 0 && duration <= 60000) {

            startCapture(duration);

        } else {

            Serial.println(
                "Duration must be 1-60000 ms."
            );
        }
    }

    else if (command == "STOP") {

        capturing = false;

        Serial.println(
            "Capture session stopped."
        );
    }

    else if (command == "STATUS") {

        Serial.printf(
            "System: %s | Capturing: %s | Receiver armed: %s | Packets: %lu | Symbols: %u\n",

            systemStatus,

            capturing ? "YES" : "NO",

            rxArmed ? "YES" : "NO",

            static_cast<unsigned long>(capturedPackets),

            static_cast<unsigned>(capturedSymbols)
        );
    }

    else if (command == "HELP") {

        Serial.println("Available commands:");

        Serial.println("  CAPTURE       - Capture for 5 seconds");
        Serial.println("  CAPTURE 10000 - Capture for 10 seconds");
        Serial.println("  STOP          - Stop capture session");
        Serial.println("  STATUS        - Show system status");
        Serial.println("  SLEEP         - Enter deep sleep");
        Serial.println("  HELP          - Show commands");
    }

    else if (command == "SLEEP") {

        enterDeepSleep();
    }

    else {

        Serial.println(
            "Unknown command. Type HELP."
        );
    }
}

// ==================================================
// SETUP
// ==================================================

void setup() {

    // Release GPIO holds left over from deep sleep.
    gpio_deep_sleep_hold_dis();
    gpio_hold_dis(VEXT_CTRL_GPIO);

    // Restore GPIO0 from RTC mode after wake-up.
    rtc_gpio_deinit(PRG_GPIO);

    pinMode(static_cast<int>(PRG_GPIO), INPUT_PULLUP);

// Only arm the button if it is already released.
    prgButtonArmed = digitalRead(
                         static_cast<int>(PRG_GPIO)) == HIGH;

    // Initialise OLED.
    initDisplay();

    // Initialise serial.
    Serial.begin(115200);
    Serial.setTimeout(50);

    delay(1500);

    Serial.println();

    Serial.println("==============================");
    Serial.println(" RT95 Protocol Analyzer");
    Serial.println(" Heltec WiFi LoRa 32 V3");
    Serial.println("==============================");

    // Report wake-up reason.
    esp_sleep_wakeup_cause_t wakeupCause =
        esp_sleep_get_wakeup_cause();

    if (wakeupCause == ESP_SLEEP_WAKEUP_EXT0) {
        Serial.println("Wake-up detected: PRG button.");
    }

    systemStatus = "INITIALISING";

    updateDisplay();

    Serial.println("Initialising RMT receiver...");

    // ----------------------------------------------
    // Create RMT RX channel
    // ----------------------------------------------

    rmt_rx_channel_config_t channelConfig = {};

    channelConfig.gpio_num = CAPTURE_GPIO;
    channelConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    channelConfig.resolution_hz = RMT_RESOLUTION_HZ;
    channelConfig.mem_block_symbols = SYMBOL_BUFFER_SIZE;

    channelConfig.flags.invert_in = false;
    channelConfig.flags.with_dma = false;

    esp_err_t result = rmt_new_rx_channel(
        &channelConfig,
        &rxChannel
    );

    if (result != ESP_OK) {

        Serial.printf(
            "RMT channel creation failed: %s\n",
            esp_err_to_name(result)
        );

        snprintf(
            lastError,
            sizeof(lastError),
            "CHANNEL FAILED"
        );

        systemStatus = "ERROR";
        return;
    }

    // ----------------------------------------------
    // Register receive callback
    // ----------------------------------------------

    rmt_rx_event_callbacks_t callbacks = {};

    callbacks.on_recv_done = onReceiveDone;

    result = rmt_rx_register_event_callbacks(
        rxChannel,
        &callbacks,
        nullptr
    );

    if (result != ESP_OK) {

        Serial.printf(
            "Callback registration failed: %s\n",
            esp_err_to_name(result)
        );

        snprintf(
            lastError,
            sizeof(lastError),
            "CALLBACK FAILED"
        );

        systemStatus = "ERROR";
        return;
    }

    // ----------------------------------------------
    // Enable RMT channel
    // ----------------------------------------------

    result = rmt_enable(rxChannel);

    if (result != ESP_OK) {

        Serial.printf(
            "RMT enable failed: %s\n",
            esp_err_to_name(result)
        );

        snprintf(
            lastError,
            sizeof(lastError),
            "ENABLE FAILED"
        );

        systemStatus = "ERROR";
        return;
    }

    // ----------------------------------------------
    // Start continuous monitoring
    // ----------------------------------------------

    if (!armReceiver()) {

        systemStatus = "ERROR";
        return;
    }

    systemStatus = "READY";

    Serial.println("RMT receiver ready.");
    Serial.println("Capture GPIO: GPIO4");
    Serial.println("Resolution: 1 MHz (1 us)");
    Serial.println();

    Serial.println("Type HELP for available commands.");

    updateDisplay();
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {
    
    // Process PRG button.
    processPrgButton();

    // Process serial commands.
    processCommands();

    // Process completed RMT receptions.
    processCapture();

    // Check capture session timeout.
    if (capturing) {

        if (static_cast<int32_t>(
                millis() - captureDeadline
            ) >= 0) {

            capturing = false;

            Serial.println(
                "Capture session complete."
            );
        }
    }

    // Update OLED.
    updateDisplay();

    delay(1);
}
