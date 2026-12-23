# RT95 Protocol Analyzer

ESP32-S3 firmware for investigating the Retevis RT95 microphone keypad signal.
The RMT receiver records pulse levels and durations without assuming a serial
protocol. Actual RT95 captures and protocol decoding have not yet been
validated.

## Hardware precautions

The intended input is GPIO4 on a Heltec WiFi LoRa 32 V3. Verify the radio
connector pinout and establish a safe common ground before connecting it.
The proposed 10 kOhm / 15 kOhm divider produces approximately 60% of the
input voltage and loads the signal. Before connecting GPIO4, verify voltage
extremes and transients, logic-high compatibility, and the divider's effect on
the signal. A multimeter alone may not reveal fast transients. Do not assume
that a divider is safe solely because its nominal output is near 3.3 V.

## Build and commands

Build the `heltec_wifi_lora_32_v3` environment with PlatformIO:

```powershell
platformio run -e heltec_wifi_lora_32_v3
```

The platform URL follows the moving `stable` release and U8g2 is unpinned, so
future builds can use different versions. The current configuration uses the
ESP32-S3 DevKitC-1 board definition with Heltec-specific pins in the firmware.

Open a serial monitor at 115200 baud and send newline-terminated commands:

| Command | Action |
| --- | --- |
| `HELP` | List commands |
| `STATUS` | Show receiver and current-session statistics |
| `CAPTURE` | Start a 5-second session |
| `CAPTURE 10000` | Start a 10-second session; allowed range is 1-60000 ms |
| `STOP` | Stop the session |
| `SLEEP` | Enter deep sleep; PRG wakes the device |

Holding PRG for two seconds and releasing it also enters deep sleep.

## Source layout

- `src/main.cpp` — Arduino entry points
- `src/application.cpp` — application startup and main-loop orchestration
- `src/capture.cpp` — RMT capture, FreeRTOS buffering, and session state
- `src/display.cpp` — OLED initialization and periodic rendering
- `src/power.cpp` — PRG button handling and deep-sleep control
- `src/serial_commands.cpp` — serial command parsing
- `include/config.h` — board pins and capture/display timing constants

## Capture interpretation and limitations

- The RMT resolution is 1 microsecond. Pulses shorter than the configured
  1-microsecond filter may be ignored; a level lasting more than 2 milliseconds
  ends a reception. These are exploratory settings, not known RT95 framing.
- Each output is an RMT reception, not necessarily a protocol packet. It has a
  session number, callback timestamp in microseconds since boot, and pairs of
  signal levels and durations. The timestamp is not an exact edge timestamp:
  it includes the idle threshold and interrupt latency.
- A reception belongs to a session if its completion callback occurs while
  that session is active and before its deadline. It may have started before
  the session. Queued output can appear after `STOP` or session completion.
- Each reception buffer holds 128 RMT symbols. A full buffer is marked
  **possibly truncated**. This warning is conservative; a non-full buffer is
  not proof that no transitions were lost.
- A receiver task rearms RMT independently of serial printing, using four
  buffers. If the output cannot keep up, completed receptions are dropped and
  a warning is printed. `STATUS` reports frames queued, dropped frames, and
  full buffers for the latest session; counters can update after the session
  ends as pending completions are processed.
- Rearming still takes time. Transitions occurring while the receiver is not
  armed cannot be counted by the drop counter. Serial output, timer
  timestamps, and the current capture settings do not guarantee lossless
  capture or precise inter-frame timing.

Before relying on measurements, compare against a known pulse generator and a
logic analyzer or oscilloscope. Exercise rapid repeated bursts, signals larger
than the buffer, session boundaries, and a deliberately overloaded serial
output. Then validate with real RT95 signals under receive-only conditions.