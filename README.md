# ESP32 Closed-Loop DC Motor Controller (ESP-IDF / FreeRTOS)

A pure-C, bare-driver closed-loop DC motor speed controller built on the ESP32 using **ESP-IDF** and **FreeRTOS**. It uses hardware quadrature decoding (`PCNT`), ultrasonic 20 kHz PWM (`LEDC`), and a decoupled telemetry pipeline for real-time CSV logging and logic-analyzer timing verification.

## Features
- **Hardware 4x Quadrature Decoding:** Uses the ESP32 `PCNT` peripheral with a `1000 ns` glitch filter to count all rising/falling edges on Encoder A & B with zero CPU overhead.
- **20 kHz Dual-Channel PWM:** Drives a DRV8871 H-bridge using 10-bit `LEDC` PWM (`-1023` to `+1023`, signed direction + magnitude) above the audible range.
- **Deterministic 100 Hz Control Loop:** FreeRTOS `control_task` (Priority 5) paced via `vTaskDelayUntil()` with a dedicated GPIO toggle pin for logic-analyzer jitter verification.
- **Non-Blocking Telemetry:** Decouples fast control math from slow UART `printf()` via a 32-element FreeRTOS queue (`logger_task`, Priority 2) streaming `time,setpoint,speed,duty` CSV rows.

## Hardware & Pinout

| Component | Signal | ESP32 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **JGA25-370 Encoder** | Channel A | `GPIO 32` | 11 PPR, 34:1 gear ratio (1,496 counts/output rev at 4x) |
| **JGA25-370 Encoder** | Channel B | `GPIO 33` | Powered by ESP32 `3V3` and `GND` |
| **DRV8871 Driver** | `IN1` | `GPIO 25` | `LEDC_CHANNEL_0` (Forward PWM) |
| **DRV8871 Driver** | `IN2` | `GPIO 26` | `LEDC_CHANNEL_1` (Reverse PWM) |
| **DRV8871 Driver** | `GND` | `GND` | Common ground with ESP32 required |
| **Logic Analyzer** | Loop Probe | `GPIO 4` | Toggles every `10 ms` (50 Hz square wave = 100 Hz loop) |

### Power Wiring Notes
- **12V Motor Supply:** Connect through a **3A inline fuse** on `12V (+)` into the DRV8871 `POWER +` / `POWER -` screw terminals.
- **Bulk Decoupling:** Place a **470 µF – 1000 µF (≥ 25V)** electrolytic capacitor in parallel across `POWER +` and `POWER -` close to the driver.
- **Isolation:** Do **not** connect DRV8871 `VM` (12V) to the ESP32.

## Software Architecture

```text
  Encoder A/B ──► [PCNT Hardware] ──► control_task (100 Hz, Prio 5) ──► [LEDC PWM] ──► DRV8871
                                               │
                                    xTelemetryQueue (32 slots,
                                     non-blocking xQueueSend)
                                               ▼
                                      logger_task (Prio 2) ──► UART CSV Output
```

## Build & Flash

```
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```

## Telemetry Output Formatt

```
time,setpoint,speed,duty
0.010,100.00,0.00,450.00
0.020,100.00,24.15,382.40
```

- time: Seconds since boot (esp_timer_get_time())
- setpoint: Target output shaft speed (RPM)
- speed: Measured output shaft speed (RPM)
- duty: Applied signed PWM command (-1023 to +1023)
