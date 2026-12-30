# ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node

A deterministic, dual-core closed-loop DC motor velocity controller and real-time telemetry node built with native **ESP-IDF v5.5.7** and **FreeRTOS** on the **ESP32-S3**. The firmware separates hard real-time control from peripheral polling and serial streaming across both CPU cores, utilizes hardware peripherals (`PCNT`, `MCPWM`, `ADC1`) to minimize CPU overhead, and includes a Python visualization pipeline for telemetry analysis.

Designed, compiled, and simulated inside **VS Code** using **Wokwi**.

---

## Table of Contents
- [Features](#features)
- [System Architecture](#system-architecture)
- [Hardware & Pin Mapping](#hardware--pin-mapping)
- [Control Algorithm & Safety Logic](#control-algorithm--safety-logic)
- [Inter-Core Communication (IPC)](#inter-core-communication-ipc)
- [Telemetry & Visualization](#telemetry--visualization)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Live Simulation & Testing](#live-simulation--testing)

---

## Features
- **True Dual-Core Execution:** Hard real-time control pinned to **Core 1** (`CtrlTask`), decoupled from setpoint polling and CSV serial streaming on **Core 0** (`TelemTask`).
- **Hardware Quadrature Decoding (`PCNT`):** 4x resolution encoder counting via the ESP32-S3 Pulse Counter peripheral with a 1000 ns glitch filter and overflow accumulation.
- **20 kHz `MCPWM` Drive Stage:** Complementary forward/reverse PWM outputs driven by a 20 MHz timer (`1000` ticks per period) with zero-cross direction forcing.
- **Discrete PID Controller:** Fixed-rate 100 Hz (`dt = 10 ms`) feedback loop with integral anti-windup clamping (`[-100.0, 100.0]`) and output duty-cycle saturation (`[-100.0%, 100.0%]`).
- **Active-LOW Hardware Fault Override:** Instantaneous E-stop input that forces PWM duty cycle to `0.0%`, clears PID integrator/derivative state, and recovers cleanly without windup spikes when released.
- **Lock-Free Inter-Core IPC:** Uses FreeRTOS `xQueueOverwrite` for latest-value setpoint delivery and a `RingBuffer` (`RINGBUF_TYPE_NOSPLIT`) for non-blocking telemetry transport.
- **Automated Telemetry Plotting:** Python script (`pandas` + `matplotlib`) that parses captured CSV logs and generates a 3-panel response chart.

---

## System Architecture

```text
                    +---------------------------------------------------+
                    |                 ESP32-S3 (Dual Core)              |
                    |                                                   |
  Potentiometer --->|  CORE 0 (TelemTask - 10 Hz / Priority 5)          |
  (GPIO 1 / ADC1)   |   - Polls ADC1_CH0 (0..4095 -> -60..+60 cps)      |
                    |   - Sends ControlCommand_t via xQueueOverwrite    |
                    |   - Drains TelemetryFrame_t from RingBuffer       |---> UART CSV Stream
                    |                                                   |     (115200 baud)
                    +---------------------+-----------------------------+
                                          |  xQueue (size 1)  |  RingBuffer (32 frames)
                    +---------------------v-----------------------------+
                    |  CORE 1 (CtrlTask - 100 Hz / Max Priority - 1)    |
  KY-040 Encoder -->|   - Reads hardware PCNT (4x quadrature)           |
  (GPIO 7, GPIO 8)  |   - Computes measured velocity (cps)              |
  Fault Button ---->|   - Evaluates active-LOW fault pin                |
  (GPIO 6)          |   - Runs discrete PID + anti-windup + clamp       |
                    |   - Updates MCPWM comparator & direction force    |---> Green / Red LEDs
                    |   - Decimates (10:1) & pushes TelemetryFrame_t    |     (GPIO 4, GPIO 5)
                    +---------------------------------------------------+
