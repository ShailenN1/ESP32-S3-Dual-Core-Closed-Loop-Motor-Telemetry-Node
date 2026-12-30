# ESP32-S3 Dual-Core Closed-Loop Motor & Telemetry Node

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
```

### Why Dual-Core?
In single-core microcontroller loops, `printf()` / UART formatting can introduce unpredictable jitter into a control loop. Pinning `CtrlTask` to **Core 1** at `configMAX_PRIORITIES - 1` using `vTaskDelayUntil()` ensures a consistent 10 ms sampling period, while **Core 0** handles lower-priority ADC polling and blocking serial I/O independently.

---

## Hardware & Pin Mapping

| Component | Wokwi Part | ESP32-S3 Pin | Peripheral / Mode | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Setpoint Potentiometer** | `wokwi-potentiometer` | `GPIO 1` | `ADC1_CH0` (12-bit, 12 dB atten) | Maps `0..4095` to `[-60.0, +60.0]` cps target velocity |
| **Forward PWM Indicator** | Green `wokwi-led` + 220 Ω | `GPIO 4` | `MCPWM` Generator A (20 kHz) | Indicates positive duty cycle (`PWM_Pct > 0`) |
| **Reverse PWM Indicator** | Red `wokwi-led` + 220 Ω | `GPIO 5` | `MCPWM` Generator B (20 kHz) | Indicates negative duty cycle (`PWM_Pct < 0`) |
| **Fault / E-Stop Button** | Red `wokwi-pushbutton` | `GPIO 6` | `GPIO_MODE_INPUT` (Internal Pull-Up) | Active-LOW hardware override (`0` = Fault active) |
| **Encoder Channel A** | `wokwi-ky-040` (`CLK`) | `GPIO 7` | `PCNT` Unit 0 (Chan A Edge / B Level) | 4x quadrature pulse decoding |
| **Encoder Channel B** | `wokwi-ky-040` (`DT`) | `GPIO 8` | `PCNT` Unit 0 (Chan B Edge / A Level) | 4x quadrature pulse decoding |

---

## Control Algorithm & Safety Logic

### Discrete PID Formulation
Executed every `dt = 0.01 s` (100 Hz) on Core 1:

- **Velocity Estimation:**
  ```c
  delta = current_count - prev_count;
  measured_vel = (float)delta / dt;
  ```
- **Error & PID Terms:**
  - $e(k) = v_{\text{target}}(k) - v_{\text{meas}}(k)$
  - $I(k) = \text{clamp}\big(I(k-1) + e(k) \cdot \Delta t,\ -100,\ 100\big)$
  - $D(k) = \frac{e(k) - e(k-1)}{\Delta t}$
  - $u(k) = K_p \cdot e(k) + K_i \cdot I(k) + K_d \cdot D(k)$

- **Default Gains:**
  - `Kp = 1.8`
  - `Ki = 0.6`
  - `Kd = 0.05`

### Anti-Windup & Fault Recovery
1. **Output Saturation:** `output_duty` is clamped to `[-100.0, 100.0]` before being applied to `MCPWM` and before being written to telemetry, ensuring logged values match the real hardware duty cycle.
2. **Fault Override:** When `GPIO 6` is pulled LOW (`fault == 1`):
   - `output_duty` is forced to `0.0%` (both `MCPWM` generators forced LOW).
   - `integral` and `prev_error` are reset to `0.0`.
3. **Clean Recovery:** Releasing the fault button restores closed-loop operation starting from zero integrator state, preventing sudden output spikes caused by accumulated error during the fault window.

---

## Inter-Core Communication (IPC)

| Mechanism | Direction | Data Structure | Rationale |
| :--- | :--- | :--- | :--- |
| **FreeRTOS Queue (`xQueueOverwrite`)** | Core 0 → Core 1 | `ControlCommand_t` | Length-1 mailbox ensures Core 1 always reads the freshest setpoint non-blockingly (`timeout = 0`). |
| **FreeRTOS RingBuffer (`RINGBUF_TYPE_NOSPLIT`)** | Core 1 → Core 0 | `TelemetryFrame_t` (packed) | Buffers up to 32 decimated (10 Hz) frames so Core 1 never stalls waiting for serial printing. |

```c
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    int32_t  encoder_count;
    float    measured_vel_cps;
    float    target_vel_cps;
    float    pwm_duty_pct;
    uint8_t  fault;
} TelemetryFrame_t;
```

---

## Telemetry & Visualization

Core 0 streams comma-separated values at **10 Hz** (`CONTROL_FREQ_HZ / TELEM_DECIM = 100 / 10`):

```csv
Time_ms,Encoder_Cnt,Meas_Vel_cps,Target_Vel_cps,PWM_Pct,Fault
4335,0,0.0,-9.3,-40.3,0
4435,0,0.0,-9.3,-40.9,0
4535,0,0.0,-9.3,0.0,1
7335,0,0.0,-9.3,0.0,1
7435,0,0.0,-9.3,-16.9,0
```

### Captured Telemetry Plot
![ESP32-S3 Dual-Core Motor Control Telemetry](telemetry_plot.png)

In the captured run above:
- **0.23 s – 4.43 s:** With a constant `-9.3 cps` setpoint and stationary encoder, the PID integrator ramps `PWM_Pct` smoothly from `-17.4%` down to `-40.9%`.
- **4.53 s – 7.33 s:** The active-LOW fault button is held (`Fault = 1`), immediately clamping `PWM_Pct` to `0.0%` and resetting the integrator.
- **7.43 s – 10.33 s:** Once the fault clears (`Fault = 0`), `PWM_Pct` resumes cleanly from `-16.9%` with zero windup spike.

---

## Repository Structure

```text
esp32s3-motor-telemetry-node/
├── main/
│   ├── CMakeLists.txt       # Component registration & ESP-IDF dependencies (driver, esp_adc, esp_timer, freertos)
│   └── main.c               # Dual-core FreeRTOS application, PCNT/MCPWM/ADC init, PID & telemetry tasks
├── CMakeLists.txt           # Top-level ESP-IDF project configuration
├── diagram.json             # Wokwi circuit schematic (ESP32-S3, KY-040, potentiometer, LEDs, fault button)
├── wokwi.toml               # Wokwi firmware/ELF paths for VS Code simulation
├── plot_telemetry.py        # Python script (pandas + matplotlib) to generate 3-panel telemetry charts
├── telemetry.csv            # Captured 10 Hz CSV telemetry log from Wokwi simulation
├── telemetry_plot.png       # Generated telemetry & fault-recovery plot
├── .gitignore               # Excludes build/, sdkconfig, and local toolchain artifacts
└── README.md                # Project documentation
```

---

## Getting Started

### Prerequisites
- **ESP-IDF v5.5.x** (tested on `v5.5.7` with Python 3.12)
- **VS Code** with the **ESP-IDF** and **Wokwi Simulator** extensions
- **Python 3.10+** with `pandas` and `matplotlib` (for plotting)

### Build & Run in VS Code (Wokwi)
1. **Clone the repository:**
   ```bash
   git clone [https://github.com/ShailenN1/ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node.git](https://github.com/ShailenN1/ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node.git)
   cd ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node
   ```
2. **Load the ESP-IDF environment** (or open the terminal via **`Ctrl+Shift+P`** → **`ESP-IDF: Open ESP-IDF Terminal`**):
   ```powershell
   C:\esp\v5.5.7\esp-idf\export.ps1
   ```
3. **Configure target and compile:**
   ```bash
   idf.py set-target esp32s3
   idf.py build
   ```
4. **Launch the Wokwi Simulator:**
   Press `Ctrl+Shift+P` in VS Code and run **`Wokwi: Start Simulator`**.

### Regenerate the Telemetry Plot
1. Capture CSV rows from the Wokwi serial monitor (starting from the `Time_ms,...` header) into `telemetry.csv`.
2. Install plotting dependencies and run the script:
   ```bash
   python -m pip install pandas matplotlib
   python plot_telemetry.py
   ```
   This outputs **`telemetry_plot.png`** in the project root.

---

## Live Simulation & Testing
- **Interactive Controls in Wokwi:**
  - **Potentiometer:** Sweep `Target_Vel_cps` from `-60.0` to `+60.0` cps and observe the green (forward) and red (reverse) LEDs swap.
  - **KY-040 Encoder:** Click left/right arrows to generate quadrature pulses and verify `Encoder_Cnt` and `Meas_Vel_cps` update in real time.
  - **Red Fault Button:** Press and hold to confirm `Fault` flips to `1` and `PWM_Pct` immediately drops to `0.0%`.
- **Browser Simulation:** *(Optional: paste your Wokwi browser project link here)*

---

## Author
**Shailen Naik** — Engineering Systems & Computing, University of Guelph
- GitHub: [@ShailenN1](https://github.com/ShailenN1)
