# ESP32-S3 Dual-Core Closed-Loop Motor Controller & Telemetry Node

A dual-core DC motor velocity controller and real-time telemetry node built with native **ESP-IDF v5.5.7** and **FreeRTOS** on the **ESP32-S3**. The firmware separates the fixed-rate control loop from setpoint polling and serial streaming across both CPU cores, uses hardware peripherals (`PCNT`, `MCPWM`, `ADC1`) to reduce CPU load, and includes a Python script for plotting telemetry.

Designed, compiled, and simulated in **VS Code** using **Wokwi**. Wokwi has no motor part, so the motor is **modeled in software** (a first-order lag driven by the PWM duty). The PID loop is closed around that model. A build switch selects the real `PCNT` encoder instead, for use with real hardware.

![Wokwi circuit diagram](ESP32-S3%20Dual-Core%20Closed-Loop%20Motor%20Controller%20%26%20Telemetry%20Node.png)

---

## Table of Contents
- [Features](#features)
- [System Architecture](#system-architecture)
- [Hardware & Pin Mapping](#hardware--pin-mapping)
- [Motor Model](#motor-model)
- [Control Algorithm & Safety Logic](#control-algorithm--safety-logic)
- [Inter-Core Communication (IPC)](#inter-core-communication-ipc)
- [Telemetry & Visualization](#telemetry--visualization)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Live Simulation & Testing](#live-simulation--testing)
- [Limitations](#limitations)

---

## Features
- **Dual-Core Execution:** The 100 Hz control loop (`CtrlTask`) is pinned to **Core 1**, separate from setpoint polling and CSV serial streaming (`TelemTask`) on **Core 0**.
- **Hardware Quadrature Decoding (`PCNT`):** 4x resolution encoder counting through the ESP32-S3 Pulse Counter peripheral, with a 1000 ns glitch filter and overflow accumulation.
- **20 kHz `MCPWM` Drive Stage:** Forward and reverse PWM outputs from a 20 MHz timer (`1000` ticks per period), with direction forcing at zero cross.
- **Closed-Loop Velocity Control:** Fixed-rate 100 Hz (`dt = 10 ms`) discrete PID with integral anti-windup clamping (`[-100, 100]`) and duty saturation (`[-100%, 100%]`). It is tuned as a PI controller (`Kd = 0`) because the quantized speed estimate makes derivative action noisy.
- **Windowed Velocity Estimate:** Speed is computed over the last 4 samples, which gives 25 cps resolution instead of the 100 cps steps from a single 10 ms sample.
- **Software Motor Model:** A first-order plant turns the applied duty into encoder counts so the loop is closed in simulation. Switch it off with `USE_PLANT_MODEL 0` to read the real `PCNT` encoder.
- **Active-LOW Hardware Fault Override:** The fault input forces the duty to `0%` and clears the PID integrator and derivative state. When released, control resumes from zero state.
- **Non-Blocking Inter-Core IPC:** FreeRTOS `xQueueOverwrite` delivers the latest setpoint, and a `RingBuffer` (`RINGBUF_TYPE_NOSPLIT`) carries telemetry, so neither core waits on the other.
- **Telemetry Plotting:** A Python script (`pandas` + `matplotlib`) reads captured CSV logs and generates a 3-panel response chart.

---

## System Architecture

```text
                    +---------------------------------------------------+
                    |                 ESP32-S3 (Dual Core)              |
                    |                                                   |
  Potentiometer --->|  CORE 0 (TelemTask - Priority 5)                  |
  (GPIO 1 / ADC1)   |   - Polls ADC1_CH0 (0..4095 -> -600..+600 cps)    |
                    |   - Sends ControlCommand_t via xQueueOverwrite    |
                    |   - Drains TelemetryFrame_t from RingBuffer       |---> UART CSV Stream
                    |                                                   |     (115200 baud)
                    +---------------------+-----------------------------+
                                          |  xQueue (size 1)  |  RingBuffer (32 frames)
                    +---------------------v-----------------------------+
                    |  CORE 1 (CtrlTask - 100 Hz / Max Priority - 1)    |
  Simulated motor ->|   - Reads encoder count (modeled, or PCNT)        |
  (or KY-040 on     |   - Computes measured velocity (cps, 4-sample)    |
   GPIO 7, 8)       |   - Evaluates active-LOW fault pin                |
  Fault Button ---->|   - Runs discrete PID + anti-windup + clamp       |
  (GPIO 6)          |   - Updates MCPWM comparator & direction force    |---> Green / Red LEDs
                    |   - Advances motor model with the applied duty    |     (GPIO 4, GPIO 5)
                    |   - Decimates (2:1) & pushes TelemetryFrame_t     |
                    +---------------------------------------------------+
```

### Why Dual-Core?
Formatting and sending `printf()` output over UART can add unpredictable delay to a control loop that shares its core. Pinning `CtrlTask` to **Core 1** at `configMAX_PRIORITIES - 1` and using `vTaskDelayUntil()` keeps the 10 ms sample period steady, while **Core 0** handles the lower-priority ADC polling and blocking serial I/O independently.

---

## Hardware & Pin Mapping

| Component | Wokwi Part | ESP32-S3 Pin | Peripheral / Mode | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Setpoint Potentiometer** | `wokwi-potentiometer` | `GPIO 1` | `ADC1_CH0` (12-bit, 12 dB atten) | Maps `0..4095` to `[-600, +600]` cps target velocity (`[-60, +60]` when `USE_PLANT_MODEL` is 0). Center position is a 2% deadband at zero |
| **Forward PWM Indicator** | Green `wokwi-led` + 220 Ω | `GPIO 4` | `MCPWM` Generator A (20 kHz) | Indicates positive duty cycle (`PWM_Pct > 0`) |
| **Reverse PWM Indicator** | Red `wokwi-led` + 220 Ω | `GPIO 5` | `MCPWM` Generator B (20 kHz) | Indicates negative duty cycle (`PWM_Pct < 0`) |
| **Fault / E-Stop Button** | Red `wokwi-pushbutton` | `GPIO 6` | `GPIO_MODE_INPUT` (Internal Pull-Up) | Active-LOW hardware override (`0` = Fault active) |
| **Encoder Channel A** | `wokwi-ky-040` (`CLK`) | `GPIO 7` | `PCNT` Unit 0 (Chan A Edge / B Level) | 4x quadrature decoding (used when `USE_PLANT_MODEL` is 0) |
| **Encoder Channel B** | `wokwi-ky-040` (`DT`) | `GPIO 8` | `PCNT` Unit 0 (Chan B Edge / A Level) | 4x quadrature decoding (used when `USE_PLANT_MODEL` is 0) |

The PWM outputs drive indicator LEDs only, since there is no motor driver or motor in the circuit. In the default model mode the KY-040 has no effect on the controller.

---

## Motor Model

With `USE_PLANT_MODEL 1` (the default), the control task advances a simple first-order motor every 10 ms using the duty it just applied:

```c
plant_vel += (dt / PLANT_TAU_S) * (PLANT_GAIN_CPS_PER_PCT * output_duty - plant_vel);
plant_frac += plant_vel * dt;           // integrate speed into encoder counts
```

| Parameter | Value | Meaning |
| :--- | :--- | :--- |
| `PLANT_GAIN_CPS_PER_PCT` | `10.0` | Steady-state speed per % duty (100% duty gives 1000 cps) |
| `PLANT_TAU_S` | `0.15 s` | Mechanical time constant |

These values are modeling assumptions, not measurements of a real motor. Whole counts are passed to the controller as the encoder position and the fractional part is carried to the next sample, so the controller sees quantized counts like a real encoder would give. The model has no friction, deadband, or load, so the response will look cleaner than a real motor.

---

## Control Algorithm & Safety Logic

### Discrete PID Formulation
Executed every `dt = 0.01 s` (100 Hz) on Core 1:

- **Velocity Estimation (4-sample window):**
  ```c
  measured_vel = (float)(current_count - oldest_count) / (VEL_WINDOW * dt);
  ```
  One count in a single 10 ms sample would read as 100 cps, so the count change is taken over `VEL_WINDOW = 4` samples, giving 25 cps resolution.
- **Error & PID Terms:**
  - $e(k) = v_{\text{target}}(k) - v_{\text{meas}}(k)$
  - $I(k) = \text{clamp}\big(I(k-1) + e(k) \cdot \Delta t,\ -100,\ 100\big)$
  - $D(k) = \frac{e(k) - e(k-1)}{\Delta t}$
  - $u(k) = K_p \cdot e(k) + K_i \cdot I(k) + K_d \cdot D(k)$

- **Default Gains (tuned for the motor model):**
  - `Kp = 0.15`
  - `Ki = 1.5`
  - `Kd = 0.0` (derivative is available but off by default)

### Anti-Windup & Fault Recovery
1. **Output Saturation:** `output_duty` is clamped to `[-100.0, 100.0]` before being applied to `MCPWM` and written to telemetry, so logged values match the applied duty.
2. **Fault Override:** When `GPIO 6` is pulled LOW (`fault == 1`):
   - `output_duty` is forced to `0.0%` (both `MCPWM` generators forced LOW).
   - `integral` and `prev_error` are reset to `0.0`.
   - The motor model keeps running, so the speed decays naturally while the fault is held.
3. **Clean Recovery:** Releasing the fault button restores closed-loop operation from zero integrator state, avoiding an output spike from error accumulated during the fault.

---

## Inter-Core Communication (IPC)

| Mechanism | Direction | Data Structure | Rationale |
| :--- | :--- | :--- | :--- |
| **FreeRTOS Queue (`xQueueOverwrite`)** | Core 0 → Core 1 | `ControlCommand_t` | A length-1 mailbox, so Core 1 always reads the freshest setpoint without blocking (`timeout = 0`). |
| **FreeRTOS RingBuffer (`RINGBUF_TYPE_NOSPLIT`)** | Core 1 → Core 0 | `TelemetryFrame_t` (packed) | Buffers up to 32 decimated frames so Core 1 never waits on serial printing. |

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

Core 0 streams comma-separated values at **50 Hz** (`CONTROL_FREQ_HZ / TELEM_DECIM = 100 / 2`; 10 Hz when `USE_PLANT_MODEL` is 0), in this format:

```csv
Time_ms,Encoder_Cnt,Meas_Vel_cps,Target_Vel_cps,PWM_Pct,Fault
```

For repeatable captures, set `USE_STEP_PROFILE 1` in `main.c`. The potentiometer is then ignored and the setpoint steps through `0, 300, 0, -300, 150` cps every 3 seconds.

### Captured Telemetry Plot
![ESP32-S3 motor control telemetry](telemetry_plot.png)

### Measured Results (Wokwi simulation, software motor model)
Read from `telemetry.csv` for a full-scale step from rest to `-600 cps`. The speed values have 25 cps resolution from the 4-sample window, and telemetry samples are 20 ms apart, so the figures below are accurate to about that much.

| Metric | Result |
| :--- | :--- |
| Rise time (10% to 90%) | about 0.12 s |
| Overshoot | about 8% (measured peak `-650 cps`) |
| Settling time (2%) | about 0.5 s |
| Steady-state error | 0 cps (encoder advances 12 counts per 20 ms, which is exactly 600 cps) |
| Steady-state duty | `-60%`, matching the model gain of 10 cps per % duty |

The duty saturates at `-100%` for the first part of the step, so the rise time is partly limited by the actuator and not only by the gains.

**Fault test:** Holding the fault button forces `PWM_Pct` to `0.0%` on the next sample and the speed decays with a time constant of about 0.15 s, matching the modeled motor. After release the duty restarts at about `-99%` (the proportional response to the 600 cps error, not a spike from stored integral), and the speed reaches `-600 cps` again in about 0.16 s and settles in about 0.5 s, the same as the first step.

---

## Repository Structure

```text
ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node/
├── main/
│   ├── CMakeLists.txt       # Component registration & ESP-IDF dependencies (driver, esp_adc, esp_timer, freertos)
│   └── main.c               # Dual-core FreeRTOS application, PCNT/MCPWM/ADC init, PID, motor model & telemetry tasks
├── CMakeLists.txt           # Top-level ESP-IDF project configuration
├── diagram.json             # Wokwi circuit schematic (ESP32-S3, KY-040, potentiometer, LEDs, fault button)
├── wokwi.toml               # Wokwi firmware/ELF paths for VS Code simulation
├── plot_telemetry.py        # Python script (pandas + matplotlib) to generate 3-panel telemetry charts
├── telemetry.csv            # Captured CSV telemetry log from Wokwi simulation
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
   git clone https://github.com/ShailenN1/ESP32-S3-Dual-Core-Closed-Loop-Motor-Telemetry-Node.git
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

### Build Switches (top of `main.c`)
| Switch | Default | Effect |
| :--- | :--- | :--- |
| `USE_PLANT_MODEL` | `1` | `1`: closed loop around the software motor model. `0`: read the real `PCNT` encoder |
| `USE_STEP_PROFILE` | `0` | `1`: ignore the potentiometer and run a fixed sequence of setpoint steps |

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
  - **Potentiometer:** Sweep `Target_Vel_cps` from `-600` to `+600` cps and watch `Meas_Vel_cps` follow it, with the green (forward) and red (reverse) LEDs swapping with direction.
  - **Red Fault Button:** Press and hold to confirm `Fault` flips to `1` and `PWM_Pct` drops to `0.0%`, then release and confirm the speed recovers without a spike.
  - **KY-040 Encoder:** Only used when `USE_PLANT_MODEL` is `0`. In the default model mode it does not affect the controller.
- **Browser Simulation:** https://wokwi.com/projects/484810156870383617

---

## Limitations
- The motor is a software model with assumed parameters, not a measured real motor. It has no friction, deadband, load, or sensor noise.
- Gains were tuned against that model and would need retuning on real hardware.
- The controller runs as PI (`Kd = 0`). Derivative action is implemented but not tuned.
- All results come from Wokwi simulation, not a physical board with a motor.

---

## Author
**Shailen Naik** — Engineering Systems & Computing, University of Guelph
- GitHub: [@ShailenN1](https://github.com/ShailenN1)
