# Smart Wardrobe: Lighting and Humidity Control (RP2040 / MicroPython)

A dual-core **Raspberry Pi Pico H (RP2040)** MicroPython embedded controller designed for humid tropical wardrobe environments. It combines **4 physical inputs**, **4 physical outputs**, and an **SSD1306 I2C OLED display** across an explicit three-state machine (`NORMAL → PRIORITY → RECOVERY → NORMAL`), paired with a matching **Wokwi single-core simulation** and **40 genuine latency benchmark observations**.

- **Live Wokwi Simulation:** https://wokwi.com/projects/483489362446797825
- **Target Hardware:** Raspberry Pi Pico H (dual Arm Cortex-M0+, MicroPython `v1.24.1`)
- **Simulator:** Wokwi (`micropython-20231005-v1.21.0`, single-core fallback)

---

## Architecture Overview

![Physical Wiring Diagram](docs/wiring_diagram.png)

### Hardware Pinout & Wokwi Mapping

| Pico Pin | Role | Physical Component | Wokwi Equivalent (`diagram.json`) | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `GP26` (`ADC0`) | Input 1 (ADC) | LDR + 1 kΩ pull-down divider | `wokwi-photoresistor-sensor` | Polarity inverted in Wokwi via `65535 - raw` |
| `GP18` | Input 2 (Priority IRQ) | MC-38 magnetic door switch | `wokwi-slide-switch` | Internal `PULL_UP` (`0` = closed, `1` = open), 30 ms debounce |
| `GP15` | Input 3 (Event IRQ) | SW-420 vibration sensor | `wokwi-pushbutton` | Internal `PULL_DOWN`, rising-edge IRQ, 50 ms debounce |
| `GP13` | Input 4 (Digital) | DHT22 temperature & humidity | `wokwi-dht22` | 1-Wire polling every 2000 ms |
| `GP12` | Output 1 (PWM) | 4010 5V fan via AOD4184 MOSFET #1 | Cyan LED + 220 Ω | 1 kHz PWM (`0%`, `40–85%` linear, `100%`) |
| `GP11` | Output 2 (PWM) | 5V 1m LED strip via AOD4184 MOSFET #2 | White LED + 220 Ω | 1 kHz PWM (`0%` shut; `15–100%` adaptive open) |
| `GP10` | Output 3 (Digital/PWM) | 5V active-low buzzer module | `wokwi-buzzer` | Active-low digital (Pico) / 2 kHz PWM (Wokwi) |
| `GP19–21` | Output 4 (Digital ×3) | G / Y / R humidity status LEDs | 3× LED + 220 Ω | Dual hysteresis (`65–68%` & `76–80%` RH) |
| `GP0`, `GP16/17` | Display (`I2C0`, `0x3C`) | 0.96" SSD1306 OLED (400 kHz) | `board-ssd1306` | `GP0` supplies VCC on physical build |

> **Electrical Safety:** All GPIO inputs operate strictly within `0–3.3 V`. High-current 5 V inductive/LED loads are isolated through dual AOD4184 low-side MOSFET modules sharing a common ground with the MB102 power rail.

---

## Dual-Core Runtime Design & State Machine

![Three-State FSM Diagram](docs/fsm_diagram.png)

Compared against the blocking single-slot polling baseline (`baseline_main.py`), `main.py` applies two software architecture techniques plus true RP2040 dual-core offloading:

1. **Technique A — `BoundedEventQueue(capacity=8)`:** Fixed-size circular FIFO array pre-allocated in SRAM (`O(1)` `push`/`pop`, bounded memory, **drop-newest** policy with explicit `missed_count`).
2. **Technique B — `10 ms` Non-Blocking Tick Scheduler & `NonBlockingBuzzer` FSM:** Uses `time.ticks_ms()` / `time.ticks_diff()` to replace `sleep_ms(500)` and the `1650 ms` blocking 3-beep loop. High-humidity alerts (`prio 2`) preempt unattended-door alerts (`prio 1`).
3. **Dual-Core Division (`USE_DUAL_CORE = True` on Physical Pico H):**
   - **Core 0 (`10 ms` real-time loop):** Hardware IRQs, queue consumption, PWM outputs, non-blocking buzzer, state transitions, and Flash CSV/TXT logging (`flush_dht_log()`).
   - **Core 1 (`_thread core1_worker`):** Offloads slow `read_dht()` (every `2000 ms`) and `render_oled()` (every `250 ms`), synchronized with `self.log_lock` to guard `I2C0`.
   - **RP2040 Flash XIP Deadlock Fix:** `flush_dht_log()` was moved from Core 1 back to Core 0 (and `disable_irq()` removed from `BoundedEventQueue`) to prevent `multicore_lockout` deadlocks when writing to external QSPI Flash.

> **Terminology Note:** The 5-stage MIPS pipeline is a teaching model only. RP2040 features dual **Arm Cortex-M0+** cores (2-stage in-order pipeline, no L1 data cache) executing MicroPython bytecode. `BoundedEventQueue` is a manually allocated SRAM software queue—not a CPU hardware cache—and the FSM stages are cooperative software scheduling—not a hardware instruction pipeline.

---

## Benchmark Results (40 Genuine Observations)

Measured with a unified asynchronous `10 ms` `Timer(-1)` stimulus schedule (`3 QUIET`, `3 NORMAL`, `4 BURST` at `150 ms` spacing per group). Full raw logs live in [`data/40_observations_log.csv`](data/40_observations_log.csv) and [`data/raw_logs/`](data/raw_logs/).

| Environment | Program | Serviced / Total | Median (ms) | Worst (ms) | Missed | `≤ 250 ms` Target (Physical Only) |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| Wokwi (1-core sim) | `baseline_main.py` | 8 / 10 | 249.662 | 2526.101 | 2 | N/A (simulator timing) |
| Wokwi (1-core sim) | `main.py` | 10 / 10 | 8.056 | 245.910 | 0 | N/A (simulator timing) |
| Physical Pico H (2-core) | `baseline_main.py` | 8 / 10 | 266.736 | 2284.249 | 2 | **FAIL** |
| Physical Pico H (2-core) | `main.py` | **10 / 10** | **7.666** | **10.551** | **0** | **PASS** |

- **Why Wokwi Improved spiked to `245.910 ms` (Trial 13):** Single-core Wokwi ran DHT22 and OLED synchronously on Core 0. Offloading them to Core 1 on real RP2040 reduced worst-case jitter to **`10.551 ms`**.
- **Memory Trade-Off (`gc.mem_free()` on Physical Pico H):** Boot free SRAM moved from `200,480 B` (Baseline) to `186,928 B` (Improved)—an overhead of **`13,552 B` (~13.6 KB)** for deterministic sub-11 ms, zero-drop control.
- **Overflow Stress Test (12 rapid events → capacity-8 queue):** Both Wokwi and Physical hardware recorded `8 ACCEPTED`, `4 OVERFLOW_DROPPED` (`missed_total=4`), drained cleanly, and recovered `PRIORITY → RECOVERY → NORMAL`.
- **Timing Limitation:** `time.ticks_us()` captures **software-observed** latency only (ISR entry to output command); it excludes mechanical switch bounce, MOSFET rise delay, and fan rotor inertia. Simulator timing cannot replace real hardware timing.

See [`data/test_results_summary.md`](data/test_results_summary.md) for per-condition breakdowns and raw overflow transcripts.

---

## Wokwi Simulation States

| NORMAL | PRIORITY | RECOVERY |
| :---: | :---: | :---: |
| ![NORMAL](docs/wokwi_screenshots/01_wokwi_normal.png) | ![PRIORITY](docs/wokwi_screenshots/02_wokwi_priority.png) | ![RECOVERY](docs/wokwi_screenshots/03_wokwi_recovery.png) |

---

## Repository Structure

```text
smart-wardrobe-pico-rp2040/
├── main.py                                  # Improved dual-core controller (Technique A + B)
├── baseline_main.py                         # Blocking single-slot baseline for comparison
├── ssd1306.py                               # SSD1306 I2C OLED driver
├── diagram.json                             # Wokwi circuit configuration
├── data/
│   ├── 40_observations_log.csv              # Consolidated 40-trial dataset
│   ├── test_results_summary.md              # Breakdown tables & overflow logs
│   └── raw_logs/
│       ├── physical_baseline.txt
│       ├── physical_improved.txt
│       ├── wokwi_baseline.txt
│       └── wokwi_improved.txt
└── docs/
    ├── smart_wardrobe_physical_circuit.drawio
    ├── wiring_diagram.png
    ├── fsm_diagram.png
    └── wokwi_screenshots/
        ├── 01_wokwi_normal.png
        ├── 02_wokwi_priority.png
        └── 03_wokwi_recovery.png
```

---

## Running & Reproducing

### Physical Raspberry Pi Pico H
1. Flash MicroPython `v1.24+` onto the Pico H.
2. Upload `ssd1306.py`, `main.py` (and optionally `baseline_main.py`) to the board via VS Code MicroPico / Thonny / `mpremote`.
3. Confirm `WardrobeConfig.USE_DUAL_CORE = True` in `main.py` (line 66) and `USE_DUAL_CORE = True` in `baseline_main.py` (line 38).
4. Run `main.py` to execute the 10-trial benchmark, 12-event overflow stress test, and continuous live monitoring loop.

### Wokwi Simulator
1. Open the live project: https://wokwi.com/projects/483489362446797825
2. Ensure `USE_DUAL_CORE = False` (enables single-core fallback, PWM buzzer drive, and inverted LDR polarity).
3. Click **Start** and inspect the serial monitor for CSV timing rows and overflow logs.

---

## Key Tunable Parameters (`main.py` → `WardrobeConfig`)

| Parameter | Line | Default | Effect |
| :--- | :---: | :---: | :--- |
| `HUM_GREEN_RECOVER` | 55 | `65.0` | Fan stop hysteresis floor (%RH) |
| `HUM_YELLOW_TH` | 56 | `68.0` | Yellow zone & fan start threshold (%RH) |
| `HUM_RED_RECOVER` | 57 | `76.0` | Red alarm exit threshold (%RH; keep `< HUM_RED_TH`) |
| `HUM_RED_TH` | 58 | `80.0` | High-humidity `PRIORITY` trigger (%RH) |
| `DOOR_TIMEOUT_S` | 59 | `15.0` | Unattended open-door alert delay (s) |
| `VIB_QUIET_MAX` | 60 | `2` | Max vibration pulses before door alert is suppressed |
| `QUEUE_CAPACITY` | 61 | `8` | Fixed ring-buffer depth (`BoundedEventQueue`) |
| `TICK_MS` | 62 | `10` | Non-blocking main-loop tick interval (ms) |
| `RECOVERY_HOLD_MS` | 63 | `2000` | Visible dwell time in `RECOVERY` before `NORMAL` (ms) |
| `USE_DUAL_CORE` | 66 | `True` | `True` on physical Pico H, `False` on Wokwi simulator |
