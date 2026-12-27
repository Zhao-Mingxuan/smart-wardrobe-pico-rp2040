# ERA112 Smart Wardrobe — 40-Observation Timing & Architecture Summary (Sections 4, 5.3, 6.2, 6.3)

## 1. Section 5.3 Four-Group Summary Table

> **Method**: Unified asynchronous `10 ms` `Timer(-1)` stimulus schedule (`3 QUIET + 3 NORMAL + 4 BURST` = 10 trials/group) injected against the real blocking loop (`baseline_main.py`, single-slot pending overwrite) and real `10 ms` non-blocking scheduler (`main.py`, `BoundedEventQueue(capacity=8)`). Median & Worst latencies are computed over serviced events; missed/overwritten events are recorded as `NA,NA,1` and counted in `Missed Events`. Only `Physical Pico H` timings are evaluated against the `<= 250 ms` target.

| Environment | Program | Trials (Serviced) | Median Latency (ms) | Worst Latency (ms) | Missed Events | <= 250 ms Target (Physical Only) |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| Wokwi (Single-Core Sim) | Baseline | 10 (8) | 249.662 | 2526.101 | 2 | N/A (Simulator — non-hardware timing) |
| Wokwi (Single-Core Sim) | Improved | 10 (10) | 8.056 | 245.910 | 0 | N/A (Simulator — non-hardware timing) |
| Physical Pico H (Dual-Core) | Baseline | 10 (8) | 266.736 | 2284.249 | 2 | FAIL (worst 2284.249 ms, missed 2) |
| Physical Pico H (Dual-Core) | Improved | 10 (10) | 7.666 | 10.551 | 0 | PASS (10.551 ms <= 250 ms, missed 0) |

## 2. Per-Condition Latency Breakdown (`3 QUIET + 3 NORMAL + 4 BURST`)

| Environment | Program | Condition | Total | Serviced | Missed | Min (ms) | Median (ms) | Worst (ms) |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Wokwi (Single-Core Sim) | Baseline | QUIET | 3 | 3 | 0 | 98.477 | 349.027 | 374.834 |
| Wokwi (Single-Core Sim) | Baseline | NORMAL | 3 | 3 | 0 | 124.348 | 150.297 | 400.779 |
| Wokwi (Single-Core Sim) | Baseline | BURST | 4 | 2 | 2 | 126.679 | 1326.390 | 2526.101 |
| Wokwi (Single-Core Sim) | Improved | QUIET | 3 | 3 | 0 | 2.126 | 9.674 | 245.910 |
| Wokwi (Single-Core Sim) | Improved | NORMAL | 3 | 3 | 0 | 0.501 | 8.292 | 9.295 |
| Wokwi (Single-Core Sim) | Improved | BURST | 4 | 4 | 0 | 4.158 | 6.924 | 9.774 |
| Physical Pico H (Dual-Core) | Baseline | QUIET | 3 | 3 | 0 | 55.249 | 286.213 | 325.262 |
| Physical Pico H (Dual-Core) | Baseline | NORMAL | 3 | 3 | 0 | 15.257 | 247.260 | 479.251 |
| Physical Pico H (Dual-Core) | Baseline | BURST | 4 | 2 | 2 | 59.252 | 1171.750 | 2284.249 |
| Physical Pico H (Dual-Core) | Improved | QUIET | 3 | 3 | 0 | 7.684 | 7.713 | 10.551 |
| Physical Pico H (Dual-Core) | Improved | NORMAL | 3 | 3 | 0 | 2.665 | 7.665 | 7.667 |
| Physical Pico H (Dual-Core) | Improved | BURST | 4 | 4 | 0 | 1.662 | 3.167 | 8.681 |

## 3. RAM Usage & Memory Trade-Off (`gc.mem_free()`, Report Section 4)

| Environment | Program | Boot `mem_free` (bytes) | Post-Bench `mem_free` (bytes) | Delta (bytes) |
| :--- | :--- | :---: | :---: | :---: |
| Wokwi (Single-Core Sim) | Baseline | 211024 | 210240 | 784 |
| Wokwi (Single-Core Sim) | Improved | 203872 | 201696 | 2176 |
| Physical Pico H (Dual-Core) | Baseline | 200480 | 199712 | 768 |
| Physical Pico H (Dual-Core) | Improved | 186928 | 181664 | 5264 |

## 4. Key Architectural Observations (Simulator vs. Physical Hardware)

### Physical Raspberry Pi Pico H (Dual-Core `Core 0` + `Core 1`, `COM3`)
- **Baseline (`baseline_main.py`)**: `500 ms` blocking polling plus `1650 ms` blocking 3-beep buzzer loops produced median latency **266.736 ms**, worst-case **2284.249 ms**, and **2 genuinely overwritten burst events** (Trials 27 and 29). Fails `<= 250 ms` target.
- **Improved (`main.py`)**: Offloading DHT22 & OLED to `Core 1` while `Core 0` runs the `10 ms` non-blocking scheduler and `BoundedEventQueue(capacity=8)` reduced median latency to **7.666 ms** and worst-case latency to **10.551 ms** (**0 missed events**), passing `<= 250 ms` with >23× margin.
- **Memory Trade-Off**: `Improved` uses ~13552 more bytes at boot (`186928` vs `200480` free bytes) for its ring buffer, state machine objects, and RTC/log buffers, trading ~13.6 KB RAM for deterministic sub-11 ms real-time response.

### Wokwi MicroPython Simulator (Single-Core `USE_DUAL_CORE = False`)
- **Baseline**: Median **249.662 ms**, worst-case **2526.101 ms**, **2 missed events** (Trials 7 and 8 overwritten during blocking loop).
- **Improved**: Median **8.056 ms**, worst-case **245.910 ms**, **0 missed events**. Notice Trial 3 reached `245.910 ms` on single-core Wokwi because `Core 0` had to execute synchronous DHT22 bit-banging and OLED I2C rendering every 2 s on the same core, directly demonstrating why dual-core offloading (`Core 1`) on the physical RP2040 improves worst-case jitter (`10.551 ms` vs `245.910 ms`).

## 5. Section 6.2 Overflow Stress Test Evidence (12 Rapid Events -> Capacity-8 Queue)

### Wokwi (Single-Core Sim)
```text
# OVERFLOW_PUSH seq=1 status=ACCEPTED q_count=1/8 missed=0
# OVERFLOW_PUSH seq=2 status=ACCEPTED q_count=2/8 missed=0
# OVERFLOW_PUSH seq=3 status=ACCEPTED q_count=3/8 missed=0
# OVERFLOW_PUSH seq=4 status=ACCEPTED q_count=4/8 missed=0
# OVERFLOW_PUSH seq=5 status=ACCEPTED q_count=5/8 missed=0
# OVERFLOW_PUSH seq=6 status=ACCEPTED q_count=6/8 missed=0
# OVERFLOW_PUSH seq=7 status=ACCEPTED q_count=7/8 missed=0
# OVERFLOW_PUSH seq=8 status=ACCEPTED q_count=8/8 missed=0
# OVERFLOW_PUSH seq=9 status=OVERFLOW_DROPPED q_count=8/8 missed=1
# OVERFLOW_PUSH seq=10 status=OVERFLOW_DROPPED q_count=8/8 missed=2
# OVERFLOW_PUSH seq=11 status=OVERFLOW_DROPPED q_count=8/8 missed=3
# OVERFLOW_PUSH seq=12 status=OVERFLOW_DROPPED q_count=8/8 missed=4
# OVERFLOW_DRAINED=8 q_count=0 state=PRIORITY
# OVERFLOW_RECOVERY state=RECOVERY buzzer_rem=0
# OVERFLOW_FINAL state=NORMAL q_count=0 missed_total=4
```

### Physical Pico H (Dual-Core)
```text
# OVERFLOW_PUSH seq=1 status=ACCEPTED q_count=1/8 missed=0
# OVERFLOW_PUSH seq=2 status=ACCEPTED q_count=2/8 missed=0
# OVERFLOW_PUSH seq=3 status=ACCEPTED q_count=3/8 missed=0
# OVERFLOW_PUSH seq=4 status=ACCEPTED q_count=4/8 missed=0
# OVERFLOW_PUSH seq=5 status=ACCEPTED q_count=5/8 missed=0
# OVERFLOW_PUSH seq=6 status=ACCEPTED q_count=6/8 missed=0
# OVERFLOW_PUSH seq=7 status=ACCEPTED q_count=7/8 missed=0
# OVERFLOW_PUSH seq=8 status=ACCEPTED q_count=8/8 missed=0
# OVERFLOW_PUSH seq=9 status=OVERFLOW_DROPPED q_count=8/8 missed=1
# OVERFLOW_PUSH seq=10 status=OVERFLOW_DROPPED q_count=8/8 missed=2
# OVERFLOW_PUSH seq=11 status=OVERFLOW_DROPPED q_count=8/8 missed=3
# OVERFLOW_PUSH seq=12 status=OVERFLOW_DROPPED q_count=8/8 missed=4
# OVERFLOW_DRAINED=8 q_count=0 state=PRIORITY
# OVERFLOW_RECOVERY state=RECOVERY buzzer_rem=0
# OVERFLOW_FINAL state=NORMAL q_count=0 missed_total=4
```

## 6. Section 6.3 Exact Live-Modification Parameter Reference (`main.py`)

| Parameter | Class / Location | Line | Current Value | Safe Examiner Live Modification & Predicted Effect |
| :--- | :--- | :---: | :---: | :--- |
| `HUM_RED_TH` | `main.py` → `WardrobeConfig` | L58 | `80.0` | Lower from `80.0` to `75.0`: triggers `PRIORITY` red LED, 100% fan, and medium buzzer earlier under rising Sepang humidity. |
| `HUM_RED_RECOVER` | `main.py` → `WardrobeConfig` | L57 | `76.0` | Adjust hysteresis exit threshold (e.g., `72.0`): widens anti-chatter recovery band before `RECOVERY -> NORMAL`. |
| `DOOR_TIMEOUT_S` | `main.py` → `WardrobeConfig` | L59 | `15.0` | Reduce from `15.0` to `5.0`: demonstrates rapid unattended-door `PRIORITY` short-beep alert during live defense. |
| `QUEUE_CAPACITY` | `main.py` → `WardrobeConfig` | L61 | `8` | Change from `8` to `4`: demonstrates earlier `BoundedEventQueue` overflow (`OVERFLOW_DROPPED`) under rapid bursts. |
| `TICK_MS` | `main.py` → `WardrobeConfig` | L62 | `10` | Increase from `10` to `100`: shows direct trade-off between scheduler polling period and worst-case response latency. |
| `RECOVERY_HOLD_MS` | `main.py` → `WardrobeConfig` | L63 | `2000` | Adjust `2000` ms dwell time in `RECOVERY` state before returning to `NORMAL`. |

## 7. Data Provenance
- Raw source logs: `raw_logs/wokwi_baseline.txt`, `raw_logs/wokwi_improved.txt`, `raw_logs/physical_baseline.txt`, `raw_logs/physical_improved.txt`.
- Combined 40-observation dataset: `40_observations_log.csv` (Trials 1–10: Wokwi Baseline, 11–20: Wokwi Improved, 21–30: Physical Baseline, 31–40: Physical Improved).
