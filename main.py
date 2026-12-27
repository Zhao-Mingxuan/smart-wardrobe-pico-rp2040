# main.py - ERA112 Improved Dual-Core Smart Wardrobe Controller
# Hardware pins matched to physical build:
# OLED: VCC=GP0, SDA=GP16, SCL=GP17 | DHT22=GP13 | MC38=GP18 | SW420=GP15 | LDR=GP26
# Fan=GP12 | Strip=GP11 | Buzzer=GP10 (active-low physical / PWM Wokwi) | LEDs: G=GP19, Y=GP20, R=GP21

from machine import Pin, ADC, PWM, I2C, RTC, Timer
import dht
import gc
import os
import time
import _thread

try:
    from ssd1306 import SSD1306_I2C
except ImportError:
    import framebuf

    class SSD1306_I2C(framebuf.FrameBuffer):
        def __init__(self, width, height, i2c, addr=0x3C):
            self.width, self.height, self.i2c, self.addr = width, height, i2c, addr
            self.pages = height // 8
            self.buffer = bytearray(self.pages * width)
            super().__init__(self.buffer, width, height, framebuf.MONO_VLSB)
            for c in (
                0xAE, 0x20, 0x00, 0x40, 0xA1, 0xA8, height - 1, 0xC8, 0xD3, 0x00,
                0xDA, 0x12, 0xD5, 0x80, 0xD9, 0xF1, 0xDB, 0x30, 0x81, 0xFF, 0xA4,
                0xA6, 0x8D, 0x14, 0xAF,
            ):
                self.i2c.writeto(self.addr, bytearray([0x80, c]))
            self.fill(0)
            self.show()

        def show(self):
            for c in (0x21, 0, self.width - 1, 0x22, 0, self.pages - 1):
                self.i2c.writeto(self.addr, bytearray([0x80, c]))
            self.i2c.writeto(self.addr, b"\x40" + self.buffer)


class WardrobeConfig:
    PIN_OLED_VCC = 0
    PIN_OLED_SDA = 16
    PIN_OLED_SCL = 17
    PIN_BUZZER = 10          # Active-low 5V active buzzer (PWM on Wokwi)
    PIN_STRIP_PWM = 11       # 5V 1m LED Strip via AOD4184 MOSFET
    PIN_FAN_PWM = 12         # 4010 5V Fan via AOD4184 MOSFET
    PIN_DHT22 = 13
    PIN_SW420_VIB = 15
    PIN_MC38_DOOR = 18
    PIN_LED_GREEN = 19
    PIN_LED_YELLOW = 20
    PIN_LED_RED = 21
    PIN_LDR_ADC = 26

    # Safe Live-Modifiable Parameters
    HUM_GREEN_RECOVER = 65.0
    HUM_YELLOW_TH = 68.0
    HUM_RED_RECOVER = 76.0
    HUM_RED_TH = 80.0
    DOOR_TIMEOUT_S = 15.0
    VIB_QUIET_MAX = 2
    QUEUE_CAPACITY = 8       # Architecture Technique A: Fixed ring-buffer depth
    TICK_MS = 10             # Architecture Technique B: Non-blocking scheduler tick
    RECOVERY_HOLD_MS = 2000  # Visible RECOVERY dwell duration before returning to NORMAL

    # Set True on physical Pico H (uses Dual Core); set False in Wokwi (single-core simulator)
    USE_DUAL_CORE = True


# Unified 10-trial stimulus schedule (ms from benchmark start): 3 QUIET, 3 NORMAL, 4 BURST
BENCH_SCHEDULE = (
    (1, "QUIET", 450),
    (2, "QUIET", 3250),
    (3, "QUIET", 6050),
    (4, "NORMAL", 8850),
    (5, "NORMAL", 11650),
    (6, "NORMAL", 14450),
    (7, "BURST", 17250),
    (8, "BURST", 17400),
    (9, "BURST", 17550),
    (10, "BURST", 17700),
)


def init_default_time():
    rtc = RTC()
    if time.localtime()[0] < 2026:
        rtc.datetime((2026, 12, 13, 6, 22, 55, 0, 0))


def ensure_log_dir(dir_name="log"):
    try:
        os.mkdir(dir_name)
    except OSError:
        pass


class BoundedEventQueue:
    """Architecture Technique A: Fixed-capacity Ring Buffer FIFO Queue."""

    def __init__(self, capacity=8):
        self.capacity = capacity
        self.buffer = [None] * capacity
        self.head = 0
        self.tail = 0
        self.count = 0
        self.missed_count = 0

    def push(self, evt_type, t_us, cond="NORMAL", meta=None):
        if self.count >= self.capacity:
            self.missed_count += 1
            return False
        self.buffer[self.tail] = (evt_type, t_us, cond, meta)
        self.tail = (self.tail + 1) % self.capacity
        self.count += 1
        return True

    def pop(self):
        if self.count == 0:
            return None
        item = self.buffer[self.head]
        self.buffer[self.head] = None
        self.head = (self.head + 1) % self.capacity
        self.count -= 1
        return item


class NonBlockingBuzzer:
    """Architecture Technique B helper: Non-blocking buzzer state machine (Physical active-low / Wokwi PWM)."""

    def __init__(self, pin, active_low=True, is_wokwi=False):
        self.is_wokwi = is_wokwi
        if self.is_wokwi:
            self.pwm = PWM(Pin(pin))
            self.pwm.freq(2000)
            self.pwm.duty_u16(0)
        else:
            self.on_val = 0 if active_low else 1
            self.off_val = 1 if active_low else 0
            self.pin = Pin(pin, Pin.OUT, value=self.off_val)
        self.rem = 0
        self.on_ms = 100
        self.off_ms = 100
        self.is_sounding = False
        self.last_ms = 0
        self.priority = 0

    def _hw_on(self):
        if self.is_wokwi:
            self.pwm.duty_u16(32768)
        else:
            self.pin.value(self.on_val)

    def _hw_off(self):
        if self.is_wokwi:
            self.pwm.duty_u16(0)
        else:
            self.pin.value(self.off_val)

    def _start(self, beeps, on_ms, off_ms, prio):
        if self.rem > 0 and prio < self.priority:
            return
        self.rem = beeps
        self.on_ms = on_ms
        self.off_ms = off_ms
        self.priority = prio
        self.is_sounding = True
        self._hw_on()
        self.last_ms = time.ticks_ms()

    def trigger_door(self):
        self._start(3, 100, 100, 1)

    def trigger_humidity(self):
        self._start(3, 350, 200, 2)

    def stop(self):
        self.rem = 0
        self.is_sounding = False
        self.priority = 0
        self._hw_off()

    def update(self, now_ms):
        if self.rem <= 0:
            if self.is_sounding:
                self.stop()
            return
        elapsed = time.ticks_diff(now_ms, self.last_ms)
        if self.is_sounding and elapsed >= self.on_ms:
            self._hw_off()
            self.is_sounding = False
            self.last_ms = now_ms
            self.rem -= 1
            if self.rem == 0:
                self.priority = 0
        elif (not self.is_sounding) and elapsed >= self.off_ms:
            self._hw_on()
            self.is_sounding = True
            self.last_ms = now_ms


class ImprovedWardrobeSystem:
    def __init__(self):
        init_default_time()
        ensure_log_dir("log")
        self.is_wokwi = not WardrobeConfig.USE_DUAL_CORE

        # Power up OLED on GP0 before I2C init
        self.oled_vcc = Pin(WardrobeConfig.PIN_OLED_VCC, Pin.OUT, value=1)
        time.sleep_ms(50)
        self.i2c = I2C(0, sda=Pin(WardrobeConfig.PIN_OLED_SDA), scl=Pin(WardrobeConfig.PIN_OLED_SCL), freq=400000)
        self.oled = SSD1306_I2C(128, 64, self.i2c)

        # Inputs
        self.dht_sensor = dht.DHT22(Pin(WardrobeConfig.PIN_DHT22))
        self.door_pin = Pin(WardrobeConfig.PIN_MC38_DOOR, Pin.IN, Pin.PULL_UP)
        self.vib_pin = Pin(WardrobeConfig.PIN_SW420_VIB, Pin.IN, Pin.PULL_DOWN)
        self.ldr_adc = ADC(Pin(WardrobeConfig.PIN_LDR_ADC))

        # Outputs
        self.fan_pwm = PWM(Pin(WardrobeConfig.PIN_FAN_PWM))
        self.fan_pwm.freq(1000)
        self.fan_pwm.duty_u16(0)

        self.strip_pwm = PWM(Pin(WardrobeConfig.PIN_STRIP_PWM))
        self.strip_pwm.freq(1000)
        self.strip_pwm.duty_u16(0)

        self.buzzer = NonBlockingBuzzer(WardrobeConfig.PIN_BUZZER, active_low=True, is_wokwi=self.is_wokwi)
        self.led_g = Pin(WardrobeConfig.PIN_LED_GREEN, Pin.OUT, value=1)
        self.led_y = Pin(WardrobeConfig.PIN_LED_YELLOW, Pin.OUT, value=0)
        self.led_r = Pin(WardrobeConfig.PIN_LED_RED, Pin.OUT, value=0)

        # Shared state between Core 0 (real-time control) and Core 1 (DHT22 + logging + OLED)
        self.queue = BoundedEventQueue(WardrobeConfig.QUEUE_CAPACITY)
        self.state = "NORMAL"
        self.recovery_start_ms = None
        self.temp = 27.0
        self.hum = 65.0
        self.fan_pct = 0
        self.strip_pct = 0
        self.light_pct = 50.0
        self.door_open = (self.door_pin.value() == 1)
        self.door_open_ms = time.ticks_ms() if self.door_open else None
        self.vib_count = 0
        self.last_vib_ms = 0
        self.last_door_irq_ms = 0
        self.last_hum_alert_ms = -10000
        self.last_door_alert_ms = -10000
        self.in_red_alarm = False
        self.door_alert_active = False
        self.last_latency_ms = 0.0
        self.running = True
        self.pending_log = False
        self.log_lock = _thread.allocate_lock() if WardrobeConfig.USE_DUAL_CORE else None

        # Hardware interrupts
        self.door_pin.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._door_irq)
        self.vib_pin.irq(trigger=Pin.IRQ_RISING, handler=self._vib_irq)

        gc.collect()
        print(f"# MEM_FREE_BOOT_BYTES={gc.mem_free()}")

    def _door_irq(self, pin):
        t_us = time.ticks_us()
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_door_irq_ms) < 30:
            return
        self.last_door_irq_ms = now
        evt = "DOOR_OPEN" if pin.value() == 1 else "DOOR_CLOSE"
        self.queue.push(evt, t_us, "LIVE")

    def _vib_irq(self, pin):
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_vib_ms) > 50:
            self.vib_count += 1
            self.last_vib_ms = now

    def set_leds(self, color):
        self.led_g.value(1 if color == "GREEN" else 0)
        self.led_y.value(1 if color == "YELLOW" else 0)
        self.led_r.value(1 if color == "RED" else 0)

    def enter_recovery(self, now_ms):
        if self.state == "PRIORITY":
            self.state = "RECOVERY"
            self.recovery_start_ms = now_ms
            self.buzzer.stop()

    def update_state_transitions(self, now_ms):
        if self.state == "PRIORITY":
            hum_cleared = (not self.in_red_alarm) and (self.hum is None or self.hum < WardrobeConfig.HUM_RED_RECOVER)
            door_cleared = (not self.door_alert_active)
            if hum_cleared and door_cleared:
                self.enter_recovery(now_ms)
        elif self.state == "RECOVERY":
            if self.recovery_start_ms is None:
                self.recovery_start_ms = now_ms
            if time.ticks_diff(now_ms, self.recovery_start_ms) >= WardrobeConfig.RECOVERY_HOLD_MS:
                self.state = "NORMAL"
                self.recovery_start_ms = None

    def update_fan_and_leds(self, hum):
        if hum is None:
            return
        if hum >= WardrobeConfig.HUM_RED_TH:
            self.in_red_alarm = True
            self.fan_pct = 100
            self.fan_pwm.duty_u16(65535)
            self.set_leds("RED")
            return
        if self.in_red_alarm and hum >= WardrobeConfig.HUM_RED_RECOVER:
            self.fan_pct = 100
            self.fan_pwm.duty_u16(65535)
            self.set_leds("RED")
            return
        self.in_red_alarm = False

        if hum >= WardrobeConfig.HUM_YELLOW_TH:
            self.fan_pct = int(40 + (hum - 68.0) / 12.0 * 45)
            self.fan_pwm.duty_u16(int(self.fan_pct * 65535 / 100))
            self.set_leds("YELLOW")
        elif hum < WardrobeConfig.HUM_GREEN_RECOVER:
            self.fan_pct = 0
            self.fan_pwm.duty_u16(0)
            self.set_leds("GREEN")
        else:
            self.fan_pct = 40 if self.fan_pct > 0 else 0
            self.fan_pwm.duty_u16(int(self.fan_pct * 65535 / 100))
            self.set_leds("GREEN")

    def update_strip(self, force_open=False):
        raw = self.ldr_adc.read_u16()
        if self.is_wokwi:
            raw = 65535 - raw
        pct = (raw - 1000) * 100.0 / (40000 - 1000)
        self.light_pct = max(0.0, min(100.0, pct))
        if self.door_open or force_open:
            self.strip_pct = int(100.0 - self.light_pct * 0.85)
            self.strip_pwm.duty_u16(int(self.strip_pct * 65535 / 100))
        else:
            self.strip_pct = 0
            self.strip_pwm.duty_u16(0)

    def handle_priority_event(self, reason, t_event_us, cond, bench_results=None, bench_idx=None):
        self.state = "PRIORITY"
        self.recovery_start_ms = None
        if reason == "HIGH_HUMIDITY":
            self.in_red_alarm = True
            self.set_leds("RED")
            self.fan_pct = 100
            self.fan_pwm.duty_u16(65535)
            self.buzzer.trigger_humidity()
        else:
            self.door_alert_active = True
            self.buzzer.trigger_door()
        t_output_us = time.ticks_us()
        self.last_latency_ms = time.ticks_diff(t_output_us, t_event_us) / 1000.0
        if bench_results is not None and bench_idx is not None:
            bench_results[bench_idx - 1] = (bench_idx, cond, t_event_us, t_output_us, self.last_latency_ms, 0)

    def process_queue(self, now_ms, bench_results=None):
        while True:
            item = self.queue.pop()
            if item is None:
                break
            evt, t_us, cond, meta = item
            if evt == "DOOR_OPEN":
                self.door_open = True
                self.door_open_ms = now_ms
                self.update_strip()
            elif evt == "DOOR_CLOSE":
                self.door_open = False
                self.door_open_ms = None
                self.door_alert_active = False
                self.update_strip()
                if self.state == "PRIORITY" and (not self.in_red_alarm and self.hum < WardrobeConfig.HUM_RED_RECOVER):
                    self.enter_recovery(now_ms)
            elif evt in ("HIGH_HUMIDITY", "DOOR_UNATTENDED"):
                self.handle_priority_event(evt, t_us, cond, bench_results=bench_results, bench_idx=meta)

    def read_dht(self):
        try:
            self.dht_sensor.measure()
            self.temp = self.dht_sensor.temperature()
            self.hum = self.dht_sensor.humidity()
            self.pending_log = True
        except OSError:
            pass

    def flush_dht_log(self):
        if not self.pending_log:
            return
        self.pending_log = False
        try:
            t = time.localtime()
            fp = f"log/{t[0]:04d}{t[1]:02d}{t[2]:02d}_{t[3]:02d}.txt"
            ts = f"{t[0]:04d}-{t[1]:02d}-{t[2]:02d} {t[3]:02d}:{t[4]:02d}:{t[5]:02d}"
            with open(fp, "a") as f:
                f.write(f"{ts}, Temp: {self.temp:.1f}C, Hum: {self.hum:.1f}%\n")
        except OSError:
            pass

    def render_oled(self):
        if self.log_lock:
            self.log_lock.acquire()
        try:
            self.oled.fill(0)
            self.oled.text(f"ST:{self.state[:4]} Q:{self.queue.count}/{self.queue.missed_count}", 0, 0)
            self.oled.text(f"H:{self.hum:.1f}% Fan:{self.fan_pct}%", 0, 16)
            d_s = "OPEN" if self.door_open else "SHUT"
            self.oled.text(f"Door:{d_s} Vib:{self.vib_count}", 0, 32)
            self.oled.text(f"Lat:{self.last_latency_ms:.2f}ms", 0, 48)
            self.oled.show()
        finally:
            if self.log_lock:
                self.log_lock.release()

    def core1_worker(self):
        """Core 1: Handles slow DHT22 1-Wire polling and I2C OLED rendering (no Flash writes on Core 1)."""
        last_dht = time.ticks_ms() - 2000
        last_oled = time.ticks_ms()
        while self.running:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_dht) >= 2000:
                last_dht = now
                self.read_dht()
                self.vib_count = 0
            if time.ticks_diff(now, last_oled) >= 250:
                last_oled = now
                self.render_oled()
            time.sleep_ms(20)

    def run_10_trial_benchmark(self):
        """
        Genuine unified 10-trial benchmark using asynchronous 10 ms Timer stimuli
        against the real non-blocking 10 ms scheduler loop (3 QUIET, 3 NORMAL, 4 BURST).
        """
        print("# === Improved 10-Trial Benchmark (Non-Blocking 10ms Scheduler + BoundedEventQueue) ===")
        self.queue.missed_count = 0
        results = [None] * len(BENCH_SCHEDULE)
        bench_state = {"step": 0, "done": False}
        bench_start_ms = time.ticks_ms()

        def stim_cb(t):
            st = bench_state["step"]
            if st >= len(BENCH_SCHEDULE):
                bench_state["done"] = True
                return
            elapsed = time.ticks_diff(time.ticks_ms(), bench_start_ms)
            idx, cond, target_ms = BENCH_SCHEDULE[st]
            if elapsed >= target_ms:
                t_ev = time.ticks_us()
                if not self.queue.push("HIGH_HUMIDITY", t_ev, cond, meta=idx):
                    results[idx - 1] = (idx, cond, t_ev, None, None, 1)
                bench_state["step"] = st + 1
                if bench_state["step"] >= len(BENCH_SCHEDULE):
                    bench_state["done"] = True

        stim_timer = Timer(-1)
        stim_timer.init(mode=Timer.PERIODIC, period=10, callback=stim_cb)

        last_dht = time.ticks_ms()
        last_oled = time.ticks_ms()
        last_sec = time.ticks_ms()

        try:
            while not (bench_state["done"] and self.queue.count == 0):
                now = time.ticks_ms()
                elapsed_b = time.ticks_diff(now, bench_start_ms)
                sim_normal_load = (7000 <= elapsed_b < 16000)

                self.process_queue(now, bench_results=results)
                self.update_strip(force_open=sim_normal_load)
                self.buzzer.update(now)

                if time.ticks_diff(now, last_sec) >= 250:
                    last_sec = now
                    self.in_red_alarm = False
                    hum_val = 74.0 if sim_normal_load else min(self.hum, 74.0)
                    self.update_fan_and_leds(hum_val)
                    self.buzzer.stop()
                    if self.state == "PRIORITY":
                        self.state = "RECOVERY"
                        self.recovery_start_ms = now
                    elif self.state == "RECOVERY":
                        self.state = "NORMAL"

                if not WardrobeConfig.USE_DUAL_CORE:
                    if time.ticks_diff(now, last_dht) >= 2000:
                        last_dht = now
                        self.read_dht()
                        self.vib_count = 0
                    if time.ticks_diff(now, last_oled) >= 250:
                        last_oled = now
                        self.render_oled()

                time.sleep_ms(WardrobeConfig.TICK_MS)

            time.sleep_ms(100)
        finally:
            stim_timer.deinit()
            self.buzzer.stop()
            self.in_red_alarm = False
            self.fan_pct = 0
            self.fan_pwm.duty_u16(0)
            self.strip_pwm.duty_u16(0)
            self.set_leds("GREEN")
            self.state = "NORMAL"

        env = "Physical" if WardrobeConfig.USE_DUAL_CORE else "Wokwi"
        for r in results:
            idx, cond, t_ev, t_out, lat_ms, missed = r
            if missed:
                print(f"{idx},{env},Improved,{cond},{t_ev},NA,NA,1")
            else:
                print(f"{idx},{env},Improved,{cond},{t_ev},{t_out},{lat_ms:.3f},0")

        gc.collect()
        print(f"# MEM_FREE_AFTER_BENCH_BYTES={gc.mem_free()}")
        print("# === Benchmark Complete; Live Dual-Core Monitoring Active ===")

    def run_overflow_demo(self):
        """Section 6.2 & PPT Slide 4 evidence: Push 12 rapid events into capacity-8 queue, log drops & recovery."""
        print("# === Overflow Stress Test (12 Rapid Events into Capacity-8 Queue) ===")
        self.queue.missed_count = 0
        while self.queue.pop() is not None:
            pass

        for seq in range(1, 13):
            ok = self.queue.push("HIGH_HUMIDITY", time.ticks_us(), "OVERFLOW_TEST", meta=seq)
            status = "ACCEPTED" if ok else "OVERFLOW_DROPPED"
            print(f"# OVERFLOW_PUSH seq={seq} status={status} q_count={self.queue.count}/{self.queue.capacity} missed={self.queue.missed_count}")

        drained = 0
        while True:
            item = self.queue.pop()
            if item is None:
                break
            evt, t_us, cond, meta = item
            self.handle_priority_event(evt, t_us, cond)
            drained += 1
        print(f"# OVERFLOW_DRAINED={drained} q_count={self.queue.count} state={self.state}")

        self.in_red_alarm = False
        self.enter_recovery(time.ticks_ms())
        print(f"# OVERFLOW_RECOVERY state={self.state} buzzer_rem={self.buzzer.rem}")
        self.fan_pct = 0
        self.fan_pwm.duty_u16(0)
        self.set_leds("GREEN")
        self.state = "NORMAL"
        self.recovery_start_ms = None
        print(f"# OVERFLOW_FINAL state={self.state} q_count={self.queue.count} missed_total={self.queue.missed_count}")
        print("# === Overflow Stress Test Complete ===")

    def run(self, run_benchmark=True, run_overflow=True, exit_after_bench=False):
        print("Trial,Environment,Program,Condition,Event_us,Output_us,Latency_ms,Missed")
        if WardrobeConfig.USE_DUAL_CORE:
            _thread.start_new_thread(self.core1_worker, ())

        if run_benchmark:
            self.run_10_trial_benchmark()

        if run_overflow:
            self.run_overflow_demo()

        if exit_after_bench:
            self.running = False
            time.sleep_ms(400)
            self.buzzer.stop()
            self.fan_pwm.duty_u16(0)
            self.strip_pwm.duty_u16(0)
            self.set_leds("GREEN")
            return

        last_dht = time.ticks_ms()
        last_oled = time.ticks_ms()
        last_sec = time.ticks_ms()

        while self.running:
            now = time.ticks_ms()
            self.process_queue(now)
            self.update_strip()
            self.buzzer.update(now)

            if time.ticks_diff(now, last_sec) >= 500:
                last_sec = now
                actual_open = (self.door_pin.value() == 1)
                if actual_open != self.door_open:
                    self.door_open = actual_open
                    self.door_open_ms = now if actual_open else None
                    if not actual_open:
                        self.door_alert_active = False
                self.flush_dht_log()
                self.update_fan_and_leds(self.hum)
                if self.hum >= WardrobeConfig.HUM_RED_TH and time.ticks_diff(now, self.last_hum_alert_ms) >= 10000:
                    self.last_hum_alert_ms = now
                    self.queue.push("HIGH_HUMIDITY", time.ticks_us(), "LIVE")
                elif self.door_open and self.door_open_ms is not None:
                    open_s = time.ticks_diff(now, self.door_open_ms) / 1000.0
                    if open_s >= WardrobeConfig.DOOR_TIMEOUT_S and self.vib_count <= WardrobeConfig.VIB_QUIET_MAX:
                        if time.ticks_diff(now, self.last_door_alert_ms) >= 10000:
                            self.last_door_alert_ms = now
                            self.queue.push("DOOR_UNATTENDED", time.ticks_us(), "LIVE")
                    else:
                        self.door_alert_active = False
                else:
                    self.door_alert_active = False

                self.update_state_transitions(now)

            # Single-core fallback when running on Wokwi simulator
            if not WardrobeConfig.USE_DUAL_CORE:
                if time.ticks_diff(now, last_dht) >= 2000:
                    last_dht = now
                    self.read_dht()
                    self.vib_count = 0
                if time.ticks_diff(now, last_oled) >= 250:
                    last_oled = now
                    self.render_oled()

            time.sleep_ms(WardrobeConfig.TICK_MS)


if __name__ == "__main__":
    sys_ctrl = ImprovedWardrobeSystem()
    sys_ctrl.run(run_benchmark=True, run_overflow=True, exit_after_bench=False)