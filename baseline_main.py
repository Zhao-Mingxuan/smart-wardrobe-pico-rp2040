# baseline_main.py - ERA112 Baseline Dual-Core Smart Wardrobe Controller
# Uses Core 0 (blocking polling loop, single-slot pending event without FIFO queue)
# + Core 1 (OLED display) on Physical Pico H (USE_DUAL_CORE = True).
# On Wokwi single-core simulator, set USE_DUAL_CORE = False.

from machine import Pin, ADC, PWM, I2C, Timer, disable_irq, enable_irq
import dht
import gc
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


USE_DUAL_CORE = True  # True on Physical Pico H, False on Wokwi
IS_WOKWI = not USE_DUAL_CORE

# Sepang, Malaysia calibrated humidity thresholds (%RH)
HUM_GREEN_RECOVER = 65.0
HUM_YELLOW_TH = 68.0
HUM_RED_RECOVER = 76.0
HUM_RED_TH = 80.0
DOOR_TIMEOUT_S = 15.0
VIB_QUIET_MAX = 2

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


class BaselineBuzzer:
    """Physical uses active-low digital Pin(10); Wokwi uses 2kHz PWM on wokwi-buzzer."""

    def __init__(self, pin_num=10, is_wokwi=False):
        self.is_wokwi = is_wokwi
        if self.is_wokwi:
            self.pwm = PWM(Pin(pin_num))
            self.pwm.freq(2000)
            self.pwm.duty_u16(0)
        else:
            self.pin = Pin(pin_num, Pin.OUT, value=1)

    def on(self):
        if self.is_wokwi:
            self.pwm.duty_u16(32768)
        else:
            self.pin.value(0)

    def off(self):
        if self.is_wokwi:
            self.pwm.duty_u16(0)
        else:
            self.pin.value(1)

    def blocking_beeps(self, count=3, on_ms=350, off_ms=200):
        for _ in range(count):
            self.on()
            time.sleep_ms(on_ms)
            self.off()
            time.sleep_ms(off_ms)


shared = {
    "hum": 65.0,
    "temp": 27.0,
    "state": "NORMAL",
    "fan_pct": 0,
    "strip_pct": 0,
    "door_open": False,
    "vib_count": 0,
    "lat_ms": 0.0,
    "running": True,
}


def run_baseline(run_benchmark=True, exit_after_bench=False):
    oled_vcc = Pin(0, Pin.OUT, value=1)
    time.sleep_ms(50)
    i2c = I2C(0, sda=Pin(16), scl=Pin(17), freq=400000)
    oled = SSD1306_I2C(128, 64, i2c)

    dht_sensor = dht.DHT22(Pin(13))
    door_pin = Pin(18, Pin.IN, Pin.PULL_UP)
    vib_pin = Pin(15, Pin.IN, Pin.PULL_DOWN)
    ldr_adc = ADC(Pin(26))

    fan_pwm = PWM(Pin(12))
    fan_pwm.freq(1000)
    fan_pwm.duty_u16(0)

    strip_pwm = PWM(Pin(11))
    strip_pwm.freq(1000)
    strip_pwm.duty_u16(0)

    buzzer = BaselineBuzzer(10, is_wokwi=IS_WOKWI)
    led_g = Pin(19, Pin.OUT, value=1)
    led_y = Pin(20, Pin.OUT, value=0)
    led_r = Pin(21, Pin.OUT, value=0)

    def set_leds(color):
        led_g.value(1 if color == "GREEN" else 0)
        led_y.value(1 if color == "YELLOW" else 0)
        led_r.value(1 if color == "RED" else 0)

    def read_light_pct():
        raw = ldr_adc.read_u16()
        if IS_WOKWI:
            raw = 65535 - raw
        pct = (raw - 1000) * 100.0 / (40000 - 1000)
        return max(0.0, min(100.0, pct))

    def update_outputs_normal(hum, door_open):
        light_pct = read_light_pct()
        if door_open:
            sp = int(100.0 - light_pct * 0.85)
            shared["strip_pct"] = sp
            strip_pwm.duty_u16(int(sp * 65535 / 100))
        else:
            shared["strip_pct"] = 0
            strip_pwm.duty_u16(0)

        if hum >= HUM_RED_TH:
            shared["fan_pct"] = 100
            fan_pwm.duty_u16(65535)
            set_leds("RED")
        elif hum >= HUM_YELLOW_TH:
            pct = int(40 + (hum - 68.0) / 12.0 * 45)
            shared["fan_pct"] = pct
            fan_pwm.duty_u16(int(pct * 65535 / 100))
            set_leds("YELLOW")
        elif hum < HUM_GREEN_RECOVER:
            shared["fan_pct"] = 0
            fan_pwm.duty_u16(0)
            set_leds("GREEN")
        else:
            pct = 40 if shared["fan_pct"] > 0 else 0
            shared["fan_pct"] = pct
            fan_pwm.duty_u16(int(pct * 65535 / 100))
            set_leds("GREEN")

    def core1_oled_loop():
        while shared["running"]:
            oled.fill(0)
            oled.text("BASE " + shared["state"][:4], 0, 0)
            oled.text(f"H:{shared['hum']:.1f}% F:{shared['fan_pct']}%", 0, 16)
            d_s = "OPEN" if shared["door_open"] else "SHUT"
            oled.text(f"D:{d_s} V:{shared['vib_count']}", 0, 32)
            oled.text(f"Lat:{shared['lat_ms']:.1f}ms", 0, 48)
            oled.show()
            time.sleep_ms(500)

    if USE_DUAL_CORE:
        _thread.start_new_thread(core1_oled_loop, ())

    gc.collect()
    print(f"# MEM_FREE_BOOT_BYTES={gc.mem_free()}")

    env = "Physical" if USE_DUAL_CORE else "Wokwi"
    print("Trial,Environment,Program,Condition,Event_us,Output_us,Latency_ms,Missed")

    last_dht_ms = time.ticks_ms() - 2000
    door_open_ms = None
    in_red_alarm = False
    vib_count = 0
    prev_vib = 0

    if run_benchmark:
        print("# === Baseline 10-Trial Benchmark (Blocking Polling Loop, Single-Slot Pending) ===")
        results = [None] * len(BENCH_SCHEDULE)
        bench_state = {"pending": None, "step": 0, "done": False}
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
                irq_s = disable_irq()
                old = bench_state["pending"]
                if old is not None:
                    old_idx, old_cond, old_tev = old
                    results[old_idx - 1] = (old_idx, old_cond, old_tev, None, None, 1)
                bench_state["pending"] = (idx, cond, t_ev)
                bench_state["step"] = st + 1
                if bench_state["step"] >= len(BENCH_SCHEDULE):
                    bench_state["done"] = True
                enable_irq(irq_s)

        stim_timer = Timer(-1)
        stim_timer.init(mode=Timer.PERIODIC, period=10, callback=stim_cb)

        try:
            while not (bench_state["done"] and bench_state["pending"] is None):
                now = time.ticks_ms()
                if time.ticks_diff(now, last_dht_ms) >= 2000:
                    last_dht_ms = now
                    try:
                        dht_sensor.measure()
                        shared["hum"] = dht_sensor.humidity()
                        shared["temp"] = dht_sensor.temperature()
                    except OSError:
                        pass

                cur_vib = vib_pin.value()
                if cur_vib == 1 and prev_vib == 0:
                    vib_count += 1
                prev_vib = cur_vib
                shared["vib_count"] = vib_count

                # Active workload during NORMAL trials (elapsed between 7000 ms and 16000 ms)
                elapsed_b = time.ticks_diff(now, bench_start_ms)
                sim_normal_load = (7000 <= elapsed_b < 16000)
                door_open_now = (door_pin.value() == 1) or sim_normal_load
                shared["door_open"] = door_open_now
                hum_val = 74.0 if sim_normal_load else shared["hum"]
                update_outputs_normal(hum_val, door_open_now)

                if not USE_DUAL_CORE:
                    oled.fill(0)
                    oled.text("BASE " + shared["state"][:4], 0, 0)
                    oled.text(f"H:{hum_val:.1f}% F:{shared['fan_pct']}%", 0, 16)
                    oled.text(f"Lat:{shared['lat_ms']:.1f}ms", 0, 48)
                    oled.show()

                # Blocking polling interval
                time.sleep_ms(500)

                # Poll single-slot pending event
                irq_s = disable_irq()
                item = bench_state["pending"]
                bench_state["pending"] = None
                enable_irq(irq_s)

                if item is not None:
                    idx, cond, t_ev = item
                    shared["state"] = "PRIORITY"
                    shared["fan_pct"] = 100
                    set_leds("RED")
                    fan_pwm.duty_u16(65535)
                    buzzer.on()
                    t_out = time.ticks_us()
                    lat_ms = time.ticks_diff(t_out, t_ev) / 1000.0
                    shared["lat_ms"] = lat_ms
                    results[idx - 1] = (idx, cond, t_ev, t_out, lat_ms, 0)

                    # Real blocking 3-beep sequence (3 * (350ms ON + 200ms OFF) = 1650ms)
                    buzzer.off()
                    buzzer.blocking_beeps(count=3, on_ms=350, off_ms=200)

                    # Explicit RECOVERY state transition before returning to NORMAL
                    shared["state"] = "RECOVERY"
                    fan_pwm.duty_u16(0)
                    shared["fan_pct"] = 0
                    set_leds("GREEN")
                    time.sleep_ms(100)
                    shared["state"] = "NORMAL"

            time.sleep_ms(200)
        finally:
            stim_timer.deinit()
            buzzer.off()
            fan_pwm.duty_u16(0)
            strip_pwm.duty_u16(0)
            set_leds("GREEN")

        for r in results:
            idx, cond, t_ev, t_out, lat_ms, missed = r
            if missed:
                print(f"{idx},{env},Baseline,{cond},{t_ev},NA,NA,1")
            else:
                print(f"{idx},{env},Baseline,{cond},{t_ev},{t_out},{lat_ms:.3f},0")

        gc.collect()
        print(f"# MEM_FREE_AFTER_BENCH_BYTES={gc.mem_free()}")
        print("# === Baseline Benchmark Complete ===")

    if exit_after_bench:
        shared["running"] = False
        time.sleep_ms(600)
        return

    # Continuous live blocking monitoring loop using all 4 inputs & all 4 outputs
    while True:
        now = time.ticks_ms()
        if time.ticks_diff(now, last_dht_ms) >= 2000:
            last_dht_ms = now
            try:
                dht_sensor.measure()
                shared["hum"] = dht_sensor.humidity()
                shared["temp"] = dht_sensor.temperature()
            except OSError:
                pass
            vib_count = 0

        cur_vib = vib_pin.value()
        if cur_vib == 1 and prev_vib == 0:
            vib_count += 1
        prev_vib = cur_vib
        shared["vib_count"] = vib_count

        door_open = (door_pin.value() == 1)
        shared["door_open"] = door_open
        if door_open:
            if door_open_ms is None:
                door_open_ms = now
            door_open_s = time.ticks_diff(now, door_open_ms) / 1000.0
        else:
            door_open_ms = None
            door_open_s = 0.0

        hum = shared["hum"]
        update_outputs_normal(hum, door_open)

        if hum >= HUM_RED_TH:
            in_red_alarm = True
            shared["state"] = "PRIORITY"
            shared["fan_pct"] = 100
            set_leds("RED")
            fan_pwm.duty_u16(65535)
            buzzer.blocking_beeps(count=3, on_ms=350, off_ms=200)
        elif door_open and door_open_s >= DOOR_TIMEOUT_S and vib_count <= VIB_QUIET_MAX:
            shared["state"] = "PRIORITY"
            buzzer.blocking_beeps(count=3, on_ms=100, off_ms=100)
        elif shared["state"] == "PRIORITY":
            if (not in_red_alarm or hum < HUM_RED_RECOVER) and (not door_open or vib_count > VIB_QUIET_MAX):
                in_red_alarm = False
                shared["state"] = "RECOVERY"
                buzzer.off()
        elif shared["state"] == "RECOVERY":
            shared["state"] = "NORMAL"

        if not USE_DUAL_CORE:
            oled.fill(0)
            oled.text("BASE " + shared["state"][:4], 0, 0)
            oled.text(f"H:{hum:.1f}% F:{shared['fan_pct']}%", 0, 16)
            d_s = "OPEN" if door_open else "SHUT"
            oled.text(f"D:{d_s} V:{vib_count}", 0, 32)
            oled.text(f"Lat:{shared['lat_ms']:.1f}ms", 0, 48)
            oled.show()

        time.sleep_ms(500)


if __name__ == "__main__":
    run_baseline(run_benchmark=True, exit_after_bench=False)
