import time
from machine import Pin, PWM

# --- 1. CẤU HÌNH 5 CẢM BIẾN TCRT5000 RỜI (Trái -> Phải) ---
# index 0: GPIO23 (Trái xa)
# index 1: GPIO22 (Trái gần)
# index 2: GPIO21 (Giữa)
# index 3: GPIO19 (Phải gần)
# index 4: GPIO18 (Phải xa)
SENSOR_PINS = [23, 22, 21, 19, 18]
sensors = [Pin(p, Pin.IN) for p in SENSOR_PINS]

# Đặt 0 nếu ngõ DO xuất LOW (0) khi gặp line đen; đặt 1 nếu xuất HIGH (1) khi gặp line đen
BLACK_LINE_LEVEL = 0

# --- ĐÈN LED RGB BÁO TRẠNG THÁI (R=4, G=16, B=17) ---
RGB_R_PIN = 4
RGB_G_PIN = 16
RGB_B_PIN = 17
RGB_COMMON_ANODE = False  # False = Cathode chung (nối GND); True = Anode chung (nối 3.3V)

rgb_r = Pin(RGB_R_PIN, Pin.OUT)
rgb_g = Pin(RGB_G_PIN, Pin.OUT)
rgb_b = Pin(RGB_B_PIN, Pin.OUT)


def set_rgb(r, g, b):
    if RGB_COMMON_ANODE:
        rgb_r.value(0 if r else 1)
        rgb_g.value(0 if g else 1)
        rgb_b.value(0 if b else 1)
    else:
        rgb_r.value(1 if r else 0)
        rgb_g.value(1 if g else 0)
        rgb_b.value(1 if b else 0)


def rgb_off():
    set_rgb(0, 0, 0)


def rgb_green():      # Đi thẳng -> màu lục
    set_rgb(0, 1, 0)


def rgb_red():        # Rẽ trái -> màu đỏ
    set_rgb(1, 0, 0)


def rgb_blue():       # Rẽ phải -> màu xanh
    set_rgb(0, 0, 1)


rgb_off()

# --- 2. CẤU HÌNH MOTOR L298N ---
# Motor trái
in1 = Pin(26, Pin.OUT)
in2 = Pin(27, Pin.OUT)
ena = PWM(Pin(14), freq=1000)

# Motor phải
in3 = Pin(33, Pin.OUT)
in4 = Pin(25, Pin.OUT)
enb = PWM(Pin(32), freq=1000)

# --- 3. THÔNG SỐ TỐC ĐỘ, PID & TỰ CHẠY ---
BASE_SPEED = 500
MAX_SPEED = 700 
MIN_SPEED = -500

KP = 1000.0
KI = 0.2
KD = 500.0
I_MAX = 250.0

WEIGHTS = [-3.0, -1.2, 0.0, 1.2, 3.0]
LOST_GRACE_MS = 250
AUTO_START_ON_LINE = True


def set_one_motor(pwm_pin, p_in1, p_in2, speed):
    speed = max(-1023, min(1023, int(speed)))
    pwm_pin.duty(abs(speed))

    if speed > 0:
        p_in1.value(1)
        p_in2.value(0)
    elif speed < 0:
        p_in1.value(0)
        p_in2.value(1)
    else:
        p_in1.value(0)
        p_in2.value(0)


def drive_motors(left_speed, right_speed):
    set_one_motor(ena, in1, in2, left_speed)
    set_one_motor(enb, in3, in4, right_speed)


def stop_motors():
    drive_motors(0, 0)


def read_sensors():
    return [1 if s.value() == BLACK_LINE_LEVEL else 0 for s in sensors]


def calc_error(states):
    active = sum(states)
    if active == 0:
        return None, 0
    weighted_sum = 0.0
    for val, w in zip(states, WEIGHTS):
        if val:
            weighted_sum += w
    return weighted_sum / active, active


def clamp_speed(spd):
    return max(MIN_SPEED, min(MAX_SPEED, spd))


def update_rgb_by_motion(left_spd, right_spd, has_line):
    if not has_line:
        rgb_off()
        return
    diff = right_spd - left_spd
    if diff > 25:
        rgb_red()       # Rẽ trái -> màu đỏ
    elif diff < -25:
        rgb_blue()      # Rẽ phải -> màu xanh
    else:
        rgb_green()     # Đi thẳng -> màu lục


def main():
    stop_motors()
    rgb_off()

    running = not AUTO_START_ON_LINE
    integral = 0.0
    prev_error = 0.0
    last_turn_dir = 0
    lost_since_ms = None
    last_loop_ms = time.ticks_ms()

    try:
        while True:
            now_ms = time.ticks_ms()
            dt_ms = time.ticks_diff(now_ms, last_loop_ms)
            if dt_ms <= 0:
                dt_ms = 1
            last_loop_ms = now_ms
            dt = dt_ms / 1000.0

            states = read_sensors()
            error, active = calc_error(states)

            # Tự động chạy PID ngay khi gặp line (1..4 mắt) nếu bật AUTO_START_ON_LINE
            if not running and AUTO_START_ON_LINE and (0 < active < 5):
                running = True
                integral = 0.0
                prev_error = 0.0
                last_turn_dir = 0
                lost_since_ms = None

            if not running:
                rgb_off()
                stop_motors()
                integral = 0.0
                prev_error = 0.0
                lost_since_ms = None
                time.sleep_ms(10)
                continue

            # 5 mắt cùng thấy line đen -> tắt LED RGB và dừng hẳn
            if active == 5:
                rgb_off()
                stop_motors()
                running = False
                integral = 0.0
                prev_error = 0.0
                last_turn_dir = 0
                lost_since_ms = None
                time.sleep_ms(10)
                continue

            if error is not None:
                lost_since_ms = None

                if error < -0.25:
                    last_turn_dir = -1
                elif error > 0.25:
                    last_turn_dir = 1
                elif abs(error) <= 0.1:
                    last_turn_dir = 0

                p_term = KP * error
                integral = max(-I_MAX, min(I_MAX, integral + error * dt))
                i_term = KI * integral
                d_term = KD * ((error - prev_error) / dt)
                prev_error = error

                correction = p_term + i_term + d_term

                left_spd = clamp_speed(BASE_SPEED + correction)
                right_spd = clamp_speed(BASE_SPEED - correction)
                drive_motors(left_spd, right_spd)
                update_rgb_by_motion(left_spd, right_spd, True)
            else:
                if lost_since_ms is None:
                    lost_since_ms = now_ms

                elapsed = time.ticks_diff(now_ms, lost_since_ms)
                if elapsed <= LOST_GRACE_MS and last_turn_dir != 0:
                    search_delta = max(160.0, KP * 1.2)
                    if last_turn_dir < 0:
                        l_spd = clamp_speed(BASE_SPEED - search_delta)
                        r_spd = clamp_speed(BASE_SPEED + search_delta)
                        drive_motors(l_spd, r_spd)
                        rgb_red()
                    else:
                        l_spd = clamp_speed(BASE_SPEED + search_delta)
                        r_spd = clamp_speed(BASE_SPEED - search_delta)
                        drive_motors(l_spd, r_spd)
                        rgb_blue()
                else:
                    stop_motors()
                    rgb_off()
                    running = False
                    integral = 0.0
                    prev_error = 0.0

            time.sleep_ms(5)
    finally:
        rgb_off()
        stop_motors()


main()