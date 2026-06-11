import time
import sys
import threading
from collections import deque
from flask import Flask, render_template, request, jsonify
import RPi.GPIO as GPIO

# RPi.GPIO の PWM は終了時に __del__ から stop() を再実行して
# lgpio 側で例外になることがあるため、デストラクタを無効化する。
try:
    GPIO.PWM.__del__ = lambda self: None
except Exception:
    pass

app = Flask(__name__)

# --- GPIOピン配置の設定 (実習環境に合わせて適宜変更してください) ---
SERVO_PIN = 20      # サーボモーター (PWM)
LED_PIN = 12        # 単色LED (PWM調光用)
TRIG_PIN = 14       # 超音波センサー Trigger
ECHO_PIN = 15       # 超音波センサー Echo

# --- 安定動作のための設定 ---
ECHO_TIMEOUT_SEC = 0.03   # Echo待ちタイムアウト
LOOP_INTERVAL_SEC = 0.1   # 自動追従ループ間隔
DISTANCE_MIN_CM = 10.0
DISTANCE_MAX_CM = 30.0
DISTANCE_TARGET_CM = 20.0
DISTANCE_SERVO_MIN_CM = 4.0
DISTANCE_LED_MIN_CM = 4.0
DISTANCE_LED_MAX_CM = 50.0
SERVO_MIN_ANGLE = 0.0
SERVO_MAX_ANGLE = 180.0
DISTANCE_FILTER_SIZE = 5
SERVO_DEADBAND_DEG = 2.0
SERVO_SMOOTHING = 0.35

# --- 排他制御 ---
state_lock = threading.Lock()
stop_event = threading.Event()

# --- 制御用グローバル変数 ---
current_mode = 1     # 1: Webフェーダーモード, 2: 自動追従モード
pan_angle = 90       # 現在のサーボ角度 (0〜180)
led_brightness = 0   # 現在のLED輝度 (0〜100%)
last_applied_pan_angle = pan_angle
distance_history = deque(maxlen=DISTANCE_FILTER_SIZE)

# --- GPIO初期設定 ---
GPIO.setmode(GPIO.BCM)
GPIO.setup(SERVO_PIN, GPIO.OUT)
GPIO.setup(LED_PIN, GPIO.OUT)
GPIO.setup(TRIG_PIN, GPIO.OUT)
GPIO.setup(ECHO_PIN, GPIO.IN)

# PWMインスタンスの生成 (サーボは50Hz、LEDは100Hzで設定)
pwm_servo = GPIO.PWM(SERVO_PIN, 50)
pwm_led = GPIO.PWM(LED_PIN, 100)

# 初期状態のパルス開始
# 角度0=2.5%, 角度90=7.5%, 角度180=12.5% の換算式
def angle_to_duty(angle):
    angle = max(SERVO_MIN_ANGLE, min(SERVO_MAX_ANGLE, float(angle)))
    return 2.5 + (angle / 180.0) * 10.0


def safe_change_servo(angle):
    angle = max(SERVO_MIN_ANGLE, min(SERVO_MAX_ANGLE, float(angle)))
    pwm_servo.ChangeDutyCycle(angle_to_duty(angle))
    return angle


def safe_change_led(brightness):
    brightness = max(0.0, min(100.0, float(brightness)))
    pwm_led.ChangeDutyCycle(brightness)
    return brightness

pwm_servo.start(angle_to_duty(pan_angle))
pwm_led.start(led_brightness)

# --- 超音波センサーによる距離計測関数 ---
def get_distance():
    # Triggerを10μsの間Highにする
    GPIO.output(TRIG_PIN, GPIO.LOW)
    time.sleep(0.000002)
    GPIO.output(TRIG_PIN, GPIO.HIGH)
    time.sleep(0.00001)
    GPIO.output(TRIG_PIN, GPIO.LOW)

    start_time = time.time()

    # EchoがHighになるのを待つ
    while GPIO.input(ECHO_PIN) == GPIO.LOW:
        signaloff = time.time()
        if signaloff - start_time > ECHO_TIMEOUT_SEC:
            return None

    # EchoがLowになるのを待つ
    signalon = time.time()
    while GPIO.input(ECHO_PIN) == GPIO.HIGH:
        signalon = time.time()
        if signalon - signaloff > ECHO_TIMEOUT_SEC:
            return None

    # 距離の計算 (音速 340m/s = 34000cm/s)
    time_passed = signalon - signaloff
    distance = (time_passed * 34000) / 2
    return distance


def log_distance(distance):
    if distance is None:
        print('超音波センサ距離: 測定失敗', flush=True)
    else:
        print(f'超音波センサ距離: {distance:.1f} cm', flush=True)


def get_filtered_distance(raw_distance):
    if raw_distance is None:
        if distance_history:
            return sum(distance_history) / len(distance_history)
        return None

    distance_history.append(raw_distance)
    return sum(distance_history) / len(distance_history)


def distance_to_servo_angle(distance):
    if distance is None:
        return None
    if distance <= DISTANCE_SERVO_MIN_CM:
        return SERVO_MIN_ANGLE
    if distance >= DISTANCE_TARGET_CM:
        return SERVO_MAX_ANGLE

    ratio = (distance - DISTANCE_SERVO_MIN_CM) / (DISTANCE_TARGET_CM - DISTANCE_SERVO_MIN_CM)
    return SERVO_MIN_ANGLE + ratio * (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE)


def distance_to_led_brightness(distance):
    if distance is None:
        return 0.0
    if distance <= DISTANCE_LED_MIN_CM:
        return 100.0
    if distance >= DISTANCE_LED_MAX_CM:
        return 0.0

    ratio = (DISTANCE_LED_MAX_CM - distance) / (DISTANCE_LED_MAX_CM - DISTANCE_LED_MIN_CM)
    return max(0.0, min(100.0, ratio * 100.0))

# --- モード2: 自動追従スレッド用の関数 ---
def auto_tracking_loop():
    global pan_angle, led_brightness, current_mode, last_applied_pan_angle
    while not stop_event.is_set():
        if current_mode == 2:
            try:
                raw_dist = get_distance()
                log_distance(raw_dist)
                dist = get_filtered_distance(raw_dist)

                # 測定失敗時は前回の値を引き継ぐ
                if dist is None:
                    time.sleep(LOOP_INTERVAL_SEC)
                    continue

                with state_lock:
                    led_brightness = safe_change_led(distance_to_led_brightness(dist))

                    # 距離を角度に直接変換
                    target_pan = distance_to_servo_angle(dist)
                    if target_pan is None:
                        continue

                    # ぶるぶる震えるのを防ぐため、少しだけ近づける
                    pan_angle = pan_angle + ((target_pan - pan_angle) * SERVO_SMOOTHING)

                    # 角度変化が小さい場合はPWMを書き換えない
                    if abs(pan_angle - last_applied_pan_angle) >= SERVO_DEADBAND_DEG:
                        pan_angle = safe_change_servo(pan_angle)
                        last_applied_pan_angle = pan_angle
                    
            except Exception as e:
                print(f'自動追従ループエラー: {e}', flush=True)
        time.sleep(LOOP_INTERVAL_SEC) # 100msごとにサンプリング

# バックグラウンドで自動追従ループを常時実行させておく
tracking_thread = threading.Thread(target=auto_tracking_loop, daemon=True)
tracking_thread.start()


# --- Flask Web ルーティング設定 ---

@app.route('/')
def index():
    # 現在のステータスを初期値としてHTMLに渡して描画
    with state_lock:
        mode = current_mode
        pan = int(pan_angle)
        brightness = int(led_brightness)
    return render_template('index.html', mode=mode, pan=pan, brightness=brightness)

@app.route('/api/set_mode', methods=['POST'])
def set_mode():
    global current_mode
    data = request.get_json(silent=True) or {}
    with state_lock:
        current_mode = int(data.get('mode', 1))
        mode = current_mode
    print(f"モード切り替え: モード {mode}", flush=True)
    return jsonify({"status": "success", "mode": current_mode})

@app.route('/api/control', methods=['POST'])
def control():
    global pan_angle, led_brightness, current_mode, last_applied_pan_angle
    # モード1（手動遠隔操作）の時のみフェーダーの値を反映
    with state_lock:
        mode = current_mode

    if mode == 1:
        data = request.get_json(silent=True) or {}
        with state_lock:
            if 'pan' in data:
                pan_angle = safe_change_servo(data['pan'])
                last_applied_pan_angle = pan_angle
            if 'brightness' in data:
                led_brightness = safe_change_led(data['brightness'])
            pan = pan_angle
            brightness = led_brightness
        return jsonify({"status": "success", "pan": pan, "brightness": brightness})

    return jsonify({"status": "error", "message": "現在自動追従モードのため無効です"}), 400

if __name__ == '__main__':
    try:
        # 外部ホストからの接続を許可
        app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        # 終了時にPWMの停止とGPIOのクリーンアップ
        pwm_servo.stop()
        pwm_led.stop()
        GPIO.cleanup()
        sys.exit()
