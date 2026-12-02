import signal
import time

import cv2
import numpy as np
import sverk_interfaces
from sensor_msgs.msg import Image

PERIOD = 0.5

def find_cyan_square(bgr, min_area=200):
    """
    Ищет голубой квадрат со скруглёнными углами на BGR-кадре.
    Возвращает True, если найден подходящий контур.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

    lower_cyan = np.array([80, 80, 80], dtype=np.uint8)
    upper_cyan = np.array([110, 255, 255], dtype=np.uint8)

    mask = cv2.inRange(hsv, lower_cyan, upper_cyan)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )[-2]

    for cnt in contours:
        area = cv2.contourArea(cnt)

        if area < min_area:
            continue

        perimeter = cv2.arcLength(cnt, True)
        if perimeter <= 0:
            continue

        approx = cv2.approxPolyDP(cnt, 0.04 * perimeter, True)

        if len(approx) == 4:
            return True

    return False

def main():
    drone = sverk_interfaces.init(Nodename="vision_stream")
    # Ctrl+C прерывает цикл, пока интерфейс ещё доступен для выключения ленты.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    latest_frame = None
    found = False

    def on_image(msg):
        nonlocal latest_frame
        latest_frame = msg

    try:
        drone.topic.subscribe(Image, "/camera_1/image_raw", on_image, qos=1)
        print("Распознавание запущено. Ctrl+C для остановки.", flush=True)
        next_tick = time.monotonic() + PERIOD
        while True:
            remaining = next_tick - time.monotonic()
            if remaining > 0:
                drone.topic.spin_once(timeout_sec=remaining)
                continue

            next_tick = time.monotonic() + PERIOD
            if latest_frame is None:
                continue
            img = drone.image.to_cv2(latest_frame)
            latest_frame = None

            detected = find_cyan_square(img)
            if detected != found:
                if detected:
                    print("Голубой квадрат найден — мигаю лентой", flush=True)
                    drone.led.set_effect("blink", r=0, g=255, b=255)
                else:
                    print("Голубой квадрат не найден — выключаю ленту", flush=True)
                    drone.led.set_effect("fill", r=0, g=0, b=0)
                found = detected

            drone.image.publish(img)
    except KeyboardInterrupt:
        print("Распознавание остановлено.", flush=True)
    finally:
        try:
            drone.led.set_effect("fill", r=0, g=0, b=0, timeout=0.5)
        except Exception as exc:
            print(f"Не удалось выключить ленту: {exc}", flush=True)
        finally:
            drone.close()

if __name__ == "__main__":
    main()
