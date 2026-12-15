"""充電機 C01 獨立硬體單測腳本 (HC-SR04 超音波 + SG90 伺服馬達).

GPIO 接線對照 (BCM 編號):
  - HC-SR04 TRIG : GPIO 23 (Pin 16)
  - HC-SR04 ECHO : GPIO 24 (Pin 18) <-- 務必經 1kΩ + 2kΩ 電阻分壓至 3.3V!
  - SG90 PWM     : GPIO 18 (Pin 12)
"""

import statistics
import time
from gpiozero import DistanceSensor, Servo

TRIG_PIN = 23
ECHO_PIN = 24
SERVO_PIN = 18


def main() -> None:
    print("Initializing C01 hardware (HC-SR04 + SG90)...")
    sensor = DistanceSensor(echo=ECHO_PIN, trigger=TRIG_PIN, max_distance=2.0)
    servo = Servo(SERVO_PIN, min_pulse_width=0.5 / 1000, max_pulse_width=2.5 / 1000)

    try:
        # 1. 測試 SG90 伺服馬達：0° (解鎖) -> 90° (鎖定) -> 0° (解鎖)
        print("1) Testing SG90 Servo (Unlock -> Lock -> Unlock)...")
        servo.min()
        time.sleep(1.0)
        servo.mid()
        time.sleep(1.0)
        servo.min()
        time.sleep(0.5)
        servo.detach()

        # 2. 持續測試 HC-SR04 超音波測距 (< 10cm 顯示 LOCK RANGE)
        print("2) Testing HC-SR04 Ultrasonic (Ctrl+C to stop)...")
        while True:
            samples = []
            for _ in range(5):
                samples.append(sensor.distance * 100.0)
                time.sleep(0.03)
            dist_cm = statistics.median(samples)
            tag = " [<= 10cm LOCK]" if dist_cm <= 10.0 else ""
            print(f"Distance: {dist_cm:6.2f} cm{tag}")
            time.sleep(0.3)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        servo.detach()


if __name__ == "__main__":
    main()
