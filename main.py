#!/usr/bin/env python3

from lib import Target, Arducopter
import time

# --- SETTINGS ---
TARGET_TOPIC = "/model/target/pose_static"
MAVLINK_CONNECTION = 'udp:127.0.0.1:14550'

target = Target(TARGET_TOPIC)

master = Arducopter(MAVLINK_CONNECTION)
master.change_mode("GUIDED")

master.arm()
time.sleep(5)
master.takeoff(10)

print("Hedef verisi bekleniyor...")
# Hedef verisinin gelmesini bekle
while target.latest_pose is None:
    time.sleep(0.1)
print(f"Hedef pozisyon alındı: {target.latest_pose}. Takip başlıyor.")

master.follow(target)