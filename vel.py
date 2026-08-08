#!/usr/bin/env python3

import os
import glob
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial

# ── SETTINGS ─────────────────────────────────────────────────────────────
SERIAL_PORT  = '/dev/ttyUSB0'  # Linked via your custom Python USB bridge
SERIAL_BAUD  = 115200
MAX_LINEAR   = 1.2             # m/s -> (Moderat: Cukup bertenaga tapi lebih halus dari 1.0)
MAX_ANGULAR  = 1.2             # rad/s -> (Moderat)

# Gain tambahan khusus rotasi, untuk menyamakan "feel" dengan translasi.
# rad/s dan m/s bukan unit yang sebanding secara mekanis, jadi meskipun
# MAX_LINEAR dan MAX_ANGULAR sama-sama 1.2, efek angular.z ke kecepatan
# roda jauh lebih besar daripada linear.x -> makanya muter kerasa lebih laju.
# Mulai dari 0.5. Kalau masih terlalu cepat, turunkan ke 0.3-0.4.
# Kalau kurang responsif, naikkan ke 0.6-0.7.
ANGULAR_GAIN = 0.5

# Deadband dalam satuan PWM (0-255, center 127). Nav2 velocity_smoother sudah
# punya deadband_velocity: 0.001 sendiri, jadi ini hanya untuk noise serial/motor,
# bukan untuk memfilter command kecil dari Nav2.
LINEAR_DEADBAND_PWM  = 3   # ~0.012 m/s pada MAX_LINEAR=1.0
ANGULAR_DEADBAND_PWM = 3   # ~0.024 rad/s pada MAX_ANGULAR=1.0
# ─────────────────────────────────────────────────────────────────────────

class CmdVelToSerial(Node):

    def __init__(self):
        super().__init__('cmd_vel_to_serial')
        self._mock_idle = False

        # ── Serial connection via the user-space bridge ─────────────────
        try:
            self.ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
            self.get_logger().info(f"✅ Serial connected → {SERIAL_PORT} @ {SERIAL_BAUD}")
        except Exception as e:
            self.get_logger().warn(f"⚠️ Serial connection failed: {e}. Running in MOCK mode (Dry Run).")
            self.ser = None

        # ── Subscribe to /cmd_vel from Nav2/Teleop ───────────────────────
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ── Watchdog: send stop if no cmd_vel for 0.5s ──────────────────
        self.last_msg_time = self.get_clock().now()
        self.create_timer(0.1, self.watchdog_callback)

        self.get_logger().info("✅ Node ready — waiting for /cmd_vel from Laptop/NUC/Teleop...")

    # ── Main Callback ─────────────────────────────────────────────────────
    def cmd_vel_callback(self, msg: Twist):
        self.last_msg_time = self.get_clock().now()
        self._mock_idle = False

        # STANDAR ROS 2:
        # msg.linear.x  = Maju (+) / Mundur (-)
        # msg.linear.y  = Kiri (+) / Kanan (-) (Strafe / Lateral)
        # msg.angular.z = Putar Kiri / CCW (+) / Putar Kanan / CW (-)

        # 1. Skalakan nilai ROS (m/s, rad/s) ke format PWM (0-255, center 127)
        #    Angular dikalikan ANGULAR_GAIN tambahan agar kecepatan putar
        #    setara "rasa"-nya dengan kecepatan maju/mundur/strafe.
        forward_speed = msg.linear.x * (255.0 / MAX_LINEAR) / 2.0
        lateral_speed = msg.linear.y * (255.0 / MAX_LINEAR) / 2.0
        angular_speed = msg.angular.z * (255.0 / MAX_ANGULAR) / 2.0 * ANGULAR_GAIN

        # 2. Deadband kecil hanya untuk noise, bukan untuk command valid dari Nav2
        if abs(forward_speed) < LINEAR_DEADBAND_PWM: forward_speed = 0.0
        if abs(lateral_speed) < LINEAR_DEADBAND_PWM: lateral_speed = 0.0
        if abs(angular_speed) < ANGULAR_DEADBAND_PWM: angular_speed = 0.0

        # 3. Masukkan ke variabel byte ESP32 (konversi ke 0-255, center 127)
        # Dari kode Arduino: rawX (byte pertama) -> Vy (lateral)
        #                    rawY (byte kedua)  -> Vx (maju/mundur)
        #                    rawW (byte ketiga) -> W (rotasi, PROPORSIONAL, bukan flag)
        x_val = int(lateral_speed + 127)
        y_val = int(forward_speed + 127)
        w_val = int(angular_speed + 127)

        # Pastikan tidak melebihi batas byte 0-255
        x_val = max(0, min(255, x_val))
        y_val = max(0, min(255, y_val))
        w_val = max(0, min(255, w_val))

        # Build packet format: <rawX,rawY,rawW>\n
        packet = f"<{x_val},{y_val},{w_val}>\n"

        if self.ser:
            try:
                self.ser.write(packet.encode('utf-8'))
                # Membaca balasan/debug dari ESP32 jika ada
                if self.ser.in_waiting > 0:
                    esp_response = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if esp_response:
                        self.get_logger().info(f"[ESP32] {esp_response}")
            except Exception as e:
                self.get_logger().error(f"Serial transmission failed: {e}")
        else:
            self.get_logger().info(f"[MOCK WRITE] {packet.strip()}")

        self.get_logger().info(
            f"[SEND] {packet.strip()} | Maju={msg.linear.x:.2f} Geser={msg.linear.y:.2f} Putar={msg.angular.z:.2f}"
        )

    # ── Watchdog ──────────────────────────────────────────────────────────
    def watchdog_callback(self):
        elapsed = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
        if elapsed > 0.5:
            # Send stop command: center position = 127 untuk semua channel
            if self.ser:
                try:
                    self.ser.write(b"<127,127,127>\n")
                except Exception:
                    pass
            else:
                if not self._mock_idle:
                    self.get_logger().info("[MOCK WRITE] <127,127,127> (Watchdog Stop)")
                    self._mock_idle = True

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Safety execution step: ensure motors stop on process kill
        try:
            if node.ser:
                node.ser.write(b"<127,127,127>\n")
                node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
