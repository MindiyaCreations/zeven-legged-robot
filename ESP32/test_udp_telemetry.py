#!/usr/bin/env python3
"""
test_udp_telemetry.py  -  Real-time UDP Telemetry Receiver & REST Client
For EN2533 Zeven ESP32-S3 Quadruped Robot

Usage:
    python test_udp_telemetry.py [ROBOT_IP] [PORT]
Example:
    python test_udp_telemetry.py 192.168.4.1 8888
"""

import sys
import socket
import struct
import json
import urllib.request

# Packet Layout (63 bytes packed little-endian):
#   magic:      uint8  (0xAA)
#   type:       uint8  (0x01)
#   angles[8]:  int16  (0.1 deg)
#   grabDeg:    int16  (0.1 deg)
#   grabState:  uint8  (0..6)
#   irMask:     uint8  (bitmask)
#   line_err:   int16  (0.1 mm)
#   junction:   uint8  (0=NONE, 1=T, 2=LEFT, 3=RIGHT, 4=LOST)
#   tofRaw[3]:  uint16 (mm)
#   tofLpf[3]:  uint16 (mm)
#   ax,ay,az:   int16  (mg)
#   gx,gy,gz:   int16  (mdeg/s)
#   pitch,roll: int16  (deg)
#   yaw_deg:    int16  (0.1 deg continuous yaw heading)
#   colorId:      uint8  (Sensor 1: 0=Red, 1=Green, 2=Blue)
#   colorRgb[3]:  uint16 (Sensor 1: delta intensities)
#   color2Id:     uint8  (Sensor 2: 0=Red, 1=Green, 2=Blue)
#   color2Rgb[3]: uint16 (Sensor 2: delta intensities)
#   ctrlMode:     uint8  (0=STOP, 1=MANUAL, 2=LINE_FOLLOW, 3=LINE_FOLLOW_90, 4=WALL_AUTO, 5=WALL_L, 6=WALL_R)
#   wallSource:   uint8  (0=NONE, 1=LEFT_TOF, 2=RIGHT_TOF, 3=DUAL_TOF, 4=IMU_HOLD)
#   wallErr:      int16  (0.1 mm precision for ToF, 0.1 deg precision for IMU)
PACKET_FMT = '<BB8hhBBhB3H3H3h3h3hB3HB3HBBh'
PACKET_SIZE = struct.calcsize(PACKET_FMT)

JUNCTION_NAMES = ["NONE", "T_JUNCTION", "LEFT_TURN", "RIGHT_TURN", "LINE_LOST"]
MODE_NAMES     = ["STOP", "MANUAL", "LINE_FOLLOW", "LINE_FOLLOW_90", "WALL_AUTO", "WALL_LEFT", "WALL_RIGHT"]
COLOR_NAMES    = ["RED", "GREEN", "BLUE"]
WALL_SRC_NAMES = ["NONE", "LEFT_TOF", "RIGHT_TOF", "DUAL_TOF", "IMU_HOLD"]

def fetch_rest_settings(robot_ip):
    """Fetch all calibration settings via HTTP REST."""
    try:
        url = f"http://{robot_ip}/api/settings"
        req = urllib.request.urlopen(url, timeout=2.0)
        data = json.loads(req.read().decode('utf-8'))
        print(f"\n[REST] Current Settings from http://{robot_ip}/api/settings:")
        print(json.dumps(data, indent=2))
    except Exception as e:
        print(f"[REST] Failed to fetch settings: {e}")

def trigger_turn(robot_ip, turn_type):
    """Trigger one of the 5 autonomous turns via REST."""
    try:
        url = f"http://{robot_ip}/api/turn/{turn_type}"
        req = urllib.request.Request(url, data=b"{}", headers={"Content-Type": "application/json"})
        resp = urllib.request.urlopen(req, timeout=2.0)
        print(f"[REST] Turn triggered: {resp.read().decode('utf-8')}")
    except Exception as e:
        print(f"[REST] Failed to trigger turn: {e}")

def set_line_follow_mode(robot_ip, enable_90=False):
    """Trigger line follow mode with or without 90 deg turn detection via REST."""
    try:
        url = f"http://{robot_ip}/api/line_follow"
        body = json.dumps({"enable_90": enable_90}).encode('utf-8')
        req = urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"})
        resp = urllib.request.urlopen(req, timeout=2.0)
        print(f"[REST] Mode set: {resp.read().decode('utf-8')}")
    except Exception as e:
        print(f"[REST] Failed to set mode: {e}")

def set_wall_follow_mode(robot_ip, mode="auto"):
    """Trigger wall follow mode (auto, left, right) via REST."""
    try:
        url = f"http://{robot_ip}/api/wall_follow"
        body = json.dumps({"mode": mode}).encode('utf-8')
        req = urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"})
        resp = urllib.request.urlopen(req, timeout=2.0)
        print(f"[REST] Wall follow set: {resp.read().decode('utf-8')}")
    except Exception as e:
        print(f"[REST] Failed to set wall follow mode: {e}")

def main():
    robot_ip = sys.argv[1] if len(sys.argv) > 1 else "0.0.0.0"
    port     = int(sys.argv[2]) if len(sys.argv) > 2 else 8888

    print(f"============================================================")
    print(f"  EN2533 Zeven UDP Telemetry Receiver (Port {port})")
    print(f"  Expected Packet Size: {PACKET_SIZE} bytes")
    print(f"============================================================")

    if robot_ip != "0.0.0.0":
        fetch_rest_settings(robot_ip)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", port))
    print(f"[UDP] Listening on 0.0.0.0:{port}...")

    # If target robot IP given, send registration ping
    if robot_ip != "0.0.0.0":
        try:
            sock.sendto(b"PING", (robot_ip, port))
            print(f"[UDP] Sent registration PING to {robot_ip}:{port}")
        except Exception as e:
            print(f"[UDP] Ping error: {e}")

    count = 0
    while True:
        try:
            data, addr = sock.recvfrom(512)
            if len(data) != PACKET_SIZE:
                continue

            fields = struct.unpack(PACKET_FMT, data)
            magic, ptype = fields[0], fields[1]
            if magic != 0xAA or ptype != 0x01:
                continue

            count += 1
            angles    = [a / 10.0 for a in fields[2:10]]
            grabDeg   = fields[10] / 10.0
            grabState = fields[11]
            irMask    = fields[12]
            lineErr   = fields[13] / 10.0
            junction  = fields[14]
            tofRaw    = fields[15:18]
            tofLpf    = fields[18:21]
            ax, ay, az = fields[21:24]
            gx, gy, gz = fields[24:27]
            pitch, roll = fields[27:29]
            yaw_deg   = fields[29] / 10.0
            colorId   = fields[30]
            colorRgb  = fields[31:34]
            color2Id  = fields[34]
            color2Rgb = fields[35:38]
            ctrlMode  = fields[38]
            wallSource = fields[39]
            wallErr    = fields[40] / 10.0

            j_str = JUNCTION_NAMES[junction] if junction < len(JUNCTION_NAMES) else str(junction)
            m_str = MODE_NAMES[ctrlMode] if ctrlMode < len(MODE_NAMES) else str(ctrlMode)
            c1_str = COLOR_NAMES[colorId] if colorId < len(COLOR_NAMES) else "NONE"
            c2_str = COLOR_NAMES[color2Id] if color2Id < len(COLOR_NAMES) else "NONE"
            w_str = WALL_SRC_NAMES[wallSource] if wallSource < len(WALL_SRC_NAMES) else str(wallSource)

            # Print compact single-line telemetry update every 5 packets (~2 Hz)
            if count % 5 == 0:
                print(f"[{count:05d} from {addr[0]}] Mode: {m_str:<11} | "
                      f"IR: 0x{irMask:02X} (Err: {lineErr:+5.1f}mm, Junc: {j_str:<10}) | "
                      f"ToF(LPF): F:{tofLpf[0]:3d} L:{tofLpf[1]:3d} R:{tofLpf[2]:3d} mm | "
                      f"Wall: {w_str} (Err: {wallErr:+5.1f}) | "
                      f"IMU: P:{pitch:+3d}° R:{roll:+3d}° Yaw:{yaw_deg:+6.1f}° | "
                      f"Grip: {grabDeg:4.1f}° (st:{grabState}) | Colors: S1:{c1_str} S2:{c2_str}")

        except KeyboardInterrupt:
            print("\nExiting telemetry receiver.")
            break
        except Exception as e:
            print(f"Error receiving telemetry: {e}")
            break

if __name__ == '__main__':
    main()
