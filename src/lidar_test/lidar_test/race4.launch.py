#!/usr/bin/env python3
"""
Chay 4 instance cua autonomous_controller.py (KHONG sua thuat toan):
  ego, opp (xe #1), opp2 (xe #2), opp3 (xe #3)

Cach dung:
  1. De file nay CUNG THU MUC voi autonomous_controller.py (khong can sua gi them)
  2. Chay gym bridge truoc (ros2 launch f1tenth_gym_ros gym_bridge_launch.py)
  3. ros2 launch ./race4.launch.py     (hoac: ros2 launch race4.launch.py)

Moi controller doi ten node + remap /scan, /drive + doi odom_topic bang tham so ROS,
nen file thuat toan giu nguyen 100%.

Man hinh: ca 4 xe gui ket qua vong qua topic /race/events; chi xe EGO ve BANG XEP HANG
chung (vi tri, vong, thoi gian, toc do, ket qua theo thu tu ve dich). Ba xe opp khong in gi.
"""
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess

# Mac dinh: tim autonomous_controller.py CUNG THU MUC voi file launch nay.
# Neu de o cho khac, sua duong dan ben duoi hoac export CONTROLLER_PATH=...
CONTROLLER_PATH = os.environ.get(
    'CONTROLLER_PATH',
    os.path.join(os.path.dirname(os.path.abspath(__file__)), 'autonomous_controller.py'))

# Toc do toi da tung xe (m/s).
# Ego (9) thuc te chay ~7.5 m/s vi bi khuc cua gioi han -> cac xe opp phai CHAM HON ego ro ret
# (<= ~6 m/s) thi ego moi that su vuot duoc. Xe o truoc nhanh hon mot chut (5 -> 5.5 -> 6) de
# cac xe opp khong duoi kip nhau o vong cua hep.
EGO_MAX_SPEED = 9.0
OPP1_MAX_SPEED = 5.0
OPP2_MAX_SPEED = 5.5
OPP3_MAX_SPEED = 6.0

# Margin nho hon cho 3 xe opp: khi ego vuot sat ben canh, xe opp khong danh lai ne manh
# sang phia tuong (nguyen nhan chinh gay "bi ep dam tuong"). Ego giu margin mac dinh (0.29).
OPP_SAFETY_MARGIN = 0.12

# (ten, scan, drive, odom, max_speed)
CARS = [
    ('ego',  '/scan',      '/drive',      '/ego_racecar/odom',  EGO_MAX_SPEED),
    ('opp1', '/opp_scan',  '/opp_drive',  '/opp_racecar/odom',  OPP1_MAX_SPEED),
    ('opp2', '/opp2_scan', '/opp2_drive', '/opp2_racecar/odom', OPP2_MAX_SPEED),
    ('opp3', '/opp3_scan', '/opp3_drive', '/opp3_racecar/odom', OPP3_MAX_SPEED),
]
# Ten hien thi tren bang xep hang (cung thu tu voi CARS)
LABELS = [name.upper() for name, *_ in CARS]


def generate_launch_description():
    actions = []
    for i, (name, scan, drive, odom, vmax) in enumerate(CARS):
        actions.append(ExecuteProcess(
            name=name,
            cmd=['python3', CONTROLLER_PATH, '--ros-args',
                 '-r', f'__node:={name}_controller',
                 '-r', f'/scan:={scan}',
                 '-r', f'/drive:={drive}',
                 '-p', f'odom_topic:={odom}',
                 '-p', f'max_speed:={vmax}',
                 *(['-p', f'safety_margin:={OPP_SAFETY_MARGIN}'] if i > 0 else []),
                 '-p', 'race_mode:=true',
                 '-p', f'show_dashboard:={"true" if i == 0 else "false"}',
                 '-p', f'car_name:={LABELS[i]}',
                 '-p', f'race_cars:={",".join(LABELS)}'],
            output='screen'))
    return LaunchDescription(actions)
