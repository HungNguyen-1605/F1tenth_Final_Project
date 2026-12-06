# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

# ---------------------------------------------------------------------------
# Phiên bản mở rộng: hỗ trợ tới 4 xe (num_agent = 1..4)
#   agent 0 : ego_racecar   (xe gốc, xuất phát ở PHÍA SAU cùng)
#   agent 1 : opp_racecar   (xe thêm #1, cách ego 5 m)      -> topic cũ giữ nguyên
#   agent 2 : opp2_racecar  (xe thêm #2, cách xe #1 5 m)
#   agent 3 : opp3_racecar  (xe thêm #3, cách xe #2 5 m)
# Topic của ego và opp (agent 1) KHÔNG đổi, nên node thuật toán cũ vẫn chạy.
# ---------------------------------------------------------------------------

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Transform
from geometry_msgs.msg import Quaternion
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster

import re
import gym
import numpy as np
from transforms3d import euler

MAX_AGENTS = 4

# prefix tham số của từng agent: ego, opp, opp2, opp3
PREFIXES = ['ego', 'opp', 'opp2', 'opp3']
# tên tham số vị trí xuất phát của từng agent
START_PARAMS = [('sx', 'sy', 'stheta'),
                ('sx1', 'sy1', 'stheta1'),
                ('sx2', 'sy2', 'stheta2'),
                ('sx3', 'sy3', 'stheta3')]


def compute_spawn_poses(waypoint_file, ego_xy, gap, n_extra):
    """Dat ego + n_extra xe cach nhau `gap` met DOC THEO raceline.
    waypoint_file: CSV, 2 cot dau la x, y (met, cung he toa do voi map).
    Tra ve (poses, dist_ego_to_line): poses = list [x, y, theta], ego o index 0,
    cac xe them nam phia truoc ego theo chieu waypoint."""
    pts = []
    with open(waypoint_file) as fh:
        for line in fh:
            if line.strip().startswith('#'):
                continue
            nums = re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', line)
            if len(nums) >= 2:
                pts.append((float(nums[0]), float(nums[1])))
    P = np.array(pts)
    if len(P) < 3:
        raise ValueError(f'waypoint_file khong hop le: {waypoint_file}')
    Pc = np.vstack([P, P[:1]])                      # khep kin vong dua
    seg = np.linalg.norm(np.diff(Pc, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = s[-1]

    def at(sq):
        sq = sq % L
        x = np.interp(sq, s, Pc[:, 0]); y = np.interp(sq, s, Pc[:, 1])
        x2 = np.interp((sq + 0.05) % L, s, Pc[:, 0])
        y2 = np.interp((sq + 0.05) % L, s, Pc[:, 1])
        return [float(x), float(y), float(np.arctan2(y2 - y, x2 - x))]

    d = np.hypot(P[:, 0] - ego_xy[0], P[:, 1] - ego_xy[1])
    i0 = int(np.argmin(d))
    poses = [at(s[i0] + k * gap) for k in range(n_extra + 1)]
    poses[0][0], poses[0][1] = ego_xy[0], ego_xy[1]   # ego giu dung vi tri yaml
    return poses, float(d[i0])


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        # ------------------------------------------------------------------
        # Khai báo tham số
        # ------------------------------------------------------------------
        # ego + opp (agent 1): giữ y nguyên như bản gốc
        self.declare_parameter('ego_namespace', '')
        self.declare_parameter('ego_odom_topic', '')
        self.declare_parameter('ego_opp_odom_topic', '')
        self.declare_parameter('ego_scan_topic', '')
        self.declare_parameter('ego_drive_topic', '')

        self.declare_parameter('opp_namespace', '')
        self.declare_parameter('opp_odom_topic', '')
        self.declare_parameter('opp_ego_odom_topic', '')
        self.declare_parameter('opp_scan_topic', '')
        self.declare_parameter('opp_drive_topic', '')

        # agent 2, 3 (MỚI) - có default nên sim.yaml cũ vẫn load được
        for p in ('opp2', 'opp3'):
            self.declare_parameter(f'{p}_namespace', f'{p}_racecar')
            self.declare_parameter(f'{p}_odom_topic', 'odom')
            self.declare_parameter(f'{p}_scan_topic', f'{p}_scan')
            self.declare_parameter(f'{p}_drive_topic', f'{p}_drive')

        self.declare_parameter('scan_distance_to_base_link', 0.0)
        self.declare_parameter('scan_fov', 0.0)
        self.declare_parameter('scan_beams', 0)

        self.declare_parameter('map_path', '')
        self.declare_parameter('map_img_ext', '')

        self.declare_parameter('num_agent', 0)

        for names in START_PARAMS:
            for n in names:
                self.declare_parameter(n, 0.0)

        self.declare_parameter('kb_teleop', False)

        # dat xe tu dong theo raceline (MOI)
        self.declare_parameter('auto_place', False)
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('spawn_gap', 5.0)

        # ------------------------------------------------------------------
        # Kiểm tra số agent
        # ------------------------------------------------------------------
        num_agents = self.get_parameter('num_agent').value
        if type(num_agents) != int:
            raise ValueError('num_agents should be an int.')
        if num_agents < 1 or num_agents > MAX_AGENTS:
            raise ValueError(f'num_agents should be between 1 and {MAX_AGENTS}.')
        self.num_agents = num_agents
        self.has_opp = num_agents >= 2

        # ------------------------------------------------------------------
        # Môi trường gym
        # ------------------------------------------------------------------
        self.env = gym.make('f110_gym:f110-v0',
                            map=self.get_parameter('map_path').value,
                            map_ext=self.get_parameter('map_img_ext').value,
                            num_agents=num_agents)

        # ------------------------------------------------------------------
        # Trạng thái từng agent (list theo index agent)
        # ------------------------------------------------------------------
        get = lambda name: self.get_parameter(name).value
        self.namespaces = [get(f'{PREFIXES[i]}_namespace') for i in range(num_agents)]
        scan_topics = [get(f'{PREFIXES[i]}_scan_topic') for i in range(num_agents)]
        drive_topics = [get(f'{PREFIXES[i]}_drive_topic') for i in range(num_agents)]
        odom_topics = [self.namespaces[i] + '/' + get(f'{PREFIXES[i]}_odom_topic')
                       for i in range(num_agents)]

        start_poses = []
        for i in range(num_agents):
            a, b, c = START_PARAMS[i]
            start_poses.append([get(a), get(b), get(c)])

        if get('auto_place'):
            wp = get('waypoint_file')
            if not wp:
                raise ValueError('auto_place=True nhung waypoint_file dang rong.')
            start_poses, d_ego = compute_spawn_poses(
                wp, start_poses[0][:2], get('spawn_gap'), num_agents - 1)
            if d_ego > 0.5:
                self.get_logger().warn(
                    f'Ego cach raceline {d_ego:.2f} m - hay dat sx, sy gan duong dua hon.')
            for i, p in enumerate(start_poses):
                self.get_logger().info(
                    f'auto_place {PREFIXES[i]}: x={p[0]:.2f} y={p[1]:.2f} theta={p[2]:.3f}')

        self.pose = [list(p) for p in start_poses]
        self.speed = [[0.0, 0.0, 0.0] for _ in range(num_agents)]
        self.requested_speed = [0.0] * num_agents
        self.steer = [0.0] * num_agents
        self.drive_published = [False] * num_agents
        self.prev_collision = [False] * num_agents
        self.prev_laps = [0] * num_agents

        scan_fov = get('scan_fov')
        scan_beams = get('scan_beams')
        self.angle_min = -scan_fov / 2.
        self.angle_max = scan_fov / 2.
        self.angle_inc = scan_fov / scan_beams
        self.scan_distance_to_base_link = get('scan_distance_to_base_link')

        # alias cũ (một số code bên ngoài có thể còn dùng)
        self.ego_namespace = self.namespaces[0]
        if self.has_opp:
            self.opp_namespace = self.namespaces[1]

        self.obs, _, self.done, _ = self.env.reset(np.array(start_poses))
        self.scans = [list(self.obs['scans'][i]) for i in range(num_agents)]

        # ------------------------------------------------------------------
        # Timer
        # ------------------------------------------------------------------
        # sim physical step timer
        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        # topic publishing timer
        self.timer = self.create_timer(0.004, self.timer_callback)

        # transform broadcaster
        self.br = TransformBroadcaster(self)

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self.scan_pubs = []
        self.odom_pubs = []
        for i in range(num_agents):
            self.scan_pubs.append(self.create_publisher(LaserScan, scan_topics[i], 10))
            self.odom_pubs.append(self.create_publisher(Odometry, odom_topics[i], 10))

        # odom chéo giữa ego và opp (agent 1) như bản gốc
        if self.has_opp:
            ego_opp_odom_topic = self.namespaces[0] + '/' + get('ego_opp_odom_topic')
            opp_ego_odom_topic = self.namespaces[1] + '/' + get('opp_ego_odom_topic')
            self.ego_opp_odom_pub = self.create_publisher(Odometry, ego_opp_odom_topic, 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, opp_ego_odom_topic, 10)

        # ------------------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------------------
        self.drive_subs = []
        for i in range(num_agents):
            self.drive_subs.append(self.create_subscription(
                AckermannDriveStamped,
                drive_topics[i],
                lambda msg, idx=i: self.drive_callback(msg, idx),
                10))

        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.ego_reset_callback,
            10)
        if self.has_opp:
            self.opp_reset_sub = self.create_subscription(
                PoseStamped,
                '/goal_pose',
                self.opp_reset_callback,
                10)

        if get('kb_teleop'):
            self.teleop_sub = self.create_subscription(
                Twist,
                '/cmd_vel',
                self.teleop_callback,
                10)

        self.get_logger().info(
            f'GymBridge started with {num_agents} agent(s): {self.namespaces}')

    # ----------------------------------------------------------------------
    # Callbacks
    # ----------------------------------------------------------------------
    def drive_callback(self, drive_msg, idx):
        self.requested_speed[idx] = drive_msg.drive.speed
        self.steer[idx] = drive_msg.drive.steering_angle
        self.drive_published[idx] = True

    def _current_poses(self):
        return [[self.obs['poses_x'][i], self.obs['poses_y'][i], self.obs['poses_theta'][i]]
                for i in range(self.num_agents)]

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        rqx = pose_msg.pose.pose.orientation.x
        rqy = pose_msg.pose.pose.orientation.y
        rqz = pose_msg.pose.pose.orientation.z
        rqw = pose_msg.pose.pose.orientation.w
        _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')
        poses = self._current_poses()
        poses[0] = [rx, ry, rtheta]
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))

    def opp_reset_callback(self, pose_msg):
        # /goal_pose reset xe opp (agent 1) như bản gốc
        if self.has_opp:
            rx = pose_msg.pose.position.x
            ry = pose_msg.pose.position.y
            rqx = pose_msg.pose.orientation.x
            rqy = pose_msg.pose.orientation.y
            rqz = pose_msg.pose.orientation.z
            rqw = pose_msg.pose.orientation.w
            _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')
            poses = self._current_poses()
            poses[1] = [rx, ry, rtheta]
            self.obs, _, self.done, _ = self.env.reset(np.array(poses))

    def teleop_callback(self, twist_msg):
        if not self.drive_published[0]:
            self.drive_published[0] = True

        self.requested_speed[0] = twist_msg.linear.x

        if twist_msg.angular.z > 0.0:
            self.steer[0] = 0.3
        elif twist_msg.angular.z < 0.0:
            self.steer[0] = -0.3
        else:
            self.steer[0] = 0.0

    # ----------------------------------------------------------------------
    # Vòng lặp mô phỏng
    # ----------------------------------------------------------------------
    def drive_timer_callback(self):
        # Như bản gốc: chỉ step khi TẤT CẢ xe đã nhận được lệnh drive
        if all(self.drive_published):
            actions = np.array([[self.steer[i], self.requested_speed[i]]
                                for i in range(self.num_agents)])
            self.obs, _, self.done, _ = self.env.step(actions)
        else:
            missing = [self.namespaces[i] for i in range(self.num_agents)
                       if not self.drive_published[i]]
            self.get_logger().warn(
                f'Sim chua chay: dang cho lenh drive tu {missing}',
                throttle_duration_sec=5.0)
        self._update_sim_state()

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()

        # pub scans
        for i in range(self.num_agents):
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = self.namespaces[i] + '/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.
            scan.range_max = 30.
            scan.ranges = self.scans[i]
            self.scan_pubs[i].publish(scan)

        # pub tf
        self._publish_odom(ts)
        self._publish_transforms(ts)
        self._publish_laser_transforms(ts)
        self._publish_wheel_transforms(ts)

    def _update_sim_state(self):
        for i in range(self.num_agents):
            self.scans[i] = list(self.obs['scans'][i])
            self.pose[i][0] = self.obs['poses_x'][i]
            self.pose[i][1] = self.obs['poses_y'][i]
            self.pose[i][2] = self.obs['poses_theta'][i]
            self.speed[i][0] = self.obs['linear_vels_x'][i]
            self.speed[i][1] = self.obs['linear_vels_y'][i]
            self.speed[i][2] = self.obs['ang_vels_z'][i]

        # log va chạm / số vòng để kiểm tra yêu cầu "10 vòng không va chạm"
        collisions = self.obs.get('collisions', None)
        lap_counts = self.obs.get('lap_counts', None)
        for i in range(self.num_agents):
            if collisions is not None:
                col = bool(collisions[i])
                if col and not self.prev_collision[i]:
                    self.get_logger().error(f'COLLISION: {self.namespaces[i]}')
                self.prev_collision[i] = col
            if lap_counts is not None:
                laps = int(lap_counts[i])
                if laps != self.prev_laps[i]:
                    self.get_logger().info(f'{self.namespaces[i]}: lap_count = {laps}')
                    self.prev_laps[i] = laps

    # ----------------------------------------------------------------------
    # Publish odom / tf
    # ----------------------------------------------------------------------
    def _make_odom(self, ts, i):
        odom = Odometry()
        odom.header.stamp = ts
        odom.header.frame_id = 'map'
        odom.child_frame_id = self.namespaces[i] + '/base_link'
        odom.pose.pose.position.x = self.pose[i][0]
        odom.pose.pose.position.y = self.pose[i][1]
        quat = euler.euler2quat(0., 0., self.pose[i][2], axes='sxyz')
        odom.pose.pose.orientation.x = quat[1]
        odom.pose.pose.orientation.y = quat[2]
        odom.pose.pose.orientation.z = quat[3]
        odom.pose.pose.orientation.w = quat[0]
        odom.twist.twist.linear.x = self.speed[i][0]
        odom.twist.twist.linear.y = self.speed[i][1]
        odom.twist.twist.angular.z = self.speed[i][2]
        return odom

    def _publish_odom(self, ts):
        odoms = [self._make_odom(ts, i) for i in range(self.num_agents)]
        for i in range(self.num_agents):
            self.odom_pubs[i].publish(odoms[i])

        if self.has_opp:
            # ego/opp_odom   = odom của xe agent 1 (xe ngay phía trước ego)
            # opp_racecar/opp_odom = odom của ego
            self.opp_ego_odom_pub.publish(odoms[0])
            self.ego_opp_odom_pub.publish(odoms[1])

    def _publish_transforms(self, ts):
        for i in range(self.num_agents):
            t = Transform()
            t.translation.x = self.pose[i][0]
            t.translation.y = self.pose[i][1]
            t.translation.z = 0.0
            quat = euler.euler2quat(0.0, 0.0, self.pose[i][2], axes='sxyz')
            t.rotation.x = quat[1]
            t.rotation.y = quat[2]
            t.rotation.z = quat[3]
            t.rotation.w = quat[0]

            tfs = TransformStamped()
            tfs.transform = t
            tfs.header.stamp = ts
            tfs.header.frame_id = 'map'
            tfs.child_frame_id = self.namespaces[i] + '/base_link'
            self.br.sendTransform(tfs)

    def _publish_wheel_transforms(self, ts):
        for i in range(self.num_agents):
            ns = self.namespaces[i]
            wheel_ts = TransformStamped()
            quat = euler.euler2quat(0., 0., self.steer[i], axes='sxyz')
            wheel_ts.transform.rotation.x = quat[1]
            wheel_ts.transform.rotation.y = quat[2]
            wheel_ts.transform.rotation.z = quat[3]
            wheel_ts.transform.rotation.w = quat[0]
            wheel_ts.header.stamp = ts
            wheel_ts.header.frame_id = ns + '/front_left_hinge'
            wheel_ts.child_frame_id = ns + '/front_left_wheel'
            self.br.sendTransform(wheel_ts)
            wheel_ts.header.frame_id = ns + '/front_right_hinge'
            wheel_ts.child_frame_id = ns + '/front_right_wheel'
            self.br.sendTransform(wheel_ts)

    def _publish_laser_transforms(self, ts):
        for i in range(self.num_agents):
            scan_ts = TransformStamped()
            scan_ts.transform.translation.x = self.scan_distance_to_base_link
            scan_ts.transform.rotation.w = 1.
            scan_ts.header.stamp = ts
            scan_ts.header.frame_id = self.namespaces[i] + '/base_link'
            scan_ts.child_frame_id = self.namespaces[i] + '/laser'
            self.br.sendTransform(scan_ts)


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)


if __name__ == '__main__':
    main()
