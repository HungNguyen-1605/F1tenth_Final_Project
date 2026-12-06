#!/usr/bin/env python3
"""
F1TENTH V3: Disparity Extender + lap timer (terminal dashboard).
 
Subscribes: /scan, <odom_topic> (default /ego_racecar/odom)
Publishes : /drive
 
Live tuning example:
  ros2 param set /disparity_controller max_speed 5.0
"""
 
import json
import math
import sys
import time
 
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
 
GREEN = '\033[92m'
BOLD = '\033[1m'
RESET = '\033[0m'
STAR = '\u2605'
 
 
CAR_COLORS = ['\033[91m', '\033[96m', '\033[92m', '\033[93m', '\033[95m']
W = 74
 
 
def fmt_clock(sec):
    if sec is None:
        return '--:--.-'
    sec = max(0.0, sec)
    return f'{int(sec // 60):02d}:{sec % 60:04.1f}'
 
 
class RaceBoard:
    """Bang xep hang cho nhieu xe. Moi xe gui 'heartbeat' (JSON) qua /race/events,
    bang nay chi ve ra MOT man hinh gon (ghi thang vao terminal, khong bi tien to cua launch)."""
 
    def __init__(self, names, target_laps):
        self.names = names
        self.T = target_laps
        self.color = {n: CAR_COLORS[i % len(CAR_COLORS)] for i, n in enumerate(names)}
        self.cars = {n: dict(times=[], tx=[], peaks=[], start=None, speed=0.0, seen=0.0,
                             still=None, fin=None) for n in names}
        # LAP LOG gom ket qua theo so vong; thu tu trong entries la thu tu ve dich.
        self.lap_logs = {}
        self.best_overall = None            # (time, car, lap)
        self.frozen = False
        try:
            self.out = open('/dev/tty', 'w')
            self.live = True
        except Exception:                   # khong co terminal: in noi tiep
            self.out = sys.stdout
            self.live = False
 
    # ---------------------------------------------------------------- nhan du lieu
    def update(self, ev, now):
        n = ev.get('car')
        if n not in self.cars or self.frozen:
            return False
        c = self.cars[n]
        c['seen'] = now
        c['speed'] = float(ev.get('speed', 0.0))
        c['start'] = ev.get('start') or c['start']
        if c['speed'] < 0.2:
            c['still'] = c['still'] or now
        else:
            c['still'] = None
        times, tx, pk = ev.get('times', []), ev.get('tx', []), ev.get('peaks', [])
        new_lap = False
        for i in range(len(c['times']), len(times)):
            t_lap = times[i]
            c['times'].append(t_lap)
            c['tx'].append(tx[i] if i < len(tx) else now)
            c['peaks'].append(pk[i] if i < len(pk) else 0.0)
            pb = min(c['times'][:-1]) if i > 0 else None
            tag = f'+{t_lap - pb:.3f}' if (pb is not None and t_lap > pb) else 'PB'
            if self.best_overall is None or t_lap < self.best_overall[0]:
                self.best_overall = (t_lap, n, i + 1)
                tag = '* FASTEST LAP'
            lap_no = i + 1
            lap_group = self.lap_logs.setdefault(
                lap_no, {'entries': [], 'cars': set()})
            # Moi xe chi duoc ghi mot lan cho moi lap.
            if n not in lap_group['cars']:
                lap_group['entries'].append(
                    (c['tx'][-1], n, t_lap, c['peaks'][-1], tag))
                lap_group['cars'].add(n)
            new_lap = True
            if i + 1 >= self.T and c['fin'] is None:
                c['fin'] = c['tx'][-1]
        return new_lap
 
    # ---------------------------------------------------------------- ve man hinh
    def race_start(self):
        st = [c['start'] for c in self.cars.values() if c['start']]
        return min(st) if st else None
 
    def order(self):
        c = self.cars
        fin = sorted([n for n in self.names if c[n]['fin'] is not None], key=lambda n: c[n]['fin'])
        run = sorted([n for n in self.names if c[n]['fin'] is None],
                     key=lambda n: (-len(c[n]['times']),
                                    c[n]['tx'][-1] if c[n]['tx'] else 1e18,
                                    self.names.index(n)))
        return fin, run
 
    def name(self, n):
        return f"{self.color[n]}{n:<5}\033[0m"
 
    def render(self, now):
        c, T = self.cars, self.T
        fin, run = self.order()
        all_fin = len(fin) == len(self.names)
        rs = self.race_start()
        if rs is None:
            clock = 0.0
        elif all_fin:
            clock = max(c[n]['fin'] for n in fin) - rs
        else:
            clock = now - rs
        L = ['=' * W,
             f' F1TENTH RACE | {len(self.names)} cars | {T} laps | race time {fmt_clock(clock)}',
             '=' * W,
             ' POS CAR    LAP      LAST      BEST    SPEED  STATUS',
             '-' * W]
        for pos, n in enumerate(fin + run, start=1):
            x = c[n]
            last = f"{x['times'][-1]:8.3f}" if x['times'] else '       -'
            best_v = min(x['times']) if x['times'] else None
            best = f'{best_v:8.3f}' if best_v is not None else '       -'
            if self.best_overall and best_v is not None and best_v == self.best_overall[0] \
                    and self.best_overall[1] == n:
                best = f'\033[92m\033[1m{best}\033[0m'
            lap = 'FIN' if x['fin'] is not None else f'{min(len(x["times"]) + 1, T)}/{T}'
            if x['fin'] is not None:
                status = f'\033[92mFINISHED\033[0m'
            elif x['start'] is None:
                status = 'WAITING'
            elif now - x['seen'] > 3.0:
                status = 'NO DATA'
            elif x['still'] and now - x['still'] > 4.0:
                status = '\033[91mSTOPPED?\033[0m'
            else:
                status = 'RACING'
            L.append(f' {pos:>2}  {self.name(n)} {lap:>6} {last} {best}   {x["speed"]:5.1f}  {status}')
        L.append('-' * W)
        # Giu lai tat ca LAP LOG sau khi lap da du 4 xe; khong tu dong xoa.
        L.append(' LAP LOG ')
        L.append('  LAP | POS | CAR   | LAP TIME | PEAK  | RESULT')
        L.append('  ' + '-' * (W - 2))
        if not self.lap_logs:
            L.append('  Waiting for the first lap to finish...')
        else:
            for lap_no in sorted(self.lap_logs):
                group = self.lap_logs[lap_no]
                complete = len(group['cars']) == len(self.names)
                L.append(f'  LAP {lap_no:>2}  ({len(group["cars"])}/{len(self.names)} cars)'
                         + ('  [4/4 FINISHED]' if complete else '  [waiting for finishers]'))
                # Entries are appended as finish events arrive: P1, then P2, P3, P4.
                for pos, (_, n, t_lap, peak, tag) in enumerate(group['entries'], start=1):
                    L.append(f'  {lap_no:>3} | P{pos:<1}  | {self.name(n)} '
                             f'{t_lap:8.3f} s | {peak:4.1f} | {tag}')
        if fin:
            L.append('-' * W)
            L.append(' RESULTS ')
            lead = c[fin[0]]['fin']
            for p, n in enumerate(fin, start=1):
                x = c[n]
                bi = x['times'].index(min(x['times'])) + 1
                gap = '    leader' if p == 1 else f'  +{x["fin"] - lead:7.2f}s'
                L.append(f'  P{p}  {self.name(n)} total {fmt_clock(sum(x["times"]))}{gap}   '
                         f'best {min(x["times"]):.3f} (L{bi})  avg {sum(x["times"]) / len(x["times"]):.3f}')
        if all_fin:
            L.append('=' * W)
            L.append(' LAP BY LAP ')
            L.append('  LAP | ' + ' | '.join(f'{n:>9}' for n in self.names))
            for k in range(T):
                cells = []
                for n in self.names:
                    t = c[n]['times']
                    if k < len(t):
                        cells.append(f'{t[k]:8.3f}' + ('*' if t[k] == min(t) else ' '))
                    else:
                        cells.append(' ' * 9)
                L.append(f'  {k + 1:>3} | ' + ' | '.join(cells))
            if self.best_overall:
                t, n, k = self.best_overall
                L.append(f' Overall Best: {n} - lap {k} - {t:.3f} s')
            L.append('=' * W)
        return '\n'.join(L)
 
    def draw(self, now, force=False):
        if self.frozen and not force:
            return
        text = self.render(now)
        all_fin = all(x['fin'] is not None for x in self.cars.values())
        if self.live:
            self.out.write('\033[H' + text.replace('\n', '\033[K\n') + '\033[K\n\033[J')
        else:
            if not force:
                return
            self.out.write(text + '\n')
        self.out.flush()
        if all_fin:
            self.frozen = True
 
 
class LapTimer:
    """Counts laps by detecting crossings of a virtual start/finish line.
 
    The line passes through the spawn point and is perpendicular to the
    initial heading of the car. The car must drive in the direction it
    initially faces for laps to be counted.
    """
 
    def __init__(self, half_width, arm_distance, min_lap_time, launch_speed=0.3):
        self.half_width = half_width
        self.arm_distance = arm_distance
        self.min_lap_time = min_lap_time
        self.launch_speed = launch_speed
 
        self.origin = None
        self.hx = 1.0
        self.hy = 0.0
        self.prev_s = 0.0
        self.armed = False
        self.lap_start = None
        self.launched = False
        self.peak = 0.0
        self.lowest = float('inf')
 
    def _reset_stats(self, speed):
        self.peak = speed
        self.lowest = float('inf')
 
    def update(self, t, x, y, yaw, speed):
        """Returns a dict when a lap has just been completed, else None."""
        if self.origin is None:
            self.origin = (x, y)
            self.hx, self.hy = math.cos(yaw), math.sin(yaw)
            self.prev_s = 0.0
            return None
 
        dx = x - self.origin[0]
        dy = y - self.origin[1]
        s = dx * self.hx + dy * self.hy        # distance along heading
        d = -dx * self.hy + dy * self.hx       # lateral offset
        dist = math.hypot(dx, dy)
 
        # Lap 1 starts the moment the car begins to move.
        if self.lap_start is None:
            if speed > self.launch_speed:
                self.lap_start = t
                self._reset_stats(speed)
            self.prev_s = s
            return None
 
        self.peak = max(self.peak, speed)
        if self.launched:
            self.lowest = min(self.lowest, speed)
        elif speed >= 1.0:                      # ignore the standing start
            self.launched = True
 
        if dist > self.arm_distance:
            self.armed = True
 
        result = None
        lap_time = t - self.lap_start
        if (self.armed and self.prev_s < 0.0 <= s
                and abs(d) < self.half_width
                and lap_time > self.min_lap_time):
            result = {
                'time': lap_time,
                'peak': self.peak,
                'lowest': 0.0 if math.isinf(self.lowest) else self.lowest,
            }
            self.lap_start = t
            self._reset_stats(speed)
            self.armed = False
 
        self.prev_s = s
        return result
 
 
class DisparityController(Node):
    DEFAULTS = {
        'max_speed': 12.0,                # V2: more speed on straights
        'min_speed': 0.5,
        'max_steering': 0.42,
        'steer_gain': 0.81,                # V2: slightly more responsive steering
        'steer_alpha': 0.71,               # V2: less steering lag
        'car_width': 0.30,
        'safety_margin': 0.29,            # V2: use more of the track, cautiously
        'disparity_threshold': 0.30,
        'max_lidar_range': 12.0,         # m
        # --- speed planning ---
        'lat_accel': 4.9,                # V2: more aggressive cornering speed
        'curv_alpha': 0.49,               # smoothing of curvature estimate (1.0 = none)
        'front_decel': 8.0,              # V2: stronger front-obstacle braking
        'front_half_angle_deg': 8.0,     # deg, width of that emergency check
        'fov_deg': 90.0,
        'gap_tolerance': 0.48,
        'decel': 9.2,
        'stop_dist': 0.6,
        'scan_timeout': 0.5,
        # --- lap timer ---
        'odom_topic': '/ego_racecar/odom',
        'target_laps': 3,
        'stop_after_laps': True,
        'finish_line_half_width': 2.0,   # m, only crossings within this width count
        'arm_distance': 3.0,             # m, car must leave the line before re-counting
        'min_lap_time': 3.0,             # s, debounce
        'finish_brake_distance': 8.0,     # m, begin slowing before finish line
        'finish_approach_speed': 2.0,     # m/s, speed cap near finish on final lap
        # --- che do nhieu xe (race4.launch.py bat) ---
        'race_mode': False,              # True: khong in log rieng, gui ket qua qua /race/events
        'show_dashboard': False,         # True: xe nay ve bang xep hang chung (chi bat o 1 xe)
        'car_name': 'CAR',
        'race_cars': 'EGO,OPP1,OPP2,OPP3',
    }
 
    def __init__(self):
        super().__init__('disparity_controller')
        for k, v in self.DEFAULTS.items():
            self.declare_parameter(k, v)
 
        self.last_scan_time = None
        self.last_steering = 0.0
        self.kappa_f = 0.0
        self.last_log = 0.0
 
        self.lap_timer = LapTimer(
            self.P('finish_line_half_width'),
            self.P('arm_distance'),
            self.P('min_lap_time'),
        )
        self.laps = []
        self.best_time = float('inf')
        self.best_lap = 0
        self.done = False
        self.finishing = False
 
        # --- race mode: gui ket qua (heartbeat) len /race/events ---
        self.race_mode = bool(self.P('race_mode'))
        self.board = None
        self.cur_speed = 0.0
        self._t_last = 0.0
        self.lap_tx = []
        self.lap_peaks = []
        if self.race_mode:
            self.evt_pub = self.create_publisher(String, '/race/events', 100)
            self.create_timer(0.5, self.heartbeat)
            if self.P('show_dashboard'):
                names = [x.strip() for x in str(self.P('race_cars')).split(',') if x.strip()]
                self.board = RaceBoard(names, self.P('target_laps'))
                self.create_subscription(String, '/race/events', self.evt_cb, 100)
                self.create_timer(0.5, self.board_tick)
 
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Odometry, self.P('odom_topic'), self.odom_cb, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_timer(0.05, self.watchdog)
 
        if not self.race_mode:
            print('=' * 66, flush=True)
            print(f" F1TENTH LAP TIMER | target: {self.P('target_laps')} laps | "
                  f"odom: {self.P('odom_topic')}", flush=True)
            print('=' * 66, flush=True)
 
    def P(self, name):
        return self.get_parameter(name).value
 
    # ------------------------------------------------------------------ race board
    def heartbeat(self):
        m = String()
        m.data = json.dumps({
            'car': self.P('car_name'),
            'speed': 0.0 if self.done else self.cur_speed,
            'start': self.lap_timer.lap_start,
            'times': [l['time'] for l in self.laps],
            'tx': self.lap_tx,
            'peaks': [l['peak'] for l in self.laps],
        })
        self.evt_pub.publish(m)
 
    def evt_cb(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if self.board.update(ev, time.time()):
            self.board.draw(time.time())
 
    def board_tick(self):
        self.board.draw(time.time())
 
    # ------------------------------------------------------------------ lap timing
    def odom_cb(self, msg):
        if self.done:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        tw = msg.twist.twist.linear
        speed = math.hypot(tw.x, tw.y)
        self.cur_speed = speed
        self._t_last = t
 
        # On the final lap, cap speed while approaching the finish line.
        # LapTimer counts a crossing from negative s to zero or positive s.
        if (len(self.laps) >= self.P('target_laps') - 1
                and self.lap_timer.origin is not None
                and self.lap_timer.armed):
            dx = p.x - self.lap_timer.origin[0]
            dy = p.y - self.lap_timer.origin[1]
            s = dx * self.lap_timer.hx + dy * self.lap_timer.hy
            d = -dx * self.lap_timer.hy + dy * self.lap_timer.hx
            brake_zone = self.P('finish_brake_distance')
            if -brake_zone <= s < 0.0 and abs(d) < self.P('finish_line_half_width'):
                self.finishing = True
 
        lap = self.lap_timer.update(t, p.x, p.y, yaw, speed)
        if lap is not None:
            self.report_lap(lap)
 
    def report_lap(self, lap):
        self.laps.append(lap)
        self.lap_tx.append(self._t_last)
        n = len(self.laps)
        prev_best = self.best_time
        is_best = lap['time'] < prev_best
        if is_best:
            self.best_time = lap['time']
            self.best_lap = n
 
        if self.race_mode:
            self.heartbeat()                # gui ket qua vong nay ngay lap tuc
        else:
            line = (f" Lap {n:>2} | Time {lap['time']:7.3f} s | "
                    f"Peak {lap['peak']:5.2f} m/s | Lowest {lap['lowest']:5.2f} m/s")
            if is_best:
                print(f"{GREEN}{BOLD}{line}  {STAR} NEW BEST{RESET}", flush=True)
            else:
                print(f"{line}  (+{lap['time'] - prev_best:.3f} s)", flush=True)
 
        if n >= self.P('target_laps'):
            if not self.race_mode:
                self.print_summary()
            if self.P('stop_after_laps'):
                self.done = True
                # Stop immediately; watchdog() and scan_cb() keep publishing
                # zero speed after the target lap has been reached.
                self.publish_drive(0.0, 0.0)
                if self.race_mode:
                    self.heartbeat()
 
    def print_summary(self):
        print('', flush=True)
        print('=' * 66, flush=True)
        print(f" SUMMARY - {len(self.laps)} LAPS", flush=True)
        print('-' * 66, flush=True)
        print(' Lap | Time (s) | Peak (m/s) | Lowest (m/s)', flush=True)
        print('-' * 66, flush=True)
        for i, lap in enumerate(self.laps, start=1):
            row = (f" {i:>3} | {lap['time']:8.3f} | {lap['peak']:10.2f} | "
                   f"{lap['lowest']:12.2f}")
            if i == self.best_lap:
                print(f"{GREEN}{BOLD}{row}  {STAR}{RESET}", flush=True)
            else:
                print(row, flush=True)
        avg = sum(l['time'] for l in self.laps) / len(self.laps)
        print('-' * 66, flush=True)
        print(f" Best lap : #{self.best_lap} - {self.best_time:.3f} s {STAR}", flush=True)
        print(f" Average  : {avg:.3f} s", flush=True)
        print('=' * 66, flush=True)
 
    # ------------------------------------------------------------------ driving
    def publish_drive(self, speed, steering):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(steering)
        self.drive_pub.publish(m)
 
    def watchdog(self):
        if self.done or self.last_scan_time is None or \
                time.monotonic() - self.last_scan_time > self.P('scan_timeout'):
            self.publish_drive(0.0, 0.0)
 
    def scan_cb(self, scan):
        self.last_scan_time = time.monotonic()
        if self.done:
            self.publish_drive(0.0, 0.0)
            return
 
        n = len(scan.ranges)
        inc = scan.angle_increment
        if n < 10 or inc <= 0.0:
            self.publish_drive(0.0, 0.0)
            return
 
        max_r = self.P('max_lidar_range')
        r = np.asarray(scan.ranges, dtype=np.float64)
        r = np.where(np.isfinite(r), r, max_r)
        r = np.clip(r, 0.0, max_r)
        angles = scan.angle_min + np.arange(n) * inc
 
        fov = math.radians(self.P('fov_deg'))
        idx = np.where(np.abs(angles) <= fov)[0]
        if len(idx) < 5:
            self.publish_drive(0.0, 0.0)
            return
        i0, i1 = int(idx[0]), int(idx[-1])
 
        # Disparity extender
        half_w = self.P('car_width') / 2.0 + self.P('safety_margin')
        thr = self.P('disparity_threshold')
        proc = r.copy()
        diffs = np.abs(np.diff(r[i0:i1 + 1]))
        for k in np.where(diffs > thr)[0]:
            i = i0 + int(k)
            if r[i] < r[i + 1]:
                near = r[i]
                num = int(math.ceil(math.atan2(half_w, max(near, 0.05)) / inc))
                for j in range(i + 1, min(i1 + 1, i + 1 + num)):
                    proc[j] = min(proc[j], near)
            else:
                near = r[i + 1]
                num = int(math.ceil(math.atan2(half_w, max(near, 0.05)) / inc))
                for j in range(max(i0, i - num + 1), i + 1):
                    proc[j] = min(proc[j], near)
 
        # Pick the centre of the farthest opening
        seg = np.convolve(proc[i0:i1 + 1], np.ones(5) / 5.0, mode='same')
        a = int(np.argmax(seg))
        good = seg >= seg[a] - self.P('gap_tolerance')
        lo = hi = a
        while lo > 0 and good[lo - 1]:
            lo -= 1
        while hi < len(seg) - 1 and good[hi + 1]:
            hi += 1
        target_angle = float(angles[i0 + (lo + hi) // 2])
 
        # Steering
        ms = self.P('max_steering')
        raw = max(-ms, min(ms, self.P('steer_gain') * target_angle))
        al = self.P('steer_alpha')
        steering = al * raw + (1.0 - al) * self.last_steering
        self.last_steering = steering
 
        # ---- Speed planning ----
        # free_dist = depth of the chosen gap = free path length toward the target.
        free_dist = float(seg[a])
        stop_d = self.P('stop_dist')
 
        # 1) Cornering limit from the curvature needed to reach the target point
        #    (pure-pursuit geometry: kappa = 2*sin(theta)/L). Gentle S-bends with a
        #    far-away target give a tiny kappa, so there is no unnecessary slow-down.
        kappa = 2.0 * abs(math.sin(target_angle)) / max(free_dist, 0.5)
        ca = self.P('curv_alpha')
        self.kappa_f = ca * kappa + (1.0 - ca) * self.kappa_f
        v_lat = math.sqrt(self.P('lat_accel') / max(self.kappa_f, 1e-3))
 
        # 2) Braking limit for the free path toward the target
        v_brake = math.sqrt(max(0.0, 2.0 * self.P('decel') * (free_dist - stop_d)))
 
        # 3) Emergency net: wall directly in front of the car (lenient deceleration)
        fa = math.radians(self.P('front_half_angle_deg'))
        fw = np.where(np.abs(angles) <= fa)[0]
        front = float(np.min(r[fw])) if len(fw) else free_dist
        v_front = math.sqrt(max(0.0, 2.0 * self.P('front_decel') * (front - stop_d)))
 
        speed = min(self.P('max_speed'), v_lat, v_brake, v_front)
 
        # Apply the minimum-speed floor only when none of the safety limits
        # requires slower driving. Never override braking or cornering limits.
        min_speed = self.P('min_speed')
        if v_lat >= min_speed and v_brake >= min_speed and v_front >= min_speed:
            speed = max(min_speed, speed)
 
        if self.finishing:
            speed = min(speed, self.P('finish_approach_speed'))
 
        self.publish_drive(speed, steering)
 
 
def main(args=None):
    rclpy.init(args=args)
    node = DisparityController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 
 
