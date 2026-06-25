#!/usr/bin/env python3
"""
=============================================================================
 校园智巡 — 导航全栈诊断监控 v2
=============================================================================
监控指标:
  定位: LIO 里程计位姿、漂移量、yaw 变化率、TF 时间戳年龄
  导航: cmd_vel、全局路径、代价地图障碍物比例
  GPS:  fix 状态、Cov_H 精度、坐标
  话题频率: LIO odom / GPS fix / cmd_vel / livox pointcloud2
  系统: CPU 总占用 & 各核心、内存、各节点进程 CPU/内存
  
用法:
  python3 drift_monitor.py                       # 自动生成 CSV
  python3 drift_monitor.py --log /tmp/nav.csv    # 指定路径
  python3 drift_monitor.py --rate 2.0            # 2Hz 采样
  python3 drift_monitor.py --no-csv              # 只看屏幕不写文件
=============================================================================
"""

import argparse
import csv
import math
import os
import signal
import sys
import time
from collections import deque
from datetime import datetime
from typing import Optional

import psutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from nav2_msgs.msg import Costmap
from rcl_interfaces.msg import Log
from sensor_msgs.msg import NavSatFix
from tf2_msgs.msg import TFMessage

# ── 颜色 ────────────────────────────────────────────────────
R     = "\033[0m"
BOLD  = "\033[1m"
DIM   = "\033[2m"
RED   = "\033[91m"
GRN   = "\033[92m"
YEL   = "\033[93m"
CYN   = "\033[96m"
MAG   = "\033[95m"

# ── 关注的节点进程名（模糊匹配） ─────────────────────────────
WATCH_PROCS = [
    'lio_node', 'livox_ros_driver', 'driver_node',
    'um982_node', 'controller_server', 'planner_server',
    'bt_navigator', 'livox_to_pc2', 'lio_odom_relay',
    'wait_for_tf',
]


def _quat_to_yaw(x, y, z, w) -> float:
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


class HzTracker:
    """滑动窗口话题频率估计"""
    def __init__(self, window=40):
        self.times = deque(maxlen=window)

    def tick(self):
        self.times.append(time.time())

    def hz(self) -> float:
        if len(self.times) < 2:
            return 0.0
        dt = self.times[-1] - self.times[0]
        return (len(self.times) - 1) / dt if dt > 0 else 0.0


class DiagMonitor(Node):
    def __init__(self, rate: float, csv_path: Optional[str]):
        super().__init__('drift_monitor')

        self.sample_interval = 1.0 / rate
        self.csv_path = csv_path
        self.sample_count = 0
        self._start = time.time()

        # ── 话题频率追踪 ──────────────────────────────────────
        self.hz_lio    = HzTracker()
        self.hz_gps    = HzTracker()
        self.hz_cmd    = HzTracker()
        self.hz_pc2    = HzTracker()
        self.hz_costmap= HzTracker()

        # ── 最新数据 ──────────────────────────────────────────
        self.tf_latest    = None   # TransformStamped odom→base_link
        self.cmd_latest   = None   # Twist
        self.path_latest  = None   # Path
        self.gps_latest   = None   # NavSatFix
        self.costmap_obs  = -1.0   # 障碍物占比

        # ── 初始位姿（漂移基准） ──────────────────────────────
        self.init_x = self.init_y = self.init_yaw = None

        # ── yaw 历史（计算变化率） ────────────────────────────
        self.yaw_hist = deque(maxlen=50)
        self.yaw_time = deque(maxlen=50)

        # ── Nav2 错误抓取 ─────────────────────────────────────
        self.nav_errors: deque = deque(maxlen=8)
        self.error_kw = [
            'no valid', 'obstacle', 'recovery', 'spin',
            'backup', 'failed', 'abort', 'oscillat', 'stuck',
            'dropping message',
        ]

        # ── 订阅 ──────────────────────────────────────────────
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_rel = QoSProfile(depth=10)
        qos_rosout = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=100)

        self.create_subscription(TFMessage,  '/tf',
                                 self._cb_tf, 200)
        self.create_subscription(Twist,      '/cmd_vel',
                                 self._cb_cmd, qos_be)
        self.create_subscription(Path,       '/plan',
                                 self._cb_path, qos_rel)
        self.create_subscription(NavSatFix,  '/gps/fix',
                                 self._cb_gps, qos_be)
        self.create_subscription(Costmap,    '/local_costmap/costmap',
                                 self._cb_costmap, qos_rel)
        # 用 /livox/pointcloud2 检测转换节点是否正常
        from sensor_msgs.msg import PointCloud2
        self.create_subscription(PointCloud2, '/livox/pointcloud2',
                                 self._cb_pc2, qos_be)
        self.create_subscription(Log, '/rosout',
                                 self._cb_rosout, qos_rosout)

        # ── CSV ───────────────────────────────────────────────
        self._csv_file = None
        self._csv_writer = None
        if csv_path:
            self._csv_file = open(csv_path, 'w', newline='')
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow([
                # 时间
                'elapsed_s', 'sample', 'wall_time',
                # 定位
                'lio_x', 'lio_y', 'lio_z', 'lio_yaw_deg',
                'drift_x_m', 'drift_y_m', 'drift_yaw_deg',
                'yaw_rate_deg_per_s', 'tf_age_ms',
                # GPS
                'gps_status', 'gps_cov_h', 'gps_std_m',
                'gps_lat', 'gps_lon',
                # 导航
                'has_path', 'path_len',
                'cmd_vx', 'cmd_vz', 'is_moving',
                'costmap_obs_pct',
                # 话题频率
                'hz_lio_odom', 'hz_gps_fix', 'hz_cmd_vel',
                'hz_pc2', 'hz_costmap',
                # 系统
                'cpu_total_pct', 'cpu_c0', 'cpu_c1', 'cpu_c2', 'cpu_c3',
                'mem_used_mb', 'mem_pct',
                # Nav2 错误
                'nav_errors',
            ])
            self._csv_file.flush()

        # ── 定时采样 ──────────────────────────────────────────
        self.create_timer(self.sample_interval, self._sample)
        self.get_logger().info(
            f'DiagMonitor v2 started | rate={rate}Hz | csv={csv_path}')

    # ══ 回调 ═════════════════════════════════════════════════

    def _cb_tf(self, msg: TFMessage):
        for t in msg.transforms:
            if (t.header.frame_id == 'odom' and
                    t.child_frame_id == 'base_link'):
                self.tf_latest = t
                self.hz_lio.tick()
                yaw = _quat_to_yaw(t.transform.rotation.x,
                                   t.transform.rotation.y,
                                   t.transform.rotation.z,
                                   t.transform.rotation.w)
                self.yaw_hist.append(yaw)
                self.yaw_time.append(time.time())
                if self.init_x is None:
                    self.init_x = t.transform.translation.x
                    self.init_y = t.transform.translation.y
                    self.init_yaw = yaw
                break

    def _cb_cmd(self, msg: Twist):
        self.cmd_latest = msg
        self.hz_cmd.tick()

    def _cb_path(self, msg: Path):
        self.path_latest = msg

    def _cb_gps(self, msg: NavSatFix):
        self.gps_latest = msg
        self.hz_gps.tick()

    def _cb_costmap(self, msg: Costmap):
        self.hz_costmap.tick()
        if msg.data:
            occ = sum(1 for v in msg.data if v > 90)
            self.costmap_obs = occ / len(msg.data)

    def _cb_pc2(self, msg):
        self.hz_pc2.tick()

    def _cb_rosout(self, msg: Log):
        txt = msg.msg.lower()
        for kw in self.error_kw:
            if kw in txt:
                self.nav_errors.append(
                    (time.time(), msg.name, msg.msg[:80]))
                break

    # ══ 采样 ═════════════════════════════════════════════════

    def _sample(self):
        now   = time.time()
        elapsed = now - self._start
        self.sample_count += 1
        wall  = datetime.now().strftime('%H:%M:%S.%f')[:-3]

        # ── 定位 ─────────────────────────────────────────────
        lx = ly = lz = lyaw = 0.0
        dx = dy = dyaw = 0.0
        tf_age = -1.0
        if self.tf_latest:
            t = self.tf_latest
            lx  = t.transform.translation.x
            ly  = t.transform.translation.y
            lz  = t.transform.translation.z
            lyaw= _quat_to_yaw(t.transform.rotation.x,
                               t.transform.rotation.y,
                               t.transform.rotation.z,
                               t.transform.rotation.w)
            if self.init_x is not None:
                dx    = lx - self.init_x
                dy    = ly - self.init_y
                dyaw_r= math.atan2(math.sin(lyaw - self.init_yaw),
                                   math.cos(lyaw - self.init_yaw))
                dyaw  = math.degrees(dyaw_r)
            tf_sec = (t.header.stamp.sec +
                      t.header.stamp.nanosec * 1e-9)
            tf_age = (now - tf_sec) * 1000.0

        # yaw 变化率
        yaw_rate = 0.0
        if len(self.yaw_hist) >= 5:
            dt = self.yaw_time[-1] - self.yaw_time[0]
            if dt > 0.01:
                dθ = math.atan2(
                    math.sin(self.yaw_hist[-1] - self.yaw_hist[0]),
                    math.cos(self.yaw_hist[-1] - self.yaw_hist[0]))
                yaw_rate = math.degrees(dθ) / dt

        # ── GPS ──────────────────────────────────────────────
        gps_stat = gps_cov = gps_std = gps_lat = gps_lon = 0.0
        gps_label = 'NO_FIX'
        if self.gps_latest:
            g = self.gps_latest
            gps_stat = g.status.status
            cov = g.position_covariance
            gps_cov = (cov[0] + cov[4]) / 2.0
            gps_std = math.sqrt(gps_cov) if gps_cov > 0 else 0.0
            gps_lat = g.latitude
            gps_lon = g.longitude
            if gps_stat == 2 and gps_std < 0.05:
                gps_label = 'RTK_FIXED'
            elif gps_stat == 2:
                gps_label = 'RTK_FLOAT'
            elif gps_stat >= 0:
                gps_label = 'SPP'
            else:
                gps_label = 'NO_FIX'

        # ── 导航 ─────────────────────────────────────────────
        has_path  = bool(self.path_latest and
                         len(self.path_latest.poses) > 0)
        path_len  = len(self.path_latest.poses) if has_path else 0
        cmd_vx = cmd_vz = 0.0
        moving = False
        if self.cmd_latest:
            cmd_vx = self.cmd_latest.linear.x
            cmd_vz = self.cmd_latest.angular.z
            moving = abs(cmd_vx) > 0.01 or abs(cmd_vz) > 0.01

        obs_pct = self.costmap_obs * 100 if self.costmap_obs >= 0 else -1.0

        # ── 话题频率 ─────────────────────────────────────────
        hz_lio  = self.hz_lio.hz()
        hz_gps  = self.hz_gps.hz()
        hz_cmd  = self.hz_cmd.hz()
        hz_pc2  = self.hz_pc2.hz()
        hz_cost = self.hz_costmap.hz()

        # ── 系统资源 ─────────────────────────────────────────
        cpu_total = psutil.cpu_percent(interval=None)
        cpu_cores = psutil.cpu_percent(interval=None, percpu=True)
        cpu_c = cpu_cores[:4] + [0.0] * max(0, 4 - len(cpu_cores))
        mem   = psutil.virtual_memory()
        mem_mb  = mem.used / 1024 / 1024
        mem_pct = mem.percent

        # 关注进程
        proc_stats = {}
        for p in psutil.process_iter(['name', 'cpu_percent', 'memory_info']):
            try:
                n = p.info['name']
                for w in WATCH_PROCS:
                    if w in n:
                        proc_stats[w] = {
                            'cpu': p.info['cpu_percent'],
                            'mem': p.info['memory_info'].rss / 1024 / 1024,
                        }
            except Exception:
                pass

        # ── 最近 Nav2 错误 ────────────────────────────────────
        recent_errs = [e for e in self.nav_errors
                       if now - e[0] < 30]
        err_str = ' | '.join([e[2][:50] for e in recent_errs[-3:]])

        # ── 写 CSV ────────────────────────────────────────────
        if self._csv_writer:
            self._csv_writer.writerow([
                f'{elapsed:.1f}', self.sample_count, wall,
                f'{lx:.4f}', f'{ly:.4f}', f'{lz:.4f}',
                f'{math.degrees(lyaw):.2f}',
                f'{dx:.4f}', f'{dy:.4f}', f'{dyaw:.2f}',
                f'{yaw_rate:.3f}', f'{tf_age:.1f}',
                gps_stat, f'{gps_cov:.6f}', f'{gps_std:.4f}',
                f'{gps_lat:.10f}', f'{gps_lon:.10f}',
                'Y' if has_path else 'N', path_len,
                f'{cmd_vx:.3f}', f'{cmd_vz:.3f}',
                'Y' if moving else 'N',
                f'{obs_pct:.2f}',
                f'{hz_lio:.1f}', f'{hz_gps:.1f}', f'{hz_cmd:.1f}',
                f'{hz_pc2:.1f}', f'{hz_cost:.1f}',
                f'{cpu_total:.1f}',
                f'{cpu_c[0]:.1f}', f'{cpu_c[1]:.1f}',
                f'{cpu_c[2]:.1f}', f'{cpu_c[3]:.1f}',
                f'{mem_mb:.0f}', f'{mem_pct:.1f}',
                err_str,
            ])
            self._csv_file.flush()

        # ── 屏幕输出 ─────────────────────────────────────────
        self._print(elapsed, wall, lx, ly, lz, lyaw, dx, dy, dyaw,
                    yaw_rate, tf_age, gps_label, gps_std, gps_lat, gps_lon,
                    has_path, path_len, cmd_vx, cmd_vz, moving, obs_pct,
                    hz_lio, hz_gps, hz_cmd, hz_pc2, hz_cost,
                    cpu_total, cpu_c, mem_mb, mem_pct,
                    proc_stats, recent_errs)

    def _print(self, elapsed, wall,
               lx, ly, lz, lyaw, dx, dy, dyaw, yaw_rate, tf_age,
               gps_label, gps_std, gps_lat, gps_lon,
               has_path, path_len, cmd_vx, cmd_vz, moving, obs_pct,
               hz_lio, hz_gps, hz_cmd, hz_pc2, hz_cost,
               cpu_total, cpu_c, mem_mb, mem_pct,
               proc_stats, recent_errs):

        os.system('clear')
        sep  = '─' * 68
        sep2 = '═' * 68

        # 标题
        print(f'{BOLD}{CYN}校园智巡 诊断监控 v2{R}  '
              f'{DIM}{wall}  #{self.sample_count}{R}  '
              f'运行 {elapsed:.0f}s')
        print(sep2)

        # ── 定位 ─────────────────────────────────────────────
        tf_color = GRN if 0 < tf_age < 200 else (YEL if tf_age < 500 else RED)
        print(f'{BOLD}【定位 / FAST-LIO2】{R}')
        print(f'  位置: x={lx:+7.3f}m  y={ly:+7.3f}m  z={lz:+6.3f}m'
              f'  yaw={math.degrees(lyaw):+7.1f}°')
        print(f'  漂移: Δx={dx:+7.3f}m  Δy={dy:+7.3f}m  Δyaw={dyaw:+6.1f}°')

        yr_color = GRN if abs(yaw_rate) < 5 else (YEL if abs(yaw_rate) < 20 else RED)
        print(f'  yaw变化率: {yr_color}{yaw_rate:+6.1f}°/s{R}'
              f'  TF年龄: {tf_color}{tf_age:.0f}ms{R}')
        print()

        # ── GPS ──────────────────────────────────────────────
        gps_colors = {'RTK_FIXED': GRN, 'RTK_FLOAT': YEL,
                      'SPP': YEL, 'NO_FIX': RED}
        gc = gps_colors.get(gps_label, RED)
        print(f'{BOLD}【GPS / UM982】{R}')
        print(f'  状态: {gc}{BOLD}{gps_label}{R}'
              f'  精度std: {gc}{gps_std:.4f}m{R}'
              f'  Hz: {hz_gps:.1f}')
        if gps_lat != 0:
            print(f'  坐标: {gps_lat:.10f}, {gps_lon:.10f}')
        print()

        # ── 导航 ─────────────────────────────────────────────
        print(f'{BOLD}【Nav2 导航状态】{R}')
        path_c = GRN if has_path else RED
        mov_c  = GRN if moving else DIM
        print(f'  路径: {path_c}{"有" if has_path else "无"} ({path_len}点){R}'
              f'  运动: {mov_c}{"是" if moving else "否"}{R}'
              f'  cmd_vel: vx={cmd_vx:+.3f}  vz={cmd_vz:+.3f}')
        obs_c = GRN if obs_pct > 1 else (YEL if obs_pct >= 0 else DIM)
        print(f'  代价地图障碍物: {obs_c}{obs_pct:.1f}%{R}'
              f'  costmap Hz: {hz_cost:.1f}')
        if recent_errs:
            print(f'  {RED}⚠️  Nav2错误:{R}')
            for _, name, msg in recent_errs[-3:]:
                print(f'    {RED}{name}: {msg[:60]}{R}')
        print()

        # ── 话题频率 ─────────────────────────────────────────
        def hz_bar(hz, target):
            c = GRN if hz >= target * 0.8 else (YEL if hz >= target * 0.4 else RED)
            return f'{c}{hz:5.1f}Hz{R}'

        print(f'{BOLD}【话题频率】{R}')
        print(f'  LIO odom:  {hz_bar(hz_lio, 10)}'
              f'  GPS fix:   {hz_bar(hz_gps, 10)}'
              f'  cmd_vel:   {hz_bar(hz_cmd, 5)}')
        print(f'  PC2转换:   {hz_bar(hz_pc2, 10)}'
              f'  costmap:   {hz_bar(hz_cost, 1)}')
        print()

        # ── 系统资源 ─────────────────────────────────────────
        def cpu_bar(pct):
            c = GRN if pct < 50 else (YEL if pct < 80 else RED)
            filled = int(pct / 5)
            bar = '█' * filled + '░' * (20 - filled)
            return f'{c}{pct:5.1f}%{R} {DIM}[{bar}]{R}'

        print(f'{BOLD}【系统资源】{R}')
        print(f'  CPU总: {cpu_bar(cpu_total)}'
              f'  内存: {mem_mb:.0f}MB ({mem_pct:.1f}%)')
        print(f'  C0:{cpu_c[0]:4.0f}%  C1:{cpu_c[1]:4.0f}%'
              f'  C2:{cpu_c[2]:4.0f}%  C3:{cpu_c[3]:4.0f}%')
        print()

        # ── 关注进程 ─────────────────────────────────────────
        if proc_stats:
            print(f'{BOLD}【关键进程】{R}')
            for name, s in sorted(proc_stats.items(),
                                  key=lambda x: -x[1]['cpu'])[:8]:
                c = RED if s['cpu'] > 80 else (YEL if s['cpu'] > 40 else GRN)
                print(f'  {name:<22} CPU:{c}{s["cpu"]:5.1f}%{R}'
                      f'  MEM:{s["mem"]:6.1f}MB')
        print(sep)

    def destroy_node(self):
        if self._csv_file:
            self._csv_file.close()
            print(f'\nCSV 已保存: {self.csv_path}')
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description='校园智巡导航诊断监控 v2')
    parser.add_argument('--log',    type=str,   default=None)
    parser.add_argument('--rate',   type=float, default=0.5,
                        help='采样频率 Hz（默认 0.5）')
    parser.add_argument('--no-csv', action='store_true',
                        help='不写 CSV')
    args = parser.parse_args()

    csv_path = None
    if not args.no_csv:
        csv_path = args.log or (
            f'drift_monitor_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv')

    rclpy.init()
    node = DiagMonitor(rate=args.rate, csv_path=csv_path)

    def _shutdown(sig, _):
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT,  _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()