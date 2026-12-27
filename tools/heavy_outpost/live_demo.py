#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""重装前哨站自瞄 · 桌面实时演示面板（Tkinter + ROS2 订阅）。

功能：
  1. 显示官方物理统计口径的实时命中率（命中/发射）、三块板分别命中数；
  2. 开火窗口指示灯、预瞄停稳状态、云台指令角 vs 实际角；
  3. 统计“窗口内云台累计转动角度”，直观证明站桩时窗口内云台纹丝不动；
  4. 平均/最近窗口时长（验证“窗口是不是极短”）、热量条（0~300）；
  5. 两个一键热切换按钮：fixed（纯站桩） / pitch_step（俯仰三档步进）；
     切换后自动留出 1.2s 收敛期再重新统计命中率；
  6. 底部内嵌相机实时画面；
  7. 自动把 MuJoCo 窗口排到屏幕左侧、本面板排到右侧。

只订阅话题，不修改模拟器任何文件；不占用显卡。
"""
import argparse
from collections import deque
import ctypes
import json
import math
import os
import subprocess
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from ctypes import c_char_p, c_int, c_long, c_uint, c_ulong, c_void_p, Structure

for _p in ('/opt/ros/humble/local/lib/python3.10/dist-packages',
           '/opt/ros/humble/lib/python3.10/site-packages'):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.append(_p)

from PIL import Image as PILImage, ImageTk

rclpy = None
Node = object
String = Float64 = Image = None
qos_profile_sensor_data = None


def _load_ros():
    global rclpy, Node, String, Float64, Image, qos_profile_sensor_data
    if rclpy is not None:
        return
    import rclpy as _rclpy
    from rclpy.node import Node as _Node
    from rclpy.qos import qos_profile_sensor_data as _qos
    from std_msgs.msg import String as _S, Float64 as _F
    from sensor_msgs.msg import Image as _Img
    rclpy = _rclpy
    Node = _Node
    String, Float64, Image = _S, _F, _Img
    qos_profile_sensor_data = _qos


# ---------------- X11 窗口排布（不依赖 wmctrl/xdotool） ----------------
class XClientMessageEvent(Structure):
    _fields_ = [
        ('type', c_int), ('serial', c_ulong), ('send_event', c_int),
        ('display', c_void_p), ('window', c_ulong), ('message_type', c_ulong),
        ('format', c_int), ('data', c_long * 5),
    ]


def _x11():
    x11 = ctypes.CDLL('libX11.so.6')
    x11.XOpenDisplay.argtypes = [c_char_p]
    x11.XOpenDisplay.restype = c_void_p
    x11.XDefaultRootWindow.argtypes = [c_void_p]
    x11.XDefaultRootWindow.restype = c_ulong
    x11.XQueryTree.argtypes = [c_void_p, c_ulong, ctypes.POINTER(c_ulong), ctypes.POINTER(c_ulong),
                               ctypes.POINTER(ctypes.POINTER(c_ulong)), ctypes.POINTER(c_uint)]
    x11.XFetchName.argtypes = [c_void_p, c_ulong, ctypes.POINTER(c_char_p)]
    x11.XInternAtom.argtypes = [c_void_p, c_char_p, c_int]
    x11.XInternAtom.restype = c_ulong
    x11.XMoveResizeWindow.argtypes = [c_void_p, c_ulong, c_int, c_int, c_uint, c_uint]
    x11.XSendEvent.argtypes = [c_void_p, c_ulong, c_int, c_long, c_void_p]
    x11.XFlush.argtypes = [c_void_p]
    x11.XFree.argtypes = [c_void_p]
    return x11


def list_top_windows():
    x11 = _x11()
    dpy = x11.XOpenDisplay(os.environ.get('DISPLAY', ':1').encode())
    if not dpy:
        return []
    root = x11.XDefaultRootWindow(dpy)
    r_root, r_parent = c_ulong(), c_ulong()
    children = ctypes.POINTER(c_ulong)()
    nchild = c_uint()
    x11.XQueryTree(dpy, root, ctypes.byref(r_root), ctypes.byref(r_parent),
                   ctypes.byref(children), ctypes.byref(nchild))
    x11.XGetWindowProperty.argtypes = [
        c_void_p, c_ulong, c_ulong, c_long, c_long, c_int, c_ulong,
        ctypes.POINTER(c_ulong), ctypes.POINTER(c_int), ctypes.POINTER(c_ulong),
        ctypes.POINTER(c_ulong), ctypes.POINTER(c_void_p)]
    atom_name = x11.XInternAtom(dpy, b'_NET_WM_NAME', 0)
    out = []
    for i in range(nchild.value):
        w = children[i]
        title = ''
        at, af = c_ulong(), c_int()
        ni, ba = c_ulong(), c_ulong()
        pr = c_void_p()
        if x11.XGetWindowProperty(dpy, w, atom_name, 0, 1024, 0, 0,
                                  ctypes.byref(at), ctypes.byref(af), ctypes.byref(ni),
                                  ctypes.byref(ba), ctypes.byref(pr)) == 0 and pr.value and ni.value:
            title = ctypes.string_at(pr.value, ni.value).decode('utf-8', errors='ignore')
            x11.XFree(pr)
        elif not title:
            name_p = c_char_p()
            if x11.XFetchName(dpy, w, ctypes.byref(name_p)) and name_p.value:
                title = name_p.value.decode('utf-8', errors='ignore')
                x11.XFree(name_p)
        if title:
            out.append((w, title))
    if children:
        x11.XFree(children)
    return out, dpy, root, x11


def move_resize_x11(win, x, y, w, h):
    res = list_top_windows()
    if not res:
        return False
    _, dpy, root, x11 = res
    # 优先走 WM 标准协议 _NET_MOVERESIZE_WINDOW，同时直接调用兜底
    atom = x11.XInternAtom(dpy, b'_NET_MOVERESIZE_WINDOW', 0)
    ev = XClientMessageEvent()
    ev.type = 33  # ClientMessage
    ev.serial = 0
    ev.send_event = 1
    ev.display = dpy
    ev.window = win
    ev.message_type = atom
    ev.format = 32
    for i in range(5):
        ev.data[i] = 0
    ev.data[0] = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11)
    ev.data[1] = x
    ev.data[2] = y
    ev.data[3] = w
    ev.data[4] = h
    x11.XSendEvent(dpy, root, 0, (1 << 20) | (1 << 19), ctypes.byref(ev))
    x11.XMoveResizeWindow(dpy, win, x, y, w, h)
    x11.XFlush(dpy)
    return True


def arrange_windows(tk_root=None):
    """找到 MuJoCo 客户窗口，贴在其右侧放置本面板；不拉大 MuJoCo 窗口以保证软渲染帧率。"""
    import re
    hud_x, hud_w = 1418, 496
    try:
        out = subprocess.check_output(['xwininfo', '-root', '-tree'], timeout=5).decode('utf-8', 'ignore')
        win_id = None
        for line in out.splitlines():
            if 'MuJoCo :' in line or '"MuJoCo"' in line:
                m = re.search(r'(0x[0-9a-fA-F]+)\s+"([^"]*)"', line)
                if m:
                    win_id = int(m.group(1), 16)
                    break
        if win_id:
            # 用 xwininfo 获取客户窗口左上角绝对坐标与宽高
            info = subprocess.check_output(['xwininfo', '-id', hex(win_id)], timeout=5).decode('utf-8', 'ignore')
            ax = re.search(r'Absolute upper-left X:\s+(\d+)', info)
            ay = re.search(r'Absolute upper-left Y:\s+(\d+)', info)
            wd = re.search(r'Width:\s+(\d+)', info)
            ht = re.search(r'Height:\s+(\d+)', info)
            if ax and wd:
                mx, my, mw, mh = int(ax.group(1)), int(ay.group(1)), int(wd.group(1)), int(ht.group(1))
                # 如果 MuJoCo 右边缘超过 1395，把它客户宽度收窄到 1240 让出右侧空间
                if mx + mw > 1395:
                    move_resize_x11(win_id, mx, my, 1230, mh)
                    import time as _t
                    _t.sleep(0.3)
                    info = subprocess.check_output(['xwininfo', '-id', hex(win_id)], timeout=5).decode('utf-8', 'ignore')
                    mx = int(re.search(r'Absolute upper-left X:\s+(\d+)', info).group(1))
                    mw = int(re.search(r'Width:\s+(\d+)', info).group(1))
                hud_x = mx + mw + 10
                hud_w = max(440, min(660, 1920 - hud_x - 6))
    except Exception:
        pass
    if tk_root is not None:
        try:
            tk_root.geometry(f'{hud_w}x1048+{hud_x}+28')
        except Exception:
            pass
    return hud_x, hud_w


# ---------------- ROS 监听节点（后台线程运行） ----------------
def _make_monitor_class():
    from auto_aim_interfaces.msg import Armors
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    class DemoMonitor(Node):
        def __init__(self):
            super().__init__('heavy_outpost_live_demo_hud')
            self.lock = threading.Lock()
            self.stats = {}
            self.dbg = {}
            self.cam_fps = 0.0
            self.img = None          # PIL.Image (RGB, 小尺寸)
            self.img_ts = 0.0
            self.last_recv_wall = time.time()
            self.trace = deque(maxlen=3600)
            self.last_plan_shots = 0
            self.triggers = []
            self.hit_events = []
            self.create_subscription(String, '/sim/statistics', self._on_stats, 10)
            self.create_subscription(String, '/debug/heavy_outpost', self._on_dbg, 20)
            self.create_subscription(String, '/sim/projectile_hit', self._on_hit, 30)
            self.create_subscription(Float64, '/sim/camera_fps', self._on_fps, 10)
            self.create_subscription(Image, '/image_raw', self._on_img, qos_profile_sensor_data)
            self.raw_odom_pts = []
            self.tf_buf = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
            self.create_subscription(Armors, '/detector/armors', self._on_armors, qos_profile_sensor_data)

        def _on_stats(self, msg):
            try:
                d = json.loads(msg.data)
                with self.lock:
                    self.stats = d
            except Exception:
                pass

        def _on_dbg(self, msg):
            try:
                d = json.loads(msg.data)
                with self.lock:
                    self.dbg = d
                    self.last_recv_wall = time.time()
                    self.trace.append(d)
                    ps = int(d.get('shots', 0))
                    if ps > self.last_plan_shots:
                        for _ in range(ps - self.last_plan_shots):
                            self.triggers.append(dict(d))
                        self.last_plan_shots = ps
                        if len(self.triggers) > 500:
                            self.triggers = self.triggers[-500:]
            except Exception:
                pass

        def _on_hit(self, msg):
            try:
                ev = json.loads(msg.data)
                with self.lock:
                    self.hit_events.append(ev)
                    if len(self.hit_events) > 500:
                        self.hit_events = self.hit_events[-500:]
            except Exception:
                pass

        def _on_armors(self, msg):
            import numpy as np
            self.armors_cb_n = getattr(self, 'armors_cb_n', 0) + 1
            self.armors_nonempty_n = getattr(self, 'armors_nonempty_n', 0) + (1 if len(msg.armors) > 0 else 0)
            try:
                if len(msg.armors) == 0:
                    return
                from rclpy.time import Time
                t_msg = Time.from_msg(msg.header.stamp)
                tf = self.tf_buf.lookup_transform('odom', msg.header.frame_id, t_msg)
                tr = tf.transform.translation
                q = tf.transform.rotation
                u = np.array([q.x, q.y, q.z], dtype=float)
                s_ = float(q.w)
                out_pts = []
                stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                for a in msg.armors:
                    v = np.array([a.pose.position.x, a.pose.position.y, a.pose.position.z], dtype=float)
                    tv = 2.0 * np.cross(u, v)
                    vr = v + s_ * tv + np.cross(u, tv)
                    out_pts.append((stamp_s, float(vr[0] + tr.x), float(vr[1] + tr.y), float(vr[2] + tr.z)))
                with open('/tmp/heavy_outpost_live_demo/armor_cb_debug.log', 'w') as f:
                    f.write(f'cb={self.armors_cb_n} nonempty={self.armors_nonempty_n} last_pts={len(out_pts)}\n')
                if out_pts:
                    with self.lock:
                        self.raw_odom_pts.extend(out_pts)
                        if len(self.raw_odom_pts) > 600:
                            self.raw_odom_pts = self.raw_odom_pts[-600:]
            except Exception as e:
                try:
                    with open('/tmp/heavy_outpost_live_demo/armor_cb_debug.log', 'a') as f:
                        f.write(f' ERR={type(e).__name__}: {e}\n')
                except Exception:
                    pass

        def _on_fps(self, msg):
            with self.lock:
                self.cam_fps = float(msg.data)

        def _on_img(self, msg):
            now = time.time()
            with self.lock:
                if now - self.img_ts < 0.12:  # 面板图像限制在 ~8Hz 刷新，省 CPU
                    return
                self.img_ts = now
            try:
                if msg.encoding in ('rgb8', 'bgr8'):
                    im = PILImage.frombytes('RGB', (msg.width, msg.height), bytes(msg.data))
                    if msg.encoding == 'bgr8':
                        # 交换 R/B
                        r, g, b = im.split()
                        im = PILImage.merge('RGB', (b, g, r))
                    im = im.resize((336, 269), PILImage.BILINEAR)
                    # 仅提亮面板预览，方便肉眼看清板体数字，不影响检测输入
                    lut = [min(255, int(i * 2.8)) for i in range(256)] * 3
                    im = im.point(lut)
                    with self.lock:
                        self.img = im
            except Exception:
                pass


    return DemoMonitor

def wrap_deg(d):
    return (d + math.pi) % (2 * math.pi) - math.pi


# ---------------- 主面板 ----------------
class DemoHUD:
    def __init__(self, root, monitor, init_mode='fixed', servo_speed=0.5):
        self.root = root
        self.mon = monitor
        self.servo_speed = servo_speed
        self.current_mode = init_mode
        self.mode_busy = False

        # 本段统计基线
        self.base_shots = None
        self.base_hits = None
        self.base_plates = None
        self.base_windows = None
        self.seg_start_wall = time.time()
        self.reset_deadline = time.time() + 1.0  # 开局给 1s 让首条统计到达

        # 窗口内角度运动累计（每帧 20Hz 增量累加）
        self.win_yaw_move_deg = 0.0
        self.win_pitch_move_deg = 0.0
        self.prev_dbg_yaw = None
        self.prev_dbg_pitch = None

        self.imgtk = None
        self.peak_heat = 0.0
        self.last_status_dump = 0.0

        families = set(tkfont.families(root))
        self.font = next((f for f in ('Noto Sans CJK SC', 'Noto Sans CJK TC', 'WenQuanYi Micro Hei')
                          if f in families), 'TkDefaultFont')

        root.title('重装前哨站自瞄 · 实时效果面板')
        root.geometry('495x1048+1418+28')
        root.configure(bg='#0f172a')
        root.protocol('WM_DELETE_WINDOW', self.on_close)

        C_BG = '#0f172a'
        C_CARD = '#1e293b'
        C_TXT = '#f8fafc'
        C_SUB = '#cbd5e1'
        C_MUTED = '#94a3b8'

        # 1. 标题栏
        head = tk.Frame(root, bg=C_CARD, padx=10, pady=6)
        head.pack(fill='x')
        tk.Label(head, text='重装前哨站 · 42mm 吊射自瞄', font=(self.font, 16, 'bold'),
                 bg=C_CARD, fg=C_TXT).pack(anchor='w')
        tk.Label(head, text='42.5mm / 44.5g / 初速16.5m/s | 距离4.0m | 0.8π rad/s',
                 font=(self.font, 10), bg=C_CARD, fg=C_SUB).pack(anchor='w')

        # 2. 命中率大卡
        hero = tk.Frame(root, bg=C_CARD, padx=12, pady=8)
        hero.pack(fill='x', pady=(6, 4), padx=8)
        top_row = tk.Frame(hero, bg=C_CARD)
        top_row.pack(fill='x')
        left = tk.Frame(top_row, bg=C_CARD)
        left.pack(side='left')
        tk.Label(left, text='本段命中率（物理官方统计）', font=(self.font, 10),
                 bg=C_CARD, fg=C_SUB).pack(anchor='w')
        self.lbl_rate = tk.Label(left, text='-- %', font=(self.font, 34, 'bold'),
                                 bg=C_CARD, fg='#4ade80')
        self.lbl_rate.pack(anchor='w')
        right = tk.Frame(top_row, bg=C_CARD)
        right.pack(side='right', anchor='s')
        self.lbl_cnt = tk.Label(right, text='命中 0 / 发射 0 发', font=(self.font, 14, 'bold'),
                                bg=C_CARD, fg=C_TXT)
        self.lbl_cnt.pack(anchor='e')
        self.lbl_time = tk.Label(right, text='统计 0.0 s', font=(self.font, 10),
                                 bg=C_CARD, fg=C_MUTED)
        self.lbl_time.pack(anchor='e')
        self.lbl_plates = tk.Label(hero, text='低板 0   |   中板 0   |   高板 0',
                                   font=(self.font, 11), bg=C_CARD, fg='#7dd3fc')
        self.lbl_plates.pack(anchor='w', pady=(2, 0))

        # 3. 窗口状态指示灯
        self.lbl_win = tk.Label(root, text='初始化中...', font=(self.font, 13, 'bold'),
                                bg='#334155', fg='white', pady=7)
        self.lbl_win.pack(fill='x', padx=8, pady=4)

        # 4. 模式切换按钮
        btn_frame = tk.Frame(root, bg=C_BG)
        btn_frame.pack(fill='x', padx=8, pady=4)
        self.btn_fixed = tk.Button(
            btn_frame, text='A 纯站桩 fixed\n原始方案：云台不动', font=(self.font, 11, 'bold'),
            command=lambda: self.switch_mode('fixed'), relief='flat', cursor='hand2')
        self.btn_fixed.pack(side='left', expand=True, fill='both', padx=(0, 4))
        self.btn_step = tk.Button(
            btn_frame, text='B 俯仰三档 pitch_step\nyaw不动，空档切高度档', font=(self.font, 11, 'bold'),
            command=lambda: self.switch_mode('pitch_step'), relief='flat', cursor='hand2')
        self.btn_step.pack(side='left', expand=True, fill='both', padx=(4, 0))

        self.lbl_mode_desc = tk.Label(root, text='', font=(self.font, 10), justify='left',
                                      wraplength=460, bg='#172554', fg='#dbeafe', padx=8, pady=6)
        self.lbl_mode_desc.pack(fill='x', padx=8, pady=(2, 4))
        self.lbl_mode_desc.bind('<Configure>', lambda e: self.lbl_mode_desc.config(wraplength=max(300, e.width - 18)))

        # 5. 参数网格
        grid = tk.Frame(root, bg=C_CARD, padx=10, pady=6)
        grid.pack(fill='x', padx=8, pady=2)
        self.rows = {}
        row_defs = [
            ('yaw', '方位角 指令 / 实际'),
            ('pitch', '俯仰角 指令 / 实际'),
            ('win_move', '窗口内累计转动 yaw/pitch'),
            ('win_ms', '窗口时长 最近 / 平均'),
            ('win_rate', '窗口频率（扇/分钟）'),
            ('eta', '距下一窗口 / 飞行时间tof'),
            ('spin', '实测前哨转速 / 真值'),
            ('center', '跟踪圆心 (x, y)'),
            ('track', '跟踪/方向锁定/相机帧率'),
        ]
        for i, (k, label) in enumerate(row_defs):
            tk.Label(grid, text=label, font=(self.font, 10), bg=C_CARD, fg=C_SUB,
                     anchor='w').grid(row=i, column=0, sticky='w', pady=1.5)
            v = tk.Label(grid, text='--', font=(self.font, 10, 'bold'), bg=C_CARD, fg=C_TXT,
                         anchor='e')
            v.grid(row=i, column=1, sticky='e', pady=1.5)
            self.rows[k] = v
        grid.columnconfigure(1, weight=1)

        # 6. 热量条
        hf = tk.Frame(root, bg=C_BG, padx=8, pady=2)
        hf.pack(fill='x')
        self.lbl_heat = tk.Label(hf, text='42mm 热量（每发+100 / 冷却100/s / 上限300）',
                                 font=(self.font, 10), bg=C_BG, fg=C_SUB, anchor='w')
        self.lbl_heat.pack(fill='x')
        self.heat_cv = tk.Canvas(hf, width=468, height=16, bg='#1e293b', highlightthickness=0)
        self.heat_cv.pack(fill='x')
        self.heat_cv.create_line(468 * 290 / 300, 0, 468 * 290 / 300, 16, fill='#facc15', width=2)

        # 7. 相机画面 + 重排窗口按钮
        bottom_bar = tk.Frame(root, bg=C_BG)
        bottom_bar.pack(fill='x', padx=8, pady=(2, 0))
        tk.Label(bottom_bar, text='相机实时画面（看三块板依次转入准星）', font=(self.font, 9),
                 bg=C_BG, fg=C_MUTED).pack(side='left')
        tk.Button(bottom_bar, text='重排左右窗口', font=(self.font, 9), relief='flat',
                  bg='#334155', fg='white', command=self.rearrange).pack(side='right')
        self.lbl_img = tk.Label(root, bg='#020617')
        self.lbl_img.pack(pady=2)

        # 定时器：MuJoCo 窗口刚起来时自动摆一次位置
        self.root.after(800, self.rearrange)
        self.root.after(3500, self.rearrange)
        self.root.after(12000, self.rearrange)
        self.refresh()

    def rearrange(self):
        try:
            arrange_windows(self.root)
        except Exception:
            pass

    def reset_baseline_after(self, delay_s):
        self.reset_deadline = time.time() + delay_s
        self.win_yaw_move_deg = 0.0
        self.win_pitch_move_deg = 0.0
        self.prev_dbg_yaw = None
        self.prev_dbg_pitch = None
        self.peak_heat = 0.0

    def switch_mode(self, mode):
        if self.mode_busy or mode == self.current_mode:
            return
        self.mode_busy = True
        self.lbl_win.config(text=f'正在切换到 {mode} ...', bg='#7c3aed')
        threading.Thread(target=self._do_switch, args=(mode,), daemon=True).start()

    def _do_switch(self, mode):
        env = os.environ.copy()
        try:
            subprocess.run(
                ['ros2', 'param', 'set', '/gimbal_controller',
                 'outpost_heavy.stance_mode', mode],
                env=env, timeout=8.0, capture_output=True)
        except Exception:
            pass
        self.current_mode = mode
        self.mode_busy = False
        # 给新姿态收敛 + 旧弹落地留 1.5 秒再开始计命中率
        self.reset_baseline_after(1.5)

    def on_close(self):
        try:
            self.root.destroy()
        except Exception:
            pass

    def refresh(self):
        try:
            self._refresh_impl()
        except Exception:
            pass
        self.root.after(120, self.refresh)

    def _refresh_impl(self):
        now = time.time()
        with self.mon.lock:
            st = dict(self.mon.stats)
            d = dict(self.mon.dbg)
            cam_fps = self.mon.cam_fps
            im = self.mon.img
            last_recv = self.mon.last_recv_wall

        # 模式按钮高亮
        mode = d.get('mode', self.current_mode)
        active_bg, active_fg = '#2563eb', 'white'
        idle_bg, idle_fg = '#e2e8f0', '#0f172a'
        self.btn_fixed.config(bg=active_bg if mode == 'fixed' else idle_bg,
                              fg=active_fg if mode == 'fixed' else idle_fg)
        self.btn_step.config(bg=active_bg if mode == 'pitch_step' else idle_bg,
                             fg=active_fg if mode == 'pitch_step' else idle_fg)

        if mode == 'pitch_step':
            desc = ('【B 俯仰三档 pitch_step】yaw 全程不动；只在两块板经过的约 0.7s 空档里，'
                    '把俯仰步进约 1.5° 到下一块板高度，低/中/高三块板轮流打，窗口数是 fixed 的 3 倍。')
            self.lbl_mode_desc.config(text=desc, bg='#172554', fg='#dbeafe')
        else:
            desc = ('【A 纯站桩 fixed】预瞄角收敛 1 秒后彻底锁死在中位板高，全程云台不再主动转，'
                    '只等对应那块板转到准星前约 0.2s 才点射。可盯着左侧画面看：云台纹丝不动。')
            self.lbl_mode_desc.config(text=desc, bg='#1e293b', fg='#e2e8f0')

        # 窗口内转动累计
        if now >= self.reset_deadline and d:
            ya, pa = d.get('yaw_act', 0.0), d.get('pitch_act', 0.0)
            if self.prev_dbg_yaw is not None and d.get('win', 0) == 1:
                self.win_yaw_move_deg += abs(wrap_deg(ya - self.prev_dbg_yaw)) * 180.0 / math.pi
                self.win_pitch_move_deg += abs(pa - self.prev_dbg_pitch) * 180.0 / math.pi
            self.prev_dbg_yaw, self.prev_dbg_pitch = ya, pa

        # 基线重置
        if now >= self.reset_deadline and st and self.base_shots is None:
            self.base_shots = st.get('shots', 0)
            self.base_hits = st.get('hits', 0)
            self.base_plates = list(st.get('outpost_plate_hits', [0, 0, 0]))
            self.base_windows = d.get('windows', 0)
            self.seg_start_wall = now

        # 命中率显示
        if self.base_shots is not None and st:
            s = max(0, st.get('shots', 0) - self.base_shots)
            h = max(0, st.get('hits', 0) - self.base_hits)
            ph = [max(0, st.get('outpost_plate_hits', [0, 0, 0])[i] - self.base_plates[i])
                  for i in range(min(3, len(self.base_plates)))]
            if s > 0:
                rate = h * 100.0 / s
                col = '#4ade80' if rate >= 80 else ('#facc15' if rate >= 60 else '#f87171')
                self.lbl_rate.config(text=f'{rate:.1f}%', fg=col)
            else:
                self.lbl_rate.config(text='-- %', fg='#94a3b8')
            self.lbl_cnt.config(text=f'命中 {h} / 发射 {s} 发')
            self.lbl_time.config(text=f'已统计 {now - self.seg_start_wall:.1f} s')
            if len(ph) == 3:
                self.lbl_plates.config(text=f'低板 {ph[0]}   |   中板 {ph[1]}   |   高板 {ph[2]}')
            wins_now = max(0, d.get('windows', 0) - (self.base_windows or 0))
            mins = max((now - self.seg_start_wall) / 60.0, 1e-3)
            win_per_min = wins_now / mins if (now - self.seg_start_wall) > 3.0 else 0.0
        else:
            win_per_min = 0.0

        # 状态灯
        if self.mode_busy or now < self.reset_deadline or time.time() - last_recv > 1.5:
            self.lbl_win.config(text='预瞄准备 / 切换收敛中（暂停计命中率）', bg='#475569')
        else:
            tracking = d.get('tracking', 0) == 1
            valid = d.get('stance_valid', 0) == 1
            win = d.get('win', 0) == 1
            fire = d.get('fire', 0) == 1
            settled = d.get('settled', 0) == 1
            if not tracking or not valid:
                self.lbl_win.config(text='跟踪未锁定 / 正在自动判向...', bg='#dc2626')
            elif win and fire:
                self.lbl_win.config(text='● 开火窗口开启 — 正在击发！', bg='#16a34a')
            elif win:
                self.lbl_win.config(text='● 开火窗口开启（点射间隔/热量节流中）', bg='#15803d')
            elif settled:
                self.lbl_win.config(text='● 预瞄已停稳 — 等待装甲板转入窗口', bg='#1d4ed8')
            else:
                self.lbl_win.config(text='● 重云台慢速转向预瞄位中...', bg='#d97706')

        # 数据网格
        if d:
            rad2deg = 180.0 / math.pi
            yst, yac = d.get('yaw_st', 0) * rad2deg, d.get('yaw_act', 0) * rad2deg
            pst, pac = d.get('pitch_st', 0) * rad2deg, d.get('pitch_act', 0) * rad2deg
            self.rows['yaw'].config(text=f'{yst:.2f}° / {yac:.2f}°')
            self.rows['pitch'].config(text=f'{pst:.2f}° / {pac:.2f}°')
            self.rows['win_move'].config(
                text=f'{self.win_yaw_move_deg:.2f}° / {self.win_pitch_move_deg:.2f}°')
            self.rows['win_ms'].config(
                text=f"{d.get('win_last_ms', 0):.0f} ms / {d.get('win_avg_ms', 0):.0f} ms")
            self.rows['win_rate'].config(text=f'{win_per_min:.1f} 扇/分钟' if win_per_min > 0 else '--')
            eta = d.get('eta_s', 0.0)
            eta_txt = '当前窗口内' if d.get('win', 0) == 1 else (f'{eta:.2f} s' if 0 <= eta < 5 else '--')
            self.rows['eta'].config(text=f"{eta_txt} / {d.get('fly_time_ms', 0):.0f} ms")
            vy = d.get('v_yaw', 0.0)
            self.rows['spin'].config(text=f'{vy:+.3f} / ±2.513 rad/s')
            self.rows['center'].config(text=f"({d.get('cx', 0):.2f}, {d.get('cy', 0):.2f}) m")
            self.rows['track'].config(
                text=f"方向锁定 {d.get('tracking', 0)} | {cam_fps:.1f} FPS")

        # 热量条
        heat = max(0.0, min(300.0, d.get('heat', 0.0))) if d else 0.0
        self.heat_cv.delete('bar')
        self.heat_cv.delete('safe_line')
        col = '#22c55e' if heat < 200 else ('#f59e0b' if heat < 265 else '#ef4444')
        cw = max(self.heat_cv.winfo_width(), 300)
        w = cw * heat / 300.0
        self.heat_cv.create_rectangle(0, 0, w, 16, fill=col, width=0, tags='bar')
        self.heat_cv.create_line(cw * 290 / 300, 0, cw * 290 / 300, 16, fill='#facc15', width=2, tags='safe_line')
        self.peak_heat = max(self.peak_heat, heat)
        self.lbl_heat.config(
            text=f'42mm 热量 当前 {heat:.0f} / 峰值 {self.peak_heat:.0f}（上限300锁枪）')

        # 每 0.5s 原子写一份快照到 /tmp，方便跨沙箱诊断读取
        if now - self.last_status_dump >= 0.5:
            self.last_status_dump = now
            snap = {
                'wall_time': now,
                'stats': st,
                'dbg': d,
                'cam_fps': cam_fps,
                'mode_busy': self.mode_busy,
                'win_yaw_move_deg': self.win_yaw_move_deg,
                'win_pitch_move_deg': self.win_pitch_move_deg,
                'peak_heat': self.peak_heat,
            }
            if self.base_shots is not None and st:
                snap['seg_shots'] = max(0, st.get('shots', 0) - self.base_shots)
                snap['seg_hits'] = max(0, st.get('hits', 0) - self.base_hits)
            try:
                os.makedirs('/tmp/heavy_outpost_live_demo', exist_ok=True)
                tmp_p = '/tmp/heavy_outpost_live_demo/status.json.tmp'
                with open(tmp_p, 'w') as f:
                    json.dump(snap, f)
                os.replace(tmp_p, '/tmp/heavy_outpost_live_demo/status.json')
                with self.mon.lock:
                    rows = list(self.mon.trace)
                keys = ['t', 'mode', 'win', 'fire', 'shots', 'windows', 'w_err_mm', 'z_err_mm',
                        'fly_time_ms', 'yaw_st', 'yaw_act', 'pitch_st', 'pitch_act', 'eta_s',
                        'cx', 'cy', 'za', 'dz1', 'dz2', 'v_yaw', 'model_yaw', 'stamp_age_ms', 'best_idx']
                csv_path = '/tmp/heavy_outpost_live_demo/dbg_trace.csv'
                with open(csv_path + '.tmp', 'w') as f:
                    f.write(','.join(keys) + '\n')
                    for r in rows:
                        f.write(','.join(str(r.get(k, '')) for k in keys) + '\n')
                os.replace(csv_path + '.tmp', csv_path)
                with self.mon.lock:
                    raw_copy = list(self.mon.raw_odom_pts)
                with open('/tmp/heavy_outpost_live_demo/raw_odom_pts.json', 'w') as f:
                    json.dump(raw_copy, f)
                with self.mon.lock:
                    trig_copy = list(self.mon.triggers)
                    hit_copy = list(self.mon.hit_events)
                sp = '/tmp/heavy_outpost_live_demo/shot_analysis.json'
                with open(sp + '.tmp', 'w') as f:
                    json.dump({'triggers': trig_copy, 'hits': hit_copy}, f)
                os.replace(sp + '.tmp', sp)
            except Exception:
                pass

        # 相机图像
        if im is not None:
            self.imgtk = ImageTk.PhotoImage(im)
            self.lbl_img.config(image=self.imgtk)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', default='fixed')
    ap.add_argument('--servo-speed', type=float, default=0.5)
    ap.add_argument('--domain-id', default='42')
    ap.add_argument('--arrange-only', action='store_true')
    args = ap.parse_args()

    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    arrange_windows()
    if args.arrange_only:
        return

    _load_ros()
    rclpy.init()
    DemoMonitorCls = _make_monitor_class()
    mon = DemoMonitorCls()
    stop = threading.Event()

    def spin_loop():
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(mon, timeout_sec=0.05)

    th = threading.Thread(target=spin_loop, daemon=True)
    th.start()

    root = tk.Tk()
    DemoHUD(root, mon, init_mode=args.mode, servo_speed=args.servo_speed)
    try:
        root.mainloop()
    finally:
        stop.set()
        th.join(timeout=2.0)
        mon.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
