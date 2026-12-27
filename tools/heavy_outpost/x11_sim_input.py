#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通过 X11 / XTest 给 MuJoCo 窗口发送真实键盘鼠标事件（调整视角、隐藏菜单面板）。

所有 ctypes 函数均显式声明 argtypes/restype，避免 64 位指针截断段错误。
用法示例：
  python3 x11_sim_input.py hide-ui          # Shift+Tab 隐藏右侧菜单
  python3 x11_sim_input.py key F            # 发送按键 F（切换第一人称/自由视角）
  python3 x11_sim_input.py scroll 80        # 在 3D 画面上滚轮向上 80 格（拉近）
  python3 x11_sim_input.py drag right 40 -20  # 右键拖拽平移视野
"""
import argparse
import ctypes
import time
from ctypes import c_char_p, c_int, c_long, c_uint, c_ulong, c_void_p, POINTER, byref


class X11Input:
    def __init__(self, display=':1'):
        self.x11 = ctypes.CDLL('libX11.so.6')
        self.xtst = ctypes.CDLL('libXtst.so.6')
        x = self.x11
        x.XOpenDisplay.argtypes = [c_char_p]
        x.XOpenDisplay.restype = c_void_p
        x.XDefaultRootWindow.argtypes = [c_void_p]
        x.XDefaultRootWindow.restype = c_ulong
        x.XQueryTree.argtypes = [c_void_p, c_ulong, POINTER(c_ulong), POINTER(c_ulong),
                                 POINTER(POINTER(c_ulong)), POINTER(c_uint)]
        x.XFetchName.argtypes = [c_void_p, c_ulong, POINTER(c_char_p)]
        x.XFree.argtypes = [c_void_p]
        x.XInternAtom.argtypes = [c_void_p, c_char_p, c_int]
        x.XInternAtom.restype = c_ulong
        x.XGetWindowProperty.argtypes = [c_void_p, c_ulong, c_ulong, c_long, c_long, c_int, c_ulong,
                                         POINTER(c_ulong), POINTER(c_int), POINTER(c_ulong),
                                         POINTER(c_ulong), POINTER(c_void_p)]
        x.XGetWindowProperty.restype = c_int
        x.XFlush.argtypes = [c_void_p]
        x.XRaiseWindow.argtypes = [c_void_p, c_ulong]
        x.XSetInputFocus.argtypes = [c_void_p, c_ulong, c_int, c_ulong]
        x.XStringToKeysym.argtypes = [c_char_p]
        x.XStringToKeysym.restype = c_ulong
        x.XKeysymToKeycode.argtypes = [c_void_p, c_ulong]
        x.XKeysymToKeycode.restype = c_uint
        x.XGetGeometry.argtypes = [c_void_p, c_ulong, POINTER(c_ulong), POINTER(c_int), POINTER(c_int),
                                   POINTER(c_uint), POINTER(c_uint), POINTER(c_uint), POINTER(c_uint)]
        x.XTranslateCoordinates.argtypes = [c_void_p, c_ulong, c_ulong, c_int, c_int,
                                            POINTER(c_int), POINTER(c_int), POINTER(c_ulong)]

        t = self.xtst
        t.XTestFakeKeyEvent.argtypes = [c_void_p, c_uint, c_int, c_ulong]
        t.XTestFakeButtonEvent.argtypes = [c_void_p, c_uint, c_int, c_ulong]
        t.XTestFakeMotionEvent.argtypes = [c_void_p, c_int, c_int, c_int, c_ulong]

        self.dpy = x.XOpenDisplay(display.encode())
        if not self.dpy:
            raise RuntimeError(f'打不开 X 显示 {display}')
        self.root = x.XDefaultRootWindow(self.dpy)
        self._net_wm_name = x.XInternAtom(self.dpy, b'_NET_WM_NAME', 0)

    def get_title(self, win):
        actual_type = c_ulong()
        actual_fmt = c_int()
        nitems = c_ulong()
        bytes_after = c_ulong()
        prop = c_void_p()
        r = self.x11.XGetWindowProperty(
            self.dpy, win, self._net_wm_name, 0, 1024, 0, 0,
            byref(actual_type), byref(actual_fmt), byref(nitems), byref(bytes_after), byref(prop))
        if r == 0 and prop.value and nitems.value > 0:
            try:
                raw = ctypes.string_at(prop.value, nitems.value)
            finally:
                self.x11.XFree(prop)
            return raw.decode('utf-8', 'ignore')
        if prop:
            self.x11.XFree(prop)
        cp = c_char_p()
        if self.x11.XFetchName(self.dpy, win, byref(cp)) and cp.value:
            t = cp.value.decode('utf-8', 'ignore')
            self.x11.XFree(cp)
            return t
        return ''

    def find_window(self, prefix='MuJoCo'):
        import subprocess, re
        out = subprocess.check_output(['xwininfo', '-root', '-tree'], timeout=5).decode('utf-8', 'ignore')
        for line in out.splitlines():
            if f'"{prefix}' in line or ('MuJoCo' in line and prefix == 'MuJoCo'):
                m = re.search(r'(0x[0-9a-fA-F]+)\s+"([^"]*)"', line)
                if m:
                    return int(m.group(1), 16)
        return None

    def focus(self, win):
        self.x11.XRaiseWindow(self.dpy, win)
        self.x11.XSetInputFocus(self.dpy, win, 2, 0)  # RevertToParent = 2
        self.x11.XFlush(self.dpy)
        time.sleep(0.15)

    def window_pos(self, win):
        wx, wy = c_int(), c_int()
        child = c_ulong()
        self.x11.XTranslateCoordinates(self.dpy, win, self.root, 0, 0,
                                       byref(wx), byref(wy), byref(child))
        w, h, bw, dep = c_uint(), c_uint(), c_uint(), c_uint()
        rr = c_ulong()
        rx, ry = c_int(), c_int()
        self.x11.XGetGeometry(self.dpy, win, byref(rr), byref(rx), byref(ry),
                              byref(w), byref(h), byref(bw), byref(dep))
        return wx.value, wy.value, int(w.value), int(h.value)

    def move_abs(self, x, y):
        self.xtst.XTestFakeMotionEvent(self.dpy, -1, int(x), int(y), 0)
        self.x11.XFlush(self.dpy)

    def key(self, name, shift=False):
        ks = self.x11.XStringToKeysym(name.encode())
        kc = self.x11.XKeysymToKeycode(self.dpy, ks)
        sh_kc = self.x11.XKeysymToKeycode(self.dpy, self.x11.XStringToKeysym(b'Shift_L'))
        if shift:
            self.xtst.XTestFakeKeyEvent(self.dpy, sh_kc, 1, 0)
            time.sleep(0.03)
        self.xtst.XTestFakeKeyEvent(self.dpy, kc, 1, 0)
        time.sleep(0.04)
        self.xtst.XTestFakeKeyEvent(self.dpy, kc, 0, 0)
        time.sleep(0.03)
        if shift:
            self.xtst.XTestFakeKeyEvent(self.dpy, sh_kc, 0, 0)
        self.x11.XFlush(self.dpy)
        time.sleep(0.1)

    def button(self, b, press):
        self.xtst.XTestFakeButtonEvent(self.dpy, b, 1 if press else 0, 0)
        self.x11.XFlush(self.dpy)

    def center_3d(self, win):
        wx, wy, w, h = self.window_pos(win)
        # 鼠标放在画面偏左中位置，确保落在 3D 渲染区 mouserect==3（避开左右菜单）
        cx, cy = wx + int(w * 0.40), wy + int(h * 0.55)
        self.move_abs(cx, cy)
        time.sleep(0.1)
        return cx, cy

    def scroll(self, n_up, win=None):
        if win is not None:
            self.focus(win)
            self.center_3d(win)
        b = 4 if n_up >= 0 else 5
        for _ in range(abs(int(n_up))):
            self.button(b, True)
            time.sleep(0.012)
            self.button(b, False)
            time.sleep(0.012)
        time.sleep(0.15)

    def drag(self, button_num, dx, dy, win=None, steps=12):
        if win is not None:
            self.focus(win)
        cx, cy = self.center_3d(win) if win is not None else (0, 0)
        self.button(button_num, True)
        time.sleep(0.06)
        for i in range(1, steps + 1):
            self.move_abs(cx + dx * i / steps, cy + dy * i / steps)
            time.sleep(0.025)
        time.sleep(0.05)
        self.button(button_num, False)
        time.sleep(0.15)


    def click_at(self, button_num, x, y, times=1, interval=0.06):
        self.move_abs(x, y)
        time.sleep(0.08)
        for _ in range(times):
            self.button(button_num, True)
            time.sleep(0.03)
            self.button(button_num, False)
            time.sleep(interval)

    def drag_at(self, button_num, x0, y0, dx, dy, steps=12):
        self.move_abs(x0, y0)
        time.sleep(0.08)
        self.button(button_num, True)
        time.sleep(0.05)
        for i in range(1, steps + 1):
            self.move_abs(x0 + dx * i / steps, y0 + dy * i / steps)
            time.sleep(0.02)
        time.sleep(0.04)
        self.button(button_num, False)
        time.sleep(0.12)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['hide-ui', 'key', 'scroll', 'drag', 'pos'])
    ap.add_argument('args', nargs='*')
    a = ap.parse_args()
    ui = X11Input()
    win = ui.find_window('MuJoCo')
    if not win:
        print('未找到 MuJoCo 窗口')
        return
    ui.focus(win)
    if a.cmd == 'pos':
        print('MuJoCo 窗口几何 (x,y,w,h):', ui.window_pos(win))
    elif a.cmd == 'hide-ui':
        ui.key('Tab', shift=True)
        print('已发送 Shift+Tab')
    elif a.cmd == 'key':
        ui.key(a.args[0])
        print('已发送按键', a.args[0])
    elif a.cmd == 'scroll':
        ui.scroll(int(a.args[0]), win)
        print('已发送滚轮', a.args[0])
    elif a.cmd == 'drag':
        # 左键 button=1 旋转视角；右键 button=3 平移视角
        btn = 1 if a.args[0] == 'left' else 3
        dx, dy = float(a.args[1]), float(a.args[2])
        ui.drag(btn, dx, dy, win)
        print(f'已拖拽 button={btn} dx={dx} dy={dy}')


if __name__ == '__main__':
    main()
