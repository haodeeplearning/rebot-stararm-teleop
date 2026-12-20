#!/usr/bin/env python3
"""用 XTEST 往 :0 发键盘事件（解锁 GNOME 屏保）。"""
import ctypes
import sys
import time

x11 = ctypes.CDLL("libX11.so.6")
xtst = ctypes.CDLL("libXtst.so.6")

x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
x11.XStringToKeysym.restype = ctypes.c_ulong
x11.XStringToKeysym.argtypes = [ctypes.c_char_p]
x11.XKeysymToKeycode.restype = ctypes.c_ubyte
x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XFlush.argtypes = [ctypes.c_void_p]
xtst.XTestFakeKeyEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]

dpy = x11.XOpenDisplay(b":0")
if not dpy:
    print("无法连接 :0")
    sys.exit(1)


def tap(name: str) -> None:
    code = x11.XKeysymToKeycode(dpy, x11.XStringToKeysym(name.encode()))
    xtst.XTestFakeKeyEvent(dpy, code, 1, 0)
    xtst.XTestFakeKeyEvent(dpy, code, 0, 0)
    x11.XFlush(dpy)
    time.sleep(0.05)


# 先按一下空格，让屏保露出密码框
tap("space")
time.sleep(1.0)
for ch in sys.argv[1] if len(sys.argv) > 1 else "nvidia":
    tap(ch)
time.sleep(0.3)
tap("Return")
time.sleep(1.5)
print("已发送按键")
