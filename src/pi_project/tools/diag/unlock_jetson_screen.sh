#!/bin/bash
# 关掉熄屏/锁屏并抓一张图
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"
PID=$(pgrep -u nvidia -f 'gnome-shell' | head -1)
if [ -n "$PID" ]; then
  ADDR=$(tr '\0' '\n' < "/proc/$PID/environ" | grep '^DBUS_SESSION_BUS_ADDRESS=' | cut -d= -f2-)
  export DBUS_SESSION_BUS_ADDRESS="$ADDR"
  dbus-send --session --dest=org.gnome.ScreenSaver /org/gnome/ScreenSaver org.gnome.ScreenSaver.SetActive boolean:false 2>&1
fi
gsettings set org.gnome.desktop.session idle-delay 0
gsettings set org.gnome.desktop.screensaver lock-enabled false
sleep 2
ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y /tmp/up2.png
ls -l /tmp/up2.png
