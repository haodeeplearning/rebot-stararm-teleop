@echo off
rem reBot 遥操作 + Star Arm 主臂：统一界面（上：主臂 / 下：从臂）
cd /d "%~dp0"
"%~dp0..\..\env\python310\pythonw.exe" "%~dp0unified.py" %*
