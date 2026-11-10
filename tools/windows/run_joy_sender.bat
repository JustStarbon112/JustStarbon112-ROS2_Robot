@echo off
rem Stream the Windows game controller to WSL2 over UDP (no install needed).
rem Canonical script lives in the WSL project; Windows Python runs it via UNC.
setlocal
set SCRIPT=\\wsl.localhost\Ubuntu-22.04\home\minhquan\DoAn_XeTuHanh_ROS2\tools\windows\joy_win_sender.py

where py >nul 2>nul
if %errorlevel%==0 (set "PY=py") else (set "PY=python")

echo Gui tay cam Windows -> WSL2 (UDP 127.0.0.1:9978)
echo Node joy_udp_bridge phai dang chay trong WSL2. Nhan Ctrl+C de dung.
echo.
%PY% "%SCRIPT%" %*
echo.
pause
