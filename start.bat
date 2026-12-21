@echo off
cd /d "%~dp0"
title SWAMP Fleet Station
if not defined PORT set PORT=8080
if not exist node_modules\serialport (
  echo Run npm ci first. See README.md for dependencies.
  pause
  exit /b 1
)
echo Connect each ESP-NOW hub over USB and choose its port in the dashboard.
start "" http://127.0.0.1:%PORT%
node server.js
pause
