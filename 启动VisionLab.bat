@echo off
chcp 65001 >nul
cd /d "%~dp0"
py -3.12 -m vision_lab
if errorlevel 1 pause
