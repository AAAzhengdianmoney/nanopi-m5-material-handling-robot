@echo off
chcp 65001 >nul
cd /d "%~dp0"
py -3.12 -c "import torch" >nul 2>nul
if errorlevel 1 (
    echo [错误] Python 3.12 环境未安装 PyTorch。
    pause
    exit /b 1
)
py -3.12 train_gui.py
if errorlevel 1 pause
