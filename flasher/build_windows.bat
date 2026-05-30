@echo off
chcp 65001 >nul
title GT7 ESP32 Flasher - Build Script

echo.
echo ╔══════════════════════════════════════════════╗
echo ║   GT7 P1000 Bridge  刷入工具构建脚本         ║
echo ╚══════════════════════════════════════════════╝
echo.

REM 检查 Python
python --version >nul 2>&1
if errorlevel 1 (
    echo [错误] 未找到 Python，请先安装 Python 3.8+
    echo 下载地址: https://www.python.org/downloads/
    pause
    exit /b 1
)

REM 安装依赖
echo [1/3] 安装依赖...
pip install pyinstaller esptool --quiet

REM 检查固件文件
if not exist "firmware\merged-binary.bin" (
    echo [错误] 找不到固件文件 firmware\merged-binary.bin
    echo 请先在 ESP-IDF 环境中执行: idf.py merge-bin
    pause
    exit /b 1
)

REM 打包
echo [2/3] 正在打包 .exe...
pyinstaller ^
    --onefile ^
    --name GT7_ESP32_Flasher ^
    --add-data "firmware\merged-binary.bin;." ^
    --clean ^
    --noconfirm ^
    flash.py

if errorlevel 1 (
    echo [错误] 打包失败
    pause
    exit /b 1
)

echo [3/3] 完成!
echo.
echo 输出文件: dist\GT7_ESP32_Flasher.exe
echo.
pause
