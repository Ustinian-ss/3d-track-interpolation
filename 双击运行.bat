@echo off
chcp 65001 >nul
title 3D 轨迹插值演示
cd /d "%~dp0"

echo.
echo   正在启动 3D 轨迹插值演示...
echo.

where python >nul 2>nul
if %errorlevel%==0 (
    python track_interpolation_demo.py
    goto :end
)

where py >nul 2>nul
if %errorlevel%==0 (
    py track_interpolation_demo.py
    goto :end
)

echo   [错误] 没有找到 Python。
echo.
echo   请先安装 Python 3.8 或更高版本： https://www.python.org/downloads/
echo   安装时记得勾选 "Add Python to PATH"。
echo.

:end
if %errorlevel% neq 0 (
    echo.
    echo   程序异常退出，错误码 %errorlevel%
    pause
)
