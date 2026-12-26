@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ============================================================
echo   CoursePS2 TrotV24 - 步态调试上位机本地启动器
echo   启动后将在浏览器打开 http://127.0.0.1:8765/
echo   (支持 Web Serial 串口直连 与 Keil4/5 日志自动实时追踪)
echo ============================================================

if exist "D:\anaconda\python.exe" goto :use_anaconda
python -c "import sys" >nul 2>nul
if %errorlevel%==0 goto :use_python
py -3 -c "import sys" >nul 2>nul
if %errorlevel%==0 goto :use_py
where node >nul 2>nul
if %errorlevel%==0 goto :use_node
goto :fallback

:use_anaconda
echo [INFO] 使用 D:\anaconda\python.exe 启动...
"D:\anaconda\python.exe" "tools\studio_server.py" %*
goto :end

:use_python
echo [INFO] 使用系统 python 启动...
python "tools\studio_server.py" %*
goto :end

:use_py
echo [INFO] 使用 py -3 启动...
py -3 "tools\studio_server.py" %*
goto :end

:use_node
echo [INFO] 使用 Node.js 启动...
node "tools\studio_server.mjs" %*
goto :end

:fallback
echo [WARN] 未检测到 Python 或 Node.js，将直接打开离线 HTML 文件
echo        (注意: file:// 模式下无法使用 Web Serial 串口直连与日志轮询)
start "" "V24_步态调试上位机.html"
goto :end

:end
if not "%~1"=="--no-open" pause
