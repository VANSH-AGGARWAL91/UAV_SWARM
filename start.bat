@echo off
rem Starts the 50-drone swarm and opens the control page. Closing this window ends everything.
rem Options:  start.bat --drones 20      a smaller swarm
rem           start.bat --gazebo         also open the Gazebo 3D view
rem           start.bat --no-browser     do not open the control page
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" goto setup
if not exist "sitl\ardupilot\ArduCopter.elf" goto setup
goto run
:setup
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup.ps1"
if errorlevel 1 goto failed
:run
".venv\Scripts\python.exe" -m swarm.launch %*
if errorlevel 1 goto failed
exit /b 0
:failed
echo.
echo Something went wrong, see the message above.
pause
exit /b 1
