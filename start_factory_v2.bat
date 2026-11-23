@echo off
setlocal
if exist "%~dp0go2.local.bat" call "%~dp0go2.local.bat"
if not defined GO2_ISAAC_DIR set "GO2_ISAAC_DIR=D:\isaacsim"
if not exist "%GO2_ISAAC_DIR%\isaac-sim.bat" (
    echo Isaac Sim not found. Set GO2_ISAAC_DIR to its installation folder.
    pause
    exit /b 1
)
cd /d "%~dp0"
if not "%CD: =%"=="%CD%" (
    echo Move this checkout to a path without spaces for Kit --exec.
    pause
    exit /b 1
)
set "GO2_PROJECT_ROOT=%CD%"
set "ROS_DOMAIN_ID=44"
set "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
set "V2_STAGE=factory_v2"
if /i "%~1"=="blockout" set "V2_STAGE=factory_v2_blockout"
if not exist "%~dp0scenes\%V2_STAGE%.usda" (
    echo Missing %V2_STAGE%.usda. See docs\FACTORY_V2.md.
    pause
    exit /b 1
)
call "%GO2_ISAAC_DIR%\isaac-sim.bat" --enable isaacsim.code_editor.python_server --/exts/isaacsim.code_editor.python_server/port=8227 --exec "%~dp0tools\isaac\run_in_kit.py %~dp0tools\isaac\start_factory_v2.py scene_name=%V2_STAGE%"
exit /b %errorlevel%
