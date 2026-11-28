@echo off
setlocal
set "RUNTIME=%~dp0..\..\.gazebo-win"
if exist "%RUNTIME%\tools\pixi.exe" (
  "%RUNTIME%\tools\pixi.exe" run --manifest-path "%RUNTIME%\pixi.toml" python "%~dp0preview_windows.py"
) else (
  where pixi >nul 2>nul
  if errorlevel 1 (
    echo Install Pixi as described in the simulation guide, then open this launcher again.
    pause
    exit /b 1
  )
  pixi run --manifest-path "%~dp0pixi.toml" python "%~dp0preview_windows.py"
)
if errorlevel 1 pause
