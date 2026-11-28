@echo off
setlocal
set "RUNTIME=%~dp0..\..\.gazebo-win"
if exist "%RUNTIME%\tools\pixi.exe" (
  "%RUNTIME%\tools\pixi.exe" run --manifest-path "%RUNTIME%\pixi.toml" python "%~dp0camera_pitch.py" %*
) else (
  pixi run --manifest-path "%~dp0pixi.toml" python "%~dp0camera_pitch.py" %*
)
