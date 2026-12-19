@echo off
setlocal
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
    where py >nul 2>nul
    if not errorlevel 1 (
        py -3 -m venv .venv
    ) else (
        python -m venv .venv
    )
    if errorlevel 1 (
        echo Failed to create .venv. Install Python 3.10 or later with venv and Tkinter.
        pause
        exit /b 1
    )
)

".venv\Scripts\python.exe" -c "import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)"
if errorlevel 1 (
    echo Python 3.10 or later is required. Recreate .venv with a supported Python version.
    pause
    exit /b 1
)

start "" ".venv\Scripts\pythonw.exe" -m vfd_sim.ui.hil_app
if errorlevel 1 (
    echo Application failed to start.
    pause
    exit /b 1
)
endlocal
