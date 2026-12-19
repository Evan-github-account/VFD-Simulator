"""Shared colours and fonts for the simulator windows."""

from pathlib import Path
import sys
import tkinter as tk


def set_taskbar_identity():
    if sys.platform == "win32":
        from ctypes import oledll

        oledll.shell32.SetCurrentProcessExplicitAppUserModelID("VFD.HILBench.Simulator")


def set_app_icon(window):
    assets = Path(__file__).with_name("assets")
    if window.tk.call("tk", "windowingsystem") == "win32":
        window.iconbitmap(str(assets / "vfd.ico"))
    else:
        window.iconphoto(True, tk.PhotoImage(master=window, file=str(assets / "vfd.png")))


BG = "#0d1117"
PANEL = "#161b22"
PANEL2 = "#21262d"
BORDER = "#3a424d"
TEXT = "#f0f6fc"
MUTED = "#b1bac4"
DISABLED = "#7d8590"
ACCENT = "#58a6ff"
SCOPE_BG = "#05080c"
GRID = "#1f2a36"
AXIS = "#3d4a5a"
GREEN, RED, ORANGE, YELLOW, PURPLE, BLUE, CYAN, PINK = (
    "#3fb950", "#ff6b61", "#f0883e", "#ffd33d", "#d2a8ff", "#58a6ff", "#56d4dd", "#ff9bce")

UI_FONT = ("Segoe UI", 10)
UI_BOLD = ("Segoe UI Semibold", 10)
GROUP_FONT = ("Segoe UI Semibold", 11)
MONO = ("Consolas", 10)
MONO_BIG = ("Consolas", 14, "bold")
