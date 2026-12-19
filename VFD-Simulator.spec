# -*- mode: python ; coding: utf-8 -*-

block_cipher = None

from pathlib import Path

project_root = Path(SPECPATH)

a = Analysis(
    [str(project_root / "vfd_sim" / "ui" / "hil_app.py")],
    pathex=[str(project_root)],
    binaries=[],
    datas=[
        (str(project_root / "vfd_sim" / "ui" / "assets"), "vfd_sim/ui/assets"),
        (str(project_root / "motor config"), "motor config"),
    ],
    hiddenimports=[],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=block_cipher,
    noarchive=False,
)
pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="VFD-Simulator",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    icon=str(project_root / "vfd_sim" / "ui" / "assets" / "vfd.ico"),
)

coll = COLLECT(
    exe,
    a.binaries,
    a.zipfiles,
    a.datas,
    strip=False,
    upx=False,
    upx_exclude=[],
    name="VFD-Simulator",
)
