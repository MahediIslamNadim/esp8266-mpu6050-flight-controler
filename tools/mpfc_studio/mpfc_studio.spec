# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller spec: single-file, windowed MPFC Studio for Windows.

    py -3 -m PyInstaller --noconfirm --clean mpfc_studio.spec
"""

a = Analysis(
    ['mpfc_studio.py'],
    pathex=['.'],
    binaries=[],
    datas=[],
    hiddenimports=[],
    hookspath=[],
    runtime_hooks=[],
    excludes=['test_studio', 'telemetry', 'tkinter.test'],
    noarchive=False,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='MPFCStudio',
    debug=False,
    strip=False,
    upx=True,
    console=False,                 # windowed: no black console window
    disable_windowed_traceback=False,
)
