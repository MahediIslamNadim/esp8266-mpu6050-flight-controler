# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller spec: single-file, windowed MPFC Studio for Windows.

    py -3 gen_version_info.py          # regenerate version_info.txt from mpfc_core.VERSION
    py -3 -m PyInstaller --noconfirm --clean mpfc_studio.spec

Produces dist\\MPFCStudio.exe (windowed, version resource embedded, includes the
headless --self-test suite). GUI requires only the stdlib (tkinter); pyserial,
esptool and pyinstaller are deliberately excluded.
"""

block_cipher = None

a = Analysis(
    ['mpfc_studio.py'],
    pathex=['.', '..'],          # '..' so `import telemetry` (tools/) resolves
    binaries=[],
    # Bundle the self-test suite + wire-format reference so MPFCStudio.exe
    # --self-test works standalone after PyInstaller's static-analysis pruning.
    datas=[
        ('test_studio.py', '.'),
        ('..\\telemetry.py', '.'),
        ('version_info.txt', '.'),
        # bundled so the frozen exe's self-test can validate GUI bounds anywhere
        ('..\\..\\firmware\\src\\config\\params.cpp', 'firmware/src/config'),
    ],
    hiddenimports=['test_studio', 'telemetry'],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    # GUI needs only the stdlib; keep optional/dev-only packages out of the exe.
    excludes=['serial', 'esptool', 'pyinstaller', 'PyInstaller',
              'tkinter.test', 'unittest.test'],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=block_cipher,
    noarchive=False,
)
pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name='MPFCStudio',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,                    # set False if UPX is not installed / AV flags it
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,               # windowed: no black console window
    disable_windowed_traceback=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    version='version_info.txt',  # embed File/Product version, description, name
)
