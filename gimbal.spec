# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller 打包配置：2自由度舵机云台控制系统。

生成方式：
    pyinstaller gimbal.spec
产物：dist/2DOF舵机云台.exe（单文件）
"""
from PyInstaller.utils.hooks import collect_all

# pyqtgraph 的 OpenGL 着色器等资源需要一并收集，否则运行时找不到
pg_datas, pg_binaries, pg_hiddenimports = collect_all("pyqtgraph")

block_cipher = None

a = Analysis(
    ["main.py"],
    pathex=[],
    binaries=pg_binaries,
    datas=pg_datas,
    hiddenimports=pg_hiddenimports + [
        "OpenGL",
        "OpenGL.GL",
        "OpenGL.arrays.numpymodule",
        "serial.tools.list_ports",
    ],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    # 本程序未使用的重型库，排除以显著减小体积
    excludes=["torch", "torchvision", "scipy", "matplotlib", "PIL", "sympy", "tensorboard"],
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
    a.datas,
    [],
    name="2DOF舵机云台",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
