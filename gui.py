#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三阶魔方 Kociemba 求解器的 tkinter 图形界面（单文件，零第三方依赖）。

v2：主视觉是纯 Python 软件 3D 渲染（27 个小方块、画家算法深度排序、
面朝向光照），鼠标左键拖动 = 轨道旋转，左键点格 = 上色，
右键点面 = 整面填充；求解回放时 3D 会真的转动。
左下角保留紧凑 2D 展开图做辅助校验。

运行方式：
    python gui.py              # 打开图形界面
    python gui.py --self-test  # 无窗口自检（3D 投影/排序/拾取/阈值 + 求解器 + GUI）
    python gui.py --smoke      # 打开窗口跑一遍完整流程后自动退出

面片编号与 solver.cpp 完全一致（标准 Kociemba / URFDLB）：
    U1..U9 R1..R9 F1..F9 D1..D9 L1..L9 B1..B9
每面行优先，从左上到右下；U1 是 U 面靠 B 的一角，U9 是 URF 角。
本文件里的 18 个转动置换表不是手抄的，而是照抄 solver.cpp 的
initFaceletGeometry() / rotateVector() / inLayer() / buildFaceletMoves()
那套几何，在启动时用同样的方法生成，因此和求解器内部模型逐格一致。
3D 视图的 54 个贴纸面片也直接由同一份几何（_facelet_geometry）映射而来。
"""

from __future__ import annotations

import math
import queue
import random
import subprocess
import sys
import threading
import time
from pathlib import Path

import tkinter as tk
from tkinter import ttk, messagebox


# =============================================================================
# 0. 路径与常量
# =============================================================================
if getattr(sys, "frozen", False):  # 打包成 exe 时也能找到同目录的 solver.exe
    APP_DIR = Path(sys.executable).resolve().parent
else:
    APP_DIR = Path(__file__).resolve().parent
SOLVER_EXE = APP_DIR / "solver.exe"

FACE_CHARS = "URFDLB"
SOLVED = "".join(ch * 9 for ch in FACE_CHARS)  # 54 字符的已复原状态

# 魔方语义色（U 白 / R 红 / F 绿 / D 黄 / L 橙 / B 蓝），不随 UI 主题改变
COLOR_HEX = {
    "U": "#F7F7F7",
    "R": "#C41E3A",
    "F": "#009E60",
    "D": "#FFD500",
    "L": "#FF5800",
    "B": "#0051BA",
}
COLOR_CN = {"U": "白", "R": "红", "F": "绿", "D": "黄", "L": "橙", "B": "蓝"}

# ---------------------------------------------------------------------------
# 一套浅色主题，所有控件颜色都取自这里，不混用系统默认灰。
# 层级：窗口底 #F5F5F7 → 卡片 #FFFFFF → 输入内嵌 #FAFAFC，分隔线 #D2D2D7。
# （对应 apple-design §12「material weight 表达层级」；tkinter 没有
#   backdrop-filter，所以用实色表面 + 1px 边框近似，见报告里的取舍说明。）
# ---------------------------------------------------------------------------
BG_APP = "#F5F5F7"
BG_CARD = "#FFFFFF"
BG_INSET = "#FAFAFC"
BG_HOVER = "#F0F0F2"
BG_PRESSED = "#E8E8ED"
BG_PRESSED_STRONG = "#DCDCE2"
BORDER = "#D2D2D7"
BORDER_STRONG = "#B0B0B8"
TEXT = "#1D1D1F"
TEXT_DIM = "#6E6E73"
TEXT_DISABLED = "#AEAEB2"
ACCENT = "#0071E3"
ACCENT_HOVER = "#0077ED"
ACCENT_PRESSED = "#0062C4"
SUCCESS = "#248A3D"
DANGER = "#D70015"
CELL_EDGE = "#3A3A3C"

# 兼容旧名字（状态色）
RED = DANGER
GREEN = SUCCESS
GRAY = TEXT_DIM

# 间距栅格：只允许 4（半格）/ 8 / 16 / 24 / 32，避免 3、7、11 这类随手值。
SPACE_XS = 4
SPACE_S = 8
SPACE_M = 16
SPACE_L = 24
SPACE_XL = 32

# README.md 里记录的编译方式（本机 MSVC Build Tools 装不上，实际用 WinLibs MinGW）
COMPILE_CMDS = (
    "g++ -O2 -march=native -std=c++17 -static -static-libgcc -static-libstdc++ "
    "solver.cpp -o solver.exe",
    r'& "C:\Users\supde\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe" '
    r"-O2 -march=native -std=c++17 -static -static-libgcc -static-libstdc++ solver.cpp -o solver.exe",
)

# 字体：Windows 平台系统字体，用字号 + 字重搭层级（Tk 不支持字距跟踪/动态字号）
FONT_UI = ("Microsoft YaHei UI", 10)
FONT_UI_B = ("Microsoft YaHei UI", 10, "bold")
FONT_UI_S = ("Microsoft YaHei UI", 9)
FONT_TITLE = ("Microsoft YaHei UI", 13, "bold")
FONT_MONO = ("Consolas", 10)
FONT_MONO_S = ("Consolas", 9)
FONT_CELL = ("Consolas", 10, "bold")
FONT_MOVE = ("Consolas", 20, "bold")
FONT_RESULT = ("Microsoft YaHei UI", 9)

# 输入框统一外观（单一主题，避免系统默认灰/白混用）
ENTRY_STYLE = dict(
    font=FONT_MONO,
    relief="flat",
    bd=0,
    bg=BG_INSET,
    fg=TEXT,
    insertbackground=ACCENT,
    highlightthickness=1,
    highlightbackground=BORDER,
    highlightcolor=ACCENT,
    selectbackground=ACCENT,
    selectforeground=BG_CARD,
    disabledbackground=BG_APP,
    disabledforeground=TEXT_DISABLED,
)

# 颜色板：56×32 的固定色块，8px 间距，选中环画在预留的 4px 余量里。
SWATCH_W = 56
SWATCH_H = 32
PALETTE_MARGIN = SPACE_S
PALETTE_W = PALETTE_MARGIN * 2 + 6 * SWATCH_W + 5 * SPACE_S  # 392
PALETTE_H = PALETTE_MARGIN * 2 + SWATCH_H                    # 48

CREATE_NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)

# 2D 展开图几何：U 上 / L F R B 中间一行 / D 下（CELL/GAP/MARGIN 都是 8 的倍数）
CELL = 32
GAP = SPACE_S
MARGIN = SPACE_S
NET = {
    "U": (3, 0),
    "L": (0, 3),
    "F": (3, 3),
    "R": (6, 3),
    "B": (9, 3),
    "D": (3, 6),
}
CANVAS_W = MARGIN * 2 + 12 * CELL + 3 * GAP  # 424
CANVAS_H = MARGIN * 2 + 9 * CELL + 2 * GAP   # 320


# =============================================================================
# 1. 面片几何与 18 个转动置换表
#    与 solver.cpp 第 149-264 行的模型逐行对应：
#      x -> R, y -> U, z -> F；顺时针 = 正对该面从外面看。
# =============================================================================
def _facelet_geometry():
    """返回 54 个面片的 ((x,y,z), (nx,ny,nz))，索引即 U1..B9 的 0-based 序号。"""
    geom = [None] * 54

    def put(face, r, c, x, y, z, nx, ny, nz):
        geom[face * 9 + r * 3 + c] = ((x, y, z), (nx, ny, nz))

    for r in range(3):
        for c in range(3):
            put(0, r, c, -1 + c, 1, -1 + r, 0, 1, 0)   # U：从上往下看，B 在上、R 在右
            put(1, r, c, 1, 1 - r, 1 - c, 1, 0, 0)     # R：从 +x 看，U 在上、F 在左
            put(2, r, c, -1 + c, 1 - r, 1, 0, 0, 1)    # F：从 +z 看，U 在上、R 在右
            put(3, r, c, -1 + c, -1, 1 - r, 0, -1, 0)  # D：从下往上看，F 在上、R 在右
            put(4, r, c, -1, 1 - r, -1 + c, -1, 0, 0)  # L：从 -x 看，U 在上、B 在左
            put(5, r, c, 1 - c, 1 - r, -1, 0, 0, -1)   # B：从 -z 看，U 在上、L 在左
    return geom


def _rotate_vector(face, x, y, z):
    """绕该面外法线顺时针转 90°（与 solver.cpp rotateVector 相同）。"""
    if face == 0:      # U: +90° about +y
        return z, y, -x
    if face == 1:      # R: +90° about +x
        return x, -z, y
    if face == 2:      # F: -90° about +z
        return y, -x, z
    if face == 3:      # D: -90° about +y
        return -z, y, x
    if face == 4:      # L: -90° about +x
        return x, z, -y
    return -y, x, z    # B: +90° about +z


def _in_layer(face, pos):
    x, y, z = pos
    if face == 0:
        return y == 1
    if face == 1:
        return x == 1
    if face == 2:
        return z == 1
    if face == 3:
        return y == -1
    if face == 4:
        return x == -1
    return z == -1


def _build_move_perms():
    """MOVES[mi][new] = old；mi = face*3 + (power-1)，power 1/2/3 = 顺时针/180°/逆时针。"""
    geom = _facelet_geometry()
    ids = {g: i for i, g in enumerate(geom)}
    moves = []
    for face in range(6):
        for power in (1, 2, 3):
            perm = [0] * 54
            for old, (pos, normal) in enumerate(geom):
                if _in_layer(face, pos):
                    for _ in range(power):
                        pos = _rotate_vector(face, *pos)
                        normal = _rotate_vector(face, *normal)
                perm[ids[(pos, normal)]] = old
            moves.append(perm)
    return moves


MOVES = _build_move_perms()
MOVE_NAMES = [f + s for f in FACE_CHARS for s in ("", "2", "'")]


# =============================================================================
# 2. 记号、状态与校验
# =============================================================================
def move_index(name):
    """Singmaster 记号 -> 0..17（与 solver.cpp cubeFromScramble 的映射一致）。"""
    s = name.strip().upper()
    if not s or s[0] not in FACE_CHARS:
        raise ValueError(f"无效的转动记号：{name!r}（应为 U/R/F/D/L/B，可带 2 或 '）")
    face = FACE_CHARS.index(s[0])
    if len(s) == 1:
        power = 1
    elif len(s) == 2 and s[1] == "2":
        power = 2
    elif len(s) == 2 and s[1] in ("'", "3"):
        power = 3
    else:
        raise ValueError(f"无效的转动记号：{name!r}（应为 U/R/F/D/L/B，可带 2 或 '）")
    return face * 3 + power - 1


def apply_move(state, mi):
    """把一个转动作用到 54 面片上，返回新的 list。"""
    perm = MOVES[mi]
    src = list(state)
    return [src[perm[i]] for i in range(54)]


def apply_moves(state, moves):
    out = list(state)
    for mi in moves:
        out = apply_move(out, mi)
    return out


def parse_scramble(text):
    """解析打乱公式，返回 move index 列表。支持空白/逗号分隔、大小写、弯引号。"""
    cleaned = text.replace("’", "'").replace("‘", "'")
    cleaned = cleaned.replace("，", ",").replace(",", " ")
    return [move_index(tok) for tok in cleaned.split()]


def scramble_facelets(text):
    return "".join(apply_moves(list(SOLVED), parse_scramble(text)))


def analyze(state):
    """返回 (颜色计数 dict, 每色是否恰好 9 个, 中心块是否标准)。"""
    s = "".join(state)
    counts = {f: s.count(f) for f in FACE_CHARS}
    counts_ok = all(counts[f] == 9 for f in FACE_CHARS)
    centers_ok = all(s[i * 9 + 4] == FACE_CHARS[i] for i in range(6))
    return counts, counts_ok, centers_ok


def is_solved(state):
    return "".join(state) == SOLVED


def _text_color(hex_color):
    h = hex_color.lstrip("#")
    r, g, b = int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)
    return "#111111" if (0.299 * r + 0.587 * g + 0.114 * b) > 150 else "#FFFFFF"


def _net_origin(face):
    gx, gy = NET[face]
    return MARGIN + gx * CELL + (gx // 3) * GAP, MARGIN + gy * CELL + (gy // 3) * GAP


def random_scramble(length=20):
    """20 步随机打乱，避免相邻同面。"""
    out = []
    prev = None
    while len(out) < length:
        face = random.choice(FACE_CHARS)
        if face == prev:
            continue
        out.append(face + random.choice(("", "2", "'")))
        prev = face
    return out


# =============================================================================
# 3. solver.exe 调用（子进程；不修改 solver.cpp / solver.exe）
# =============================================================================
def _parse_solver_output(stdout):
    info = {
        "solution": "",
        "moves": 0,
        "search_ms": None,
        "table_build_ms": None,
        "tables_memory_mb": None,
        "nodes": None,
    }
    for line in stdout.splitlines():
        if ":" not in line:
            continue
        key, _, value = line.partition(":")
        key = key.strip()
        value = value.strip()
        try:
            if key == "solution":
                info["solution"] = "" if value.lower() == "(already solved)" else value
            elif key == "moves":
                info["moves"] = int(value)
            elif key == "search_ms":
                info["search_ms"] = float(value)
            elif key == "table_build_ms":
                info["table_build_ms"] = float(value)
            elif key == "tables_memory_mb":
                info["tables_memory_mb"] = float(value)
            elif key == "nodes":
                info["nodes"] = int(value)
        except ValueError:
            pass
    return info


def call_solver(arg, mode="--facelets", attempts=6, timeout=300.0):
    """同步调用同目录 solver.exe，返回 dict。

    kind: "ok" / "illegal"（退出码 2）/ "missing" / "busy"（exe 被占用）
          / "timeout" / "error"
    另一个会话可能正在重新编译 solver.exe，遇到 WinError 32/5 时自动重试。
    """
    if not SOLVER_EXE.exists():
        return {"kind": "missing"}
    args = [str(SOLVER_EXE), mode, arg]
    last_error = None
    last_oserror = False
    for attempt in range(attempts):
        started = time.perf_counter()
        try:
            proc = subprocess.run(
                args,
                cwd=str(APP_DIR),
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=timeout,
                creationflags=CREATE_NO_WINDOW,
            )
        except FileNotFoundError:
            return {"kind": "missing"}
        except subprocess.TimeoutExpired:
            return {"kind": "timeout", "detail": f"超过 {timeout:.0f} 秒"}
        except OSError as exc:  # exe 正在被别的进程覆盖/占用
            last_oserror = True
            last_error = exc
            time.sleep(0.35 * (attempt + 1))
            continue
        wall_ms = (time.perf_counter() - started) * 1000.0
        stdout = proc.stdout or ""
        stderr = proc.stderr or ""
        info = _parse_solver_output(stdout)
        info.update(
            kind="ok" if proc.returncode == 0 else ("illegal" if proc.returncode == 2 else "error"),
            rc=proc.returncode,
            wall_ms=wall_ms,
            stdout=stdout,
            stderr=stderr,
            mode=mode,
        )
        if proc.returncode in (0, 2):
            return info
        last_error = f"退出码 {proc.returncode}：{stderr.strip() or stdout.strip()}"
        last_oserror = False
        time.sleep(0.3 * (attempt + 1))
    if last_oserror:
        return {"kind": "busy", "detail": repr(last_error), "attempts": attempts}
    return {"kind": "error", "detail": str(last_error), "attempts": attempts}


def missing_solver_text():
    return "\n".join(
        [
            "未找到 solver.exe：请先编译 solver.exe",
            "",
            f"本程序目录：{APP_DIR}",
            "",
            "编译命令（在 PowerShell 中执行）：",
            COMPILE_CMDS[0],
            "",
            "如果 g++ 不在 PATH 中，使用本机 WinLibs MinGW 完整路径：",
            COMPILE_CMDS[1],
            "",
            "编译出的 solver.exe 必须和 gui.py 放在同一目录。",
            "首次运行会自动生成距离表缓存文件（约 76 MB），可能要几秒钟。",
        ]
    )


# =============================================================================
# 4. 3D 软件渲染（纯 Python 数学 + tkinter Canvas polygon，无 OpenGL）
#    坐标与 solver.cpp 相同：x -> R, y -> U, z -> F。
#    27 个小方块 × 6 个面 = 162 个多边形；只有位于大立方体表面的 54 个
#    「贴纸面」带颜色，内部面为黑色（不绘制，永远被外层挡住）。
# =============================================================================
FACE_NORMALS = (
    (0, 1, 0),   # U
    (1, 0, 0),   # R
    (0, 0, 1),   # F
    (0, -1, 0),  # D
    (-1, 0, 0),  # L
    (0, 0, -1),  # B
)
FACE_AXIS = ("y", "x", "z", "y", "x", "z")        # 转动轴
FACE_LAYER = (1, 1, 1, -1, -1, -1)                # 该层坐标
FACE_QUARTER = (90.0, 90.0, -90.0, -90.0, -90.0, 90.0)  # 顺时针 90°
AXIS_INDEX = {"x": 0, "y": 1, "z": 2}

def _face_tangents():
    """每个面的两个单位切向量（u 沿列方向 c+，v 沿行方向 r+）。

    直接从 solver.cpp 同一份 _facelet_geometry() 差分得到，不手抄：
        u = pos(r, c+1) - pos(r, c)
        v = pos(r+1, c) - pos(r, c)
    """
    geom = _facelet_geometry()
    out = []
    for face in range(6):
        base = geom[face * 9 + 0][0]
        right = geom[face * 9 + 1][0]
        down = geom[face * 9 + 3][0]
        u = tuple(float(right[i] - base[i]) for i in range(3))
        v = tuple(float(down[i] - base[i]) for i in range(3))
        out.append((u, v))
    return out


FACE_TANGENTS = _face_tangents()

# (面片位置, 法线) -> 0..53 的 Kociemba 面片编号
STICKER_INDEX = {}
for _i, (_p, _n) in enumerate(_facelet_geometry()):
    STICKER_INDEX[(_p, _n)] = _i

# 世界光方向（固定在世界坐标，转动视角时明暗随之变化）
LIGHT_DIR = (0.45, 0.85, 0.55)
_l = (LIGHT_DIR[0] ** 2 + LIGHT_DIR[1] ** 2 + LIGHT_DIR[2] ** 2) ** 0.5
LIGHT_DIR = (LIGHT_DIR[0] / _l, LIGHT_DIR[1] / _l, LIGHT_DIR[2] / _l)

# 3D 视图固定尺寸（8px 栅格的倍数）+ 轨道相机参数
VIEW_W = 528
VIEW_H = 348
VIEW_FOCAL = 700.0
VIEW_DISTANCE = 9.5
VIEW_BG = "#1B1B1D"
STICKER_OUTLINE = "#0E0E10"
DEFAULT_YAW = 30.0       # 初始略微俯视，能看到 U/F/R 三面
DEFAULT_PITCH = 20.0
PITCH_LIMIT = 80.0
ORBIT_SPEED = 0.40       # 度 / 像素
DRAG_THRESHOLD = 4.0     # 小于 4px 算点击，大于算拖动

# 滚轮缩放：只改有效焦距（= 改相机距离的等价做法），不缩放 Canvas/窗口。
# 缩放范围 [0.55x, 2.2x]，每格滚轮 10%。
DEFAULT_ZOOM = 1.05
ZOOM_MIN = 0.55
ZOOM_MAX = 2.20
ZOOM_STEP = 1.10
# 透视下魔方轮廓中心略低于画布中心，固定上移 20px 让默认构图居中
# （缩放仍以画布中心为基准，不影响拾取）
VIEW_OFFSET_Y = 20

# 编辑状态视觉标识
EDIT_COLOR = "#E8710A"

# 回放速度（8 档；最后一档不做逐帧动画）
SPEED_VALUES = ("0.25x", "0.5x", "1x", "2x", "4x", "8x", "16x", "立即完成")
SPEED_IMMEDIATE = "立即完成"

# 紧凑 2D 校验图（主视觉是 3D，这里只做辅助）
MINI_CELL = 10
MINI_GAP = SPACE_XS
MINI_MARGIN = SPACE_XS
MINI_W = MINI_MARGIN * 2 + 12 * MINI_CELL + 3 * MINI_GAP  # 140
MINI_H = MINI_MARGIN * 2 + 9 * MINI_CELL + 2 * MINI_GAP   # 106


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _normalize(v):
    n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) ** 0.5
    if n <= 1e-9:
        return (0.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def _rotate_axis(axis, angle_deg, p):
    """绕 x/y/z 轴旋转 angle_deg（右手系正角），返回新坐标。"""
    import math

    c = math.cos(math.radians(angle_deg))
    s = math.sin(math.radians(angle_deg))
    x, y, z = p
    if axis == "x":
        return (x, y * c - z * s, y * s + z * c)
    if axis == "y":
        return (x * c + z * s, y, -x * s + z * c)
    return (x * c - y * s, x * s + y * c, z)


def _shade_color(color_hex, normal):
    """按面朝向做明暗（Lambert 近似）：0.68 环境光 + 0.32 漫反射。"""
    diffuse = max(0.0, _dot(normal, LIGHT_DIR))
    factor = 0.68 + 0.32 * diffuse
    h = color_hex.lstrip("#")
    r = int(h[0:2], 16)
    g = int(h[2:4], 16)
    b = int(h[4:6], 16)
    r = max(0, min(255, int(round(r * factor))))
    g = max(0, min(255, int(round(g * factor))))
    b = max(0, min(255, int(round(b * factor))))
    return f"#{r:02X}{g:02X}{b:02X}"


def _point_in_poly(x, y, pts):
    inside = False
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i][0], pts[i][1]
        x2, y2 = pts[(i + 1) % n][0], pts[(i + 1) % n][1]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < xin:
                inside = not inside
    return inside


def _move_total_angle(mi):
    """一个动作的视觉旋转角度（度，绕 FACE_AXIS），取最短路径。"""
    face = mi // 3
    power = mi % 3 + 1
    q = FACE_QUARTER[face]
    if power == 1:
        return q
    if power == 2:
        return 180.0
    return -q  # 270° 等价于 -90°


def _inverse_mi(mi):
    return (mi // 3) * 3 + (2 - mi % 3)


def _mini_origin(face):
    gx, gy = NET[face]
    return (
        MINI_MARGIN + gx * MINI_CELL + (gx // 3) * MINI_GAP,
        MINI_MARGIN + gy * MINI_CELL + (gy // 3) * MINI_GAP,
    )


# =============================================================================
# 5. GUI
# =============================================================================
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("mZip 无关，是魔方求解器 GUI")
        # 固定尺寸：控件/文字变化都不会改变窗口大小（fix-layout-shift）
        self.geometry("1200x780")
        self.minsize(1200, 780)

        # 运行时状态
        self.cube = list(SOLVED)
        self.palette_face = "U"
        self.legal = True
        self.busy = False
        self.rejected_states = set()
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None

        # 3D 视图状态
        self.yaw = DEFAULT_YAW
        self.pitch = DEFAULT_PITCH
        self.zoom = DEFAULT_ZOOM
        self._drag = None
        self._face_geom = []
        self._face_geom_by_facelet = {}
        self.anim = None
        self.anim_timer = None
        self.anim_last_ms = 0
        self._face_geom_by_facelet = {}

        # 回放状态
        self.play_start = None
        self.play_tokens = []
        self.play_move_indices = []
        self.play_pos = 0
        self.play_timer = None
        self.playing = False
        self.var_speed = tk.StringVar(value="1x")
        self.result_queue = queue.Queue()
        self._cell_boxes = {}

        # 手动录入（编辑状态）默认关闭；撤销栈只在编辑涂色时记历史
        self.var_edit_mode = tk.BooleanVar(value=False)
        self.undo_stack = []
        self._tip_after = None

        self._setup_style()
        self._build_toolbar()
        self._build_body()
        self._build_status_bar()
        self._init_face_geometry()

        self.canvas3d.bind("<ButtonPress-1>", lambda e: self._press_3d(e.x, e.y))
        self.canvas3d.bind("<B1-Motion>", lambda e: self._motion_3d(e.x, e.y))
        self.canvas3d.bind("<ButtonRelease-1>", lambda e: self._release_3d(e.x, e.y))
        self.canvas3d.bind("<Button-3>", lambda e: self._right_click_3d(e.x, e.y))
        self.canvas3d.bind("<MouseWheel>", self._on_mousewheel)
        self.canvas3d.bind("<Button-4>", lambda e: self._zoom_step(+1))
        self.canvas3d.bind("<Button-5>", lambda e: self._zoom_step(-1))
        self.bind_all("<Control-z>", lambda e: self._on_undo())
        self.bind_all("<Control-Z>", lambda e: self._on_undo())
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._on_edit_mode_changed()  # 默认关闭：锁定涂色

        self._select_palette("U")
        self._set_cube(list(SOLVED))
        self._update_playback_ui()
        self._set_status_time(None)
        self._set_status_steps(None)

        exists = SOLVER_EXE.exists()
        self.lbl_solver_status.config(
            text=("solver.exe：已找到" if exists else "solver.exe：未找到（请先编译）"),
            fg=(SUCCESS if exists else DANGER),
        )
        self._set_result(
            self._welcome_text()
            + ("" if exists else "\n\n" + missing_solver_text())
        )

    # ------------------------------------------------------------ 样式
    def _setup_style(self):
        self.configure(bg=BG_APP)
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(
            ".",
            background=BG_CARD,
            foreground=TEXT,
            font=FONT_UI,
            bordercolor=BORDER,
            focuscolor=ACCENT,
            selectbackground=ACCENT,
            selectforeground=BG_CARD,
        )
        style.configure("TFrame", background=BG_APP)
        style.configure("TLabel", background=BG_CARD, foreground=TEXT, font=FONT_UI)
        style.configure(
            "TButton",
            background=BG_HOVER,
            foreground=TEXT,
            font=FONT_UI,
            bordercolor=BORDER_STRONG,
            lightcolor=BG_HOVER,
            darkcolor=BG_HOVER,
            relief="flat",
            padding=(SPACE_M, SPACE_XS),
            focusthickness=0,
        )
        style.map(
            "TButton",
            background=[
                ("disabled", BG_CARD),
                ("pressed", BG_PRESSED_STRONG),
                ("active", BG_PRESSED),
            ],
            foreground=[("disabled", TEXT_DISABLED)],
            bordercolor=[("pressed", ACCENT)],
            lightcolor=[("pressed", BG_PRESSED_STRONG), ("active", BG_PRESSED)],
            darkcolor=[("pressed", BG_PRESSED_STRONG), ("active", BG_PRESSED)],
        )
        style.configure(
            "Edit.TCheckbutton",
            background=BG_CARD,
            foreground=TEXT,
            font=FONT_UI_B,
            focuscolor=EDIT_COLOR,
        )
        style.map(
            "Edit.TCheckbutton",
            background=[("active", BG_CARD)],
            foreground=[("disabled", TEXT_DISABLED)],
        )
        style.configure(
            "Accent.TButton",
            background=ACCENT,
            foreground=BG_CARD,
            bordercolor=ACCENT,
            font=FONT_UI_B,
            padding=(SPACE_M, SPACE_XS),
        )
        style.map(
            "Accent.TButton",
            background=[
                ("disabled", "#B9D7F7"),
                ("pressed", ACCENT_PRESSED),
                ("active", ACCENT_HOVER),
            ],
            foreground=[("disabled", BG_CARD)],
            bordercolor=[("pressed", ACCENT_PRESSED), ("active", ACCENT_HOVER)],
            lightcolor=[("pressed", ACCENT_PRESSED), ("active", ACCENT_HOVER)],
            darkcolor=[("pressed", ACCENT_PRESSED), ("active", ACCENT_HOVER)],
        )
        style.configure(
            "TCombobox",
            fieldbackground=BG_INSET,
            background=BG_CARD,
            foreground=TEXT,
            arrowcolor=TEXT,
            bordercolor=BORDER,
            lightcolor=BG_CARD,
            darkcolor=BG_CARD,
            padding=(SPACE_S, SPACE_XS),
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", BG_INSET)],
            background=[("active", BG_HOVER)],
            foreground=[("readonly", TEXT)],
            selectbackground=[("readonly", ACCENT)],
            selectforeground=[("readonly", BG_CARD)],
        )
        style.configure("TSeparator", background=BORDER)
        style.configure(
            "Vertical.TScrollbar",
            background=BG_APP,
            troughcolor=BG_APP,
            bordercolor=BG_APP,
            arrowcolor=TEXT_DIM,
            lightcolor=BG_APP,
            darkcolor=BG_APP,
        )
        self.option_add("*TCombobox*Listbox.background", BG_CARD)
        self.option_add("*TCombobox*Listbox.foreground", TEXT)
        self.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.option_add("*TCombobox*Listbox.selectForeground", BG_CARD)

    def _entry(self, parent, variable):
        options = dict(ENTRY_STYLE)
        try:
            return tk.Entry(parent, textvariable=variable, **options)
        except tk.TclError:
            options.pop("disabledbackground", None)
            options.pop("disabledforeground", None)
            return tk.Entry(parent, textvariable=variable, **options)

    # ------------------------------------------------------------ 顶部工具栏
    def _build_toolbar(self):
        bar = tk.Frame(self, bg=BG_APP)
        bar.grid(row=0, column=0, sticky="ew", padx=SPACE_M, pady=(SPACE_M, SPACE_S))
        self.columnconfigure(0, weight=1)

        tk.Label(
            bar,
            text="三阶魔方 · 3D 编辑 / 求解 / 回放",
            font=FONT_TITLE,
            fg=TEXT,
            bg=BG_APP,
        ).pack(side="left", padx=(0, SPACE_M))
        self.btn_solve = ttk.Button(
            bar, text="求解", width=8, style="Accent.TButton", command=self._on_solve
        )
        self.btn_solve.pack(side="left", padx=(0, SPACE_S))
        self.btn_reset_solved = ttk.Button(
            bar, text="全部复原", width=9, command=self._on_reset_solved
        )
        self.btn_reset_solved.pack(side="left", padx=(0, SPACE_S))
        self.btn_copy = ttk.Button(
            bar, text="复制解法", width=9, command=self._on_copy_solution
        )
        self.btn_copy.pack(side="left", padx=(0, SPACE_S))
        self.btn_undo = ttk.Button(
            bar, text="撤销涂色", width=10, command=self._on_undo
        )
        self.btn_undo.pack(side="left", padx=(0, SPACE_S))

        # 固定宽度：solver.exe 状态变化不推挤按钮
        self.lbl_solver_status = tk.Label(
            bar,
            text="solver.exe",
            font=FONT_UI_S,
            fg=TEXT_DIM,
            bg=BG_APP,
            width=24,
            anchor="e",
        )
        self.lbl_solver_status.pack(side="right")

    # ------------------------------------------------------------ 主体
    def _build_body(self):
        body = tk.Frame(self, bg=BG_APP)
        body.grid(row=1, column=0, sticky="nsew", padx=SPACE_M)
        self.rowconfigure(1, weight=1)
        body.columnconfigure(0, weight=0)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)
        self._build_left(body)
        self._build_right(body)

    # ------------------------------------------------------------ 左：3D + 2D 校验
    def _build_left(self, parent):
        box = tk.Frame(parent, bg=BG_APP)
        box.grid(row=0, column=0, sticky="nw", padx=(0, SPACE_M))

        card = tk.Frame(box, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.pack(fill="x")
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="x", padx=SPACE_M, pady=SPACE_S)

        head = tk.Frame(inner, bg=BG_CARD)
        head.pack(fill="x")
        tk.Label(
            head, text="3D 视图", font=FONT_UI_B, fg=TEXT, bg=BG_CARD, anchor="w"
        ).pack(side="left")
        # 固定宽度的编辑状态标识：锁定 / 编辑中，文字变化不推挤按钮
        self.lbl_edit_badge = tk.Label(
            head,
            text="涂色已锁定",
            font=FONT_UI_B,
            fg=TEXT_DIM,
            bg=BG_CARD,
            width=16,
            anchor="w",
        )
        self.lbl_edit_badge.pack(side="left", padx=(SPACE_S, 0))
        self.btn_reset_view = ttk.Button(
            head, text="复位视角", width=8, command=self._reset_view
        )
        self.btn_reset_view.pack(side="right")

        edit_row = tk.Frame(inner, bg=BG_CARD)
        edit_row.pack(fill="x", pady=(SPACE_XS, 0))
        self.chk_edit = ttk.Checkbutton(
            edit_row,
            text="✎ 编辑状态（手动录入魔方）",
            variable=self.var_edit_mode,
            command=self._on_edit_mode_changed,
            style="Edit.TCheckbutton",
        )
        self.chk_edit.pack(side="left")
        tk.Label(
            inner,
            text="录入你手上的真实魔方时用；只想试试求解请直接“随机打乱并求解”",
            font=FONT_UI_S,
            fg=TEXT_DIM,
            bg=BG_CARD,
            anchor="w",
        ).pack(anchor="w", pady=(SPACE_XS, 0))

        # 固定 2px 边框：编辑中变橙色，不改厚度就不会造成布局跳动
        self.canvas3d = tk.Canvas(
            inner,
            width=VIEW_W,
            height=VIEW_H,
            bg=VIEW_BG,
            highlightthickness=2,
            highlightbackground=BORDER,
            cursor="hand2",
        )
        self.canvas3d.pack(pady=(SPACE_S, 0))

        tk.Label(
            box,
            text="拖动 = 转视角\n"
            "滚轮 = 放大 / 缩小\n"
            "编辑状态下：左键点格 = 改这一格颜色，右键点面 = 整个面改色",
            font=FONT_UI_S,
            fg=TEXT_DIM,
            bg=BG_APP,
            anchor="w",
            justify="left",
        ).pack(fill="x", pady=(SPACE_S, SPACE_XS))

        self._build_mini(box)

    def _build_mini(self, box):
        card = tk.Frame(box, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.pack(fill="x")
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="x", padx=SPACE_M, pady=SPACE_S)
        head = tk.Frame(inner, bg=BG_CARD)
        head.pack(fill="x")
        tk.Label(
            head, text="2D 校验图", font=FONT_UI_B, fg=TEXT, bg=BG_CARD, anchor="w"
        ).pack(side="left")
        tk.Label(
            head, text="与 3D 同步", font=FONT_UI_S, fg=TEXT_DIM, bg=BG_CARD
        ).pack(side="left", padx=(SPACE_S, 0))
        self.canvas2d = tk.Canvas(
            inner,
            width=MINI_W,
            height=MINI_H,
            bg=BG_CARD,
            highlightthickness=0,
        )
        self.canvas2d.pack(anchor="w", pady=(SPACE_XS, 0))
        self._build_mini_items()

    # ------------------------------------------------------------ 右：色板/输入/结果/回放
    def _build_right(self, parent):
        right = tk.Frame(parent, bg=BG_APP)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(2, weight=1)
        self._build_palette(right)
        self._build_input(right)
        self._build_result(right)
        self._build_play(right)

    def _build_palette(self, parent):
        card = tk.Frame(parent, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.grid(row=0, column=0, sticky="ew")
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="x", padx=SPACE_M, pady=SPACE_S)
        head = tk.Frame(inner, bg=BG_CARD)
        head.pack(fill="x")
        tk.Label(
            head, text="颜色板", font=FONT_UI_B, fg=TEXT, bg=BG_CARD, anchor="w"
        ).pack(side="left")
        tk.Label(
            head, text="选中后点 3D 面格涂色", font=FONT_UI_S, fg=TEXT_DIM, bg=BG_CARD
        ).pack(side="left", padx=(SPACE_S, 0))

        self.palette_canvas = tk.Canvas(
            inner,
            width=PALETTE_W,
            height=PALETTE_H,
            bg=BG_CARD,
            highlightthickness=0,
            cursor="hand2",
        )
        self.palette_canvas.pack(anchor="w", pady=(SPACE_XS, 0))
        self.swatch_rings = {}
        for i, face in enumerate(FACE_CHARS):
            x0 = PALETTE_MARGIN + i * (SWATCH_W + SPACE_S)
            y0 = PALETTE_MARGIN
            ring = self.palette_canvas.create_rectangle(
                x0 - SPACE_XS,
                y0 - SPACE_XS,
                x0 + SWATCH_W + SPACE_XS,
                y0 + SWATCH_H + SPACE_XS,
                outline=ACCENT,
                width=2,
                state="hidden",
                tags="swatch_ring",
            )
            tags = (f"sw_{face}",)
            self.palette_canvas.create_rectangle(
                x0,
                y0,
                x0 + SWATCH_W,
                y0 + SWATCH_H,
                fill=COLOR_HEX[face],
                outline=BORDER_STRONG,
                width=1,
                tags=tags,
            )
            self.palette_canvas.create_text(
                x0 + SWATCH_W / 2,
                y0 + SWATCH_H / 2,
                text=f"{face} {COLOR_CN[face]}",
                fill=_text_color(COLOR_HEX[face]),
                font=FONT_MONO_S,
                tags=tags,
            )
            self.palette_canvas.tag_bind(
                f"sw_{face}", "<Button-1>", lambda e, f=face: self._select_palette(f)
            )
            self.swatch_rings[face] = ring

    def _build_input(self, parent):
        card = tk.Frame(parent, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.grid(row=1, column=0, sticky="ew", pady=(SPACE_M, 0))
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="x", padx=SPACE_M, pady=SPACE_M)
        inner.columnconfigure(1, weight=1)

        tk.Label(
            inner, text="面片串", font=FONT_UI, fg=TEXT, bg=BG_CARD, width=8, anchor="w"
        ).grid(row=0, column=0, sticky="w")
        self.var_facelets = tk.StringVar()
        self.entry_facelets = self._entry(inner, self.var_facelets)
        self.entry_facelets.grid(row=0, column=1, sticky="ew", padx=(0, SPACE_S))
        self.var_facelets.trace_add("write", self._on_facelets_changed)
        self.btn_apply_facelets = ttk.Button(
            inner, text="应用到编辑区", width=12, command=self._on_apply_facelets
        )
        self.btn_apply_facelets.grid(row=0, column=2, sticky="e")

        row1 = tk.Frame(inner, bg=BG_CARD)
        row1.grid(row=1, column=1, sticky="w", pady=(SPACE_XS, 0))
        self.btn_sync = ttk.Button(
            row1, text="从编辑区生成", width=12, command=self._on_sync_entry
        )
        self.btn_sync.pack(side="left")
        self.lbl_entry_count = tk.Label(
            row1, text="54/54", font=FONT_MONO_S, fg=TEXT_DIM, bg=BG_CARD, width=8, anchor="w"
        )
        self.lbl_entry_count.pack(side="left", padx=(SPACE_S, 0))

        ttk.Separator(inner, orient="horizontal").grid(
            row=2, column=0, columnspan=3, sticky="ew", pady=SPACE_S
        )

        tk.Label(
            inner, text="打乱公式", font=FONT_UI, fg=TEXT, bg=BG_CARD, width=8, anchor="w"
        ).grid(row=3, column=0, sticky="w")
        self.var_scramble = tk.StringVar()
        self.entry_scramble = self._entry(inner, self.var_scramble)
        self.entry_scramble.grid(row=3, column=1, sticky="ew", padx=(0, SPACE_S))
        self.btn_apply_scramble = ttk.Button(
            inner, text="应用打乱", width=12, command=self._on_apply_scramble
        )
        self.btn_apply_scramble.grid(row=3, column=2, sticky="e")

        row4 = tk.Frame(inner, bg=BG_CARD)
        row4.grid(row=4, column=1, columnspan=2, sticky="w", pady=(SPACE_XS, 0))
        self.btn_random = ttk.Button(
            row4, text="随机打乱并求解", width=14, command=self._on_random_solve
        )
        self.btn_random.pack(side="left")
        tk.Label(
            row4,
            text="例：R U F2 D' L B R2 U' F D2 L2 B'",
            font=FONT_UI_S,
            fg=TEXT_DIM,
            bg=BG_CARD,
        ).pack(side="left", padx=(SPACE_S, 0))

    def _build_result(self, parent):
        card = tk.Frame(parent, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.grid(row=2, column=0, sticky="nsew", pady=(SPACE_M, 0))
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="both", expand=True, padx=SPACE_M, pady=SPACE_M)
        inner.columnconfigure(0, weight=1)
        inner.rowconfigure(1, weight=1)
        tk.Label(
            inner, text="求解结果", font=FONT_UI_B, fg=TEXT, bg=BG_CARD, anchor="w"
        ).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, SPACE_S))

        holder = tk.Frame(inner, bg=BG_CARD)
        holder.grid(row=1, column=0, columnspan=2, sticky="nsew")
        holder.columnconfigure(0, weight=1)
        holder.rowconfigure(0, weight=1)
        self.text_result = tk.Text(
            holder,
            width=40,
            height=6,
            wrap="char",
            font=FONT_RESULT,
            state="disabled",
            relief="flat",
            bd=0,
            bg=BG_INSET,
            fg=TEXT,
            padx=SPACE_S,
            pady=SPACE_S,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=BORDER,
            insertbackground=ACCENT,
            selectbackground=ACCENT,
            selectforeground=BG_CARD,
        )
        self.text_result.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(holder, orient="vertical", command=self.text_result.yview)
        self.text_result.configure(yscrollcommand=scroll.set)
        scroll.grid(row=0, column=1, sticky="ns", padx=(SPACE_S, 0))

    def _build_play(self, parent):
        card = tk.Frame(parent, bg=BG_CARD, highlightbackground=BORDER, highlightthickness=1)
        card.grid(row=3, column=0, sticky="ew", pady=(SPACE_M, 0))
        inner = tk.Frame(card, bg=BG_CARD)
        inner.pack(fill="x", padx=SPACE_M, pady=SPACE_M)
        inner.columnconfigure(1, weight=1)

        tk.Label(
            inner, text="解法回放（3D 会真的转动）", font=FONT_UI_B, fg=TEXT,
            bg=BG_CARD, anchor="w",
        ).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, SPACE_S))

        self.lbl_move = tk.Label(
            inner,
            text="—",
            font=FONT_MOVE,
            width=6,
            height=1,
            bg=BG_INSET,
            fg=TEXT,
            relief="flat",
            bd=0,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.lbl_move.grid(row=1, column=0, sticky="nw", padx=(0, SPACE_M))
        self.lbl_progress = tk.Label(
            inner, text="尚未求解", font=FONT_UI_B, fg=TEXT, bg=BG_CARD,
            width=18, anchor="w",
        )
        self.lbl_progress.grid(row=1, column=1, sticky="sw")
        self.lbl_play_hint = tk.Label(
            inner, text="先点“求解”，然后可逐步回放。", font=FONT_UI_S,
            fg=TEXT_DIM, bg=BG_CARD, width=32, anchor="w",
        )
        self.lbl_play_hint.grid(row=2, column=1, sticky="nw", pady=(SPACE_XS, SPACE_S))

        nav = tk.Frame(inner, bg=BG_CARD)
        nav.grid(row=3, column=0, columnspan=2, sticky="ew")
        self.btn_play_reset = ttk.Button(nav, text="重置", width=6, command=self._play_reset)
        self.btn_play_reset.pack(side="left", padx=(0, SPACE_XS))
        self.btn_prev = ttk.Button(nav, text="上一动", width=7, command=self._step_back)
        self.btn_prev.pack(side="left", padx=(0, SPACE_XS))
        self.btn_next = ttk.Button(nav, text="下一动", width=7, command=self._step_forward)
        self.btn_next.pack(side="left", padx=(0, SPACE_XS))
        self.btn_play = ttk.Button(nav, text="自动播放", width=10, command=self._toggle_play)
        self.btn_play.pack(side="left", padx=(0, SPACE_XS))

        tk.Label(
            nav, text="速度", font=FONT_UI_S, fg=TEXT_DIM, bg=BG_CARD
        ).pack(side="left", padx=(0, SPACE_XS))
        self.cbo_speed = ttk.Combobox(
            nav,
            textvariable=self.var_speed,
            values=SPEED_VALUES,
            width=10,
            state="readonly",
        )
        self.cbo_speed.pack(side="left")
        self.cbo_speed.bind("<<ComboboxSelected>>", self._on_speed_changed)

    def _build_status_bar(self):
        bar = tk.Frame(
            self, bg=BG_CARD, height=32,
            highlightbackground=BORDER, highlightthickness=1,
        )
        bar.grid(row=2, column=0, sticky="ew")
        bar.grid_propagate(False)
        self.status_bar = bar
        self.status_legal = self._status_cell(bar, 140, FONT_UI)
        self.status_counts = self._status_cell(bar, 250, FONT_UI)
        self.status_time = self._status_cell(bar, 320, FONT_UI)
        self.status_steps = self._status_cell(bar, 110, FONT_UI)
        self.status_tip = tk.Label(
            bar,
            text="提示：拖动可旋转视角",
            font=FONT_UI_S,
            bg=BG_CARD,
            fg=TEXT_DIM,
            width=40,
            anchor="e",
        )
        self.status_tip.pack(side="right", padx=(0, SPACE_M))

    def _status_cell(self, parent, width, font):
        holder = tk.Frame(parent, width=width, height=32, bg=BG_CARD)
        holder.pack(side="left", padx=(SPACE_M, 0))
        holder.pack_propagate(False)
        label = tk.Label(holder, text="", font=font, fg=TEXT, bg=BG_CARD, anchor="w")
        label.pack(fill="both", expand=True)
        return label

    # ------------------------------------------------------------ 3D 几何
    def _init_face_geometry(self):
        """一次性生成 27 个 cube × 6 面 = 162 个面的静态几何。

        每个面：面片编号（内部面为 None）、面中心、两个切向量、法线、
        所属 cubie 坐标。渲染时只取 54 个外表面片。
        """
        self._face_geom = []
        self._face_geom_by_facelet = {}
        for cx in (-1, 0, 1):
            for cy in (-1, 0, 1):
                for cz in (-1, 0, 1):
                    pos = (cx, cy, cz)
                    for face, normal in enumerate(FACE_NORMALS):
                        center = (
                            cx + normal[0] * 0.5,
                            cy + normal[1] * 0.5,
                            cz + normal[2] * 0.5,
                        )
                        u, v = FACE_TANGENTS[face]
                        idx = STICKER_INDEX.get((pos, normal))
                        item = (idx, center, u, v, normal, pos)
                        self._face_geom.append(item)
                        if idx is not None:
                            self._face_geom_by_facelet[idx] = item

    def _camera(self, yaw=None, pitch=None):
        import math

        if yaw is None:
            yaw = self.yaw
        if pitch is None:
            pitch = self.pitch
        cy = math.cos(math.radians(pitch))
        sy = math.sin(math.radians(pitch))
        cw = math.cos(math.radians(yaw))
        sw = math.sin(math.radians(yaw))
        return (
            VIEW_DISTANCE * sw * cy,
            VIEW_DISTANCE * sy,
            VIEW_DISTANCE * cw * cy,
        )

    def _camera_basis(self, yaw, pitch):
        cam = self._camera(yaw, pitch)
        fwd = _normalize((-cam[0], -cam[1], -cam[2]))
        right = _normalize(_cross(fwd, (0.0, 1.0, 0.0)))
        up = _cross(right, fwd)
        return cam, fwd, right, up

    def _project(self, p, cam, fwd, right, up):
        rel = (p[0] - cam[0], p[1] - cam[1], p[2] - cam[2])
        depth = _dot(rel, fwd)
        if depth < 0.1:
            depth = 0.1
        # 滚轮缩放 = 有效焦距缩放（等价于改相机距离），投影中心始终是画布中心
        focal = VIEW_FOCAL * self.zoom
        sx = VIEW_W / 2.0 + focal * _dot(rel, right) / depth
        sy = VIEW_H / 2.0 - VIEW_OFFSET_Y - focal * _dot(rel, up) / depth
        return sx, sy, depth

    def _cubie_faces(self, yaw=None, pitch=None, inset=0.94, anim=None):
        """生成 162 个面的投影多边形（含内部面，用于渲染/测试）。

        返回 list[dict]：facelet（内部面 None）、pos、normal、center、
        pts（4 个 (sx, sy, depth)）、depth、front（是否朝向相机）。
        """
        cam, fwd, right, up = self._camera_basis(
            self.yaw if yaw is None else yaw,
            self.pitch if pitch is None else pitch,
        )
        half = 0.5 * inset
        axis = anim["axis"] if anim else None
        axis_i = AXIS_INDEX[axis] if axis else -1
        angle = anim["angle"] if anim else 0.0
        sign = anim["sign"] if anim else 0
        faces = []
        for facelet, center, u, v, normal, pos in self._face_geom:
            c = center
            n = normal
            uu = u
            vv = v
            if anim is not None and pos[axis_i] == sign:
                c = _rotate_axis(axis, angle, center)
                n = _rotate_axis(axis, angle, normal)
                uu = _rotate_axis(axis, angle, u)
                vv = _rotate_axis(axis, angle, v)
            front = _dot(n, (cam[0] - c[0], cam[1] - c[1], cam[2] - c[2])) > 1e-6
            corners = (
                (c[0] - uu[0] * half - vv[0] * half,
                 c[1] - uu[1] * half - vv[1] * half,
                 c[2] - uu[2] * half - vv[2] * half),
                (c[0] + uu[0] * half - vv[0] * half,
                 c[1] + uu[1] * half - vv[1] * half,
                 c[2] + uu[2] * half - vv[2] * half),
                (c[0] + uu[0] * half + vv[0] * half,
                 c[1] + uu[1] * half + vv[1] * half,
                 c[2] + uu[2] * half + vv[2] * half),
                (c[0] - uu[0] * half + vv[0] * half,
                 c[1] - uu[1] * half + vv[1] * half,
                 c[2] - uu[2] * half + vv[2] * half),
            )
            pts = tuple(self._project(p, cam, fwd, right, up) for p in corners)
            depth = _dot((c[0] - cam[0], c[1] - cam[1], c[2] - cam[2]), fwd)
            faces.append(
                {
                    "facelet": facelet,
                    "pos": pos,
                    "normal": n,
                    "center": c,
                    "pts": pts,
                    "depth": depth,
                    "front": front,
                }
            )
        return faces

    def _render_faces(self):
        """只返回可见的外表面片，按画家算法从远到近排序。"""
        faces = self._cubie_faces(inset=0.94, anim=self.anim)
        visible = [f for f in faces if f["facelet"] is not None and f["front"]]
        visible.sort(key=lambda f: -f["depth"])
        for f in visible:
            f["fill"] = _shade_color(
                COLOR_HEX[self.cube[f["facelet"]]], f["normal"]
            )
        return visible

    def _draw_3d(self):
        if not hasattr(self, "canvas3d"):
            return
        self.canvas3d.delete("poly3d")
        for f in self._render_faces():
            self.canvas3d.create_polygon(
                [(p[0], p[1]) for p in f["pts"]],
                fill=f["fill"],
                outline=STICKER_OUTLINE,
                width=2,
                tags="poly3d",
            )

    def _pick_sticker(self, x, y):
        """屏幕像素 -> 0..53 面片编号；没点中返回 None。

        使用满尺寸（不内缩）的前向面片做点在多边形内测试，
        按深度从近到远取第一个命中（3D 拾取）。
        """
        faces = self._cubie_faces(inset=1.0)
        candidates = [
            f for f in faces if f["facelet"] is not None and f["front"]
        ]
        candidates.sort(key=lambda f: f["depth"])
        for f in candidates:
            if _point_in_poly(x, y, f["pts"]):
                return f["facelet"]
        return None

    def _sticker_center_screen(self, facelet):
        """面片中心在当前视角下的屏幕坐标（用于测试拾取）。"""
        item = self._face_geom_by_facelet.get(facelet)
        if item is None:
            return None
        _, center, _, _, _, _ = item
        cam, fwd, right, up = self._camera_basis(self.yaw, self.pitch)
        sx, sy, _ = self._project(center, cam, fwd, right, up)
        return sx, sy

    def _reset_view(self):
        self.yaw = DEFAULT_YAW
        self.pitch = DEFAULT_PITCH
        self.zoom = DEFAULT_ZOOM
        self._draw_3d()

    def _zoom_step(self, direction):
        """滚轮缩放：只改渲染用的有效焦距，clamp 后立即重绘。"""
        factor = ZOOM_STEP if direction > 0 else (1.0 / ZOOM_STEP)
        new_zoom = max(ZOOM_MIN, min(ZOOM_MAX, self.zoom * factor))
        if abs(new_zoom - self.zoom) < 1e-12:
            return
        self.zoom = new_zoom
        self._draw_3d()

    def _on_mousewheel(self, event):
        delta = getattr(event, "delta", 0)
        if delta:
            self._zoom_step(+1 if delta > 0 else -1)

    # ------------------------------------------------------------ 编辑状态 / 撤销
    def _on_edit_mode_changed(self):
        on = bool(self.var_edit_mode.get())
        if hasattr(self, "canvas3d"):
            # 只改边框颜色，厚度固定 2px，不会让画面/布局跳动
            self.canvas3d.configure(
                highlightbackground=(EDIT_COLOR if on else BORDER)
            )
        if hasattr(self, "lbl_edit_badge"):
            self.lbl_edit_badge.config(
                text=("编辑中：点击格子改色" if on else "涂色已锁定"),
                fg=(EDIT_COLOR if on else TEXT_DIM),
            )
        if on:
            self._status_tip("已进入编辑状态：左键点格改色，右键点面整面改色")
        else:
            self._status_tip("已退出编辑状态：涂色已锁定")

    def _push_undo(self):
        self.undo_stack.append("".join(self.cube))
        if len(self.undo_stack) > 50:
            del self.undo_stack[0]
        self._update_buttons()

    def _on_undo(self):
        if self.busy or self.playing or self.anim is not None:
            return
        if not self.undo_stack:
            self._status_tip("没有可撤销的涂色")
            return
        snapshot = self.undo_stack.pop()
        self._stop_playback(clear=True)
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None
        self._set_status_time(None)
        self._set_status_steps(None)
        self._set_cube(list(snapshot))
        self._set_result("已撤销上一步涂色。")
        self._status_tip("已撤销上一步涂色")
        self._update_buttons()

    def _status_tip(self, text, timeout_ms=3000):
        if not hasattr(self, "status_tip"):
            return
        self.status_tip.config(text=text)
        if self._tip_after is not None:
            try:
                self.after_cancel(self._tip_after)
            except Exception:
                pass
            self._tip_after = None
        self._tip_after = self.after(
            timeout_ms,
            lambda: self.status_tip.config(text="提示：拖动可旋转视角"),
        )

    def _edit_locked(self):
        if not self.var_edit_mode.get():
            self._status_tip("涂色已锁定：请先勾选“编辑状态（手动录入魔方）”")
            return True
        return False

    # ------------------------------------------------------------ 3D 交互
    def _press_3d(self, x, y):
        if self.anim is not None:
            return
        self._drag = {"x0": x, "y0": y, "x": x, "y": y, "moved": False}

    def _motion_3d(self, x, y):
        drag = self._drag
        if drag is None:
            return
        if not drag["moved"]:
            if math.hypot(x - drag["x0"], y - drag["y0"]) <= DRAG_THRESHOLD:
                return
            drag["moved"] = True
            dx = x - drag["x0"]
            dy = y - drag["y0"]
        else:
            dx = x - drag["x"]
            dy = y - drag["y"]
        drag["x"], drag["y"] = x, y
        # 拖动 = 轨道旋转（yaw 左右，pitch 上下），松手保持姿态
        self.yaw = (self.yaw - dx * ORBIT_SPEED) % 360.0
        self.pitch = max(-PITCH_LIMIT, min(PITCH_LIMIT, self.pitch + dy * ORBIT_SPEED))
        self._draw_3d()

    def _release_3d(self, x, y):
        drag = self._drag
        self._drag = None
        if drag is None or drag["moved"]:
            return
        idx = self._pick_sticker(x, y)
        if idx is None:
            return
        if self._edit_locked():
            return
        self._paint_sticker(idx)

    def _right_click_3d(self, x, y):
        if self.busy or self.anim is not None:
            return
        idx = self._pick_sticker(x, y)
        if idx is None:
            return
        if self._edit_locked():
            return
        self._push_undo()
        face = idx // 9
        base = face * 9
        for i in range(base, base + 9):
            self.cube[i] = self.palette_face
        self._on_user_edit(
            f"已把 {FACE_CHARS[face]} 面 9 格整体刷成 {self.palette_face}"
            f"（{COLOR_CN[self.palette_face]}）。"
        )

    def _paint_sticker(self, idx):
        if self.busy or self.anim is not None:
            return
        if not self.var_edit_mode.get():
            return
        if self.cube[idx] == self.palette_face:
            return
        self._push_undo()
        self.cube[idx] = self.palette_face
        self._on_user_edit(
            f"已把 {FACE_CHARS[idx // 9]}{idx % 9 + 1} 刷成 "
            f"{self.palette_face}（{COLOR_CN[self.palette_face]}）。"
        )

    # ------------------------------------------------------------ 2D 校验图
    def _build_mini_items(self):
        self.mini_rects = {}
        for face in FACE_CHARS:
            bx, by = _mini_origin(face)
            fi = FACE_CHARS.index(face)
            for r in range(3):
                for c in range(3):
                    idx = fi * 9 + r * 3 + c
                    x0 = bx + c * MINI_CELL
                    y0 = by + r * MINI_CELL
                    self.mini_rects[idx] = self.canvas2d.create_rectangle(
                        x0, y0, x0 + MINI_CELL, y0 + MINI_CELL,
                        fill=COLOR_HEX["U"], outline=CELL_EDGE, width=1,
                        tags=("cellrect", "minicell"),
                    )

    def _render_mini(self):
        for idx, ch in enumerate(self.cube):
            self.canvas2d.itemconfigure(self.mini_rects[idx], fill=COLOR_HEX[ch])

    # ------------------------------------------------------------ 状态与按钮
    def _set_cube(self, cube):
        self.cube = list(cube)
        self.var_facelets.set("".join(self.cube))
        self._render_mini()
        self._draw_3d()
        self._refresh_status()

    def _refresh_status(self):
        s = "".join(self.cube)
        counts, counts_ok, centers_ok = analyze(s)
        rejected = s in self.rejected_states
        legal = counts_ok and centers_ok and not rejected
        self.legal = legal
        if legal:
            self.status_legal.config(text="状态：合法 ✓", fg=SUCCESS)
        else:
            self.status_legal.config(text="状态：非法 ✗", fg=DANGER)
        self.status_counts.config(
            text="颜色计数：" + " ".join(f"{f}{counts[f]}" for f in FACE_CHARS)
        )
        self._update_buttons()

    def _update_buttons(self):
        if not hasattr(self, "btn_solve"):
            return
        blocking = self.busy or self.playing or self.anim is not None
        can_solve = self.legal and not blocking
        self.btn_solve.state(["!disabled" if can_solve else "disabled"])

        for btn in (
            self.btn_random,
            self.btn_apply_scramble,
            self.btn_apply_facelets,
            self.btn_sync,
            self.btn_reset_solved,
        ):
            btn.state(["disabled" if blocking else "!disabled"])
        for entry in (self.entry_facelets, self.entry_scramble):
            entry.configure(state=("disabled" if blocking else "normal"))

        self.btn_undo.state(
            ["!disabled" if (self.undo_stack and not blocking) else "disabled"]
        )
        self.chk_edit.state(["disabled" if blocking else "!disabled"])

        has = bool(self.play_tokens) and self.play_start is not None and not self.busy
        n = len(self.play_tokens)
        animating = self.anim is not None
        self.btn_play_reset.state(
            ["!disabled" if has else "disabled"]
        )
        self.btn_prev.state(
            ["!disabled" if (has and self.play_pos > 0 and not animating and not self.playing) else "disabled"]
        )
        self.btn_next.state(
            ["!disabled" if (has and self.play_pos < n and not animating and not self.playing) else "disabled"]
        )
        self.btn_play.state(
            ["!disabled" if (has and n > 0 and not self.busy) else "disabled"]
        )
        self.btn_play.config(text="暂停" if self.playing else "自动播放")

    def _set_status_time(self, res):
        if res is None:
            self.status_time.config(text="求解耗时：—")
            return
        search = res.get("search_ms")
        wall = res.get("wall_ms")
        if search is not None and wall is not None:
            text = f"求解耗时：搜索 {search:.2f} ms · 进程 {wall:.1f} ms"
        elif wall is not None:
            text = f"求解耗时：进程 {wall:.1f} ms"
        else:
            text = "求解耗时：—"
        self.status_time.config(text=text)

    def _set_status_steps(self, steps):
        self.status_steps.config(text="步数：" + ("—" if steps is None else str(steps)))

    def _set_result(self, text):
        if not hasattr(self, "text_result"):
            return
        self.text_result.configure(state="normal")
        self.text_result.delete("1.0", "end")
        self.text_result.insert("1.0", text)
        self.text_result.configure(state="disabled")
        self.text_result.see("1.0")

    def _welcome_text(self):
        return "\n".join(
            [
                "就绪。",
                "",
                "· 左键拖动 3D 视图 = 转视角（松手保持），点“复位视角”回默认角度；",
                "· 涂色编辑默认关闭；勾选“✎ 编辑状态（手动录入魔方）”后，",
                "  左键点格 = 改这一格颜色，右键点面 = 整个面改色；",
                "· 误点可以用“撤销涂色”或 Ctrl+Z 回退；只想求解可直接“随机打乱并求解”。",
                "",
                f"solver.exe：{SOLVER_EXE}",
            ]
        )

    # ------------------------------------------------------------ 编辑
    def _select_palette(self, face):
        self.palette_face = face
        for f, ring in self.swatch_rings.items():
            self.palette_canvas.itemconfigure(
                ring, state=("normal" if f == face else "hidden")
            )

    def _on_user_edit(self, note=None):
        self._stop_playback(clear=True)
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None
        self._set_status_time(None)
        self._set_status_steps(None)
        self._set_cube(list(self.cube))
        if note is not None:
            self._set_result(note)

    def _on_facelets_changed(self, *args):
        if not hasattr(self, "lbl_entry_count"):
            return
        compact = "".join(self.var_facelets.get().split())
        self.lbl_entry_count.config(
            text=f"{len(compact)}/54",
            foreground=(DANGER if len(compact) != 54 else TEXT_DIM),
        )

    def _on_sync_entry(self):
        if self.busy:
            return
        self.var_facelets.set("".join(self.cube))
        self._set_result("已从 3D 视图生成 54 字符面片串。")

    def _on_apply_facelets(self):
        if self.busy:
            return
        raw = self.var_facelets.get()
        s = "".join(raw.split()).upper()
        if len(s) != 54:
            messagebox.showwarning(
                "面片串长度错误",
                f"需要 54 个字符（U/R/F/D/L/B），当前 {len(s)} 个。",
            )
            return
        bad = sorted({ch for ch in s if ch not in FACE_CHARS})
        if bad:
            messagebox.showwarning(
                "面片串含非法字符", "只允许 U R F D L B，发现：" + " ".join(bad)
            )
            return
        self._stop_playback(clear=True)
        self.undo_stack.clear()
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None
        self._set_status_time(None)
        self._set_status_steps(None)
        self._set_cube(list(s))
        counts, counts_ok, centers_ok = analyze(s)
        if not counts_ok:
            note = "已应用面片串，但颜色计数不合法（每色必须恰好 9 个），求解按钮已禁用。"
        elif not centers_ok:
            note = "已应用面片串，但中心块颜色不合标准（U R F D L B），求解按钮已禁用。"
        else:
            note = "已应用面片串。点击“求解”调用 solver.exe。"
        self._set_result(note)

    def _on_apply_scramble(self):
        if self.busy:
            return
        text = self.var_scramble.get().strip()
        if not text:
            messagebox.showinfo(
                "打乱公式", "请输入打乱公式，例如：R U F2 D' L B R2 U' F D2 L2 B'"
            )
            return
        try:
            moves = parse_scramble(text)
        except ValueError as exc:
            messagebox.showwarning("打乱公式无效", str(exc))
            return
        self._stop_playback(clear=True)
        self.undo_stack.clear()
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None
        self._set_status_time(None)
        self._set_status_steps(None)
        self._set_cube(apply_moves(list(SOLVED), moves))
        self.var_scramble.set(" ".join(MOVE_NAMES[mi] for mi in moves))
        self._set_result(
            f"已应用 {len(moves)} 步打乱。\n"
            "3D 视图与 2D 校验图已刷新。点“求解”调用同目录 solver.exe（--facelets）。"
        )

    def _on_random_solve(self):
        if self.busy or self.playing or self.anim is not None:
            return
        moves = random_scramble(20)
        self.var_scramble.set(" ".join(moves))
        self._on_apply_scramble()
        self._on_solve()

    def _on_reset_solved(self):
        if self.busy:
            return
        self._stop_playback(clear=True)
        self.undo_stack.clear()
        self.last_result = None
        self.last_search_ms = None
        self.last_steps = None
        self._set_status_time(None)
        self._set_status_steps(None)
        self._set_cube(list(SOLVED))
        self._set_result(
            "已复原到标准状态。拖动转视角；手动录入请先勾选“编辑状态”。"
        )

    def _on_copy_solution(self):
        if not self.play_tokens:
            messagebox.showinfo("复制解法", "当前没有可复制的解法，请先求解。")
            return
        text = " ".join(self.play_tokens)
        self.clipboard_clear()
        self.clipboard_append(text)
        messagebox.showinfo("已复制解法", text)

    # ------------------------------------------------------------ 求解
    def _on_solve(self):
        if self.busy or self.playing or self.anim is not None:
            return
        s = "".join(self.cube)
        counts, counts_ok, centers_ok = analyze(s)
        if not (counts_ok and centers_ok):
            messagebox.showwarning(
                "状态非法", "该状态不合法：请先修正（每色 9 个、中心块标准）。"
            )
            return
        self._refresh_solver_label()
        if not SOLVER_EXE.exists():
            self._show_missing_solver()
            return
        if s in self.rejected_states:
            messagebox.showwarning("状态不合法", "该状态不合法（不存在解），请修改。")
            return

        self._stop_playback(clear=True)
        self.busy = True
        self.last_result = None
        self._update_buttons()
        self._set_result(f"正在调用 solver.exe 求解…\n{len(s)} 字符面片串\n")
        self.status_time.config(text="求解耗时：计算中…")
        threading.Thread(target=self._solver_worker, args=(s,), daemon=True).start()
        self._poll_result()

    def _refresh_solver_label(self):
        exists = SOLVER_EXE.exists()
        if hasattr(self, "lbl_solver_status"):
            self.lbl_solver_status.config(
                text=("solver.exe：已找到" if exists else "solver.exe：未找到（请先编译）"),
                fg=(SUCCESS if exists else DANGER),
            )

    def _solver_worker(self, state_str):
        try:
            res = call_solver(state_str, mode="--facelets")
        except Exception as exc:
            res = {"kind": "error", "detail": repr(exc)}
        self.result_queue.put((state_str, res))

    def _poll_result(self):
        if not self.busy:
            return
        try:
            state_str, res = self.result_queue.get_nowait()
        except queue.Empty:
            try:
                self.after(40, self._poll_result)
            except tk.TclError:
                pass
            return
        self._finish_solve(state_str, res)

    def _finish_solve(self, state_str, res):
        self.busy = False
        kind = res.get("kind", "error")

        if kind == "ok":
            tokens = list(res.get("solution", "").split())
            move_indices = []
            local_ok = False
            try:
                move_indices = [move_index(t) for t in tokens]
                local_ok = "".join(apply_moves(state_str, move_indices)) == SOLVED
            except ValueError:
                local_ok = False
            self.rejected_states.discard(state_str)
            self.play_start = list(state_str)
            self.play_tokens = tokens
            self.play_move_indices = move_indices
            self.play_pos = 0
            self.playing = False
            self.last_result = res
            self.last_search_ms = res.get("search_ms")
            self.last_steps = len(tokens)
            self._set_cube(state_str)
            self._update_playback_ui()
            self._set_status_time(res)
            self._set_status_steps(len(tokens))
            lines = ["求解成功" if tokens else "已复原状态（无需转动）"]
            lines.append("解法: " + (" ".join(tokens) if tokens else "（无需转动）"))
            lines.append(f"步数: {len(tokens)}")
            if res.get("search_ms") is not None:
                lines.append(f"搜索耗时: {res['search_ms']:.2f} ms")
            if res.get("wall_ms") is not None:
                lines.append(f"进程总耗时: {res['wall_ms']:.1f} ms")
            if res.get("table_build_ms") is not None:
                lines.append(f"建表耗时: {res['table_build_ms']:.2f} ms")
            if res.get("nodes") is not None:
                lines.append(f"搜索节点: {res['nodes']}")
            lines.append(
                "本地面片校验: "
                + ("通过 ✓（按本界面的置换表逐步执行后已复原）" if local_ok
                   else "失败 ✗（本界面置换表与 solver 不一致，请报告）")
            )
            self._set_result("\n".join(lines))
            self._update_buttons()
            return

        if kind == "illegal":
            self.rejected_states.add(state_str)
            self._stop_playback(clear=True)
            self.last_result = res
            self.last_search_ms = None
            self.last_steps = None
            self._set_cube(state_str)
            self._set_status_time(None)
            self._set_status_steps(None)
            lines = ["该状态不合法（不存在解）", f"solver.exe 退出码: {res.get('rc', 2)}"]
            detail = (res.get("stderr") or "").strip() or (res.get("stdout") or "").strip()
            if detail:
                lines += ["", detail]
            self._set_result("\n".join(lines))
            self._update_buttons()
            return

        self.last_result = res
        self._set_status_time(None)
        self._set_status_steps(None)
        if kind == "missing":
            self._set_result(missing_solver_text())
        elif kind == "busy":
            self._set_result(
                "solver.exe 正被占用（可能另一个进程正在重新编译/覆盖它），"
                f"已自动重试 {res.get('attempts', 0)} 次仍未成功。\n\n"
                f"详情: {res.get('detail', '')}\n\n请稍等片刻，再点一次“求解”。"
            )
        elif kind == "timeout":
            self._set_result("求解超时，已放弃本次调用。请稍后重试。")
        else:
            self._set_result(f"调用 solver.exe 失败：\n{res.get('detail', '未知错误')}")
        self._refresh_solver_label()
        self._update_buttons()

    def _show_missing_solver(self):
        self._set_result(missing_solver_text())
        self._set_status_time(None)
        messagebox.showwarning(
            "未找到 solver.exe",
            "请先编译 solver.exe。\n\n"
            "编译命令（在本目录执行）：\n"
            + COMPILE_CMDS[0]
            + "\n\n编译产物需与 gui.py 放在同一目录：\n"
            + str(APP_DIR),
        )

    # ------------------------------------------------------------ 回放（3D 真转动）
    def _speed_factor(self):
        speeds = {
            "0.25x": 0.25,
            "0.5x": 0.5,
            "1x": 1.0,
            "2x": 2.0,
            "4x": 4.0,
            "8x": 8.0,
            "16x": 16.0,
        }
        return speeds.get(self.var_speed.get(), 1.0)

    def _is_immediate(self):
        return self.var_speed.get() == SPEED_IMMEDIATE

    def _interval_ms(self):
        if self._is_immediate():
            return 0
        return max(40, int(900 / self._speed_factor()))

    def _anim_duration(self):
        if self._is_immediate():
            return 0
        return max(24, min(260, int(self._interval_ms() * 0.65)))

    def _finish_immediately(self):
        """“立即完成”：不做逐帧动画，直接把整段解法应用到最终状态。"""
        if self.play_start is None:
            return
        self._stop_play_timer()
        self._cancel_anim()
        self.playing = False
        self.play_pos = len(self.play_tokens)
        self._set_cube(apply_moves(self.play_start, self.play_move_indices))
        self._set_status_steps(len(self.play_tokens))
        self._update_playback_ui()
        self._status_tip("立即完成：已到达最终状态")

    def _on_speed_changed(self, _event=None):
        if self._is_immediate():
            if self.play_start is not None:
                self._finish_immediately()
            return
        # 播放中改速度：若当前没有动画在跑，立即按新间隔重排下一次
        if self.playing and self.anim is None:
            self._stop_play_timer()
            self._schedule_next()

    def _stop_play_timer(self):
        if self.play_timer is not None:
            try:
                self.after_cancel(self.play_timer)
            except Exception:
                pass
            self.play_timer = None

    def _cancel_anim(self):
        if self.anim_timer is not None:
            try:
                self.after_cancel(self.anim_timer)
            except Exception:
                pass
            self.anim_timer = None
        self.anim = None

    def _stop_playback(self, clear=True):
        self._stop_play_timer()
        self._cancel_anim()
        self.playing = False
        if clear:
            self.play_start = None
            self.play_tokens = []
            self.play_move_indices = []
            self.play_pos = 0
        if hasattr(self, "lbl_move"):
            self._update_playback_ui()
            self._draw_3d()

    def _play_reset(self):
        if self.play_start is None:
            return
        self._stop_play_timer()
        self._cancel_anim()
        self.playing = False
        self.play_pos = 0
        self._set_cube(list(self.play_start))
        self._update_playback_ui()

    def _step_forward(self):
        if self.play_start is None or self.anim is not None:
            return
        if self.play_pos >= len(self.play_tokens):
            return
        mi = self.play_move_indices[self.play_pos]
        before = self.play_pos

        def done():
            self.play_pos = before + 1
            self._set_cube(
                apply_moves(self.play_start, self.play_move_indices[: self.play_pos])
            )
            self._update_playback_ui()
            if self.playing:
                self._schedule_next()

        if self._is_immediate():
            self.play_pos = before + 1
            self._set_cube(
                apply_moves(self.play_start, self.play_move_indices[: self.play_pos])
            )
            self._update_playback_ui()
            return
        self._animate_move(mi, +1, done)

    def _step_back(self):
        if self.play_start is None or self.anim is not None:
            return
        if self.play_pos <= 0:
            return
        before = self.play_pos
        mi = self.play_move_indices[before - 1]

        def done():
            self.play_pos = before - 1
            self._set_cube(
                apply_moves(self.play_start, self.play_move_indices[: self.play_pos])
            )
            self._update_playback_ui()

        if self._is_immediate():
            self.play_pos = before - 1
            self._set_cube(
                apply_moves(self.play_start, self.play_move_indices[: self.play_pos])
            )
            self._update_playback_ui()
            return
        self._animate_move(mi, -1, done)

    def _toggle_play(self):
        if self.play_start is None or not self.play_tokens:
            return
        if self.playing:
            self.playing = False
            self._stop_play_timer()
            self._update_playback_ui()
            return
        if self.anim is not None:
            return
        if self._is_immediate():
            self._finish_immediately()
            return
        if self.play_pos >= len(self.play_tokens):
            self._play_reset()
        self.playing = True
        self._update_playback_ui()
        self._play_next()

    def _play_next(self):
        self.play_timer = None
        if not self.playing or self.anim is not None:
            return
        if self._is_immediate():
            self._finish_immediately()
            return
        if self.play_pos >= len(self.play_tokens):
            self.playing = False
            self._update_playback_ui()
            return
        self._step_forward()

    def _schedule_next(self):
        if not self.playing:
            return
        delay = max(0, self._interval_ms() - self.anim_last_ms)
        self.play_timer = self.after(delay, self._play_next)

    def _animate_move(self, mi, direction, on_done):
        duration = self._anim_duration()
        if self._is_immediate() or duration <= 0:
            # 高倍速/立即完成：允许直接跳到该步结束态，避免 UI 卡顿
            on_done()
            return
        face = mi // 3
        total = _move_total_angle(mi)
        if direction < 0:
            total = -total
        self.anim = {
            "axis": FACE_AXIS[face],
            "sign": FACE_LAYER[face],
            "angle": 0.0,
            "total": total,
            "t0": time.perf_counter(),
            "duration": duration,
            "on_done": on_done,
        }
        self.anim_last_ms = self.anim["duration"]
        self._update_buttons()
        self._anim_tick()

    def _anim_tick(self):
        anim = self.anim
        if anim is None:
            return
        elapsed = (time.perf_counter() - anim["t0"]) * 1000.0
        t = min(1.0, elapsed / anim["duration"])
        ease = 1.0 - (1.0 - t) ** 3  # ease-out cubic（Apple 的 ease-out 节奏）
        anim["angle"] = anim["total"] * ease
        self._draw_3d()
        if t < 1.0:
            self.anim_timer = self.after(16, self._anim_tick)
        else:
            self.anim = None
            self.anim_timer = None
            callback = anim["on_done"]
            callback()

    def _update_playback_ui(self):
        if not hasattr(self, "lbl_move"):
            return
        n = len(self.play_tokens)
        if self.play_start is None:
            move_text = "—"
            progress = "尚未求解"
            hint = "先点“求解”，然后可逐步回放。"
        elif n == 0:
            move_text = "✓"
            progress = "0 步 · 无需转动"
            hint = "该状态已复原。"
        elif self.play_pos >= n:
            move_text = "✓"
            progress = f"第 {n} / {n} 步 · 完成"
            hint = (
                "立即完成：已到达最终状态"
                if self._is_immediate()
                else "回放完成，3D 已复原。"
            )
        else:
            token = self.play_tokens[self.play_pos]
            move_text = token
            progress = f"第 {self.play_pos} / {n} 步"
            hint = f"下一步 {token} · 3D 会转动 {token[0]} 面"
        self.lbl_move.config(text=move_text)
        self.lbl_progress.config(text=progress)
        self.lbl_play_hint.config(text=hint)
        self._update_buttons()

    def _on_close(self):
        self._stop_play_timer()
        self._cancel_anim()
        self.destroy()


# =============================================================================
# 6. 自检 / 冒烟测试
# =============================================================================
def _apply_n(state, mi, n):
    out = list(state)
    for _ in range(n):
        out = apply_move(out, mi)
    return out


def self_test():
    import math

    print("gui.py self-test")
    print(f"  python : {sys.version.split()[0]}")
    print(f"  tk     : {tk.TkVersion}")
    print(f"  app dir: {APP_DIR}")
    print(f"  solver : {SOLVER_EXE} ({'found' if SOLVER_EXE.exists() else 'MISSING'})")
    print()

    failures = []
    checks = 0

    def check(name, cond, detail=""):
        nonlocal checks
        checks += 1
        ok = bool(cond)
        suffix = f"  ({detail})" if detail else ""
        print(f"[{'PASS' if ok else 'FAIL'}] {name}{suffix}")
        if not ok:
            failures.append(name)

    # ---- 1. 面片置换表性质 ------------------------------------------------
    inv = [(mi // 3) * 3 + (2 - mi % 3) for mi in range(18)]
    check(
        "1. 18 valid facelet permutations generated",
        len(MOVES) == 18
        and all(len(p) == 54 and sorted(p) == list(range(54)) for p in MOVES),
    )
    check(
        "2. every single move changes the solved state",
        all("".join(apply_move(SOLVED, mi)) != SOLVED for mi in range(18)),
    )
    check(
        "3. move + inverse restores solved (18/18)",
        all(
            "".join(apply_move(apply_move(SOLVED, mi), inv[mi])) == SOLVED
            for mi in range(18)
        ),
    )
    check(
        "4. four quarter turns restore solved (18/18)",
        all("".join(_apply_n(SOLVED, mi, 4)) == SOLVED for mi in range(18)),
    )
    random.seed(20261203)
    ok_counts = True
    for _ in range(200):
        moves = [move_index(t) for t in random_scramble(20)]
        state = apply_moves(list(SOLVED), moves)
        counts, counts_ok, centers_ok = analyze(state)
        ok_counts = ok_counts and counts_ok and centers_ok
    check("5. colour counts/centres preserved by 200 random scrambles", ok_counts)

    try:
        sys.path.insert(0, str(APP_DIR))
        import facelet_cube  # noqa: F401

        same = all(list(MOVES[i]) == list(facelet_cube.MOVES[i]) for i in range(18))
        check("6. move tables identical to independent facelet_cube.py", same)
    except Exception as exc:
        print(f"[SKIP] 6. facelet_cube.py cross-check ({exc})")

    # ---- 2. 与 solver.exe 的端到端验证 ------------------------------------
    scrambles = [
        "R U F2 D' L B R2 U' F D2 L2 B'",
        "U2 R' F2 L D B' R2 U F' D2 L2 B2 R U' F D' L2 B R' U2",
    ]
    if SOLVER_EXE.exists():
        for i, scr in enumerate(scrambles, 1):
            state = scramble_facelets(scr)
            res = call_solver(state, mode="--facelets")
            if res.get("kind") != "ok":
                check(f"7.{i} solver.exe solves scramble via --facelets", False, res.get("kind"))
                continue
            try:
                sol = [move_index(t) for t in res["solution"].split()]
            except ValueError as exc:
                check(f"7.{i} solver.exe solves scramble via --facelets", False, str(exc))
                continue
            check(
                f"7.{i} solver.exe --facelets solution replays to solved",
                "".join(apply_moves(state, sol)) == SOLVED,
                f"{len(sol)} moves",
            )
            res2 = call_solver(scr, mode="--scramble")
            ok2 = False
            if res2.get("kind") == "ok":
                try:
                    sol2 = [move_index(t) for t in res2["solution"].split()]
                    ok2 = "".join(apply_moves(state, sol2)) == SOLVED
                except ValueError:
                    ok2 = False
            check(
                f"8.{i} --scramble model agrees with local scramble",
                ok2,
                "solver --scramble solution solves locally-built state",
            )

        bad = list(SOLVED)
        bad[8], bad[9], bad[20] = SOLVED[9], SOLVED[20], SOLVED[8]
        res = call_solver("".join(bad), mode="--facelets")
        check(
            "9. single corner twist -> exit code 2 (illegal state)",
            res.get("kind") == "illegal" and res.get("rc") == 2,
            (res.get("stderr") or "").strip().splitlines()[:1],
        )
    else:
        print("[SKIP] 7-9. solver.exe not found")

    # ---- 3. GUI 构造、编辑、求解、回放 ------------------------------------
    app = None

    class WheelEvent:
        def __init__(self, delta):
            self.delta = delta

    def pump_until(predicate, timeout=15.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            app.update()
            if predicate():
                return True
            time.sleep(0.01)
        app.update()
        return predicate()

    try:
        app = App()
        app.withdraw()
        app.update_idletasks()
        check("10. window title is as required", app.title() == "mZip 无关，是魔方求解器 GUI")
        check(
            "11. 2D mini map draws exactly 54 facelet cells",
            len(app.canvas2d.find_withtag("cellrect")) == 54,
        )
        check("12. facelet entry synced to SOLVED", app.var_facelets.get() == SOLVED)
        check(
            "13. solved state legal, solve button enabled",
            app.legal and not app.btn_solve.instate(["disabled"]),
        )

        app.cube[0] = "R"
        app._on_user_edit()
        check(
            "14. wrong colour counts -> illegal + solve disabled",
            (not app.legal)
            and app.btn_solve.instate(["disabled"])
            and "非法" in app.status_legal.cget("text"),
        )

        app._on_reset_solved()
        check(
            "15. reset to solved -> legal, solve enabled",
            app.legal and not app.btn_solve.instate(["disabled"]),
        )

        app.var_scramble.set("R U F2 D' L B R2 U' F D2 L2 B'")
        app._on_apply_scramble()
        scr_state = app.var_facelets.get()
        check(
            "16. scramble applied -> 54-char facelet string",
            len(scr_state) == 54 and scr_state != SOLVED,
        )

        if SOLVER_EXE.exists():
            app._on_solve()
            deadline = time.time() + 120
            while app.busy and time.time() < deadline:
                app.update()
                time.sleep(0.01)
            app.update()
            res = app.last_result or {}
            check(
                "17. GUI solve via subprocess returned ok",
                res.get("kind") == "ok" and res.get("rc") == 0,
                res.get("kind"),
            )
            n = len(app.play_tokens)
            check("18. playback has >= 1 move", n > 0, f"{n} moves")

            # 回放第一步：3D 必须在真的旋转，而不是只高亮
            app._step_forward()
            app.update()
            time.sleep(0.05)
            app.update()
            turning = (
                app.anim is not None
                and app.anim["angle"] != 0.0
                and len(app.canvas3d.find_withtag("poly3d")) > 0
            )
            check(
                "19. playback animates real 3D layer rotation (mid-move angle)",
                turning,
                f"angle={0.0 if app.anim is None else round(app.anim['angle'], 1)}",
            )
            pump_until(lambda: app.anim is None, 5.0)

            # 逐步走完整个解法
            ok_steps = True
            guard = 0
            while app.play_pos < n and guard < n + 2:
                guard += 1
                before = app.play_pos
                app._step_forward()
                if not pump_until(
                    lambda: app.anim is None and app.play_pos == before + 1, 5.0
                ):
                    ok_steps = False
                    break
            check(
                "20. full playback returns 3D cube to solved",
                ok_steps and "".join(app.cube) == SOLVED,
            )

            # 3D 模型与 2D 校验图一致：54 个面片各出现一次 + 2D 填色一致
            outer = set()
            for f in app._cubie_faces(inset=0.94):
                if f["facelet"] is not None:
                    outer.add(f["facelet"])
            mini_ok = all(
                app.canvas2d.itemcget(app.mini_rects[idx], "fill").lower()
                == COLOR_HEX[app.cube[idx]].lower()
                for idx in range(54)
            )
            check(
                "21. 3D model covers all 54 facelets once and matches 2D map",
                outer == set(range(54)) and mini_ok and "".join(app.cube) == SOLVED,
            )
            check(
                "22. status bar shows solve time and step count",
                "—" not in app.status_time.cget("text")
                and "—" not in app.status_steps.cget("text"),
            )

            twist = list(SOLVED)
            twist[8], twist[9], twist[20] = SOLVED[9], SOLVED[20], SOLVED[8]
            app._set_cube(twist)
            app._on_solve()
            deadline = time.time() + 60
            while app.busy and time.time() < deadline:
                app.update()
                time.sleep(0.01)
            app.update()
            res2 = app.last_result or {}
            shown = app.text_result.get("1.0", "end")
            check(
                "23. illegal state -> GUI says 该状态不合法（不存在解）",
                res2.get("kind") == "illegal"
                and "该状态不合法（不存在解）" in shown
                and app.btn_solve.instate(["disabled"]),
                res2.get("kind"),
            )
            app._on_reset_solved()
        else:
            print("[SKIP] 17-23. solver.exe not found")

        pasted = scramble_facelets("F R U' B2 D L2")
        app.var_facelets.set(pasted)
        app._on_apply_facelets()
        check(
            "24. pasted 54-char facelet string backfills the 3D/2D view",
            "".join(app.cube) == pasted,
        )

        # ---- 布局稳定性（fix-layout-shift 回归检查）------------------------
        app.update_idletasks()
        bar_h0 = app.status_bar.winfo_reqheight()
        legal_w0 = app.status_legal.master.winfo_reqwidth()
        time_w0 = app.status_time.master.winfo_reqwidth()
        steps_w0 = app.status_steps.master.winfo_reqwidth()
        app.status_time.config(text="求解耗时：搜索 12345.67 ms · 进程 123456.7 ms")
        app.status_legal.config(text="状态：非法 ✗")
        app.update_idletasks()
        check(
            "25. status bar fixed (height + cell widths) while text changes",
            app.status_bar.winfo_reqheight() == bar_h0 == 34
            and app.status_legal.master.winfo_reqwidth() == legal_w0
            and app.status_time.master.winfo_reqwidth() == time_w0
            and app.status_steps.master.winfo_reqwidth() == steps_w0,
            f"h={app.status_bar.winfo_reqheight()}",
        )
        app.status_time.config(text="求解耗时：—")
        app.status_legal.config(text="状态：合法 ✓")

        win_w0, win_h0 = app.winfo_reqwidth(), app.winfo_reqheight()
        app._set_result("布局稳定性测试 " * 200)
        app.update_idletasks()
        check(
            "26. window requested size unchanged by long result text",
            (app.winfo_reqwidth(), app.winfo_reqheight()) == (win_w0, win_h0),
            f"{win_w0}x{win_h0}",
        )
        app._set_result("已恢复默认结果区文本。")

        swatch_before = app.palette_canvas.bbox("sw_U")
        app._select_palette("R")
        app.update_idletasks()
        swatch_after = app.palette_canvas.bbox("sw_U")
        app._select_palette("U")
        check(
            "27. palette swatches do not move when selection changes",
            swatch_before == swatch_after and swatch_before is not None,
            f"bbox={swatch_before}",
        )

        move_geo0 = (app.lbl_move.winfo_reqwidth(), app.lbl_move.winfo_reqheight())
        app.lbl_move.config(text="R2")
        app.update_idletasks()
        move_geo1 = (app.lbl_move.winfo_reqwidth(), app.lbl_move.winfo_reqheight())
        app.lbl_move.config(text="—")
        check(
            "28. move label box fixed when the token changes",
            move_geo0 == move_geo1,
            f"{move_geo0}",
        )

        # ---- 4. 3D 渲染 / 排序 / 拾取 / 拖动阈值（v2 新增）----------------
        app._on_reset_solved()
        app._reset_view()

        # 29. 任意 yaw/pitch：27 cubies × 6 面都能生成 4 点多边形
        views = [
            (yaw, pitch)
            for yaw in range(-180, 181, 30)
            for pitch in (-80, -60, -30, 0, 30, 60, 80)
        ]
        proj_ok = len(views) == 91
        min_visible = 10 ** 9
        for yaw, pitch in views:
            faces = app._cubie_faces(yaw, pitch, inset=0.94)
            if len(faces) != 162:
                proj_ok = False
                break
            for f in faces:
                if len(f["pts"]) != 4 or not all(
                    math.isfinite(p[0]) and math.isfinite(p[1]) for p in f["pts"]
                ):
                    proj_ok = False
                    break
                if not math.isfinite(f["depth"]):
                    proj_ok = False
                    break
            if not proj_ok:
                break
            visible = sum(
                1 for f in faces if f["front"] and f["facelet"] is not None
            )
            min_visible = min(min_visible, visible)
        check(
            "29. 3D projection: 27 cubies x 6 faces across 91 views",
            proj_ok and min_visible > 0,
            f"views={len(views)} min_visible={min_visible}",
        )

        # 30. 正面视角：画家算法把后层画在前层之前（远 -> 近）
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        faces = app._cubie_faces(0.0, 0.0, inset=0.94)
        ordered = sorted(faces, key=lambda f: -f["depth"])
        monotonic = all(
            ordered[i]["depth"] >= ordered[i + 1]["depth"] - 1e-9
            for i in range(len(ordered) - 1)
        )
        back_idx = [i for i, f in enumerate(ordered) if f["pos"][2] == -1]
        front_idx = [i for i, f in enumerate(ordered) if f["pos"][2] == 1]
        check(
            "30. painter order: back layer drawn before front layer (front view)",
            monotonic and max(back_idx) < min(front_idx) and len(front_idx) > 0,
            f"max_back={max(back_idx)} min_front={min(front_idx)}",
        )

        # 31. 已知像素拾取：正面视角画布中心 -> F 面中心格（编号 22 = F5）
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        picked = app._pick_sticker(VIEW_W // 2, VIEW_H // 2)
        check(
            "31. picking: centre pixel at front view -> F5 (facelet 22)",
            picked == 22,
            f"picked={picked}",
        )

        # 32. 默认视角：三个可见面中心格投影点都能拾取回自己
        app._reset_view()
        round_ok = True
        for idx in (4, 13, 22):
            pt = app._sticker_center_screen(idx)
            if pt is None:
                round_ok = False
                break
            got = app._pick_sticker(int(round(pt[0])), int(round(pt[1])))
            if got != idx:
                round_ok = False
                break
        check("32. picking: projected sticker centres pick themselves", round_ok)

        # 33. 拖动阈值 3px -> 点击涂色（不旋转；需先进入编辑状态）
        app._on_reset_solved()
        app._reset_view()
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        app.var_edit_mode.set(True)
        app._on_edit_mode_changed()
        app._select_palette("R")
        yaw0 = app.yaw
        cx, cy = VIEW_W // 2, VIEW_H // 2
        app._press_3d(cx, cy)
        app._motion_3d(cx + 3, cy)
        app._release_3d(cx + 3, cy)
        check(
            "33. 3px drag = click paint (no orbit)",
            app.cube[22] == "R" and abs(app.yaw - yaw0) < 1e-9,
            f"cube22={app.cube[22]}",
        )

        # 34. 拖动阈值 30px -> 旋转视角（不上色）
        app._on_reset_solved()
        app._reset_view()
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        yaw0 = app.yaw
        app._press_3d(cx, cy)
        app._motion_3d(cx + 30, cy)
        app._release_3d(cx + 30, cy)
        check(
            "34. 30px drag = orbit rotate (no paint)",
            abs(app.yaw - yaw0) > 1.0 and "".join(app.cube) == SOLVED,
            f"yaw={app.yaw:.1f}",
        )

        # 35. 复位视角
        app.yaw = 123.0
        app.pitch = 45.0
        app._draw_3d()
        app._reset_view()
        check(
            "35. reset view restores default yaw/pitch",
            abs(app.yaw - DEFAULT_YAW) < 1e-9
            and abs(app.pitch - DEFAULT_PITCH) < 1e-9
            and len(app.canvas3d.find_withtag("poly3d")) > 0,
        )

        # 36. 右键整面填充：正面视角右键 -> F 面 9 格全部变成当前颜色
        app._on_reset_solved()
        app._reset_view()
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        app.var_edit_mode.set(True)
        app._on_edit_mode_changed()
        app._select_palette("D")
        app._right_click_3d(VIEW_W // 2, VIEW_H // 2)
        check(
            "36. right-click fills the whole face with selected colour",
            app.cube[18:27] == ["D"] * 9,
            f"F={''.join(app.cube[18:27])}",
        )
        app._on_reset_solved()
        app._select_palette("U")
        app._reset_view()

        # 37. 默认视角能看到 U/F/R 三面（每面 9 个贴纸，共 27 个）
        visible_count = {}
        for f in app._cubie_faces():
            if f["front"] and f["facelet"] is not None:
                face = f["facelet"] // 9
                visible_count[face] = visible_count.get(face, 0) + 1
        check(
            "37. default view shows exactly U/F/R faces (27 stickers)",
            visible_count == {0: 9, 1: 9, 2: 9},
            "visible=" + str({FACE_CHARS[k]: v for k, v in visible_count.items()}),
        )

        # ---- 5. 编辑状态 / 撤销 / 倍速（v3 新增）--------------------------
        # 38. 默认未勾选：点击不涂色，状态栏出现锁定提示
        app.var_edit_mode.set(False)
        app._on_edit_mode_changed()
        app._on_reset_solved()
        app._reset_view()
        app.yaw = 0.0
        app.pitch = 0.0
        app._draw_3d()
        before_state = "".join(app.cube)
        cx, cy = VIEW_W // 2, VIEW_H // 2
        app._press_3d(cx, cy)
        app._motion_3d(cx + 3, cy)
        app._release_3d(cx + 3, cy)
        check(
            "38. edit mode off by default: click does not paint + locked tip",
            "".join(app.cube) == before_state
            and "锁定" in app.status_tip.cget("text")
            and not app.var_edit_mode.get(),
            f"tip={app.status_tip.cget('text')}",
        )

        # 39. 勾选后可涂色；撤销恢复到涂色前
        app.var_edit_mode.set(True)
        app._on_edit_mode_changed()
        app._select_palette("R")
        app._paint_sticker(22)
        painted = app.cube[22] == "R"
        app._on_undo()
        check(
            "39. edit mode on -> paint, then undo restores previous state",
            painted and app.cube[22] == "F" and "".join(app.cube) == SOLVED,
            f"cube22={app.cube[22]}",
        )

        # 40. 撤销栈至少 20 步：连改 20 格后全部撤销
        app._on_reset_solved()
        app.var_edit_mode.set(True)
        app._on_edit_mode_changed()
        app._select_palette("R")
        targets = list(range(0, 9)) + list(range(18, 29))  # 20 个原本不是 R 的格子
        for idx in targets:
            app._paint_sticker(idx)
        depth_ok = len(app.undo_stack) >= 20
        for _ in range(len(targets)):
            app._on_undo()
        check(
            "40. undo stack rolls back 20 paint steps to the original state",
            depth_ok and "".join(app.cube) == SOLVED and not app.undo_stack,
            f"depth={len(targets)}",
        )

        # 41. 右键整面填充同样受编辑状态开关控制
        app._on_reset_solved()
        app.var_edit_mode.set(False)
        app._on_edit_mode_changed()
        app._select_palette("D")
        app._right_click_3d(cx, cy)
        locked_ok = (
            "".join(app.cube) == SOLVED
            and "锁定" in app.status_tip.cget("text")
        )
        app.var_edit_mode.set(True)
        app._on_edit_mode_changed()
        app._right_click_3d(cx, cy)
        filled_ok = app.cube[18:27] == ["D"] * 9
        check(
            "41. right-click face fill respects the edit-state switch",
            locked_ok and filled_ok,
            f"F={''.join(app.cube[18:27])}",
        )
        app._on_reset_solved()
        app.var_edit_mode.set(False)
        app._on_edit_mode_changed()
        app._select_palette("U")

        # 42. 倍速 8 档 + “立即完成”
        app.var_scramble.set("R U F2 D' L B R2 U' F D2 L2 B'")
        app._on_apply_scramble()
        app._on_solve()
        deadline = time.time() + 120
        while app.busy and time.time() < deadline:
            app.update()
            time.sleep(0.01)
        app.update()
        n2 = len(app.play_tokens)
        values = list(app.cbo_speed.cget("values"))
        speed_ok = (
            len(values) == 8
            and "8x" in values
            and "16x" in values
            and SPEED_IMMEDIATE in values
        )
        app.var_speed.set("16x")
        d16 = app._anim_duration()
        app.var_speed.set("1x")
        d1 = app._anim_duration()
        app._play_reset()
        app.var_speed.set(SPEED_IMMEDIATE)
        app._on_speed_changed()
        immediate_ok = (
            "".join(app.cube) == SOLVED
            and app.play_pos == n2
            and str(n2) in app.status_steps.cget("text")
        )
        check(
            "42. speed list has 8 options; 立即完成 jumps to final state",
            speed_ok and d16 < d1 and immediate_ok,
            f"values={len(values)} d16={d16} d1={d1}",
        )
        app.var_speed.set("1x")

        # ---- 6. 滚轮缩放（v4 新增）--------------------------------------
        app._reset_view()
        app.update_idletasks()
        zoom0 = app.zoom
        init_f5 = app._sticker_center_screen(22)
        for _ in range(60):
            app._on_mousewheel(WheelEvent(120))
        up_zoom = app.zoom
        up_ok = up_zoom > zoom0 and abs(up_zoom - ZOOM_MAX) < 1e-9
        for _ in range(120):
            app._on_mousewheel(WheelEvent(-120))
        down_zoom = app.zoom
        down_ok = down_zoom < zoom0 and abs(down_zoom - ZOOM_MIN) < 1e-9
        check(
            "43. wheel up/down zooms and clamps at both limits",
            up_ok and down_ok,
            f"up={up_zoom:.2f} down={down_zoom:.2f}",
        )

        def faces_valid(zoom):
            app.zoom = zoom
            app._draw_3d()
            faces = app._cubie_faces(inset=0.94)
            if len(faces) != 162:
                return False
            for f in faces:
                xs = [p[0] for p in f["pts"]]
                ys = [p[1] for p in f["pts"]]
                if not all(math.isfinite(v) for v in xs + ys):
                    return False
                # 投影后不能退化成一点
                if max(xs) - min(xs) < 1e-6 and max(ys) - min(ys) < 1e-6:
                    return False
            return True

        check(
            "44. all 162 faces finite & non-degenerate at min/default/max zoom",
            all(faces_valid(z) for z in (ZOOM_MIN, DEFAULT_ZOOM, ZOOM_MAX)),
        )

        pick_ok = True
        for z in (DEFAULT_ZOOM, ZOOM_MAX, ZOOM_MIN):
            app.zoom = z
            app._draw_3d()
            pt = app._sticker_center_screen(22)
            if pt is None:
                pick_ok = False
                break
            got = app._pick_sticker(int(round(pt[0])), int(round(pt[1])))
            if got != 22:
                pick_ok = False
                break
        check(
            "45. picking F5 stays correct at default/max/min zoom",
            pick_ok,
            "F5 projected centre pick",
        )

        app.zoom = ZOOM_MAX
        app.yaw = 123.0
        app.pitch = 45.0
        app._draw_3d()
        app._reset_view()
        reset_f5 = app._sticker_center_screen(22)
        same_render = (
            init_f5 is not None
            and reset_f5 is not None
            and abs(reset_f5[0] - init_f5[0]) < 1e-6
            and abs(reset_f5[1] - init_f5[1]) < 1e-6
        )
        check(
            "46. reset view restores yaw/pitch/zoom and initial framing",
            abs(app.zoom - DEFAULT_ZOOM) < 1e-9
            and abs(app.yaw - DEFAULT_YAW) < 1e-9
            and abs(app.pitch - DEFAULT_PITCH) < 1e-9
            and same_render,
            f"zoom={app.zoom:.2f}",
        )
    except tk.TclError as exc:
        print(f"[SKIP] 10-46. GUI tests skipped: {exc}")
    finally:
        if app is not None:
            try:
                app._stop_play_timer()
                app._cancel_anim()
                app.destroy()
            except Exception:
                pass

    print()
    total = checks
    if failures:
        print(f"RESULT: {len(failures)} failed / {total} checks")
        for name in failures:
            print(f"  FAILED: {name}")
        return 1
    print(f"RESULT: all {total} checks passed")
    return 0


def smoke_test():
    """真实启动窗口：打乱 -> 求解 -> 3D 逐动转完 -> 自动退出。"""
    if not SOLVER_EXE.exists():
        print("SMOKE SKIP: solver.exe not found (GUI still starts)")
        return 0
    app = App()
    app.smoke_rc = 1
    app.var_scramble.set("R U F2 D' L B R2 U' F D2 L2 B'")

    def start():
        app._on_apply_scramble()
        app._on_solve()
        app.after(100, wait)

    def wait():
        if app.busy:
            app.after(50, wait)
            return
        res = app.last_result or {}
        if res.get("kind") != "ok":
            print(f"SMOKE FAIL: solve result={res.get('kind')!r}")
            app.after(100, app.quit)
            return

        def step():
            if app.anim is not None:
                app.after(30, step)
                return
            if app.play_pos < len(app.play_tokens):
                app._step_forward()
                app.after(30, step)
                return
            ok = "".join(app.cube) == SOLVED
            polygons = len(app.canvas3d.find_withtag("poly3d"))
            print(
                f"SMOKE: moves={len(app.play_tokens)} solved_after_replay={ok} "
                f"3d_polygons={polygons} entry_len={len(app.var_facelets.get())}"
            )
            app.smoke_rc = 0 if (ok and polygons > 0) else 1
            app.after(400, app.quit)

        app.after(100, step)

    app.after(250, start)
    app.after(90000, lambda: (print("SMOKE FAIL: timeout"), app.quit()))
    app.mainloop()
    rc = app.smoke_rc
    try:
        app._stop_play_timer()
        app._cancel_anim()
        app.destroy()
    except Exception:
        pass
    print("SMOKE OK" if rc == 0 else "SMOKE FAIL")
    return rc


# =============================================================================
# 7. 入口
# =============================================================================
def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--help" in argv or "-h" in argv:
        print(__doc__)
        print("用法：python gui.py [--self-test | --smoke | --help]")
        return 0
    if "--self-test" in argv:
        return self_test()
    if "--smoke" in argv:
        return smoke_test()
    try:
        app = App()
    except tk.TclError as exc:
        print(f"无法启动图形界面：{exc}")
        return 1
    app.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
