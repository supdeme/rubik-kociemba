"""Pure-Python Kociemba two-phase Rubik's cube solver.

This is the primary deliverable for the Python-only environment.  It uses
numpy only during table construction; the search itself uses Python bytes /
lists so that no compiled extension is required.

Run:
    python solver.py --self-test
    python solver.py --scramble "R U2 F' ..."
    python solver.py --facelets "UUUUUUUUU..."
    python solver.py                 # quick built-in benchmark
    python bench.py 1000             # full benchmark (independent verifier)
"""

from __future__ import annotations

import argparse
import math
import os
import random
import statistics
import sys
import time
from array import array

try:
    import numpy as np
except Exception:  # pragma: no cover
    np = None


# ---------------------------------------------------------------------------
# 1. Basic definitions: faces, cubie names, facelet order
# ---------------------------------------------------------------------------

FACE_CHARS = "URFDLB"
SOLVED_FACELETS = "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"
U, R, F, D, L, B = 0, 1, 2, 3, 4, 5

# Standard Kociemba corner facelet triples (0-based facelet indices).
CORNER_FACELET = (
    (8, 9, 20),    # URF: U9 R1 F3
    (6, 18, 38),   # UFL: U7 F1 L3
    (0, 36, 47),   # ULB: U1 L1 B3
    (2, 45, 11),   # UBR: U3 B1 R3
    (29, 26, 15),  # DFR: D3 F9 R7
    (27, 44, 24),  # DLF: D1 L9 F7
    (33, 53, 42),  # DBL: D7 B9 L7
    (35, 17, 51),  # DRB: D9 R9 B7
)

EDGE_FACELET = (
    (5, 10),   # UR: U6 R2
    (7, 19),   # UF: U8 F2
    (3, 37),   # UL: U4 L2
    (1, 46),   # UB: U2 B2
    (32, 16),  # DR: D6 R8
    (28, 25),  # DF: D2 F8
    (30, 43),  # DL: D4 L8
    (34, 52),  # DB: D8 B8
    (23, 12),  # FR: F6 R4
    (21, 41),  # FL: F4 L6
    (50, 39),  # BL: B6 L4
    (48, 14),  # BR: B4 R6
)

CORNER_COLOR = (
    ("U", "R", "F"), ("U", "F", "L"), ("U", "L", "B"), ("U", "B", "R"),
    ("D", "F", "R"), ("D", "L", "F"), ("D", "B", "L"), ("D", "R", "B"),
)
EDGE_COLOR = (
    ("U", "R"), ("U", "F"), ("U", "L"), ("U", "B"),
    ("D", "R"), ("D", "F"), ("D", "L"), ("D", "B"),
    ("F", "R"), ("F", "L"), ("B", "L"), ("B", "R"),
)

# 18 moves: face*3 + (power-1), power 1=clockwise, 2=half, 3=counter-clockwise.
MOVE_NAMES = [
    face + suffix
    for face in FACE_CHARS
    for suffix in ("", "2", "'")
]
PHASE2_MOVES = (0, 1, 2, 9, 10, 11, 4, 7, 13, 16)  # U U2 U' D D2 D' R2 F2 L2 B2


def is_opposite_face(a, b):
    if a < 0 or b < 0:
        return False
    return (a, b) in ((U, D), (D, U), (R, L), (L, R), (F, B), (B, F))


# Legal phase-1 moves for each possible previous face.  Index 0 is "no last
# face"; index f+1 means the previous move was face f.  This avoids re-running
# the same-face / opposite-face checks in every search node.
PHASE1_ALLOWED = []
for _last in (-1, 0, 1, 2, 3, 4, 5):
    _lst = []
    for _m in range(18):
        _face = _m // 3
        if _face == _last:
            continue
        if is_opposite_face(_face, _last) and _face < _last:
            continue
        _lst.append(_m)
    PHASE1_ALLOWED.append(tuple(_lst))

PHASE2_ALLOWED = []
for _last in (-1, 0, 1, 2, 3, 4, 5):
    _lst = []
    for _j, _m in enumerate(PHASE2_MOVES):
        _face = _m // 3
        if _face == _last:
            continue
        if is_opposite_face(_face, _last) and _face < _last:
            continue
        _lst.append(_j)
    PHASE2_ALLOWED.append(tuple(_lst))


# ---------------------------------------------------------------------------
# 2. Independent-ish facelet geometry used to derive cubie move tables
# ---------------------------------------------------------------------------

def _facelet_geometry(i):
    face, rc = divmod(i, 9)
    r, c = divmod(rc, 3)
    if face == U:
        return (-1 + c, 1, -1 + r), (0, 1, 0)
    if face == R:
        return (1, 1 - r, 1 - c), (1, 0, 0)
    if face == F:
        return (-1 + c, 1 - r, 1), (0, 0, 1)
    if face == D:
        return (-1 + c, -1, 1 - r), (0, -1, 0)
    if face == L:
        return (-1, 1 - r, -1 + c), (-1, 0, 0)
    return (1 - c, 1 - r, -1), (0, 0, -1)


_GEOM = [_facelet_geometry(i) for i in range(54)]


def _rotate(face, p, n):
    x, y, z = p
    nx, ny, nz = n
    if face == U:
        return (z, y, -x), (nz, ny, -nx)
    if face == R:
        return (x, -z, y), (nx, -nz, ny)
    if face == F:
        return (y, -x, z), (ny, -nx, nz)
    if face == D:
        return (-z, y, x), (-nz, ny, nx)
    if face == L:
        return (x, z, -y), (nx, nz, -ny)
    return (-y, x, z), (-ny, nx, nz)


def _in_layer(face, p):
    if face == U:
        return p[1] == 1
    if face == R:
        return p[0] == 1
    if face == F:
        return p[2] == 1
    if face == D:
        return p[1] == -1
    if face == L:
        return p[0] == -1
    return p[2] == -1


def _build_facelet_moves():
    ids = {pn: i for i, pn in enumerate(_GEOM)}
    out = []
    for face in range(6):
        for power in (1, 2, 3):
            perm = [0] * 54  # new facelet -> old facelet
            for old, (p, n) in enumerate(_GEOM):
                if _in_layer(face, p):
                    for _ in range(power):
                        p, n = _rotate(face, p, n)
                perm[ids[(p, n)]] = old
            out.append(perm)
    return out


FACELET_MOVES = _build_facelet_moves()


# ---------------------------------------------------------------------------
# 3. Cubie state, parser and validation
# ---------------------------------------------------------------------------

def solved_cube():
    return list(range(8)), [0] * 8, list(range(12)), [0] * 12


def _same_colors(a, b):
    return len(a) == len(b) and all(x in b for x in a) and all(y in a for y in b)


def parse_facelets(text):
    """Return (cp, co, ep, eo); raise ValueError for illegal states."""
    s = "".join(str(text).split()).upper()
    if s.startswith("\ufeff"):
        s = s[1:]
    if len(s) != 54:
        raise ValueError(f"facelet string must contain exactly 54 non-space characters (got {len(s)})")
    for ch in s:
        if ch not in "URFDLB":
            raise ValueError(f"invalid facelet colour {ch!r} (expected U/R/F/D/L/B)")
    for face, ch in enumerate("URFDLB"):
        if s[face * 9 + 4] != ch:
            raise ValueError(f"centre of face {ch} must be {ch!r}, got {s[face * 9 + 4]!r}")

    cp = [0] * 8
    co = [0] * 8
    corner_seen = [False] * 8
    for p in range(8):
        cols = tuple(s[i] for i in CORNER_FACELET[p])
        cubie = -1
        for k in range(8):
            if _same_colors(cols, CORNER_COLOR[k]):
                if cubie >= 0:
                    raise ValueError("ambiguous corner colours (duplicate colour in one corner)")
                cubie = k
        if cubie < 0:
            raise ValueError(f"corner at position {p} has an invalid colour combination")
        if corner_seen[cubie]:
            raise ValueError("duplicate corner cubie in facelet string")
        corner_seen[cubie] = True
        cp[p] = cubie
        ori = -1
        for k in range(3):
            if s[CORNER_FACELET[p][k]] in "UD":
                ori = k
                break
        if ori < 0:
            raise ValueError("corner without U/D sticker (invalid colour scheme)")
        co[p] = ori

    ep = [0] * 12
    eo = [0] * 12
    edge_seen = [False] * 12
    for p in range(12):
        cols = tuple(s[i] for i in EDGE_FACELET[p])
        cubie = -1
        for k in range(12):
            if _same_colors(cols, EDGE_COLOR[k]):
                if cubie >= 0:
                    raise ValueError("ambiguous edge colours (duplicate colour in one edge)")
                cubie = k
        if cubie < 0:
            raise ValueError(f"edge at position {p} has an invalid colour combination")
        if edge_seen[cubie]:
            raise ValueError("duplicate edge cubie in facelet string")
        edge_seen[cubie] = True
        ep[p] = cubie
        # index of the reference sticker (U/D for UD edges, F/B for middle)
        idx = 0 if s[EDGE_FACELET[p][0]] in ("U", "D") else 1
        if cubie >= 8:
            idx = 0 if s[EDGE_FACELET[p][0]] in ("F", "B") else 1
        eo[p] = idx

    if not all(corner_seen):
        raise ValueError("missing corner cubie in facelet string")
    if not all(edge_seen):
        raise ValueError("missing edge cubie in facelet string")
    if sum(co) % 3:
        raise ValueError("illegal state: corner twist sum is not 0 mod 3 (single corner twist)")
    if sum(eo) % 2:
        raise ValueError("illegal state: edge flip sum is not 0 mod 2 (single edge flip)")

    def parity(p, n):
        inv = 0
        for i in range(n):
            for j in range(i + 1, n):
                if p[i] > p[j]:
                    inv ^= 1
        return inv
    if parity(cp, 8) != parity(ep, 12):
        raise ValueError("illegal state: corner and edge permutation parity differ")
    return cp, co, ep, eo


# ---------------------------------------------------------------------------
# 4. Cubie move tables
# ---------------------------------------------------------------------------

def _build_cubie_moves():
    solved = SOLVED_FACELETS
    cp_perm = [[0] * 8 for _ in range(18)]
    co_add = [[0] * 8 for _ in range(18)]
    ep_perm = [[0] * 12 for _ in range(18)]
    eo_add = [[0] * 12 for _ in range(18)]
    for mi in range(18):
        moved = [solved[FACELET_MOVES[mi][i]] for i in range(54)]
        cp, co, ep, eo = parse_facelets("".join(moved))
        cp_perm[mi] = cp
        co_add[mi] = co
        ep_perm[mi] = ep
        eo_add[mi] = eo
    return cp_perm, co_add, ep_perm, eo_add


CP_PERM, CO_ADD, EP_PERM, EO_ADD = _build_cubie_moves()


def apply_move(c, mi):
    cp, co, ep, eo = c
    pp = CP_PERM[mi]
    pa = CO_ADD[mi]
    pe = EP_PERM[mi]
    ea = EO_ADD[mi]
    ncp = [cp[pp[i]] for i in range(8)]
    nco = [(co[pp[i]] + pa[i]) % 3 for i in range(8)]
    nep = [ep[pe[i]] for i in range(12)]
    neo = [eo[pe[i]] ^ ea[i] for i in range(12)]
    return ncp, nco, nep, neo


def is_solved_cube(c):
    cp, co, ep, eo = c
    return cp == list(range(8)) and co == [0] * 8 and ep == list(range(12)) and eo == [0] * 12


def cube_from_scramble(text):
    c = solved_cube()
    for tok in text.replace(",", " ").split():
        mi = move_index(tok)
        c = apply_move(c, mi)
    return c


def move_index(name):
    s = name.strip().upper()
    if not s or s[0] not in "URFDLB":
        raise ValueError(f"bad move {name!r}")
    face = "URFDLB".index(s[0])
    if len(s) == 1:
        power = 1
    elif len(s) == 2 and s[1] in ("2", "3"):
        power = int(s[1])
    elif len(s) == 2 and s[1] == "'":
        power = 3
    else:
        raise ValueError(f"bad move {name!r}")
    return face * 3 + power - 1


# ---------------------------------------------------------------------------
# 5. Coordinates and ranking
# ---------------------------------------------------------------------------

FACT = [1] * 13
for _i in range(1, 13):
    FACT[_i] = FACT[_i - 1] * _i


def perm_rank(p, n):
    r = 0
    for i in range(n):
        smaller = 0
        pi = p[i]
        for j in range(i + 1, n):
            if p[j] < pi:
                smaller += 1
        r += smaller * FACT[n - 1 - i]
    return r


def perm_unrank(rank, n):
    used = [False] * n
    out = [0] * n
    for i in range(n):
        f = FACT[n - 1 - i]
        d, rank = divmod(rank, f)
        cnt = 0
        for k in range(n):
            if not used[k]:
                if cnt == d:
                    out[i] = k
                    used[k] = True
                    break
                cnt += 1
    return out


def twist_encode(co):
    r = 0
    for i in range(7):
        r = r * 3 + co[i]
    return r


def twist_decode(idx):
    co = [0] * 8
    s = 0
    for i in range(6, -1, -1):
        co[i] = idx % 3
        s += co[i]
        idx //= 3
    co[7] = (3 - s % 3) % 3
    return co


def flip_encode(eo):
    r = 0
    for i in range(11):
        r = r * 2 + eo[i]
    return r


def flip_decode(idx):
    eo = [0] * 12
    s = 0
    for i in range(10, -1, -1):
        eo[i] = idx & 1
        s += eo[i]
        idx >>= 1
    eo[11] = s & 1
    return eo


_BINOM = [[0] * 13 for _ in range(13)]
for _n in range(13):
    _BINOM[_n][0] = 1
    for _k in range(1, _n + 1):
        _BINOM[_n][_k] = _BINOM[_n - 1][_k - 1] + (_BINOM[_n - 1][_k] if _k <= _n - 1 else 0)


def slice_rank_mask(mask):
    rank = 0
    j = 0
    for p in range(12):
        if (mask >> p) & 1:
            rank += _BINOM[p][j + 1]
            j += 1
    return rank


MASK_OF_SLICE = [0] * 495
for _mask in range(1 << 12):
    if _mask.bit_count() == 4:
        MASK_OF_SLICE[slice_rank_mask(_mask)] = _mask

SOLVED_SLICE = 494  # middle edge positions are {8,9,10,11}


def slice_of_ep(ep):
    mask = 0
    for i, e in enumerate(ep):
        if e >= 8:
            mask |= 1 << i
    return slice_rank_mask(mask)


# ---------------------------------------------------------------------------
# 6. Move tables for search coordinates
# ---------------------------------------------------------------------------

def _build_coord_moves():
    twist_move = [None] * 2187
    for t in range(2187):
        co = twist_decode(t)
        row = [0] * 18
        for m in range(18):
            pp = CP_PERM[m]
            pa = CO_ADD[m]
            nco = [(co[pp[i]] + pa[i]) % 3 for i in range(8)]
            row[m] = twist_encode(nco)
        twist_move[t] = row

    flip_move = [None] * 2048
    for f in range(2048):
        eo = flip_decode(f)
        row = [0] * 18
        for m in range(18):
            pe = EP_PERM[m]
            ea = EO_ADD[m]
            neo = [eo[pe[i]] ^ ea[i] for i in range(12)]
            row[m] = flip_encode(neo)
        flip_move[f] = row

    slice_move = [None] * 495
    for s in range(495):
        mask = MASK_OF_SLICE[s]
        row = [0] * 18
        for m in range(18):
            nm = 0
            pe = EP_PERM[m]
            for i in range(12):
                if (mask >> pe[i]) & 1:
                    nm |= 1 << i
            row[m] = slice_rank_mask(nm)
        slice_move[s] = row

    cp_move = [None] * 40320
    for r in range(40320):
        cp = perm_unrank(r, 8)
        row = [0] * 10
        for j, m in enumerate(PHASE2_MOVES):
            pp = CP_PERM[m]
            row[j] = perm_rank([cp[pp[i]] for i in range(8)], 8)
        cp_move[r] = row

    ep8_move = [None] * 40320
    for r in range(40320):
        ep8 = perm_unrank(r, 8)
        row = [0] * 10
        for j, m in enumerate(PHASE2_MOVES):
            pe = EP_PERM[m]
            row[j] = perm_rank([ep8[pe[i]] for i in range(8)], 8)
        ep8_move[r] = row

    sp_move = [None] * 24
    for r in range(24):
        sp = perm_unrank(r, 4)
        row = [0] * 10
        for j, m in enumerate(PHASE2_MOVES):
            pe = EP_PERM[m]
            row[j] = perm_rank([sp[pe[8 + i] - 8] for i in range(4)], 4)
        sp_move[r] = row

    return twist_move, flip_move, slice_move, cp_move, ep8_move, sp_move


def _flatten_move(rows):
    out = []
    for row in rows:
        out.extend(row)
    return out


# ---------------------------------------------------------------------------
# 7. Pruning tables via numpy BFS
# ---------------------------------------------------------------------------

def _bfs_flat(n, flat_moves, nmoves, start):
    if np is None:
        raise RuntimeError("numpy is required for table construction")
    mt = np.asarray(flat_moves, dtype=np.int32).reshape(n, nmoves)
    dist = np.full(n, 255, dtype=np.uint8)
    dist[start] = 0
    frontier = np.array([start], dtype=np.int64)
    depth = 0
    while frontier.size:
        depth += 1
        new_frontiers = []
        for m in range(nmoves):
            nxt = mt[frontier, m]
            valid = dist[nxt] == 255
            if not valid.any():
                continue
            nxt = np.unique(nxt[valid])
            nxt = nxt[dist[nxt] == 255]
            if nxt.size:
                dist[nxt] = depth
                new_frontiers.append(nxt)
        if not new_frontiers:
            break
        frontier = np.concatenate(new_frontiers)
    return dist


def _bfs_pair(n_a, n_b, moves_a, moves_b, nmoves, start_a, start_b):
    """BFS over combined index a*n_b+b using two component move tables."""
    if np is None:
        raise RuntimeError("numpy is required for table construction")
    ma = np.asarray(moves_a, dtype=np.int32).reshape(n_a, nmoves)
    mb = np.asarray(moves_b, dtype=np.int32).reshape(n_b, nmoves)
    n = n_a * n_b
    dist = np.full(n, 255, dtype=np.uint8)
    start = start_a * n_b + start_b
    dist[start] = 0
    frontier = np.array([start], dtype=np.int64)
    depth = 0
    while frontier.size:
        depth += 1
        a = frontier // n_b
        b = frontier - a * n_b
        new_frontiers = []
        for m in range(nmoves):
            nxt = ma[a, m] * n_b + mb[b, m]
            valid = dist[nxt] == 255
            if not valid.any():
                continue
            nxt = np.unique(nxt[valid])
            nxt = nxt[dist[nxt] == 255]
            if nxt.size:
                dist[nxt] = depth
                new_frontiers.append(nxt)
        if not new_frontiers:
            break
        frontier = np.concatenate(new_frontiers)
    return dist


# --- extra phase-2 table: 4-corner pattern x full U/D edge permutation ----
# 1680 possible placements of corner cubies 0..3, times 40320 edge permutations
# = 67,737,600 entries.  It ignores the other four corners but is much stronger
# than cp/ep8 alone and cuts the phase-2 search dramatically.
_CP4_WEIGHTS = (210, 30, 5, 1)
CP4_EP8_CACHE = "phase2_cp4ep8_dist.bin"


def _cp4_rank_positions(pos4):
    avail = list(range(8))
    r = 0
    for i, v in enumerate(pos4):
        d = avail.index(v)
        r += d * _CP4_WEIGHTS[i]
        avail.pop(d)
    return r


def _cp4_unrank_positions(r):
    avail = list(range(8))
    pos = []
    for w in _CP4_WEIGHTS:
        d, r = divmod(r, w)
        pos.append(avail.pop(d))
    return pos


def _build_cp4_helpers():
    cp4_of_cp = [0] * 40320
    for cpr in range(40320):
        cp = perm_unrank(cpr, 8)
        pos = [0, 0, 0, 0]
        for p, c in enumerate(cp):
            if c < 4:
                pos[c] = p
        cp4_of_cp[cpr] = _cp4_rank_positions(pos)
    cp4_move = [[0] * 10 for _ in range(1680)]
    for r in range(1680):
        pos = _cp4_unrank_positions(r)
        for j, m in enumerate(PHASE2_MOVES):
            old_to_new = [0] * 8
            pp = CP_PERM[m]
            for newpos in range(8):
                old_to_new[pp[newpos]] = newpos
            cp4_move[r][j] = _cp4_rank_positions(
                [old_to_new[pos[k]] for k in range(4)])
    return cp4_of_cp, cp4_move


def _load_or_build_cp4ep8(cp4_move, ep8_move, verbose=False):
    n = 1680 * 40320
    cache = os.path.join(os.path.dirname(os.path.abspath(__file__)), CP4_EP8_CACHE)
    if os.path.exists(cache) and os.path.getsize(cache) == n:
        with open(cache, "rb") as f:
            data = f.read()
        if len(data) == n:
            if verbose:
                print(f"  loaded phase2 cp4+ep8 table from {CP4_EP8_CACHE}", file=sys.stderr)
            return data
    if verbose:
        print("  building phase2 cp4+ep8 table (first run, ~35 s)...", file=sys.stderr)
    cp4_flat = _flatten_move(cp4_move)
    ep8_flat = _flatten_move(ep8_move)
    dist = _bfs_pair(1680, 40320, cp4_flat, ep8_flat, 10, 0, 0)
    data = dist.tobytes()
    tmp = cache + ".tmp"
    try:
        with open(tmp, "wb") as f:
            f.write(data)
        os.replace(tmp, cache)
        if verbose:
            print(f"  cached phase2 cp4+ep8 table -> {CP4_EP8_CACHE}", file=sys.stderr)
    except OSError as e:
        if verbose:
            print(f"  warning: could not cache cp4+ep8 table: {e}", file=sys.stderr)
    return data


class Tables:
    def __init__(self, verbose=False):
        t0 = time.perf_counter()
        if np is None:
            raise RuntimeError("numpy is required (pip/DSH bundled Python provides it)")
        (self.twist_move, self.flip_move, self.slice_move,
         self.cp_move, self.ep8_move, self.sp_move) = _build_coord_moves()
        if verbose:
            print(f"  coordinate move tables: {time.perf_counter()-t0:.2f}s", file=sys.stderr)

        t1 = time.perf_counter()
        twist_flat = _flatten_move(self.twist_move)
        flip_flat = _flatten_move(self.flip_move)
        slice_flat = _flatten_move(self.slice_move)
        cp_flat = _flatten_move(self.cp_move)
        ep8_flat = _flatten_move(self.ep8_move)
        sp_flat = _flatten_move(self.sp_move)

        self.twist_dist = _bfs_flat(2187, twist_flat, 18, 0).tobytes()
        self.flip_dist = _bfs_flat(2048, flip_flat, 18, 0).tobytes()
        self.slice_dist = _bfs_flat(495, slice_flat, 18, SOLVED_SLICE).tobytes()
        self.cp_dist = _bfs_flat(40320, cp_flat, 10, 0).tobytes()
        self.ep8_dist = _bfs_flat(40320, ep8_flat, 10, 0).tobytes()
        self.sp_dist = _bfs_flat(24, sp_flat, 10, 0).tobytes()

        self.co_slice_dist = _bfs_pair(
            2187, 495, twist_flat, slice_flat, 18, 0, SOLVED_SLICE).tobytes()
        self.eo_slice_dist = _bfs_pair(
            2048, 495, flip_flat, slice_flat, 18, 0, SOLVED_SLICE).tobytes()
        self.co_eo_dist = _bfs_pair(
            2187, 2048, twist_flat, flip_flat, 18, 0, 0).tobytes()
        self.cp_sp_dist = _bfs_pair(
            40320, 24, cp_flat, sp_flat, 10, 0, 0).tobytes()
        self.ep8_sp_dist = _bfs_pair(
            40320, 24, ep8_flat, sp_flat, 10, 0, 0).tobytes()
        if verbose:
            print(f"  pruning tables: {time.perf_counter()-t1:.2f}s", file=sys.stderr)

        # A stronger phase-2 table: placements of 4 corners x all 8 U/D edges.
        self.cp4_of_cp, self.cp4_move = _build_cp4_helpers()
        self.cp4_ep8_dist = _load_or_build_cp4ep8(
            self.cp4_move, self.ep8_move, verbose=verbose)
        if verbose:
            print(f"  cp4+ep8 table: {time.perf_counter()-t1:.2f}s total", file=sys.stderr)

        self.build_ms = (time.perf_counter() - t0) * 1000.0
        self.memory_bytes = sum(
            len(getattr(self, name)) for name in (
                "twist_dist", "flip_dist", "slice_dist", "cp_dist", "ep8_dist",
                "sp_dist", "co_slice_dist", "eo_slice_dist", "co_eo_dist",
                "cp_sp_dist", "ep8_sp_dist", "cp4_ep8_dist"
            )
        )
        # Python move tables are lists of ints; rough estimate.
        self.memory_bytes += (2187 * 18 + 2048 * 18 + 495 * 18 +
                              40320 * 10 * 2 + 24 * 10) * 8

    def phase1_h(self, tw, fl, sl):
        # The three combined tables already dominate the individual twist /
        # flip / slice distances in practice.  Dropping the three individual
        # lookups keeps the same pruning power on random states and makes the
        # Python inner loop measurably cheaper.
        h = self.co_slice_dist[tw * 495 + sl]
        v = self.eo_slice_dist[fl * 495 + sl]
        if v > h:
            h = v
        v = self.co_eo_dist[tw * 2048 + fl]
        if v > h:
            h = v
        return h

    def phase2_h(self, cp, ep8, sp):
        d = self.cp_dist
        h = d[cp]
        v = self.ep8_dist[ep8]
        if v > h:
            h = v
        v = self.sp_dist[sp]
        if v > h:
            h = v
        v = self.cp_sp_dist[cp * 24 + sp]
        if v > h:
            h = v
        v = self.ep8_sp_dist[ep8 * 24 + sp]
        if v > h:
            h = v
        cp4 = self.cp4_of_cp[cp]
        v = self.cp4_ep8_dist[cp4 * 40320 + ep8]
        if v > h:
            h = v
        return h


# ---------------------------------------------------------------------------
# 8. Search
# ---------------------------------------------------------------------------

def normalize_path(path):
    faces = []
    powers = []
    for mi in path:
        face, p = divmod(mi, 3)
        power = p + 1
        if faces and faces[-1] == face:
            powers[-1] = (powers[-1] + power) & 3
            if powers[-1] == 0:
                faces.pop()
                powers.pop()
        else:
            faces.append(face)
            powers.append(power)
    return [f * 3 + (p - 1) for f, p in zip(faces, powers)]


class Solver:
    def __init__(self, verbose=False):
        self.t = Tables(verbose=verbose)
        self.nodes = 0
        self._phase2_calls = 0
        self.p1_nodes = 0
        self.p2_nodes = 0
        self.targets = (21, 22, 23, 24, 30)
        self.d1_limit_21 = 11
        self.budget21 = 600000
        self._aborted = False
        self._node_deadline = 1 << 62

    # ---- phase 2 ---------------------------------------------------------
    def _dfs2(self, cp, ep8, sp, rem, last_face, path):
        self.nodes += 1
        self.p2_nodes += 1
        if self.nodes > self._node_deadline:
            self._aborted = True
            return False
        t = self.t
        h = t.phase2_h(cp, ep8, sp)
        if h > rem:
            return False
        if rem == 0:
            return cp == 0 and ep8 == 0 and sp == 0
        cm = t.cp_move[cp]
        em = t.ep8_move[ep8]
        sm = t.sp_move[sp]
        for j in PHASE2_ALLOWED[last_face + 1]:
            mi = PHASE2_MOVES[j]
            face = mi // 3
            path.append(mi)
            if self._dfs2(cm[j], em[j], sm[j], rem - 1, face, path):
                return True
            path.pop()
        return False

    def _solve_phase2(self, cp, ep8, sp, max_depth, path):
        h = self.t.phase2_h(cp, ep8, sp)
        if h > max_depth:
            return False
        for d in range(h, max_depth + 1):
            if self._dfs2(cp, ep8, sp, d, -1, path):
                return True
        return False

    # ---- phase 1 ---------------------------------------------------------
    def _cube_from_path(self, start, path):
        c = start
        for mi in path:
            c = apply_move(c, mi)
        return c

    def _dfs1(self, tw, fl, sl, rem, last_face, h, path, target, found):
        self.nodes += 1
        self.p1_nodes += 1
        if self.nodes > self._node_deadline:
            self._aborted = True
            return False
        if h > rem:
            return False
        t = self.t
        if rem == 0:
            if tw != 0 or fl != 0 or sl != SOLVED_SLICE:
                return False
            cur = self._cube_from_path(self._start, path)
            cp = perm_rank(cur[0], 8)
            ep8 = perm_rank(cur[2], 8)
            sp = perm_rank(cur[2][8:], 4)
            max2 = min(18, target - len(path))
            if max2 < 0 or t.phase2_h(cp, ep8, sp) > max2:
                return False
            full = path.copy()
            self._phase2_calls += 1
            if self._solve_phase2(cp, ep8, sp, max2, full):
                norm = normalize_path(full)
                if len(norm) <= target:
                    if not found or len(norm) < len(found[0]):
                        found[:] = [norm]
                    return True
            return False

        # Build legal children.  h is computed once here and passed down, so
        # the recursive call does not have to repeat the six table lookups.
        children = []
        tm = t.twist_move[tw]
        fm = t.flip_move[fl]
        smv = t.slice_move[sl]
        co_slice = t.co_slice_dist
        eo_slice = t.eo_slice_dist
        co_eo = t.co_eo_dist
        child_rem = rem - 1
        for mi in PHASE1_ALLOWED[last_face + 1]:
            ntw = tm[mi]
            nfl = fm[mi]
            nsl = smv[mi]
            nh = co_slice[ntw * 495 + nsl]
            v = eo_slice[nfl * 495 + nsl]
            if v > nh:
                nh = v
            v = co_eo[ntw * 2048 + nfl]
            if v > nh:
                nh = v
            if nh <= child_rem:
                children.append((nh, mi, ntw, nfl, nsl, mi // 3))
        children.sort(key=lambda x: x[0])
        for ch in children:
            path.append(ch[1])
            if self._dfs1(ch[2], ch[3], ch[4], child_rem, ch[5], ch[0],
                          path, target, found):
                return True
            path.pop()
        return False

    def _run_target(self, start, target, found):
        t = self.t
        tw = twist_encode(start[1])
        fl = flip_encode(start[3])
        sl = slice_of_ep(start[2])
        self._start = start
        h0 = t.phase1_h(tw, fl, sl)
        if h0 > 12:
            return False
        d1_limit = self.d1_limit_21 if target == 21 else 12
        self._aborted = False
        self._node_deadline = self.nodes + (self.budget21 if target == 21 else 1 << 62)
        path = []
        for d1 in range(0, d1_limit + 1):
            if self._aborted or d1 > target:
                break
            if self._dfs1(tw, fl, sl, d1, -1, h0, path, target, found):
                return True
        return False

    def solve_cube(self, start):
        self.nodes = 0
        self._phase2_calls = 0
        self.p1_nodes = 0
        self.p2_nodes = 0
        if is_solved_cube(start):
            return [], 0
        found = []
        for target in self.targets:
            if self._run_target(start, target, found):
                break
        if not found:
            raise RuntimeError("solver failed to find a solution (internal error)")
        moves = found[0]
        check = self._cube_from_path(start, moves)
        if not is_solved_cube(check):
            raise RuntimeError("internal error: returned sequence does not solve cubie state")
        return moves, self.nodes

    def solve_facelets(self, text):
        c = parse_facelets(text)
        return self.solve_cube(c)

    def solve_scramble(self, text):
        c = cube_from_scramble(text)
        return self.solve_cube(c)


def moves_to_string(moves):
    return " ".join(MOVE_NAMES[m] for m in moves)


def solve_facelets(text, verbose=False):
    solver = Solver(verbose=verbose)
    return solver.solve_facelets(text)


# ---------------------------------------------------------------------------
# 9. CLI / self-test / quick benchmark
# ---------------------------------------------------------------------------

def _apply_solution_facelet(facelet_cube, moves):
    c = facelet_cube.copy()
    c.apply(moves)
    return c


def self_test(verbose=True):
    from facelet_cube import FaceletCube, scramble_cube, apply_solution

    solver = Solver(verbose=verbose)
    results = []
    # 6 faces x 3 powers = 18 cases.
    for face in range(6):
        for power in (1, 2, 3):
            name = FACE_CHARS[face] + ("", "2", "'")[power - 1]
            cube = scramble_cube(name)
            moves, nodes = solver.solve_facelets(str(cube))
            check = apply_solution(cube, moves)
            ok = check.is_solved()
            results.append((name, len(moves), nodes, ok))
            if verbose:
                print(f"  {name:>3}: {len(moves)} moves, {nodes} nodes, "
                      f"{'OK' if ok else 'FAIL'}")
    # Solved state.
    solved = FaceletCube()
    moves, nodes = solver.solve_facelets(str(solved))
    results.append(("(solved)", len(moves), nodes, solved.is_solved() and not moves))
    if verbose:
        print(f"  solved: {len(moves)} moves, {nodes} nodes, "
              f"{'OK' if results[-1][3] else 'FAIL'}")
    return all(r[3] for r in results)


def quick_benchmark(n=100, seed=20261201):
    from facelet_cube import FaceletCube, apply_solution
    import random as _random

    solver = Solver(verbose=True)
    rng = _random.Random(seed)
    times = []
    lengths = []
    failures = 0
    t_solve = 0.0
    for i in range(n):
        cube = FaceletCube()
        last = -1
        for _ in range(20 + rng.randrange(6)):
            face = rng.randrange(6)
            while face == last:
                face = rng.randrange(6)
            power = 1 + rng.randrange(3)
            cube.move(face * 3 + power - 1)
            last = face
        t0 = time.perf_counter()
        moves, nodes = solver.solve_facelets(str(cube))
        dt = (time.perf_counter() - t0) * 1000.0
        check = apply_solution(cube, moves)
        if not check.is_solved():
            failures += 1
            print(f"VERIFY FAILED i={i} state={cube} sol={moves_to_string(moves)}")
            continue
        times.append(dt)
        lengths.append(len(moves))
        t_solve += dt
    times_sorted = sorted(times)
    p99 = times_sorted[min(len(times_sorted) - 1, int(0.99 * len(times_sorted)))] if times else 0.0
    print(f"quick benchmark: n={len(lengths)}/{n} avg_moves={sum(lengths)/max(1,len(lengths)):.2f} "
          f"max_moves={max(lengths, default=0)} avg_ms={t_solve/max(1,len(lengths)):.2f} "
          f"P99_ms={p99:.2f} failures={failures}")
    return failures == 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="Pure-Python Kociemba two-phase cube solver")
    ap.add_argument("--facelets", type=str, help="54 facelets, URFDLB order")
    ap.add_argument("--scramble", type=str, help="Singmaster scramble")
    ap.add_argument("--self-test", action="store_true", help="test all 18 moves + solved state")
    ap.add_argument("--bench", type=int, default=0, help="run quick benchmark of N states")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)

    if args.self_test:
        ok = self_test(verbose=True)
        return 0 if ok else 1

    if not args.facelets and not args.scramble:
        # No explicit state: run a benchmark.  No arguments means the small
        # 100-case interactive benchmark; --bench N chooses N.
        return 0 if quick_benchmark(args.bench or 100) else 1

    solver = Solver(verbose=args.verbose)
    try:
        if args.facelets:
            moves, nodes = solver.solve_facelets(args.facelets)
        else:
            moves, nodes = solver.solve_scramble(args.scramble)
    except Exception as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(f"solution: {moves_to_string(moves) if moves else '(already solved)'}")
    print(f"moves: {len(moves)}")
    print(f"nodes: {nodes}")
    print(f"table_build_ms: {solver.t.build_ms:.2f}")
    print(f"table_memory_mb: {solver.t.memory_bytes / (1024*1024):.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())




