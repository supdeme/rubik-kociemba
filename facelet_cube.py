"""Independent facelet-level Rubik's cube simulator.

This module is deliberately separate from solver.py's cubie representation.
It stores the 54 stickers directly and applies the 18 geometric face turns.
It is used by bench.py and by solver.py --self-test to verify solutions
without trusting the solver's internal cp/co/ep/eo state.

Facelet order (URFDLB), each face row-major 3x3:

    U1 U2 U3
    U4 U5 U6
    U7 U8 U9

    R1 R2 R3   F1 F2 F3   D1 D2 D3   L1 L2 L3   B1 B2 B3
    R4 R5 R6   F4 F5 F6   D4 D5 D6   L4 L5 L6   B4 B5 B6
    R7 R8 R9   F7 F8 F9   D7 D8 D9   L7 L8 L9   B7 B8 B9

Directions: a quarter turn is clockwise when looking directly at that face
from outside the cube.  Coordinates: x=R, y=U, z=F.
"""

from __future__ import annotations

FACE_CHARS = "URFDLB"
SOLVED = "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"

# face index -> name index in FACE_CHARS
U, R, F, D, L, B = 0, 1, 2, 3, 4, 5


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
        p = (z, y, -x); n = (nz, ny, -nx)
    elif face == R:
        p = (x, -z, y); n = (nx, -nz, ny)
    elif face == F:
        p = (y, -x, z); n = (ny, -nx, nz)
    elif face == D:
        p = (-z, y, x); n = (-nz, ny, nx)
    elif face == L:
        p = (x, z, -y); n = (nx, nz, -ny)
    else:
        p = (-y, x, z); n = (-ny, nx, nz)
    return p, n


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


def _build_moves():
    # facelet id from (position, normal)
    ids = {}
    for i, (p, n) in enumerate(_GEOM):
        ids[(p, n)] = i
    moves = []
    for face in range(6):
        for power in (1, 2, 3):
            perm = [0] * 54  # perm[new] = old
            for old, (p, n) in enumerate(_GEOM):
                if _in_layer(face, p):
                    for _ in range(power):
                        p, n = _rotate(face, p, n)
                new = ids[(p, n)]
                perm[new] = old
            moves.append(perm)
    return moves


MOVES = _build_moves()
MOVE_NAMES = []
for _face in FACE_CHARS:
    for _suffix in ("", "2", "'"):
        MOVE_NAMES.append(_face + _suffix)


def move_index(name):
    """Singmaster token -> 0..17, or raise ValueError."""
    s = name.strip().upper()
    if not s or s[0] not in "URFDLB":
        raise ValueError(f"bad move {name!r}")
    face = "URFDLB".index(s[0])
    if len(s) == 1:
        power = 1
    elif len(s) == 2 and s[1] == "2":
        power = 2
    elif len(s) == 2 and s[1] in ("'", "3"):
        power = 3
    else:
        raise ValueError(f"bad move {name!r}")
    return face * 3 + power - 1


def parse_scramble(text):
    """Parse whitespace/comma separated Singmaster notation."""
    tokens = text.replace(",", " ").split()
    return [move_index(t) for t in tokens]


class FaceletCube:
    __slots__ = ("f",)

    def __init__(self, state=None):
        if state is None:
            self.f = list(SOLVED)
        else:
            s = "".join(str(state).split()).upper()
            if s.startswith("\ufeff"):
                s = s[1:]
            if len(s) != 54:
                raise ValueError(f"facelet string must have 54 chars, got {len(s)}")
            for ch in s:
                if ch not in "URFDLB":
                    raise ValueError(f"invalid facelet {ch!r}")
            self.f = list(s)

    def copy(self):
        c = FaceletCube.__new__(FaceletCube)
        c.f = self.f[:]
        return c

    def move(self, mi):
        perm = MOVES[mi]
        old = self.f
        self.f = [old[perm[i]] for i in range(54)]

    def apply(self, moves):
        for mi in moves:
            self.move(mi)

    def is_solved(self):
        for face in range(6):
            c = FACE_CHARS[face]
            if any(x != c for x in self.f[face * 9: face * 9 + 9]):
                return False
        return True

    def centers_ok(self):
        return all(self.f[face * 9 + 4] == FACE_CHARS[face] for face in range(6))

    def __str__(self):
        return "".join(self.f)


def scramble_cube(scramble):
    c = FaceletCube()
    c.apply(parse_scramble(scramble))
    return c


def apply_solution(cube: FaceletCube, moves) -> FaceletCube:
    out = cube.copy()
    out.apply(moves)
    return out


if __name__ == "__main__":
    # Tiny smoke test: each quarter turn must have its inverse.
    for mi, name in enumerate(MOVE_NAMES):
        c = FaceletCube()
        c.move(mi)
        assert not c.is_solved(), name
        # inverse index: same face, 4-power
        power = mi % 3 + 1
        inv_power = 4 - power
        inv = (mi // 3) * 3 + inv_power - 1
        c.move(inv)
        assert c.is_solved(), name
    print("facelet_cube.py self-check OK")
