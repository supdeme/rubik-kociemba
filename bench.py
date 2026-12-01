"""1000-state validation and timing benchmark for the pure-Python solver.

The verifier uses facelet_cube.FaceletCube, never solver.py's cubie arrays.
"""

from __future__ import annotations

import argparse
import random
import statistics
import sys
import time

from solver import Solver
from facelet_cube import FaceletCube, apply_solution, MOVE_NAMES


def percentile(values, q):
    if not values:
        return 0.0
    v = sorted(values)
    if q <= 0:
        return v[0]
    if q >= 1:
        return v[-1]
    pos = q * (len(v) - 1)
    lo = int(pos)
    hi = min(lo + 1, len(v) - 1)
    t = pos - lo
    return v[lo] * (1 - t) + v[hi] * t


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("n", nargs="?", type=int, default=1000)
    ap.add_argument("--seed", type=int, default=20261201)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    n = max(1, args.n)
    print("Pure-Python Kociemba two-phase benchmark")
    print(f"N={n} seed={args.seed}")
    solver = Solver(verbose=not args.quiet)
    print(f"table build: {solver.t.build_ms:.1f} ms")
    print(f"table memory: {solver.t.memory_bytes/(1024*1024):.1f} MiB")
    print("phase-1 tables: twist=2187 flip=2048 slice=495 "
          "twist-slice=1082565 flip-slice=1013760 twist-flip=4478976")
    print("phase-2 tables: cp=40320 ep8=40320 sp=24 cp-sp=967680 "
          "ep8-sp=967680 cp4-ep8=67737600")
    print()

    rng = random.Random(args.seed)
    solve_times = []
    lengths = []
    nodes = []
    failures = 0
    solve_errors = 0
    max_ms = 0.0
    max_len = 0

    for i in range(n):
        cube = FaceletCube()
        last = -1
        scramble_len = 20 + rng.randrange(6)  # 20..25
        for _ in range(scramble_len):
            face = rng.randrange(6)
            while face == last:
                face = rng.randrange(6)
            power = 1 + rng.randrange(3)
            cube.move(face * 3 + power - 1)
            last = face
        t0 = time.perf_counter()
        try:
            moves, node_count = solver.solve_facelets(str(cube))
        except Exception as e:
            solve_errors += 1
            if solve_errors <= 5:
                print(f"solve error i={i}: {e}", file=sys.stderr)
            continue
        ms = (time.perf_counter() - t0) * 1000.0
        check = apply_solution(cube, moves)
        if not check.is_solved():
            failures += 1
            if failures <= 5:
                print(f"VERIFY FAILED i={i} state={cube} "
                      f"sol={' '.join(MOVE_NAMES[m] for m in moves)}", file=sys.stderr)
            continue
        solve_times.append(ms)
        lengths.append(len(moves))
        nodes.append(node_count)
        max_ms = max(max_ms, ms)
        max_len = max(max_len, len(moves))

    total = len(lengths)
    print("-" * 62)
    print(f"validated successes : {total}")
    print(f"failed verification : {failures}")
    print(f"solve errors        : {solve_errors}")
    print(f"average moves       : {sum(lengths)/total:.2f}" if total else "average moves       : n/a")
    print(f"max moves           : {max_len}")
    if total:
        print(f"average time (ms)   : {sum(solve_times)/total:.2f}")
        print(f"P99 time (ms)       : {percentile(solve_times, 0.99):.2f}")
        print(f"max time (ms)       : {max_ms:.2f}")
        print(f"average nodes       : {sum(nodes)//total}")
    print(f"table memory        : {solver.t.memory_bytes/(1024*1024):.1f} MiB")
    print("-" * 62)
    return 0 if failures == 0 and solve_errors == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
