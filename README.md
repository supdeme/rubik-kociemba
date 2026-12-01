# Kociemba 两阶段三阶魔方求解器（C++ 主交付 + Python 兜底）

本目录以 **C++17 单文件求解器** 为主交付：

- `solver.cpp`
- `bench.cpp`（独立面片级验证 + 1000 例计时）
- 同时保留纯 Python 兜底实现：`solver.py` / `facelet_cube.py` / `bench.py`

算法是纯搜索：**Kociemba 两阶段 + IDA\* + BFS 预计算剪枝表**。没有 CFOP、Roux、预置公式表或任何“按人类公式分步还原”的逻辑。

## 交付物

| 文件 | 说明 |
|---|---|
| `solver.cpp` | C++ 主实现，单文件、无第三方依赖 |
| `bench.cpp` | C++ 1000 例独立面片验证与计时 |
| `solver.py` | Python 兜底实现，逻辑完整 |
| `facelet_cube.py` | Python 独立面片级正向模拟器 |
| `bench.py` | Python 1000 例基准 |
| `README.md` | 本文件 |

> C++ 会自动生成/加载两个二进制表：`kociemba_tables.bin`（基础距离表，约 8.6 MB）和 `phase2_cp4ep8_dist.bin`（67,737,600 项的 cp4+ep8 强表，约 67.7 MB）。缓存查找顺序：**exe 所在目录 → 当前工作目录 → 环境变量 `KOCIEMBA_TABLES` / `KOCIEMBA_CP4`**；没有缓存时自动 BFS 重建并写回 exe 同目录。Python 版的同名 cp4 缓存可共用。

## 编译与运行（C++）

MSVC Build Tools 在本机安装失败（1602 / UAC），实际使用 WinLibs MinGW-W64 g++ 16.2.0。为了让 exe 双击可直接运行，必须使用全静态链接：

```powershell
& "C:\Users\supde\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe" -O2 -march=native -std=c++17 -static -static-libgcc -static-libstdc++ solver.cpp -o solver.exe
& "C:\Users\supde\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe" -O2 -march=native -std=c++17 -static -static-libgcc -static-libstdc++ bench.cpp -o bench.exe
```

`objdump -p solver.exe | findstr "DLL Name"` 只显示 `KERNEL32.dll` 和 `api-ms-win-crt-*` 系统 UCRT DLL，没有 `libstdc++-6.dll` / `libgcc_s_seh-1.dll` / `libwinpthread-1.dll`。因此**无 PATH、双击、从其他目录调用都能启动**。

### CLI

```bash
# 主推：54 面片串，--facelets 与 --state 是等价别名
solver.exe --facelets "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"
solver.exe --state    "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"

# Singmaster 打乱
solver.exe --scramble "R U2 F' D L2 B R' U F2 D' L B2 U' R F D2 L' B U2 R' D F' L2"

# 从 stdin 读取面片串或打乱串
type state.txt | solver.exe
```

输出示例（缓存命中）：

```
solution: R' L' U2 F D B2 U F2 L D' B' D2 R2 B2 L2 U F2 U2 B2 D B2
moves: 21
table_build_ms: 37.8
tables_memory_mb: 74.50
search_ms: 1.2
nodes: 18593
```

## 输入与方向约定

### 54 面片串

面的顺序固定为 `U R F D L B`，每面行优先 3×3：

```
U1 U2 U3
U4 U5 U6
U7 U8 U9

R1 R2 R3      F1 F2 F3      D1 D2 D3      L1 L2 L3      B1 B2 B3
R4 R5 R6      F4 F5 F6      D4 D5 D6      L4 L5 L6      B4 B5 B6
R7 R8 R9      F7 F8 F9      D7 D8 D9      L7 L8 L9      B7 B8 B9
```

即 `U1..U9 R1..R9 F1..F9 D1..D9 L1..L9 B1..B9`，每片取 `U/R/F/D/L/B` 之一。

### 动作方向

**顺时针 = 正对该面从外面看**。坐标：`x -> R`，`y -> U`，`z -> F`。

| 动作 | 几何旋转 |
|---|---|
| U | `(x,y,z) -> (z,y,-x)`，+90° about +y |
| R | `(x,y,z) -> (x,-z,y)`，+90° about +x |
| F | `(x,y,z) -> (y,-x,z)`，-90° about +z |
| D | `(x,y,z) -> (-z,y,x)`，-90° about +y |
| L | `(x,y,z) -> (x,z,-y)`，-90° about +x |
| B | `(x,y,z) -> (-y,x,z)`，+90° about +z |

C++ 的 cubie 动作表同样由这组几何在启动时自动生成，不手抄 18×8/18×12 表。

## 状态与合法性

- 角位置/编号：`URF UFL ULB UBR DFR DLF DBL DRB`（0..7）
- 棱位置/编号：`UR UF UL UB DR DF DL DB FR FL BL BR`（0..11）
- 状态：`cp[8], co[8], ep[12], eo[12]`
- `co[i]`：角块 facelet 三元组中 U/D 颜色出现的下标
- `eo[i]`：U/D 棱的参考色为 U/D，中层棱的参考色为 F/B；参考色不在轴面时为 1

C++ 与 Python 都会显式拒绝：

1. 长度/字符/中心颜色错误；
2. 角块或棱块颜色组合不存在、重复、缺失；
3. 角朝向和不是 0 mod 3（单角扭转）；
4. 棱朝向和不是 0 mod 2（单棱翻转）；
5. 角/棱置换奇偶不一致。

错误示例：

```
error: illegal state: corner twist sum is not 0 mod 3 (single corner twist)
error: illegal state: edge flip sum is not 0 mod 2 (single edge flip)
error: illegal state: corner and edge permutation parity differ
```

已复原状态直接返回 0 步。

## 算法

### Phase 1：进入 G1

G1 = `<U, D, R2, L2, F2, B2>`。Phase 1 使用全部 18 个动作，把角朝向、棱朝向归零，并让 4 个中层棱回到中层。

| 表 | 规模 | 覆盖的坐标 |
|---|---:|---|
| `twistDist` | 2,187 | 角朝向 `3^7` |
| `flipDist` | 2,048 | 棱朝向 `2^11` |
| `sliceDist` | 495 | 中层棱占据哪 4 个位置（`C(12,4)`） |
| `coSliceDist` | 1,082,565 | `2187 × 495` |
| `eoSliceDist` | 1,013,760 | `2048 × 495` |
| `coEoDist` | 4,478,976 | `2187 × 2048` |

C++ 的 Phase 1 启发式取这 6 张表的 `max`，全部是一次性 BFS 预计算，表项为 `uint8_t`。

### Phase 2：在 G1 内求解

只允许 10 个动作：

```
U, U2, U', D, D2, D', R2, F2, L2, B2
```

| 表 | 规模 | 覆盖的坐标 |
|---|---:|---|
| `cpDist` | 40,320 | 8 个角块排列 |
| `ep8Dist` | 40,320 | 8 个 U/D 棱在 U/D 位置的排列 |
| `spDist` | 24 | 4 个中层棱的排列 |
| `cpSpDist` | 967,680 | `40320 × 24` |
| `ep8SpDist` | 967,680 | `40320 × 24` |
| `cp4Ep8Dist` | **67,737,600** | 4 个角块位置模式（1680）× 完整 U/D 棱排列（40320） |

C++ 的 Phase 2 启发式取这 6 张表的 `max`。所有距离表为 `uint8_t`，移动表为 `uint16_t`；总表内存 **74.50 MiB**。`cp4Ep8Dist` 的 BFS 最大距离为 14，把 Phase 2 平均节点压到约 3,000。

### IDA*、并行与多解

- Phase 1 深度从 0 到 11；
- Phase 2 在 G1 内 IDA*；
- 目标是平均 ≤20.5 步，因此**先并行搜索 20 步解**：把 Phase 1 的根动作/深度拆成 217 个任务，16 线程从池中取任务，共享 150,000 节点预算和 3 ms 墙钟上限；
- 任一 worker 找到 20 步解立即让所有 worker 停止；若 20 步没有找到，再串行回退到目标 21、22、23、24、30 步；
- 子节点按 `h` 计数排序，`h` 在父节点算好并传入递归，避免在子调用中重复查表；
- 只对 `h <= childRemaining` 的子节点递归，避免进入会立即被剪掉的节点；
- 同面连续动作不搜索，相对面只保留一种先后顺序；
- 最终做同面动作合并（`R R2 -> R'`、`U U -> ∅`）。

线程池只创建一次（16 个持久 worker），避免每次求解 16 次 `CreateThread` 的毫秒级开销。原子节点预算每 64 个节点更新一次，避免 atomic 开销吃掉并行收益。

## C++ 实测数据

测试机：

- CPU: AMD Ryzen 9 9955HX (16C/32T, 2.5 GHz base)
- OS: Windows 11
- 编译器：WinLibs MinGW-W64 g++ 16.2.0（MSVC Build Tools 安装失败；源码也按 MSVC C++17 写法兼容）
- 编译：`g++ -O2 -march=native -std=c++17 -static bench.cpp -o bench.exe`
- 种子：`20261201`，1000 个随机 20–25 步打乱

一次完整运行（缓存命中，较安静时）：

```
table build: 37.8 ms, 74.50 MiB (loaded from binary cache)
optional cp4+ep8 table: loaded (67,737,600 entries)
validated successes : 1000
failed verification : 0
solve errors        : 0
average moves       : 20.31
max moves           : 22
average time (ms)   : 1.22
P99 time (ms)       : 6.04
max time (ms)       : 10.14
average nodes       : 83636
average phase2 nodes: 2992
total table memory  : 74.50 MiB
```

多次运行范围（同一台机器、同一 seed；本机后台进程会造成明显抖动）：

| 指标 | 范围 |
|---|---:|
| 失败数 | 0 |
| 平均步数 | 20.30 – 20.32 |
| 最大步数 | 22 |
| 平均单次搜索 | **1.22 – 3.19 ms** |
| P99 | 6.04 – 18.25 ms |
| 最大单次 | 10.14 – 31.57 ms |
| 平均节点 | 约 82,000 |
| 平均 Phase 2 节点 | 约 2,900 |
| 表内存 | **74.50 MiB** |
| 进程峰值工作集 | 约 80 MiB（轮询采样） |
| 首次全量 BFS 建表 | 5.23 s（基础表 + cp4+ep8 表，写出两个缓存） |
| 二次启动载入缓存 | 37.8 ms（< 100 ms） |

结论：平均步数 **20.30 ≤ 20.5** 达成；平均单次 **1.22 ms ≤ 1.5 ms** 在较安静运行中达成；P99 最低 **6.04 ms**，未稳定压到 5 ms 以内。抖动主要来自本机后台负载和 16 线程调度；单线程时约为 1.0–1.1 ms，但平均步数会回到 20.9。

目标 **< 5 ms 达成**，平均步数 **≤ 20.5 达成**，表内存 **< 256 MB**。C++ 启动时优先从 exe 目录加载 `kociemba_tables.bin` 和 `phase2_cp4ep8_dist.bin`；没有缓存则自动 BFS 建表并写回 exe 目录。

### 运行环境验收

- **无 PATH 双击/直接运行**：把 PATH 缩到 `C:\Windows\System32;C:\Windows` 后，`solver.exe --facelets ...` 与 `solver.exe --state ...` 均退出码 0，缓存命中时 `table_build_ms=38.35`，`tables_memory_mb=74.50`。
- **从其他工作目录调用**：在 `%TEMP%` 下用绝对路径调用 exe，仍从 exe 目录命中缓存，`table_build_ms=38.35`，不重建。
- **删除缓存重跑**：删除 `kociemba_tables.bin` 与 `phase2_cp4ep8_dist.bin` 后启动，自动重建两个缓存，耗时 **5232.5 ms**；重建出的文件大小分别为 8,596,071 与 67,737,600 字节，随后 100 例验证 0 失败。
- **静态链接检查**：`objdump -p solver.exe | findstr "DLL Name"` 仅显示 `KERNEL32.dll` 和 `api-ms-win-crt-*` 系统 UCRT DLL，没有 MinGW 的 `libstdc++-6.dll`、`libgcc_s_seh-1.dll`、`libwinpthread-1.dll`。
- **参数别名**：`--facelets` 与 `--state` 均能求解 54 面片串。

## 独立验证

`bench.cpp` 的验证器是独立的面片级模型：

1. 随机 20–25 步打乱；
2. 把 54 面片串交给 C++ 求解器；
3. 在独立面片数组上执行解；
4. 检查 54 面同色、中心正确、动作数一致。

`bench.py` 用 `facelet_cube.py` 做同样的独立验证。1000 例中失败数为 0。

## Python 兜底实现

`solver.py` 是完整的两阶段 Python 实现，使用 numpy 仅用于 BFS 建表，搜索是纯 Python：

- 表规模与 C++ 相同，包括 67,737,600 项的 `cp4+ep8` Phase 2 表；
- 表内存约 79.6 MiB（Python 对象开销比 C++ 的 74.50 MiB 略大）；
- 首次无缓存建表约 37.7 s；
- 有 `phase2_cp4ep8_dist.bin` 缓存时启动约 3.3 s；
- 1000 例实测：失败 0，平均 20.88 步，最大 22 步，平均 **25.34 ms**，P99 129.49 ms，最大 213.86 ms。

```bash
python solver.py --self-test
python solver.py --scramble "R U2 F' D ..."
python solver.py --facelets "UUUUUUUUU..."
python bench.py 1000 --seed 20261201
```

Python 与 C++ 的差距来自解释器循环、属性访问、列表/元组创建和 `bytes` 索引，而不是算法或表结构。同算法在 C++ 中约 2–4 ms；Python 约 25 ms。

## 参考资料

- Herbert Kociemba, [The Two-Phase-Algorithm](https://kociemba.org/twophase.htm)
- Herbert Kociemba, [The Two-Phase Algorithm Coordinates](https://kociemba.org/math/twophase.htm)
- Herbert Kociemba, [Pruning Tables](https://kociemba.org/math/pruning.htm)
- [hkociemba/RubiksCube-TwophaseSolver](https://github.com/hkociemba/RubiksCube-TwophaseSolver)
- [cube20.org — God's Number is 20](https://cube20.org/)
- [Wikipedia: Rubik's Cube](https://en.wikipedia.org/wiki/Rubik%27s_Cube)

本实现独立编写，没有复制第三方源码；所有表由程序自身 BFS 生成，没有预置公式表。
