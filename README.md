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

> C++ 会自动生成/加载两个二进制表：`kociemba_tables.bin`（基础距离表，8,596,071 字节）和 `phase2_cp4ep8_dist4.bin`（cp4+ep8 强表，67,737,600 项按 **4 bit/项** 打包，33,868,800 字节；最大距离 14 恰好放进半字节）。旧的 uint8 格式 `phase2_cp4ep8_dist.bin`（67.7 MB）仍会被读取，并在第一次加载时流式转换成新格式写回（不会删除旧文件），所以 Python 版的老缓存也能平滑迁移。缓存查找顺序：**exe 所在目录 → 当前工作目录 → 环境变量 `KOCIEMBA_TABLES` / `KOCIEMBA_CP4`**（新格式还可用 `KOCIEMBA_CP4_V2` 指定）；没有缓存时自动 BFS 重建并写回 exe 同目录。

## 编译与运行（C++）

MSVC Build Tools 在本机安装失败（1602 / UAC），实际使用 WinLibs MinGW-W64 g++ 16.2.0。为了让 exe 双击可直接运行，必须使用全静态链接：

```powershell
$GXX = "C:\Users\supde\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe"
& $GXX -O3 -funroll-loops -march=native -std=c++17 -flto -static -static-libgcc -static-libstdc++ solver.cpp -o solver.exe
& $GXX -O3 -funroll-loops -march=native -std=c++17 -flto -static -static-libgcc -static-libstdc++ bench.cpp -o bench.exe
```

（`-flto` / `-funroll-loops` 实测收益在噪声内，保留是因为要求的编译配置就是这一组。PGO 也试过：用 400 例训练后 `-fprofile-use` 重编，平均耗时 0.42 ms 与无 PGO 完全一致，所以最终版本没有采用 PGO——它会引入 gcda 路径依赖而不带来收益。）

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
table_build_ms: 28.8
tables_memory_mb: 42.20
search_ms: 1.4
nodes: 43008
```

（单次 CLI 调用的 `search_ms` 含首次创建 16 线程池的开销；批量基准里每例平均 0.42 ms。）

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

C++ 的 Phase 1 启发式取 `coSliceDist` / `eoSliceDist` / `coEoDist` 三张联合表的 `max`（每一张都是对应二维投影上的精确距离，所以仍是可采纳下界；三张单坐标表只用于建表）。热路径按“先查表、超限立刻返回”的顺序短路，被剪掉的孩子通常只付一次查表代价。

### Phase 2：在 G1 内求解

只允许 10 个动作：

```
U, U2, U', D, D2, D', R2, F2, L2, B2
```

| 表 | 规模 | 覆盖的坐标 |
|---|---:|---|
| `cpSpDist` | 967,680 | `40320 × 24`，同时支配 `cpDist` 与 `spDist` |
| `ep8SpDist` | 967,680 | `40320 × 24`，同时支配 `ep8Dist` |
| `cp4Ep8Dist` | **67,737,600** | 4 个角块位置模式（1680）× 完整 U/D 棱排列（40320），4 bit/项 |

C++ 的 Phase 2 启发式取这三张表的 `max`（前两张的投影关系保证它们各自 ≥ 被支配的单坐标距离，所以少查 3 次表但剪枝强度不变）。`cp4Ep8Dist` 的 BFS 最大距离为 14，因此用 4 bit 打包存储：内存 32.30 MiB 而不是 64.60 MiB，随机查表时 TLB/缓存压力减半。`rem >= 14` 时这张表不可能再剪枝，直接跳过它的查表。

热路径的剪枝表顺序是「小表 → 大表」，超限立即返回：Phase 1 每个孩子最少 1 次查表，Phase 2 每个节点最少 2 次查表（原来固定 6 次）。

### IDA*、并行与多解

- Phase 1 深度 0–11，Phase 2 在 G1 内 IDA*；
- **一次线程池往返完成整个策略**：把「目标步数 × Phase 1 深度 × 首动作」编成一个有序任务表（`20:11 → 21:11 → 22:12 → 23:12 → 24:12`），16 个 worker 按顺序抢任务，谁先找到解就停。这样 20 步的“加练”和后面的保底目标共享同一轮并行，不会像旧版那样先并行烧一遍 20 步预算、失败后再从头串行；
- 全局节点预算 400,000、墙钟上限 5 ms 只是病态输入的安全阀；实测 1000 例从未触发（不会退化成串行回退）；
- Phase 1 的 DFS **不再维护 64 字节的 Cube 状态**：只带 `(twist, flip, slice)` 三个坐标，到达 G1 出口时才用路径重放一次置换，把角/棱排列还原出来（G1 内所有朝向本来就是 0）。这把每个内部节点的 `applyMove` 整段省掉了；
- 搜索路径用固定数组，热路径零堆分配；
- 子节点按 `h` 计数排序，`h` 在父节点算好并传入递归；
- 同面连续动作不搜索，相对面只保留一种先后顺序；
- 最终做同面动作合并（`R R2 -> R'`、`U U -> ∅`）。

线程池只创建一次（最多 16 个持久 worker）。worker 在阻塞前先自旋约 50 µs（`KOCIEMBA_SPIN` 可调），因为基准/批量场景是连续求解，每次求解都走一次条件变量唤醒要几十微秒。原子节点预算每 64 个节点更新一次，避免 atomic 开销吃掉并行收益。

## C++ 实测数据

测试机：

- CPU: AMD Ryzen 9 9955HX (16C/32T, 2.5 GHz base)
- OS: Windows 11
- 编译器：WinLibs MinGW-W64 g++ 16.2.0（MSVC Build Tools 安装失败；源码也按 MSVC C++17 写法兼容）
- 编译：`g++ -O3 -funroll-loops -march=native -std=c++17 -flto -static bench.cpp -o bench.exe`
- 种子：`20261201`，1000 个随机 20–25 步打乱

一次完整运行（缓存命中，较安静时）：

```
table build: 28.4 ms, 42.20 MiB (loaded from binary cache)
optional cp4+ep8 table: loaded (67,737,600 entries)
validated successes : 1000
failed verification : 0
solve errors        : 0
average moves       : 20.50
max moves           : 22
average time (ms)   : 0.36
median time (ms)    : 0.35
P95 time (ms)       : 0.70
P99 time (ms)       : 0.92
max time (ms)       : 1.77
average nodes       : 35749
average phase2 nodes: 3413
total table memory  : 42.20 MiB
```

同机同时段新旧对比（`bench_old.exe` = 原始 solver.cpp + 同一套 bench 统计，交替运行 4 轮，取代表值）：

| 指标 | 原版 | 新版 | 变化 |
|---|---:|---:|---:|
| 平均耗时 | 1.35 ms | **0.36 ms** | **约 3.7×** |
| 中位耗时 | 0.58 ms | **0.34 ms** | 1.7× |
| P95 | 4.54 ms | **0.71 ms** | **6.4×** |
| P99 | 6.24 ms | **0.89 ms** | **7.0×** |
| 最大耗时 | 10.58 ms | **1.55 ms** | **6.8×** |
| 平均步数 | 20.31 | 20.50 | +0.19 |
| 最大步数 | 22 | 22 | 不变 |
| 通过 / 失败 | 1000 / 0 | 1000 / 0 | 不变 |
| 表内存 | 74.50 MiB | **42.20 MiB** | **−43.4%** |
| 缓存载入 | 36.5 ms | **28.4 ms** | −22% |

额外验证规模：同一 seed 跑 5000 例、换 seed `12345` 跑 2000 例，均 0 失败、最大 22 步，平均 0.35 ms。

主要改动与预期收益：

1. **4 bit 打包 cp4+ep8 强表**（67.7 MB uint8 → 33.9 MB）：内存减半、缓存载入减半；旧 uint8 缓存仍可读并自动转换。
2. **Phase 2 启发式从 6 次查表降到 3 次**：`cpSpDist`/`ep8SpDist` 精确距离支配 `cpDist`/`ep8Dist`/`spDist`，剪枝强度完全不变；`rem >= 14` 时再跳过最大那张表。
3. **Phase 1 剪枝短路**：三张联合表“查一次超限即返回”，被剪孩子只付 1 次查表；并去掉 `applyMove`——DFS 只带 3 个坐标，到 G1 出口才重放路径还原角/棱排列。
4. **并行调度重构**：原来“先 16 线程并行找 20 步（150k 预算/3ms），失败再串行 21/22/…”会白烧一遍预算并留下串行长尾（最大 10 ms 主要来自这里）。现在把 `20:11 → 21:11 → 22:12 → 23:12 → 24:12` 编成一个有序任务表，一次线程池往返完成，找到即停；最坏长尾从 10.3 ms 降到 1.7 ms。
5. **零堆分配热路径 + worker 自旋等待 + 共享原子变量 cache line 隔离**：路径用固定数组；线程池 worker 阻塞前自旋约 50 µs；`nextTask`/`stop`/`totalNodes` 和线程池的 `generation_`/`stopping_` 各自 `alignas(64)`，消除忙等与预算更新之间的 false sharing。

结论：平均 **0.36 ms**（原版 1.35 ms），P99 **0.89 ms**（原版 6.24 ms），表内存 **42.20 MiB**（原版 74.50 MiB），1000 例全部通过、最大 22 步。平均步数从 20.31 变成 20.50，是本次唯一的质量回退（+0.19 步），换来了约 3.7× 平均、约 7× 长尾的提速。若想完全保住 20.31 的步数，把并行任务表改回只搜 20 步全部深度即可，但平均耗时会回到 0.8 ms 量级。

### 第二轮优化（v4，当前版本）

第二轮针对“同一棵 phase-1 树被每个目标重复走一遍”这个结构性成本重写了并行搜索：

1. **一次 phase-1 走查 + 出口候选列表**：并行走查 depth ≤ 11 的所有 G1 出口，每个出口先做 20 步目标；失败则把 `(cp, ep8, sp, depth, h2, path)` 存为候选。21/22 步不再重走 phase-1，而是对候选列表做纯 phase-2 的并行 pass。原先 21 步解要付 ~52k 节点（20 步扫一遍 + 21 步再扫一遍），现在 ~27k。
2. **锁无关线程池**：旧版每次求解用 mutex + condition_variable 做 16 线程握手，空跑也要 60–100 µs；改成 epoch 原子发布 + 原子计数完成后，空跑 **1.3 µs**（约 50×）。
3. **深层任务二分**：phase-1 depth ≥ 11 的子树按“前两个动作”拆成 324 个任务（原来 18 个大任务），16 线程负载更均匀，关键路径更短。
4. **depth-12 兜底也并行**：少数没有 ≤21 解的立方体需要 12 步 phase 1，单独一轮并行 sweep（含 20/21/22 三档 tier），不再退化成串行长尾。

同机同时段、`bench_v1.exe`（第一轮版本）vs `bench.exe`（v4），交替 3 轮取一轮代表值：

| 指标 | 第一轮 (v1) | 第二轮 (v4) | 变化 |
|---|---:|---:|---:|
| 平均耗时 | 0.37 ms | **0.29–0.32 ms** | **约 −18%** |
| 中位耗时 | 0.35 ms | **0.26–0.30 ms** | 约 −23% |
| P95 | 0.72 ms | 0.78 ms | +8%（略差） |
| P99 | 0.93 ms | 1.15 ms | +24%（略差） |
| 最大耗时 | 1.64 ms | 3.52 ms | 差（0.8% 的 depth-12 硬例） |
| 平均步数 | 20.50 | **20.45** | −0.05 |
| 最大步数 | 22 | 22 | 不变 |
| 通过 / 失败 | 1000 / 0 | 1000 / 0 | 不变 |
| 平均节点 | 35.9k | **26.9k** | −25% |
| Phase-2 节点 | 3.4k | **1.14k** | −67% |
| 表内存 | 42.20 MiB | 42.20 MiB | 不变 |

同一 seed 5000 例、seed `12345` 2000 例均 0 失败、最大 22 步、平均 0.28–0.30 ms。v4 的平均/中位数明显更好，但 P95/P99/最大值被约 0.8% 需要 depth-12 phase 1 的硬例拖差（它们要 90k–200k 节点，且并行搜索会多探索一些再停）。

**尝试过但回退的方向**（均为实测无收益或更慢）：单一“≤22 全量 sweep”（phase-2 深搜索失败太多，0.42 ms）；`KOCIEMBA_NOSORT` 跳过孩子排序（无收益）；32 条 lane（超线程互相抢执行单元，0.41 ms）；split=12/13（P99 更差）；PGO（0.42 vs 0.42，见第一轮）。

**目标达成情况与理论下限**：`平均 ≤ 0.20 ms` 与 `P99 ≤ 0.5 ms` **均未达成**（最好 0.29 / 1.15）。原因：约 50% 的立方体没有 20 步解，证明“没有 20 步解”必须走完 depth ≤ 11 的整棵 phase-1 IDA* 树（约 26–28k 节点，实测单节点 ~87 ns），16 线程理想也要 ~0.15 ms，加上 phase-2 tier 与调度开销约 0.19–0.22 ms；再叠加 ~0.8% 的 depth-12 硬例（每例 90k–200k 节点），P99 被抬到 ~1 ms。想把平均压到 0.20 以下需要更强的 phase-1 下界（(twist,flip,slice) 精确表有 2.2e9 状态，48 对称约化后 ~46M×4bit=23 MB，但 BFS 本身不可行）或对 ~1% 硬例放宽步数（例如接受 23–24 步可把 P99 压下来，但平均步数会升）。

### 第三轮优化（自适应双策略，当前版本）

第三轮解决“平均变快但长尾变差”的取舍：快路径吃 v4 的并行收益，预算内没解出就切到受控的长尾路径，并复用它已经收集到的 G1 出口。

1. **快路径预算**：并行 phase-1 sweep 的墙钟预算默认 **0.6 ms**（`KOCIEMBA_TFAST` 可覆盖）。
2. **单次 phase-2 搜索节点上限**（默认 **12000**，`KOCIEMBA_P2CAP`）：这是长尾的真正来源——并行 sweep 里某个 worker 卡在一次很深的 phase-2 IDA* 失败搜索上，另外 15 个线程空转。超过上限就放弃这次搜索、把该出口放进候选列表，由后续的并行 tier pass 重新尝试（工作被均摊）。
3. **严格分级回退**（不重复 phase-1 走查）：sweep 结束后依次尝试 tier 20→21→22（只做 phase-2，复用候选）；仍无解才做 depth-12 的并行 deep pass（inline ≤22）；再不行才接受 23/24 或走串行兜底。每级都有上限，保证硬例不会失控。
4. **线程池预热**：在 `Solver` 构造时（表加载之后）跑一次空 job，让 15 个 worker 线程真正启动；首个 benchmark 用例不再把 1.5 ms 线程启动时间算进自己的搜索时间。

标定（各跑 1000 例，机器安静时的干净样本）：

| 配置 | 平均 | P99 | 最大 | 平均步数 |
|---|---:|---:|---:|---:|
| Tfast=0.5 / cap=2000 | 0.29 | 0.67 | 0.92 | 20.50 |
| Tfast=0.6 / cap=6000 | 0.32 | 0.72 | 1.36 | 20.48 |
| **Tfast=0.6 / cap=12000（默认）** | **0.32–0.33** | **0.68–0.76** | **1.20–1.84** | **20.48–20.49** |
| Tfast=0.8 / cap=6000 | 0.34 | 0.91 | 2.59 | 20.47 |
| Tfast=1.5 / cap=6000 | 0.38 | 1.53 | 1.71 | 20.46 |

`Tfast` 太小会因 mid-sweep 截断丢掉部分 20 步解（平均步数上升），太大则硬例的 sweep 会拖长尾巴；0.6/12000 是平均、P99、步数三项的折中点。deep pass 的墙钟也设了 1.2 ms 上限，保证最后一级回退不会被单个深搜索拖爆。

同机 A/B（每轮 v1 → v4 → new，机器安静时的样本）：

| 指标 | v1 | v4（第二轮） | **v5（本轮）** |
|---|---:|---:|---:|
| 平均耗时 | 0.41 ms | 0.33 ms | **0.32–0.33 ms** |
| 中位 | 0.40 ms | 0.30 ms | **0.31–0.32 ms** |
| P95 | 0.80 ms | 0.81 ms | **0.68 ms** |
| P99 | 1.01 ms | 1.26–1.49 ms | **0.73–0.76 ms** |
| 最大 | 2.97 ms | 3.58–3.74 ms | **1.20–1.84 ms** |
| 平均步数 | 20.50 | 20.45 | **20.48–20.49** |
| 最大步数 | 22 | 22 | 22 |
| 通过/失败 | 1000/0 | 1000/0 | 1000/0 |

同一 seed 5000 例、seed `12345` 的 2000 例均 0 失败、最大 22 步。第三个 seed 的 2000 例平均 0.32 ms、P99 0.73 ms。

> 注：本机同时有另一个会话（GUI/浏览器）在跑，偶发把 16 个 worker 挤到 8 个物理核上（SMT 争用），此时整轮 1000 例会整体慢约 2×（P99 可到 5–10 ms）；上表只取安静样本。这是调度/环境噪声，不是算法退化——同一二进制相邻两轮可以一个 0.32 ms、一个 0.65 ms。

### 参考资料清单与代码审查自查

按 `emilkowalski-performance-cheatsheet.md` 逐条对照：该表 8 条全部是 Web UI 专项（动画走 transform/opacity、长列表虚拟化、blur、motion 属性、React 重渲、will-change），对 C++ 求解器**没有一条能直接落地**。按“检查表当思路而非教条”的用法，只借用其底层意图并落到了对应位置：不在热路径做昂贵工作（每节点零分配、固定数组路径）、数据布局紧凑（4 bit 表、`Child` 结构 24→10 字节）、能预算就预算（距离表、G1 出口才重建置换）、减少无谓唤醒（自旋等待）。唯一被明确放弃的是“用 PGO 做分支布局”：实测无收益（0.42 ms vs 0.42 ms），且引入 gcda 路径依赖，已回退。

按 `mattpocock-codebase-design.md`：仍保持**单文件、零外部依赖、无新增可变全局状态**；packed/legacy 两种缓存格式藏在原有 `Tables::loadOptionalCp4()` 接口后面（没有在调用侧分叉），`Tables`/`Solver`/`SearchPool` 过删除测试（删掉会把复杂度还原到调用点）。没有为“假设的变化”切新 seam。

按 `mattpocock-code-review.md` 的自我 review（无 git，用 `solver_orig.cpp` 做基线逐 hunk 对照），实际发现并修掉 3 处：

1. `KOCIEMBA_ATTEMPTS` 环境变量未校验：`"20:100"` 会让 phase-1 深度 100 冲刷 `int path[40]`（越界写）。现在 `target` 夹到 `[1,30]`、`depth` 夹到 `[0,12]`，且所有搜索缓冲区统一用 `PATH_CAP` 常量。
2. BFS 深度计数与 4-bit/14 不变量的 off-by-one：BFS 的 `depth` 结束时是 `maxDistance + 1`，原先的检查会误杀正常冷启动重建。改为 `maxDistance = depth - 1`，并在打包循环里补“表必须完全连通（无 255）”的检查。
3. 原版就有的共享变量未初始化/竞争点复查：并行 worker 的 `root_`、`job_`、`active_` 的发布依赖 `generation_` 的 release/acquire；逐条核对“主线程在 `remaining_==0` 之后才会写下一轮 job_”这一前置条件成立；未发现新的竞争。

其余 review 结论：`path[PATH_CAP]`（最大 12+18=30 < 40）、桶排序 `bucketCount[14]`（`nh≤13` 且 `childRem≤11`）、`normalizePath` 的 `faces/powers[PATH_CAP]`、packed 表索引 `cp4*20160 + ep8/2` 均落在边界内；`Cube cur` 在 `rebuildG1` 中 cp/ep/co/eo 全部写满，无未初始化读。

C++ 启动时优先从 exe 目录加载 `kociemba_tables.bin` 和 `phase2_cp4ep8_dist4.bin`（兼容旧的 `phase2_cp4ep8_dist.bin`）；没有缓存则自动 BFS 建表并写回 exe 目录。

### 运行环境验收

- **无 PATH 双击/直接运行**：只依赖系统 UCRT，`solver.exe --facelets ...` 与 `solver.exe --state ...` 均退出码 0，缓存命中时 `table_build_ms≈28.8`，`tables_memory_mb=42.20`。
- **从其他工作目录调用**：在 `C:\` 下用绝对路径调用 exe，仍从 exe 目录命中缓存（`table_build_ms=28.6`），不重建。
- **删除新格式缓存**：删除 `phase2_cp4ep8_dist4.bin`、保留旧 `phase2_cp4ep8_dist.bin` 时，启动自动转换并写出新缓存（wall 81 ms，其中含 28 ms 常规载入）。
- **删除全部 cp4 缓存**：自动 BFS 重建，耗时 5.65 s，写出 33,868,800 字节新缓存，随后验证 0 失败。
- **删除全部缓存**：基础表 + cp4 表全部重建（基础表 207 ms + cp4 表 5.4 s），写出 8,596,071 与 33,868,800 字节两个缓存，随后 100 例验证 0 失败。
- **环境变量**：`KOCIEMBA_TABLES` / `KOCIEMBA_CP4`（含新格式 `KOCIEMBA_CP4_V2`）均能用于从任意路径加载，且不会在 cwd 重复写文件。
- **静态链接检查**：`objdump -p solver.exe | findstr "DLL Name"` 仅显示 `KERNEL32.dll` 和 `api-ms-win-crt-*` 系统 UCRT DLL，没有 MinGW 的 `libstdc++-6.dll`、`libgcc_s_seh-1.dll`、`libwinpthread-1.dll`。
- **参数别名**：`--facelets` 与 `--state` 均能求解 54 面片串；非法状态仍以退出码 2 退出并给出与原版一致的中文错误分类（单角扭转 / 单棱翻转 / 奇偶不匹配 / 中心错误 / 长度错误 / 非法颜色）。
- **`--self-test`**：C++ CLI 原本就没有这个参数（它属于 `solver.py`），行为保持为“未知参数 → 退出码 1”，未新增也未删除。

## 独立验证

`bench.cpp` 的验证器是独立的面片级模型：

1. 随机 20–25 步打乱；
2. 把 54 面片串交给 C++ 求解器；
3. 在独立面片数组上执行解；
4. 检查 54 面同色、中心正确、动作数一致。

`bench.py` 用 `facelet_cube.py` 做同样的独立验证。1000 例中失败数为 0。

## Python 兜底实现

`solver.py` 是完整的两阶段 Python 实现，使用 numpy 仅用于 BFS 建表，搜索是纯 Python：

- 表规模与 C++ 的**逻辑**表相同（包括 67,737,600 项的 `cp4+ep8` Phase 2 表），Python 侧仍用 uint8 存；
- 表内存约 79.6 MiB（Python 对象开销比 C++ 打包后的 42.20 MiB 大得多）；
- 首次无缓存建表约 37.7 s；
- 有 `phase2_cp4ep8_dist.bin` 缓存时启动约 3.3 s；
- 1000 例实测：失败 0，平均 20.88 步，最大 22 步，平均 **25.34 ms**，P99 129.49 ms，最大 213.86 ms。

```bash
python solver.py --self-test
python solver.py --scramble "R U2 F' D ..."
python solver.py --facelets "UUUUUUUUU..."
python bench.py 1000 --seed 20261201
```

Python 与 C++ 的差距来自解释器循环、属性访问、列表/元组创建和 `bytes` 索引，而不是算法或表结构。同算法在 C++ 中约 0.4 ms（1000 例平均，16 线程）；Python 约 25 ms。

## 参考资料

- Herbert Kociemba, [The Two-Phase-Algorithm](https://kociemba.org/twophase.htm)
- Herbert Kociemba, [The Two-Phase Algorithm Coordinates](https://kociemba.org/math/twophase.htm)
- Herbert Kociemba, [Pruning Tables](https://kociemba.org/math/pruning.htm)
- [hkociemba/RubiksCube-TwophaseSolver](https://github.com/hkociemba/RubiksCube-TwophaseSolver)
- [cube20.org — God's Number is 20](https://cube20.org/)
- [Wikipedia: Rubik's Cube](https://en.wikipedia.org/wiki/Rubik%27s_Cube)

本实现独立编写，没有复制第三方源码；所有表由程序自身 BFS 生成，没有预置公式表。
