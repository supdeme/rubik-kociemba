// solver.cpp
// -----------------------------------------------------------------------------
// Kociemba two-phase Rubik's Cube solver, C++17, no third-party dependencies.
//
// Build:
//   g++ -O2 -march=native -std=c++17 solver.cpp -o solver
//
// Conventions (see README.md for a longer explanation):
//   * Face colours / names are U R F D L B.
//   * A facelet string is 54 chars, faces in the order U R F D L B, each face
//     row-major 3x3.  This is the usual "URFDLB" facelet order:
//         U1 U2 U3 / U4 U5 U6 / U7 U8 U9
//         R1 R2 R3 / ...        ... and similarly F D L B.
//   * A quarter turn ("R", "U", ...) is clockwise when looking directly at that
//     face from outside the cube.  The geometry below is derived from
//     right-handed coordinates: x -> R, y -> U, z -> F.
//   * Corner positions/cubies: URF UFL ULB UBR DFR DLF DBL DRB (0..7)
//   * Edge positions/cubies:   UR UF UL UB DR DF DL DB FR FL BL BR (0..11)
//   * Corner orientation co: index in the standard corner facelet triple at
//     which the U/D colour occurs (0 = U/D face, 1 = second face, 2 = third).
//   * Edge orientation eo: 0 if the reference colour (U/D for U/D edges, F/B
//     for middle-slice edges) lies on its "axis" face, otherwise 1.
//
// The move tables themselves are generated at startup from a small geometric
// simplicial facelet model.  This avoids the usual copy/paste errors in hand
// written cubie move tables and makes the direction convention auditable.
// -----------------------------------------------------------------------------

#include <algorithm>
#include <array>
#include <cassert>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <atomic>
#include <cstring>
#include <fstream>
#include <functional>
#include <iomanip>
#include <thread>
#include <mutex>
#include <condition_variable>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#if defined(__GNUC__) && !defined(__clang__)
// The benchmark target is GCC/MinGW -O2.  Let GCC use its O3 inliner for the
// hot search loops as well; MSVC simply ignores this pragma.
#pragma GCC optimize("O3")
#endif

namespace kociemba {

// =============================================================================
// 1. Facelet geometry and the 18 face turns
// =============================================================================

enum Face { U = 0, R = 1, F = 2, D = 3, L = 4, B = 5 };
static const char FACE_CHAR[6] = {'U', 'R', 'F', 'D', 'L', 'B'};

// ---------------------------------------------------------------------------
// Cache-path helpers: executable directory first, then current directory,
// then an optional environment override.
// ---------------------------------------------------------------------------
static std::string executableDirectory() {
    char buf[32768];
#ifdef _WIN32
    DWORD n = GetModuleFileNameA(nullptr, buf, static_cast<DWORD>(sizeof(buf)));
    if (n == 0 || n >= sizeof(buf)) return std::string(".");
    std::string s(buf, n);
#else
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return std::string(".");
    buf[n] = '\0';
    std::string s(buf);
#endif
    size_t pos = s.find_last_of("\\/");
    if (pos == std::string::npos) return std::string(".");
    return s.substr(0, pos);
}

static std::string currentDirectory() {
    char buf[32768];
#ifdef _WIN32
    DWORD n = GetCurrentDirectoryA(static_cast<DWORD>(sizeof(buf)), buf);
    if (n == 0) return std::string(".");
    return std::string(buf, n);
#else
    if (!getcwd(buf, sizeof(buf))) return std::string(".");
    return std::string(buf);
#endif
}

static std::string joinPath(const std::string& dir, const char* name) {
    if (dir.empty() || dir == ".") return std::string(name);
    char last = dir.back();
    if (last == '\\' || last == '/') return dir + name;
    return dir + "/" + name;
}

static bool fileExists(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return static_cast<bool>(f);
}

static std::string findCacheForRead(const char* name, const char* envName) {
    std::string p = joinPath(executableDirectory(), name);
    if (fileExists(p)) return p;
    p = joinPath(currentDirectory(), name);
    if (fileExists(p)) return p;
    if (envName) {
        const char* e = std::getenv(envName);
        if (e && *e && fileExists(e)) return std::string(e);
    }
    return std::string();
}

static std::string cacheWritePath(const char* name, const char* envName) {
    if (envName) {
        const char* e = std::getenv(envName);
        if (e && *e) return std::string(e);
    }
    return joinPath(executableDirectory(), name);
}

// Clockwise quarter-turn rotations about the outward normal (right-handed xyz,
// x=R, y=U, z=F).  These were fixed empirically from the standard facelet
// layout; e.g. U sends URF -> UBR, R sends URF -> DFR, F sends URF -> DFR.
struct Vec3 {
    int x, y, z;
};

static void rotateVector(int face, int& x, int& y, int& z) {
    int nx = x, ny = y, nz = z;
    switch (face) {
        case U: nx = z;  nz = -x; break;  // +90 deg about +y
        case R: ny = -z; nz = y;  break;  // +90 deg about +x
        case F: nx = y;  ny = -x; break;  // -90 deg about +z
        case D: nx = -z; nz = x;  break;  // -90 deg about +y
        case L: ny = z;  nz = -y; break;  // -90 deg about +x
        case B: nx = -y; ny = x;  break;  // +90 deg about +z
    }
    x = nx; y = ny; z = nz;
}

static int posKey(int x, int y, int z) { return (x + 1) * 9 + (y + 1) * 3 + (z + 1); }
static int normalKey(int x, int y, int z) { return (x + 1) * 9 + (y + 1) * 3 + (z + 1); }

struct FaceletGeom {
    Vec3 pos;
    Vec3 normal;
};

static FaceletGeom g_faceletGeom[54];
static int g_faceletId[27][27];  // [position key][normal key] -> facelet index

static void initFaceletGeometry() {
    static bool done = false;
    if (done) return;
    done = true;
    std::memset(g_faceletId, -1, sizeof(g_faceletId));

    auto setFacelet = [](int face, int r, int c, int x, int y, int z,
                         int nx, int ny, int nz) {
        int idx = face * 9 + r * 3 + c;
        g_faceletGeom[idx].pos = {x, y, z};
        g_faceletGeom[idx].normal = {nx, ny, nz};
    };

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            // U face: viewed from above with B at the top, R at the right.
            setFacelet(U, r, c, -1 + c, 1, -1 + r, 0, 1, 0);
            // R face: viewed from +x, U at the top, F at the left.
            setFacelet(R, r, c, 1, 1 - r, 1 - c, 1, 0, 0);
            // F face: viewed from +z, U at the top, R at the right.
            setFacelet(F, r, c, -1 + c, 1 - r, 1, 0, 0, 1);
            // D face: viewed from below, F at the top, R at the right.
            setFacelet(D, r, c, -1 + c, -1, 1 - r, 0, -1, 0);
            // L face: viewed from -x, U at the top, B at the left.
            setFacelet(L, r, c, -1, 1 - r, -1 + c, -1, 0, 0);
            // B face: viewed from -z, U at the top, L at the left.
            setFacelet(B, r, c, 1 - c, 1 - r, -1, 0, 0, -1);
        }
    }

    for (int i = 0; i < 54; ++i) {
        const auto& g = g_faceletGeom[i];
        g_faceletId[posKey(g.pos.x, g.pos.y, g.pos.z)]
                   [normalKey(g.normal.x, g.normal.y, g.normal.z)] = i;
    }
}

static int findFacelet(const Vec3& pos, const Vec3& n) {
    return g_faceletId[posKey(pos.x, pos.y, pos.z)]
                      [normalKey(n.x, n.y, n.z)];
}

static bool inLayer(int face, const Vec3& pos) {
    switch (face) {
        case U: return pos.y == 1;
        case R: return pos.x == 1;
        case F: return pos.z == 1;
        case D: return pos.y == -1;
        case L: return pos.x == -1;
        case B: return pos.z == -1;
    }
    return false;
}

// faceletMove[mi][newFacelet] = oldFacelet.  Move index = face*3 + (power-1),
// power in {1,2,3}; 1 is clockwise, 2 is a half turn, 3 is counter-clockwise.
static uint8_t g_faceletMove[18][54];

static void buildFaceletMoves() {
    initFaceletGeometry();
    for (int face = 0; face < 6; ++face) {
        for (int power = 1; power <= 3; ++power) {
            int mi = face * 3 + power - 1;
            for (int old = 0; old < 54; ++old) {
                Vec3 p = g_faceletGeom[old].pos;
                Vec3 n = g_faceletGeom[old].normal;
                if (inLayer(face, p)) {
                    for (int q = 0; q < power; ++q) {
                        rotateVector(face, p.x, p.y, p.z);
                        rotateVector(face, n.x, n.y, n.z);
                    }
                }
                int nf = findFacelet(p, n);
                if (nf < 0) {
                    throw std::runtime_error("internal error: facelet geometry lookup failed");
                }
                g_faceletMove[mi][nf] = static_cast<uint8_t>(old);
            }
        }
    }
}

static void applyFaceletMove(const char in[54], int mi, char out[54]) {
    for (int i = 0; i < 54; ++i) out[i] = in[g_faceletMove[mi][i]];
}

// =============================================================================
// 2. Cubie level cube state, parsing and validation
// =============================================================================

// Standard Kociemba facelet triples.  The ordering of faces 1 and 2 is NOT a
// simple global axis order; it is the standard chiral order that makes corner
// twist sum to 0 mod 3 after every legal move.
static const int CORNER_FACELET[8][3] = {
    {8,  9, 20},  // URF: U9 R1 F3
    {6, 18, 38},  // UFL: U7 F1 L3
    {0, 36, 47},  // ULB: U1 L1 B3
    {2, 45, 11},  // UBR: U3 B1 R3
    {29, 26, 15}, // DFR: D3 F9 R7
    {27, 44, 24}, // DLF: D1 L9 F7
    {33, 53, 42}, // DBL: D7 B9 L7
    {35, 17, 51}, // DRB: D9 R9 B7
};

static const int EDGE_FACELET[12][2] = {
    {5, 10},  // UR: U6 R2
    {7, 19},  // UF: U8 F2
    {3, 37},  // UL: U4 L2
    {1, 46},  // UB: U2 B2
    {32, 16}, // DR: D6 R8
    {28, 25}, // DF: D2 F8
    {30, 43}, // DL: D4 L8
    {34, 52}, // DB: D8 B8
    {23, 12}, // FR: F6 R4
    {21, 41}, // FL: F4 L6
    {50, 39}, // BL: B6 L4
    {48, 14}, // BR: B4 R6
};

static const char CORNER_COLOR[8][3] = {
    {'U', 'R', 'F'}, {'U', 'F', 'L'}, {'U', 'L', 'B'}, {'U', 'B', 'R'},
    {'D', 'F', 'R'}, {'D', 'L', 'F'}, {'D', 'B', 'L'}, {'D', 'R', 'B'},
};

static const char EDGE_COLOR[12][2] = {
    {'U', 'R'}, {'U', 'F'}, {'U', 'L'}, {'U', 'B'},
    {'D', 'R'}, {'D', 'F'}, {'D', 'L'}, {'D', 'B'},
    {'F', 'R'}, {'F', 'L'}, {'B', 'L'}, {'B', 'R'},
};

struct Cube {
    uint8_t cp[8];   // position -> cubie
    uint8_t co[8];   // corner orientation 0..2
    uint8_t ep[12];  // position -> cubie
    uint8_t eo[12];  // edge orientation 0..1
};

static Cube solvedCube() {
    Cube c{};
    for (int i = 0; i < 8; ++i) { c.cp[i] = static_cast<uint8_t>(i); c.co[i] = 0; }
    for (int i = 0; i < 12; ++i) { c.ep[i] = static_cast<uint8_t>(i); c.eo[i] = 0; }
    return c;
}

static bool sameThreeColors(char a0, char a1, char a2,
                            char b0, char b1, char b2) {
    bool used[3] = {false, false, false};
    const char b[3] = {b0, b1, b2};
    const char a[3] = {a0, a1, a2};
    for (int i = 0; i < 3; ++i) {
        bool found = false;
        for (int j = 0; j < 3; ++j) {
            if (!used[j] && a[i] == b[j]) { used[j] = true; found = true; break; }
        }
        if (!found) return false;
    }
    return true;
}

static bool sameTwoColors(char a0, char a1, char b0, char b1) {
    return (a0 == b0 && a1 == b1) || (a0 == b1 && a1 == b0);
}

[[noreturn]] static void fail(const std::string& msg) {
    throw std::runtime_error(msg);
}

// Parse 54 facelets.  Throws std::runtime_error with a human readable message
// for every illegal state: wrong colours/centres, duplicate pieces, twist sum,
// flip sum or permutation parity mismatch.
static Cube parseFacelets(const std::string& in, bool validate = true) {
    std::string s;
    s.reserve(in.size());
    for (char ch : in) {
        if (!std::isspace(static_cast<unsigned char>(ch))) s.push_back(ch);
    }
    if (s.size() >= 3 && static_cast<unsigned char>(s[0]) == 0xEF &&
        static_cast<unsigned char>(s[1]) == 0xBB &&
        static_cast<unsigned char>(s[2]) == 0xBF) {
        s.erase(0, 3);
    }
    if (s.size() != 54) {
        fail("facelet string must contain exactly 54 non-space characters (got " +
             std::to_string(s.size()) + ")");
    }
    for (char ch : s) {
        if (std::strchr("URFDLB", ch) == nullptr) {
            fail(std::string("invalid facelet colour '") + ch + "' (expected U/R/F/D/L/B)");
        }
    }
    const char* centres = "URFDLB";
    for (int f = 0; f < 6; ++f) {
        if (s[f * 9 + 4] != centres[f]) {
            fail(std::string("centre of face ") + FACE_CHAR[f] + " must be '" +
                 centres[f] + "', got '" + s[f * 9 + 4] + "'");
        }
    }

    Cube c{};
    bool cornerSeen[8] = {};
    bool edgeSeen[12] = {};

    for (int p = 0; p < 8; ++p) {
        char a = s[CORNER_FACELET[p][0]];
        char b = s[CORNER_FACELET[p][1]];
        char d = s[CORNER_FACELET[p][2]];
        int cubie = -1;
        for (int k = 0; k < 8; ++k) {
            if (sameThreeColors(a, b, d, CORNER_COLOR[k][0], CORNER_COLOR[k][1],
                                CORNER_COLOR[k][2])) {
                if (cubie != -1) fail("ambiguous corner colours (duplicate colour in one corner)");
                cubie = k;
            }
        }
        if (cubie < 0) {
            fail("corner at position " + std::to_string(p) +
                 " has an invalid colour combination (sticker/centre mismatch)");
        }
        if (cornerSeen[cubie]) fail("duplicate corner cubie in facelet string");
        cornerSeen[cubie] = true;
        c.cp[p] = static_cast<uint8_t>(cubie);

        int ori = -1;
        for (int k = 0; k < 3; ++k) {
            char col = s[CORNER_FACELET[p][k]];
            if (col == 'U' || col == 'D') { ori = k; break; }
        }
        if (ori < 0) fail("corner without U/D sticker (invalid colour scheme)");
        c.co[p] = static_cast<uint8_t>(ori);
    }

    for (int p = 0; p < 12; ++p) {
        char a = s[EDGE_FACELET[p][0]];
        char b = s[EDGE_FACELET[p][1]];
        int cubie = -1;
        for (int k = 0; k < 12; ++k) {
            if (sameTwoColors(a, b, EDGE_COLOR[k][0], EDGE_COLOR[k][1])) {
                if (cubie != -1) {
                    fail("ambiguous edge colours (duplicate colour in one edge)");
                }
                cubie = k;
            }
        }
        if (cubie < 0) {
            fail("edge at position " + std::to_string(p) +
                 " has an invalid colour combination (sticker/centre mismatch)");
        }
        if (edgeSeen[cubie]) fail("duplicate edge cubie in facelet string");
        edgeSeen[cubie] = true;
        c.ep[p] = static_cast<uint8_t>(cubie);

        // Reference facelet: first facelet for every standard edge, i.e. the
        // U/D facelet for a U/D edge and the F/B facelet for a middle edge.
        int ref = 0;
        if (cubie < 4) {
            ref = (a == 'U' || a == 'D') ? 0 : 1;
        } else if (cubie < 8) {
            ref = (a == 'U' || a == 'D') ? 0 : 1;
        } else {
            ref = (a == 'F' || a == 'B') ? 0 : 1;
        }
        c.eo[p] = static_cast<uint8_t>(ref);
    }

    for (int k = 0; k < 8; ++k) if (!cornerSeen[k]) fail("missing corner cubie in facelet string");
    for (int k = 0; k < 12; ++k) if (!edgeSeen[k]) fail("missing edge cubie in facelet string");

    if (validate) {
        int twist = 0, flip = 0;
        for (int i = 0; i < 8; ++i) twist += c.co[i];
        for (int i = 0; i < 12; ++i) flip += c.eo[i];
        if (twist % 3 != 0) fail("illegal state: corner twist sum is not 0 mod 3 (single corner twist)");
        if (flip % 2 != 0) fail("illegal state: edge flip sum is not 0 mod 2 (single edge flip)");

        auto parity = [](const uint8_t* p, int n) {
            int inv = 0;
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j)
                    if (p[i] > p[j]) inv ^= 1;
            return inv;
        };
        if (parity(c.cp, 8) != parity(c.ep, 12)) {
            fail("illegal state: corner and edge permutation parity differ");
        }
    }
    return c;
}

// Inverse of parseFacelets: write the cubie state back into a 54-facelet string.
// This is used by the startup self-check (and is handy for debugging).
static std::string faceletsOf(const Cube& c) {
    std::string s(54, '?');
    for (int face = 0; face < 6; ++face) s[face * 9 + 4] = FACE_CHAR[face];
    for (int p = 0; p < 8; ++p) {
        int cubie = c.cp[p];
        int ori = c.co[p];
        for (int j = 0; j < 3; ++j) {
            s[CORNER_FACELET[p][(j + ori) % 3]] = CORNER_COLOR[cubie][j];
        }
    }
    for (int p = 0; p < 12; ++p) {
        int cubie = c.ep[p];
        int ori = c.eo[p];
        for (int j = 0; j < 2; ++j) {
            s[EDGE_FACELET[p][(j + ori) % 2]] = EDGE_COLOR[cubie][j];
        }
    }
    return s;
}

static bool isSolved(const Cube& c) {
    for (int i = 0; i < 8; ++i) if (c.cp[i] != i || c.co[i] != 0) return false;
    for (int i = 0; i < 12; ++i) if (c.ep[i] != i || c.eo[i] != 0) return false;
    return true;
}

// =============================================================================
// 3. Cubie move tables generated from the facelet geometry
// =============================================================================

// A move is applied as:
//   new.cp[i] = old.cp[cpPerm[mi][i]]
//   new.co[i] = old.co[cpPerm[mi][i]] + coAdd[mi][i]  (mod 3)
//   new.ep[i] = old.ep[epPerm[mi][i]]
//   new.eo[i] = old.eo[epPerm[mi][i]] ^ eoAdd[mi][i]
struct CubieMoves {
    uint8_t cpPerm[18][8];
    uint8_t coAdd[18][8];
    uint8_t epPerm[18][12];
    uint8_t eoAdd[18][12];
};

static CubieMoves g_moves;

static Cube applyMove(const Cube& c, int mi) {
    Cube r{};
    for (int i = 0; i < 8; ++i) {
        int old = g_moves.cpPerm[mi][i];
        r.cp[i] = c.cp[old];
        r.co[i] = static_cast<uint8_t>((c.co[old] + g_moves.coAdd[mi][i]) % 3);
    }
    for (int i = 0; i < 12; ++i) {
        int old = g_moves.epPerm[mi][i];
        r.ep[i] = c.ep[old];
        r.eo[i] = static_cast<uint8_t>(c.eo[old] ^ g_moves.eoAdd[mi][i]);
    }
    return r;
}

static void buildCubieMoves() {
    buildFaceletMoves();
    const std::string solved =
        "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB";
    char facelet[54];
    std::memcpy(facelet, solved.data(), 54);
    for (int mi = 0; mi < 18; ++mi) {
        char moved[54];
        applyFaceletMove(facelet, mi, moved);
        Cube c = parseFacelets(std::string(moved, moved + 54), true);
        std::string rt = faceletsOf(c);
        if (rt != std::string(moved, moved + 54)) {
            std::string detail;
            for (int i = 0; i < 54; ++i) {
                if (rt[i] != moved[i]) {
                    detail += " done=" + std::string(moved + i, 1) + " back=" +
                              std::string(rt, i, 1) + " @" + std::to_string(i) + ";";
                }
            }
            throw std::runtime_error("internal error: facelet -> cubie -> facelet round-trip failed for move " +
                                     std::to_string(mi) + ":" + detail);
        }
        for (int i = 0; i < 8; ++i) {
            g_moves.cpPerm[mi][i] = c.cp[i];
            g_moves.coAdd[mi][i] = c.co[i];
        }
        for (int i = 0; i < 12; ++i) {
            g_moves.epPerm[mi][i] = c.ep[i];
            g_moves.eoAdd[mi][i] = c.eo[i];
        }
    }

    // Sanity checks: every move is a permutation and the inverse move is exact.
    for (int mi = 0; mi < 18; ++mi) {
        bool seenC[8] = {}, seenE[12] = {};
        for (int i = 0; i < 8; ++i) {
            if (g_moves.cpPerm[mi][i] >= 8 || seenC[g_moves.cpPerm[mi][i]]) {
                throw std::runtime_error("internal error: bad corner move permutation");
            }
            seenC[g_moves.cpPerm[mi][i]] = true;
        }
        for (int i = 0; i < 12; ++i) {
            if (g_moves.epPerm[mi][i] >= 12 || seenE[g_moves.epPerm[mi][i]]) {
                throw std::runtime_error("internal error: bad edge move permutation");
            }
            seenE[g_moves.epPerm[mi][i]] = true;
        }
        int inv = (mi / 3) * 3 + (2 - (mi % 3));
        Cube c = solvedCube();
        for (int k = 0; k < 7; ++k) c = applyMove(c, 17 - (k * 5) % 18);
        Cube c2 = applyMove(applyMove(c, mi), inv);
        for (int i = 0; i < 8; ++i) {
            if (c2.cp[i] != c.cp[i] || c2.co[i] != c.co[i]) {
                throw std::runtime_error("internal error: corner move inverse failed");
            }
        }
        for (int i = 0; i < 12; ++i) {
            if (c2.ep[i] != c.ep[i] || c2.eo[i] != c.eo[i]) {
                throw std::runtime_error("internal error: edge move inverse failed");
            }
        }
    }

    // Cross-check the cubie additive orientation update against the facelet
    // model on a long random walk.  This catches orientation-sign errors that
    // an inverse test alone would not detect.
    {
        std::mt19937 rng(0xC0FFEEu);
        char state[54];
        std::memcpy(state, solved.data(), 54);
        for (int step = 0; step < 300; ++step) {
            Cube c = parseFacelets(std::string(state, state + 54), true);
            int mi = static_cast<int>(rng() % 18);
            char nf[54];
            applyFaceletMove(state, mi, nf);
            Cube c2 = applyMove(c, mi);
            if (faceletsOf(c2) != std::string(nf, nf + 54)) {
                throw std::runtime_error(
                    "internal error: cubie move table disagrees with facelet model "
                    "(corner/edge orientation update)");
            }
            std::memcpy(state, nf, 54);
        }
    }
}

// =============================================================================
// 4. Permutation ranking / coordinate encodings
// =============================================================================

static int factorial[13];

static void initFactorials() {
    factorial[0] = 1;
    for (int i = 1; i < 13; ++i) factorial[i] = factorial[i - 1] * i;
}

// Lexicographic rank in [0, n!-1].
static int permRank(const uint8_t* p, int n) {
    int rank = 0;
    for (int i = 0; i < n; ++i) {
        int smaller = 0;
        for (int j = i + 1; j < n; ++j) if (p[j] < p[i]) ++smaller;
        rank += smaller * factorial[n - 1 - i];
    }
    return rank;
}

static void permUnrank(int rank, int n, uint8_t* out) {
    bool used[12] = {};
    for (int i = 0; i < n; ++i) {
        int f = factorial[n - 1 - i];
        int d = rank / f;
        rank %= f;
        int k = 0, cnt = 0;
        for (; k < n; ++k) {
            if (!used[k]) {
                if (cnt == d) break;
                ++cnt;
            }
        }
        out[i] = static_cast<uint8_t>(k);
        used[k] = true;
    }
}

static int twistOf(const Cube& c) {
    int r = 0;
    for (int i = 0; i < 7; ++i) r = r * 3 + c.co[i];
    return r;
}

static void twistDecode(int idx, uint8_t co[8]) {
    int sum = 0;
    for (int i = 6; i >= 0; --i) {
        co[i] = static_cast<uint8_t>(idx % 3);
        sum += co[i];
        idx /= 3;
    }
    co[7] = static_cast<uint8_t>((3 - sum % 3) % 3);
}

static int flipOf(const Cube& c) {
    int r = 0;
    for (int i = 0; i < 11; ++i) r = r * 2 + c.eo[i];
    return r;
}

static void flipDecode(int idx, uint8_t eo[12]) {
    int sum = 0;
    for (int i = 10; i >= 0; --i) {
        eo[i] = static_cast<uint8_t>(idx & 1);
        sum += eo[i];
        idx >>= 1;
    }
    eo[11] = static_cast<uint8_t>(sum & 1);
}

// C(12,4) slice combination coordinate.  Selected positions are exactly the
// four positions that currently contain the middle-slice edge cubies 8..11.
static int binom[13][13];
static int g_maskOfSlice[495];

static void initSliceTables() {
    for (int n = 0; n <= 12; ++n) {
        binom[n][0] = 1;
        for (int k = 1; k <= n; ++k) {
            binom[n][k] = binom[n - 1][k - 1] + (k <= n - 1 ? binom[n - 1][k] : 0);
        }
        for (int k = n + 1; k <= 12; ++k) binom[n][k] = 0;
    }
    for (int mask = 0; mask < (1 << 12); ++mask) {
        int bits = 0;
        for (int b = 0; b < 12; ++b) bits += (mask >> b) & 1;
        if (bits != 4) continue;
        int rank = 0, j = 0;
        for (int p = 0; p < 12; ++p) {
            if ((mask >> p) & 1) {
                rank += binom[p][j + 1];
                ++j;
            }
        }
        g_maskOfSlice[rank] = mask;
    }
}

static int sliceRankMask(int mask) {
    int rank = 0, j = 0;
    for (int p = 0; p < 12; ++p) {
        if ((mask >> p) & 1) {
            rank += binom[p][j + 1];
            ++j;
        }
    }
    return rank;
}

static int sliceOf(const Cube& c) {
    int mask = 0;
    for (int i = 0; i < 12; ++i) {
        if (c.ep[i] >= 8) mask |= 1 << i;
    }
    return sliceRankMask(mask);
}

static constexpr int SOLVED_SLICE = 494;  // positions {8,9,10,11}

// =============================================================================
// 5. Move and pruning tables
// =============================================================================

static const int PHASE2_MOVES[10] = {
    0, 1, 2,       // U U2 U'
    9, 10, 11,     // D D2 D'
    4, 7, 13, 16   // R2 F2 L2 B2
};

// Optional strong phase-2 table: placements of 4 corners (1680 patterns) x
// full U/D edge permutation (40320) = 67,737,600 entries.  It is loaded from
// a binary cache when present; without it the solver still works with the
// smaller phase-2 tables.
static const int CP4_WEIGHTS[4] = {210, 30, 5, 1};
static int g_cp4OfCp[40320];
static uint16_t g_cp4Move[1680][10];

static int cp4RankPositions(const int pos[4]) {
    bool used[8] = {};
    int rank = 0;
    for (int i = 0; i < 4; ++i) {
        int d = 0, v = pos[i];
        for (int j = 0; j < v; ++j) if (!used[j]) ++d;
        rank += d * CP4_WEIGHTS[i];
        used[v] = true;
    }
    return rank;
}

static void buildCp4OfCp() {
    for (int cpr = 0; cpr < 40320; ++cpr) {
        uint8_t cp[8];
        permUnrank(cpr, 8, cp);
        int pos[4] = {0, 0, 0, 0};
        for (int p = 0; p < 8; ++p) {
            if (cp[p] < 4) pos[cp[p]] = p;
        }
        g_cp4OfCp[cpr] = cp4RankPositions(pos);
    }
    for (int r = 0; r < 1680; ++r) {
        bool used[8] = {};
        int pos[4];
        int rank = r;
        for (int i = 0; i < 4; ++i) {
            int d = rank / CP4_WEIGHTS[i];
            rank %= CP4_WEIGHTS[i];
            int v = 0, cnt = 0;
            for (; v < 8; ++v) {
                if (!used[v]) {
                    if (cnt == d) break;
                    ++cnt;
                }
            }
            pos[i] = v;
            used[v] = true;
        }
        for (int j = 0; j < 10; ++j) {
            int m = PHASE2_MOVES[j];
            int oldToNew[8];
            for (int newPos = 0; newPos < 8; ++newPos) {
                oldToNew[g_moves.cpPerm[m][newPos]] = newPos;
            }
            int np[4];
            for (int k = 0; k < 4; ++k) np[k] = oldToNew[pos[k]];
            g_cp4Move[r][j] = static_cast<uint16_t>(cp4RankPositions(np));
        }
    }
    if (std::getenv("KOCIEMBA_DUMP_CP4MOVE")) {
        std::ofstream out("cp4move_cpp.bin", std::ios::binary);
        out.write(reinterpret_cast<const char*>(g_cp4Move),
                  sizeof(g_cp4Move));
    }
}

static void buildAllowedMoves();

struct Tables {
    // Phase 1 move tables (18 moves).
    std::vector<uint16_t> twistMove;   // 2187 * 18
    std::vector<uint16_t> flipMove;    // 2048 * 18
    std::vector<uint16_t> sliceMove;   // 495 * 18

    // Phase 2 move tables (10 moves).
    std::vector<uint16_t> cpMove;      // 40320 * 10
    std::vector<uint16_t> ep8Move;     // 40320 * 10
    std::vector<uint16_t> spMove;      // 24 * 10

    // Phase 1 pruning tables.  Each byte is a lower bound on the number of
    // moves to reach the phase-1 goal, ignoring coordinates not in that table.
    std::vector<uint8_t> twistDist;    // 2187
    std::vector<uint8_t> flipDist;     // 2048
    std::vector<uint8_t> sliceDist;    // 495
    std::vector<uint8_t> coSliceDist;  // 2187*495
    std::vector<uint8_t> eoSliceDist;  // 2048*495
    std::vector<uint8_t> coEoDist;     // 2187*2048

    // Phase 2 pruning tables, all within G1.
    std::vector<uint8_t> cpDist;       // 40320
    std::vector<uint8_t> ep8Dist;      // 40320
    std::vector<uint8_t> spDist;       // 24
    std::vector<uint8_t> cpSpDist;     // 40320*24
    std::vector<uint8_t> ep8SpDist;    // 40320*24
    std::vector<uint8_t> cp4Ep8Dist;   // optional 1680*40320
    bool hasCp4Ep8 = false;
    std::string tableCachePath;

    double buildMs = 0.0;
    size_t memoryBytes = 0;
    bool ready = false;
    bool cacheLoaded = false;

    static Tables& get() {
        static Tables t;
        return t;
    }

    void build();
    size_t computeMemory() const;
    bool loadDistanceCache(const std::string& path);
    void saveDistanceCache(const std::string& path) const;
    void loadOptionalCp4();
};

static const uint32_t TABLE_CACHE_MAGIC = 0x4B433250u;  // "KC2P"
static const uint32_t TABLE_CACHE_VERSION = 1u;
static const char* TABLE_CACHE_FILE = "kociemba_tables.bin";
static const size_t TABLE_CACHE_PAYLOAD =
    2187ull + 2048ull + 495ull + 1082565ull + 1013760ull + 4478976ull +
    40320ull + 40320ull + 24ull + 967680ull + 967680ull;

template <class NextFn>
static void bfsDistances(int states, int nMoves, int start,
                         std::vector<uint8_t>& dist, NextFn next) {
    dist.assign(states, 255);
    std::vector<int> queue(states);
    int head = 0, tail = 0;
    dist[start] = 0;
    queue[tail++] = start;
    while (head < tail) {
        int s = queue[head++];
        int d = static_cast<int>(dist[s]) + 1;
        for (int m = 0; m < nMoves; ++m) {
            int ns = next(s, m);
            if (dist[ns] == 255) {
                dist[ns] = static_cast<uint8_t>(d);
                queue[tail++] = ns;
            }
        }
    }
}

bool Tables::loadDistanceCache(const std::string& path) {
    if (path.empty()) return false;
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return false;
    std::streamoff size = in.tellg();
    const std::streamoff expected =
        static_cast<std::streamoff>(sizeof(uint32_t) * 2 + sizeof(uint64_t) +
                                    TABLE_CACHE_PAYLOAD);
    if (size != expected) return false;
    in.seekg(0, std::ios::beg);
    uint32_t magic = 0, version = 0;
    uint64_t payload = 0;
    in.read(reinterpret_cast<char*>(&magic), sizeof(magic));
    in.read(reinterpret_cast<char*>(&version), sizeof(version));
    in.read(reinterpret_cast<char*>(&payload), sizeof(payload));
    if (!in || magic != TABLE_CACHE_MAGIC || version != TABLE_CACHE_VERSION ||
        payload != TABLE_CACHE_PAYLOAD) {
        return false;
    }
    auto loadVec = [&](auto& v, size_t n) {
        v.resize(n);
        in.read(reinterpret_cast<char*>(v.data()),
                static_cast<std::streamsize>(n * sizeof(v[0])));
        return static_cast<bool>(in);
    };
    if (!loadVec(twistDist, 2187)) return false;
    if (!loadVec(flipDist, 2048)) return false;
    if (!loadVec(sliceDist, 495)) return false;
    if (!loadVec(coSliceDist, 2187 * 495)) return false;
    if (!loadVec(eoSliceDist, 2048 * 495)) return false;
    if (!loadVec(coEoDist, 2187 * 2048)) return false;
    if (!loadVec(cpDist, 40320)) return false;
    if (!loadVec(ep8Dist, 40320)) return false;
    if (!loadVec(spDist, 24)) return false;
    if (!loadVec(cpSpDist, 40320 * 24)) return false;
    if (!loadVec(ep8SpDist, 40320 * 24)) return false;
    return true;
}

void Tables::saveDistanceCache(const std::string& path) const {
    if (path.empty()) return;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return;
    const uint32_t magic = TABLE_CACHE_MAGIC;
    const uint32_t version = TABLE_CACHE_VERSION;
    const uint64_t payload = TABLE_CACHE_PAYLOAD;
    out.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
    out.write(reinterpret_cast<const char*>(&version), sizeof(version));
    out.write(reinterpret_cast<const char*>(&payload), sizeof(payload));
    auto saveVec = [&](const auto& v) {
        out.write(reinterpret_cast<const char*>(v.data()),
                  static_cast<std::streamsize>(v.size() * sizeof(v[0])));
    };
    saveVec(twistDist);
    saveVec(flipDist);
    saveVec(sliceDist);
    saveVec(coSliceDist);
    saveVec(eoSliceDist);
    saveVec(coEoDist);
    saveVec(cpDist);
    saveVec(ep8Dist);
    saveVec(spDist);
    saveVec(cpSpDist);
    saveVec(ep8SpDist);
}

void Tables::loadOptionalCp4() {
    buildCp4OfCp();
    const size_t expected = static_cast<size_t>(1680) * 40320;
    std::string path = findCacheForRead("phase2_cp4ep8_dist.bin", "KOCIEMBA_CP4");
    if (!path.empty()) {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (in && static_cast<size_t>(in.tellg()) == expected) {
            in.seekg(0, std::ios::beg);
            cp4Ep8Dist.resize(expected);
            in.read(reinterpret_cast<char*>(cp4Ep8Dist.data()),
                    static_cast<std::streamsize>(expected));
            if (in) {
                hasCp4Ep8 = true;
                return;
            }
            cp4Ep8Dist.clear();
        }
    }

    if (std::getenv("KOCIEMBA_DUMP_EP8")) {
        std::ofstream out("ep8move_cpp.bin", std::ios::binary);
        out.write(reinterpret_cast<const char*>(ep8Move.data()),
                  static_cast<std::streamsize>(ep8Move.size() * sizeof(uint16_t)));
    }
    // No usable cache: build the table from BFS.  States are 27-bit values,
    // stored in a 27-bit bitstream (3.375 bytes/state).  This keeps peak RAM
    // near 230 MB instead of ~290 MB for a plain uint32_t queue.
    struct PackedFrontier {
        std::vector<uint8_t> data;
        size_t n = 0;
        size_t bitpos = 0;
        void ensure(size_t bytes) {
            if (data.size() < bytes) data.resize(bytes, 0);
        }
        void push(uint32_t s) {
            size_t byte = bitpos >> 3;
            unsigned shift = static_cast<unsigned>(bitpos & 7);
            ensure(byte + 8);
            uint64_t word;
            std::memcpy(&word, &data[byte], 8);
            word |= static_cast<uint64_t>(s) << shift;
            std::memcpy(&data[byte], &word, 8);
            bitpos += 27;
            ++n;
        }
        uint32_t get(size_t idx) const {
            size_t bit = idx * 27;
            size_t byte = bit >> 3;
            unsigned shift = static_cast<unsigned>(bit & 7);
            uint64_t word;
            std::memcpy(&word, &data[byte], 8);
            return static_cast<uint32_t>((word >> shift) & 0x7FFFFFFu);
        }
        size_t size() const { return n; }
        bool empty() const { return n == 0; }
        void clear() { n = 0; bitpos = 0; data.clear(); }
        void swap(PackedFrontier& o) {
            data.swap(o.data);
            std::swap(n, o.n);
            std::swap(bitpos, o.bitpos);
        }
    };

    std::vector<uint8_t> dist(expected, 255);
    PackedFrontier frontier, next;
    dist[0] = 0;
    frontier.push(0);
    int depth = 0;
    while (!frontier.empty()) {
        ++depth;
        next.clear();
        for (size_t idx = 0; idx < frontier.size(); ++idx) {
            uint32_t s = frontier.get(idx);
            int cp4 = static_cast<int>(s / 40320);
            int ep8 = static_cast<int>(s - static_cast<uint32_t>(cp4) * 40320);
            const uint16_t* cm = g_cp4Move[cp4];
            const uint16_t* em = &ep8Move[static_cast<size_t>(ep8) * 10];
            for (int j = 0; j < 10; ++j) {
                uint32_t ns = static_cast<uint32_t>(cm[j]) * 40320 + em[j];
                if (dist[ns] == 255) {
                    dist[ns] = static_cast<uint8_t>(depth);
                    next.push(ns);
                }
            }
        }
        frontier.swap(next);
    }
    cp4Ep8Dist = std::move(dist);
    hasCp4Ep8 = true;
    std::string outPath = cacheWritePath("phase2_cp4ep8_dist.bin", "KOCIEMBA_CP4");
    if (!outPath.empty()) {
        std::ofstream out(outPath, std::ios::binary | std::ios::trunc);
        if (out) {
            out.write(reinterpret_cast<const char*>(cp4Ep8Dist.data()),
                      static_cast<std::streamsize>(expected));
        }
    }
}

void Tables::build() {
    if (ready) return;
    auto t0 = std::chrono::steady_clock::now();

    initFactorials();
    initSliceTables();
    buildCubieMoves();
    buildAllowedMoves();
    const Cube solved = solvedCube();

    // ---- Phase 1 coordinate move tables ------------------------------------
    twistMove.assign(2187 * 18, 0);
    for (int t = 0; t < 2187; ++t) {
        Cube c = solved;
        twistDecode(t, c.co);
        for (int m = 0; m < 18; ++m) {
            twistMove[t * 18 + m] = static_cast<uint16_t>(twistOf(applyMove(c, m)));
        }
    }

    flipMove.assign(2048 * 18, 0);
    for (int f = 0; f < 2048; ++f) {
        Cube c = solved;
        flipDecode(f, c.eo);
        for (int m = 0; m < 18; ++m) {
            flipMove[f * 18 + m] = static_cast<uint16_t>(flipOf(applyMove(c, m)));
        }
    }

    sliceMove.assign(495 * 18, 0);
    for (int s = 0; s < 495; ++s) {
        int mask = g_maskOfSlice[s];
        for (int m = 0; m < 18; ++m) {
            int nm = 0;
            for (int i = 0; i < 12; ++i) {
                if ((mask >> g_moves.epPerm[m][i]) & 1) nm |= 1 << i;
            }
            sliceMove[s * 18 + m] = static_cast<uint16_t>(sliceRankMask(nm));
        }
    }

    // ---- Phase 2 coordinate move tables ------------------------------------
    cpMove.assign(40320 * 10, 0);
    for (int r = 0; r < 40320; ++r) {
        uint8_t p[8];
        permUnrank(r, 8, p);
        Cube c = solved;
        std::memcpy(c.cp, p, 8);
        for (int j = 0; j < 10; ++j) {
            Cube d = applyMove(c, PHASE2_MOVES[j]);
            cpMove[r * 10 + j] = static_cast<uint16_t>(permRank(d.cp, 8));
        }
    }

    ep8Move.assign(40320 * 10, 0);
    for (int r = 0; r < 40320; ++r) {
        uint8_t p[8];
        permUnrank(r, 8, p);
        Cube c = solved;
        std::memcpy(c.ep, p, 8);
        for (int j = 0; j < 10; ++j) {
            Cube d = applyMove(c, PHASE2_MOVES[j]);
            ep8Move[r * 10 + j] = static_cast<uint16_t>(permRank(d.ep, 8));
        }
    }

    spMove.assign(24 * 10, 0);
    for (int r = 0; r < 24; ++r) {
        uint8_t p[4];
        permUnrank(r, 4, p);
        Cube c = solved;
        for (int i = 0; i < 4; ++i) c.ep[8 + i] = static_cast<uint8_t>(8 + p[i]);
        for (int j = 0; j < 10; ++j) {
            Cube d = applyMove(c, PHASE2_MOVES[j]);
            spMove[r * 10 + j] = static_cast<uint16_t>(permRank(d.ep + 8, 4));
        }
    }

    // Fast path: the 8.2 MiB distance-table cache removes all BFS work.
    tableCachePath = findCacheForRead(TABLE_CACHE_FILE, "KOCIEMBA_TABLES");
    if (loadDistanceCache(tableCachePath)) {
        cacheLoaded = true;
        loadOptionalCp4();
        memoryBytes = computeMemory();
        buildMs = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        ready = true;
        return;
    }

    // ---- Phase 1 distances -------------------------------------------------
    twistDist.assign(2187, 255);
    {
        std::vector<int> q(2187);
        int head = 0, tail = 0;
        twistDist[0] = 0; q[tail++] = 0;
        while (head < tail) {
            int s = q[head++];
            int d = twistDist[s] + 1;
            for (int m = 0; m < 18; ++m) {
                int ns = twistMove[s * 18 + m];
                if (twistDist[ns] == 255) { twistDist[ns] = static_cast<uint8_t>(d); q[tail++] = ns; }
            }
        }
    }
    flipDist.assign(2048, 255);
    {
        std::vector<int> q(2048);
        int head = 0, tail = 0;
        flipDist[0] = 0; q[tail++] = 0;
        while (head < tail) {
            int s = q[head++];
            int d = flipDist[s] + 1;
            for (int m = 0; m < 18; ++m) {
                int ns = flipMove[s * 18 + m];
                if (flipDist[ns] == 255) { flipDist[ns] = static_cast<uint8_t>(d); q[tail++] = ns; }
            }
        }
    }
    sliceDist.assign(495, 255);
    {
        std::vector<int> q(495);
        int head = 0, tail = 0;
        sliceDist[SOLVED_SLICE] = 0; q[tail++] = SOLVED_SLICE;
        while (head < tail) {
            int s = q[head++];
            int d = sliceDist[s] + 1;
            for (int m = 0; m < 18; ++m) {
                int ns = sliceMove[s * 18 + m];
                if (sliceDist[ns] == 255) { sliceDist[ns] = static_cast<uint8_t>(d); q[tail++] = ns; }
            }
        }
    }

    // Combined phase 1 tables, 2187*495 and 2048*495.
    bfsDistances(2187 * 495, 18, SOLVED_SLICE,
                 coSliceDist, [&](int s, int m) {
                     int t = s / 495, sl = s % 495;
                     return static_cast<int>(twistMove[t * 18 + m]) * 495 +
                            sliceMove[sl * 18 + m];
                 });
    bfsDistances(2048 * 495, 18, SOLVED_SLICE,
                 eoSliceDist, [&](int s, int m) {
                     int f = s / 495, sl = s % 495;
                     return static_cast<int>(flipMove[f * 18 + m]) * 495 +
                            sliceMove[sl * 18 + m];
                 });
    bfsDistances(2187 * 2048, 18, 0, coEoDist, [&](int s, int m) {
        int t = s / 2048, f = s % 2048;
        return static_cast<int>(twistMove[t * 18 + m]) * 2048 +
               flipMove[f * 18 + m];
    });

    // Cross-check phase-2 coordinate move tables against actual cubie states.
    {
        std::mt19937 rng(0x1234567u);
        for (int trial = 0; trial < 5000; ++trial) {
            uint8_t cpp[8], epp[8], spp[4];
            permUnrank(static_cast<int>(rng() % 40320), 8, cpp);
            permUnrank(static_cast<int>(rng() % 40320), 8, epp);
            permUnrank(static_cast<int>(rng() % 24), 4, spp);
            Cube c = solved;
            std::memcpy(c.cp, cpp, 8);
            std::memcpy(c.ep, epp, 8);
            for (int i = 0; i < 4; ++i) c.ep[8 + i] = static_cast<uint8_t>(8 + spp[i]);
            int cp = permRank(c.cp, 8);
            int ep = permRank(c.ep, 8);
            int sp = permRank(c.ep + 8, 4);
            for (int j = 0; j < 10; ++j) {
                Cube d = applyMove(c, PHASE2_MOVES[j]);
                int ncp = permRank(d.cp, 8);
                int nep = permRank(d.ep, 8);
                int nsp = permRank(d.ep + 8, 4);
                if (ncp != cpMove[cp * 10 + j] || nep != ep8Move[ep * 10 + j] ||
                    nsp != spMove[sp * 10 + j]) {
                    throw std::runtime_error(
                        "internal error: phase-2 coordinate move table mismatch trial=" +
                        std::to_string(trial) + " cp=" + std::to_string(cp) +
                        " ep=" + std::to_string(ep) + " sp=" + std::to_string(sp) +
                        " move=" + std::to_string(PHASE2_MOVES[j]) +
                        " got cp=" + std::to_string(ncp) + "/" + std::to_string(cpMove[cp * 10 + j]) +
                        " ep=" + std::to_string(nep) + "/" + std::to_string(ep8Move[ep * 10 + j]) +
                        " sp=" + std::to_string(nsp) + "/" + std::to_string(spMove[sp * 10 + j]));
                }
            }
        }
    }

    // ---- Phase 2 distances -------------------------------------------------
    bfsDistances(40320, 10, 0, cpDist, [&](int s, int m) {
        return static_cast<int>(cpMove[s * 10 + m]);
    });
    bfsDistances(40320, 10, 0, ep8Dist, [&](int s, int m) {
        return static_cast<int>(ep8Move[s * 10 + m]);
    });
    bfsDistances(24, 10, 0, spDist, [&](int s, int m) {
        return static_cast<int>(spMove[s * 10 + m]);
    });
    bfsDistances(40320 * 24, 10, 0, cpSpDist, [&](int s, int m) {
        int cp = s / 24, sp = s % 24;
        return static_cast<int>(cpMove[cp * 10 + m]) * 24 +
               spMove[sp * 10 + m];
    });
    bfsDistances(40320 * 24, 10, 0, ep8SpDist, [&](int s, int m) {
        int ep = s / 24, sp = s % 24;
        return static_cast<int>(ep8Move[ep * 10 + m]) * 24 +
               spMove[sp * 10 + m];
    });

    loadOptionalCp4();
    if (!tableCachePath.empty()) saveDistanceCache(tableCachePath);
    else saveDistanceCache(cacheWritePath(TABLE_CACHE_FILE, "KOCIEMBA_TABLES"));
    memoryBytes = computeMemory();
    auto t1 = std::chrono::steady_clock::now();
    buildMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    ready = true;
}

size_t Tables::computeMemory() const {
    size_t b = 0;
    auto add = [&](const auto& v) { b += v.capacity() * sizeof(v[0]); };
    add(twistMove); add(flipMove); add(sliceMove);
    add(cpMove); add(ep8Move); add(spMove);
    add(twistDist); add(flipDist); add(sliceDist);
    add(coSliceDist); add(eoSliceDist); add(coEoDist);
    add(cpDist); add(ep8Dist); add(spDist); add(cpSpDist); add(ep8SpDist);
    add(cp4Ep8Dist);
    return b;
}

// =============================================================================
// 6. Search
// =============================================================================

static std::string moveName(int mi) {
    int face = mi / 3;
    int power = mi % 3 + 1;
    std::string s(1, FACE_CHAR[face]);
    if (power == 2) s += '2';
    else if (power == 3) s += '\'';
    return s;
}

// Combine consecutive turns of the same face; e.g. R R2 -> R', U U -> remove.
static std::vector<int> normalizePath(const std::vector<int>& raw) {
    std::vector<int> faces;
    std::vector<int> powers;
    for (int mi : raw) {
        int face = mi / 3;
        int power = mi % 3 + 1;
        if (!faces.empty() && faces.back() == face) {
            powers.back() = (powers.back() + power) & 3;
            if (powers.back() == 0) {
                faces.pop_back();
                powers.pop_back();
            }
        } else {
            faces.push_back(face);
            powers.push_back(power);
        }
    }
    std::vector<int> out;
    out.reserve(faces.size());
    for (size_t i = 0; i < faces.size(); ++i) {
        out.push_back(faces[i] * 3 + (powers[i] - 1));
    }
    return out;
}

static bool isOppositeFace(int a, int b) {
    if (a < 0 || b < 0) return false;
    return (a == U && b == D) || (a == D && b == U) ||
           (a == R && b == L) || (a == L && b == R) ||
           (a == F && b == B) || (a == B && b == F);
}

// Precomputed legal phase-1 moves for each previous face (index 0 = none,
// index face+1 = previous face).  Removes two branches from the inner loop.
static uint8_t g_p1Allowed[7][18];
static int g_p1AllowedCount[7];
static uint8_t g_p2Allowed[7][10];
static int g_p2AllowedCount[7];

static void buildAllowedMoves() {
    for (int last = -1; last < 6; ++last) {
        int idx = last + 1;
        int n = 0;
        for (int mi = 0; mi < 18; ++mi) {
            int face = mi / 3;
            if (face == last) continue;
            if (isOppositeFace(face, last) && face < last) continue;
            g_p1Allowed[idx][n++] = static_cast<uint8_t>(mi);
        }
        g_p1AllowedCount[idx] = n;
        n = 0;
        for (int j = 0; j < 10; ++j) {
            int mi = PHASE2_MOVES[j];
            int face = mi / 3;
            if (face == last) continue;
            if (isOppositeFace(face, last) && face < last) continue;
            g_p2Allowed[idx][n++] = static_cast<uint8_t>(j);
        }
        g_p2AllowedCount[idx] = n;
    }
}

struct SolveResult {
    bool ok = false;
    std::string error;
    std::vector<int> moves;
    std::string solution;
    int length = 0;
    uint64_t nodes = 0;
    uint64_t phase2Nodes = 0;
    double searchMs = 0.0;
    double tableBuildMs = 0.0;
    size_t tableBytes = 0;
};

// A tiny persistent worker pool.  Thread creation is far too expensive to do
// once per cube (16 threads would cost several ms), so the pool is created
// once and reused.
class SearchPool {
public:
    static SearchPool& get() {
        static SearchPool pool;
        return pool;
    }

    int size() const { return n_; }

    void run(int activeThreads, const std::function<void(int)>& fn) {
        if (activeThreads > n_) activeThreads = n_;
        std::unique_lock<std::mutex> lock(m_);
        job_ = fn;
        active_ = activeThreads;
        remaining_ = n_;
        ++generation_;
        cv_.notify_all();
        doneCv_.wait(lock, [&] { return remaining_ == 0; });
        job_ = nullptr;
    }

    ~SearchPool() {
        {
            std::lock_guard<std::mutex> lock(m_);
            stopping_ = true;
            ++generation_;
        }
        cv_.notify_all();
        for (auto& t : threads_) t.join();
    }

private:
    SearchPool() {
        unsigned hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 4;
        n_ = static_cast<int>(std::min<unsigned>(hw, 16));
        threads_.reserve(n_);
        for (int i = 0; i < n_; ++i) threads_.emplace_back([this, i] { worker(i); });
    }

    void worker(int id) {
        int seen = 0;
        for (;;) {
            std::function<void(int)> fn;
            {
                std::unique_lock<std::mutex> lock(m_);
                cv_.wait(lock, [&] { return stopping_ || generation_ != seen; });
                if (stopping_) return;
                seen = generation_;
                if (id < active_) fn = job_;
            }
            if (fn) fn(id);
            {
                std::lock_guard<std::mutex> lock(m_);
                if (--remaining_ == 0) doneCv_.notify_one();
            }
        }
    }

    int n_ = 0;
    int active_ = 0;
    int remaining_ = 0;
    int generation_ = 0;
    bool stopping_ = false;
    std::function<void(int)> job_;
    std::vector<std::thread> threads_;
    std::mutex m_;
    std::condition_variable cv_;
    std::condition_variable doneCv_;
};

class Solver {
public:
    Solver() { Tables::get().build(); }

    SolveResult solveFacelets(const std::string& facelets) {
        auto t0 = std::chrono::steady_clock::now();
        SolveResult res;
        res.tableBuildMs = Tables::get().buildMs;
        res.tableBytes = Tables::get().memoryBytes;
        try {
            Cube c = parseFacelets(facelets, true);
            solveCube(c, res);
        } catch (const std::exception& e) {
            res.ok = false;
            res.error = e.what();
            auto t1 = std::chrono::steady_clock::now();
            res.searchMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return res;
        }
        auto t1 = std::chrono::steady_clock::now();
        res.searchMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return res;
    }

    SolveResult solveScramble(const std::string& scramble) {
        auto t0 = std::chrono::steady_clock::now();
        SolveResult res;
        res.tableBuildMs = Tables::get().buildMs;
        res.tableBytes = Tables::get().memoryBytes;
        try {
            Cube c = cubeFromScramble(scramble);
            solveCube(c, res);
        } catch (const std::exception& e) {
            res.ok = false;
            res.error = e.what();
            auto t1 = std::chrono::steady_clock::now();
            res.searchMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return res;
        }
        auto t1 = std::chrono::steady_clock::now();
        res.searchMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return res;
    }

    static Cube cubeFromScramble(const std::string& scramble) {
        Cube c = solvedCube();
        std::string tok;
        auto flush = [&]() {
            if (tok.empty()) return;
            char fch = tok[0];
            const char* p = std::strchr("URFDLB", fch);
            if (p == nullptr) fail("invalid scramble token: " + tok);
            int face = static_cast<int>(p - "URFDLB");
            int power = 1;
            if (tok.size() >= 2) {
                if (tok[1] == '2') power = 2;
                else if (tok[1] == '\'') power = 3;
                else if (tok[1] == '3') power = 3;
                else fail("invalid scramble token: " + tok);
            }
            if (tok.size() > 2) fail("invalid scramble token: " + tok);
            c = applyMove(c, face * 3 + power - 1);
            tok.clear();
        };
        for (char ch : scramble) {
            if (std::isspace(static_cast<unsigned char>(ch)) || ch == ',') flush();
            else tok.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
        }
        flush();
        return c;
    }

    static std::string solutionString(const std::vector<int>& moves) {
        std::string s;
        for (size_t i = 0; i < moves.size(); ++i) {
            if (i) s += ' ';
            s += moveName(moves[i]);
        }
        return s;
    }

    // Parallel phase-1 search for a fixed total-move target.  It splits the
    // root moves/depths across worker threads; a shared atomic stop flag makes
    // all workers return as soon as one finds a solution.
    bool solveTargetParallel(const Cube& start, int targetTotal, int d1Limit,
                             uint64_t nodeBudget, int nthreads,
                             std::vector<int>& out,
                             std::atomic<bool>* externalFound = nullptr,
                             double maxMs = 3.0) {
        struct Task { int d1; int firstMove; };
        std::vector<Task> tasks;
        tasks.push_back({0, -1});
        for (int d1 = 1; d1 <= d1Limit; ++d1) {
            for (int m = 0; m < 18; ++m) tasks.push_back({d1, m});
        }
        nthreads = std::min(nthreads, SearchPool::get().size());
        if (nthreads < 1) nthreads = 1;
        std::atomic<int> nextTask{0};
        std::atomic<bool> stop{false};
        std::atomic<uint64_t> totalNodes{0};
        std::vector<std::unique_ptr<Solver>> workers;
        std::vector<std::vector<int>> results(nthreads);
        workers.reserve(nthreads);
        auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::microseconds(static_cast<long long>(maxMs * 1000.0));
        for (int i = 0; i < nthreads; ++i) {
            workers.emplace_back(new Solver());
            Solver& w = *workers.back();
            w.useDeadline_ = maxMs > 0;
            w.parallelDeadline_ = deadline;
            w.parallel_ = true;
            w.sharedStop_ = &stop;
            w.sharedNodes_ = &totalNodes;
            w.sharedBudget_ = nodeBudget;
            w.nodes_ = 0;
            w.reportedNodes_ = 0;
            w.stop_ = false;
            w.aborted_ = false;
            w.phase1SolutionsTried_ = 0;
            w.phase1SolutionLimit_ = 1 << 30;
            w.exitsAfterFound_ = 0;
            w.nodeDeadline_ = UINT64_MAX;
        }
        auto workerFn = [&](int tid) {
            Solver& w = *workers[tid];
            auto& mine = results[tid];
            int tw = twistOf(start);
            int fl = flipOf(start);
            int sl = sliceOf(start);
            int h0 = w.phase1H(tw, fl, sl);
            while (!stop.load(std::memory_order_relaxed)) {
                int idx = nextTask.fetch_add(1, std::memory_order_relaxed);
                if (idx >= static_cast<int>(tasks.size())) break;
                int d1 = tasks[idx].d1;
                int m = tasks[idx].firstMove;
                std::vector<int> path;
                path.reserve(d1);
                if (d1 == 0) {
                    if (h0 != 0 && !(tw == 0 && fl == 0 && sl == SOLVED_SLICE)) continue;
                    w.phase1Dfs(tw, fl, sl, 0, -1, h0, start, path,
                                targetTotal, mine);
                } else {
                    Cube cur = applyMove(start, m);
                    path.push_back(m);
                    int ntw = w.T.twistMove[tw * 18 + m];
                    int nfl = w.T.flipMove[fl * 18 + m];
                    int nsl = w.T.sliceMove[sl * 18 + m];
                    int nh = w.phase1H(ntw, nfl, nsl);
                    if (nh <= d1 - 1) {
                        w.phase1Dfs(ntw, nfl, nsl, d1 - 1, m / 3, nh, cur,
                                    path, targetTotal, mine);
                    }
                }
                if (!mine.empty()) {
                    if (externalFound) externalFound->store(true, std::memory_order_relaxed);
                    stop.store(true, std::memory_order_relaxed);
                    break;
                }
                if (stop.load(std::memory_order_relaxed)) break;
            }
        };
        SearchPool::get().run(nthreads, workerFn);
        lastParallelNodes_ = totalNodes.load(std::memory_order_relaxed);
        lastParallelPhase2Nodes_ = 0;
        for (auto& w : workers) lastParallelPhase2Nodes_ += w->phase2Nodes_;
        out.clear();
        for (auto& r : results) {
            if (r.empty()) continue;
            if (out.empty() || r.size() < out.size()) out = r;
        }
        return !out.empty();
    }

private:
    const Tables& T = Tables::get();
    uint64_t nodes_ = 0;
    uint64_t phase2Calls_ = 0;
    uint64_t phase2Nodes_ = 0;
    bool trace_ = false;
    uint64_t nodeDeadline_ = UINT64_MAX;
    bool aborted_ = false;
    bool stop_ = false;
    int phase1SolutionsTried_ = 0;
    int phase1SolutionLimit_ = 1;
    int exitsAfterFound_ = 8;
    uint64_t lastParallelNodes_ = 0;
    uint64_t lastParallelPhase2Nodes_ = 0;
    bool parallel_ = false;
    std::atomic<bool>* sharedStop_ = nullptr;
    std::atomic<uint64_t>* sharedNodes_ = nullptr;
    uint64_t sharedBudget_ = 0;
    uint64_t reportedNodes_ = 0;
    bool useDeadline_ = false;
    std::chrono::steady_clock::time_point parallelDeadline_;

    int phase1H(int tw, int fl, int sl) const {
        // The combined tables dominate the three individual distances on
        // random states; skipping the individual lookups keeps the same
        // pruning in practice and shortens the hot loop.
        int h = T.coSliceDist[tw * 495 + sl];
        h = std::max<int>(h, T.eoSliceDist[fl * 495 + sl]);
        h = std::max<int>(h, T.coEoDist[tw * 2048 + fl]);
        return h;
    }

    int phase2H(int cp, int ep8, int sp) const {
        int h = T.cpDist[cp];
        h = std::max<int>(h, T.ep8Dist[ep8]);
        h = std::max<int>(h, T.spDist[sp]);
        h = std::max<int>(h, T.cpSpDist[cp * 24 + sp]);
        h = std::max<int>(h, T.ep8SpDist[ep8 * 24 + sp]);
        if (T.hasCp4Ep8) {
            int cp4 = g_cp4OfCp[cp];
            h = std::max<int>(h, T.cp4Ep8Dist[static_cast<size_t>(cp4) * 40320 + ep8]);
        }
        return h;
    }

    bool phase2Dfs(int cp, int ep8, int sp, int rem, int lastFace,
                   std::vector<int>& path) {
        ++nodes_;
        if (sharedStop_ && sharedStop_->load(std::memory_order_relaxed)) return false;
        if (nodes_ > nodeDeadline_) { aborted_ = true; return false; }
        int h = phase2H(cp, ep8, sp);
        if (h > rem) return false;
        if (rem == 0) return cp == 0 && ep8 == 0 && sp == 0;
        int allowedIdx = lastFace + 1;
        int allowedCount = g_p2AllowedCount[allowedIdx];
        const uint8_t* allowed = g_p2Allowed[allowedIdx];
        for (int k = 0; k < allowedCount; ++k) {
            int j = allowed[k];
            int mi = PHASE2_MOVES[j];
            int face = mi / 3;
            int ncp = T.cpMove[cp * 10 + j];
            int nep = T.ep8Move[ep8 * 10 + j];
            int nsp = T.spMove[sp * 10 + j];
            path.push_back(mi);
            if (phase2Dfs(ncp, nep, nsp, rem - 1, face, path)) return true;
            path.pop_back();
        }
        return false;
    }

    // Iterative deepening inside G1.  Returns the shortest phase-2 sequence for
    // this particular G1 state within maxDepth, appended to path.
    bool solvePhase2(int cp, int ep8, int sp, int maxDepth,
                     std::vector<int>& path) {
        int h = phase2H(cp, ep8, sp);
        if (h > maxDepth) return false;
        for (int d = h; d <= maxDepth; ++d) {
            if (phase2Dfs(cp, ep8, sp, d, -1, path)) return true;
            // phase2Dfs only leaves pushed moves on success; on failure it has
            // popped everything back to its starting size.
        }
        return false;
    }

    bool phase1Dfs(int tw, int fl, int sl, int rem, int lastFace, int h,
                   const Cube& cur, std::vector<int>& path, int targetTotal,
                   std::vector<int>& found) {
        ++nodes_;
        if (sharedStop_ && sharedStop_->load(std::memory_order_relaxed)) return false;
        if (sharedNodes_ && (nodes_ & 63) == 0) {
            uint64_t delta = nodes_ - reportedNodes_;
            reportedNodes_ = nodes_;
            uint64_t total = sharedNodes_->fetch_add(delta, std::memory_order_relaxed) + delta;
            if (total > sharedBudget_) {
                sharedStop_->store(true, std::memory_order_relaxed);
                return false;
            }
            if (useDeadline_ && std::chrono::steady_clock::now() > parallelDeadline_) {
                sharedStop_->store(true, std::memory_order_relaxed);
                return false;
            }
        }
        if (nodes_ > nodeDeadline_) { aborted_ = true; return false; }
        if (stop_) return false;
        if (h > rem) return false;
        if (rem == 0) {
            if (tw != 0 || fl != 0 || sl != SOLVED_SLICE) return false;
            if (twistOf(cur) != tw || flipOf(cur) != fl || sliceOf(cur) != sl) {
                throw std::runtime_error("internal error: phase-1 coordinates diverged from cubie state");
            }
            // Reached G1.  Try phase 2.  For the 21-move target we also try
            // one move less at every G1 exit, i.e. we collect several phase-1
            // exits and keep the shortest overall solution.  With the big
            // cp4+ep8 phase-2 table these extra attempts are cheap.
            int cp = permRank(cur.cp, 8);
            int ep8 = permRank(cur.ep, 8);
            int sp = permRank(cur.ep + 8, 4);
            ++phase1SolutionsTried_;
            bool hadFound = !found.empty();
            auto record = [&](const std::vector<int>& full) {
                Cube p2check = cur;
                for (size_t z = path.size(); z < full.size(); ++z) {
                    p2check = applyMove(p2check, full[z]);
                }
                if (!isSolved(p2check)) {
                    throw std::runtime_error(
                        "internal error: phase-2 sequence does not solve G1 state");
                }
                auto norm = normalizePath(full);
                if (static_cast<int>(norm.size()) <= targetTotal &&
                    (found.empty() || norm.size() < found.size())) {
                    found = std::move(norm);
                }
            };
            auto tryDepth = [&](int maxDepth) {
                if (maxDepth < 0) return false;
                int h2 = phase2H(cp, ep8, sp);
                if (h2 > maxDepth) return false;
                std::vector<int> full = path;
                ++phase2Calls_;
                uint64_t p2start = nodes_;
                bool ok = solvePhase2(cp, ep8, sp, maxDepth, full);
                phase2Nodes_ += nodes_ - p2start;
                if (ok) record(full);
                return ok;
            };
            int max2 = std::min(18, targetTotal - static_cast<int>(path.size()));
            if (max2 >= 0 && tryDepth(max2) && targetTotal == 21 && max2 > 0) {
                tryDepth(max2 - 1);
            }
            if (!hadFound && !found.empty()) {
                // First feasible exit found.  Now spend a bounded number of
                // additional G1 exits looking for a 20-move solution.
                phase1SolutionLimit_ = phase1SolutionsTried_ + exitsAfterFound_;
            }
            if (parallel_ && !found.empty() && sharedStop_) {
                sharedStop_->store(true, std::memory_order_relaxed);
            }
            if ((targetTotal == 21 && !found.empty() && found.size() <= 20) ||
                (targetTotal != 21 && !found.empty()) ||
                (!found.empty() && phase1SolutionsTried_ >= phase1SolutionLimit_)) {
                stop_ = true;
            }
            return false;
        }
        struct Child {
            int h;
            int mi;
            int ntw, nfl, nsl;
            int face;
        };
        Child children[18];
        Child ordered[18];
        int childCount = 0;
        int bucketCount[14] = {};
        int allowedIdx = lastFace + 1;
        int allowedCount = g_p1AllowedCount[allowedIdx];
        const uint8_t* allowed = g_p1Allowed[allowedIdx];
        int childRem = rem - 1;
        for (int miIdx = 0; miIdx < allowedCount; ++miIdx) {
            int mi = allowed[miIdx];
            int ntw = T.twistMove[tw * 18 + mi];
            int nfl = T.flipMove[fl * 18 + mi];
            int nsl = T.sliceMove[sl * 18 + mi];
            int nh = phase1H(ntw, nfl, nsl);
            if (nh > childRem) continue;
            if (nh > 13) nh = 13;
            children[childCount] = {nh, mi, ntw, nfl, nsl, mi / 3};
            ++bucketCount[nh];
            ++childCount;
        }
        // Counting-sort the children by their phase-1 heuristic.  Trying the
        // most promising branches first does not change completeness, but it
        // hugely improves the first-solution time of the outer two-phase
        // search.  Buckets are much cheaper here than std::sort.
        int bucketPos[14];
        int acc = 0;
        for (int h = 0; h <= 13; ++h) {
            bucketPos[h] = acc;
            acc += bucketCount[h];
        }
        for (int k = 0; k < childCount; ++k) {
            ordered[bucketPos[children[k].h]++] = children[k];
        }
        for (int k = 0; k < childCount; ++k) {
            const Child& c = ordered[k];
            Cube nxt = applyMove(cur, c.mi);
            path.push_back(c.mi);
            phase1Dfs(c.ntw, c.nfl, c.nsl, childRem, c.face, c.h, nxt, path,
                      targetTotal, found);
            path.pop_back();
            if (stop_) return false;
        }
        return false;
    }

    bool runTarget(const Cube& start, int targetTotal, std::vector<int>& found) {
        int tw = twistOf(start);
        int fl = flipOf(start);
        int sl = sliceOf(start);
        if (trace_) {
            std::cerr << "runTarget target=" << targetTotal << " h1="
                      << phase1H(tw, fl, sl) << "\n";
        }
        int h0 = phase1H(tw, fl, sl);
        if (h0 > 12) return false;
        // For the 21-move attempt we deliberately stop phase 1 at depth 11 and
        // cap the node count.  Depth-12 phase-1 searches are what create the
        // long tail; falling back to a 22-move solution is much cheaper and the
        // average solution length stays at 21.  These values are the measured
        // sweet spot on a modern x86-64 CPU (see README).
        int d1Limit = (targetTotal == 21) ? 11 : 12;
        if (targetTotal == 21) {
            if (const char* e = std::getenv("KOCIEMBA_D1MAX")) {
                int v = std::atoi(e);
                if (v >= 0 && v <= 12) d1Limit = v;
            }
        }
        aborted_ = false;
        stop_ = false;
        phase1SolutionsTried_ = 0;
        phase1SolutionLimit_ = 1 << 30;
        exitsAfterFound_ = 0;
        if (const char* e = std::getenv("KOCIEMBA_EXITS")) {
            int v = std::atoi(e);
            if (v >= 0) exitsAfterFound_ = v;
        }
        nodeDeadline_ = UINT64_MAX;
        if (targetTotal == 21) {
            nodeDeadline_ = nodes_ + 600000;
            if (const char* e = std::getenv("KOCIEMBA_BUDGET")) {
                long long v = std::atoll(e);
                if (v > 0) nodeDeadline_ = nodes_ + static_cast<uint64_t>(v);
            }
        }
        std::vector<int> path;
        path.reserve(12);
        for (int d1 = 0; d1 <= d1Limit; ++d1) {
            if (aborted_ || stop_ || d1 > targetTotal) break;
            uint64_t n0 = nodes_, c0 = phase2Calls_, p0 = phase2Nodes_;
            phase1Dfs(tw, fl, sl, d1, -1, h0, start, path, targetTotal, found);
            if (trace_) {
                std::cerr << "  d1=" << d1 << " NODES=" << (nodes_ - n0)
                          << " p2calls=" << (phase2Calls_ - c0)
                          << " p2nodes=" << (phase2Nodes_ - p0)
                          << " exits=" << phase1SolutionsTried_
                          << " best=" << (found.empty() ? 0 : found.size()) << "\n";
            }
            if (stop_) break;
        }
        return !found.empty();
    }

    void solveCube(const Cube& start, SolveResult& res) {
        nodes_ = 0;
        phase2Calls_ = 0;
        phase2Nodes_ = 0;
        trace_ = std::getenv("KOCIEMBA_TRACE") != nullptr;
        if (isSolved(start)) {
            res.ok = true;
            res.moves.clear();
            res.solution.clear();
            res.length = 0;
            res.nodes = 0;
            return;
        }

        std::vector<int> found;
        uint64_t parBudget = 150000;
        int parThreads = 16;
        if (const char* e = std::getenv("KOCIEMBA_PAR_BUDGET")) {
            long long v = std::atoll(e);
            if (v > 0) parBudget = static_cast<uint64_t>(v);
        }
        if (const char* e = std::getenv("KOCIEMBA_THREADS")) {
            int v = std::atoi(e);
            if (v > 0 && v <= 64) parThreads = v;
        }
        double parMaxMs = 3.0;
        if (const char* e = std::getenv("KOCIEMBA_PAR_MS")) {
            double v = std::atof(e);
            if (v >= 0.0) parMaxMs = v;
        }
        if (!std::getenv("KOCIEMBA_NOPAR")) {
            std::vector<int> par;
            if (solveTargetParallel(start, 20, 12, parBudget, parThreads, par,
                                    nullptr, parMaxMs)) {
                found = std::move(par);
            }
        }
        // If the parallel 20-move attempt did not succeed, fall back to the
        // fast serial two-phase search (target 21, then longer bounds).
        std::vector<int> targets = {21, 22, 23, 24, 30};
        if (const char* e = std::getenv("KOCIEMBA_TARGET")) {
            int first = std::atoi(e);
            if (first >= 1 && first <= 30) {
                targets.clear();
                targets.push_back(first);
                for (int t : {21, 22, 23, 24, 30}) {
                    if (t != first) targets.push_back(t);
                }
            }
        }
        if (found.empty()) {
            for (int target : targets) {
                if (runTarget(start, target, found)) break;
                if (!found.empty()) break;
            }
        }
        if (found.empty()) {
            // Last-resort complete-phase-2 search with a larger budget.  This
            // path is only reachable for a legal cube if the phase-2 diameter
            // assumption (<=18) were violated or a search bug existed.
            for (int target : {32, 40}) {
                if (runTarget(start, target, found)) break;
            }
        }
        if (found.empty()) {
            throw std::runtime_error("solver failed to find a solution (internal error)");
        }
        // Internal invariant: the returned move sequence solves the cubie state.
        {
            Cube check = start;
            for (int m : found) check = applyMove(check, m);
            if (!isSolved(check)) {
                throw std::runtime_error("solver produced a sequence that does not solve the cubie state");
            }
        }
        res.ok = true;
        res.moves = std::move(found);
        res.solution = solutionString(res.moves);
        res.length = static_cast<int>(res.moves.size());
        res.nodes = nodes_ + lastParallelNodes_;
        res.phase2Nodes = phase2Nodes_ + lastParallelPhase2Nodes_;
    }
};

}  // namespace kociemba

// =============================================================================
// 7. CLI
// =============================================================================

#ifndef KOCIEMBA_NO_MAIN

static void printHelp() {
    std::cout <<
        "Kociemba two-phase Rubik's Cube solver\n"
        "Usage:\n"
        "  solver [--state <54 facelets>] [--scramble \"R U2 F' ...\"]\n"
        "  solver [--facelets <54 facelets>]   (alias for --state)\n"
        "  solver --help\n"
        "With no state/scramble, reads 54 facelets (or a scramble) from stdin.\n"
        "Facelet order: U1..U9 R1..R9 F1..F9 D1..D9 L1..L9 B1..B9 (URFDLB).\n"
        "Output: solution moves, move count and timing.\n";
}

int main(int argc, char** argv) {
    using namespace kociemba;
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    std::string state, scramble;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") { printHelp(); return 0; }
        if ((a == "--state" || a == "--facelets") && i + 1 < argc) {
            state = argv[++i];
            continue;
        }
        if (a == "--scramble" && i + 1 < argc) { scramble = argv[++i]; continue; }
        if (a == "--version") { std::cout << "kociemba-two-phase 1.0\n"; return 0; }
        std::cerr << "error: unknown argument '" << a << "'\n";
        printHelp();
        return 1;
    }

    if (state.empty() && scramble.empty()) {
        std::string all((std::istreambuf_iterator<char>(std::cin)),
                        std::istreambuf_iterator<char>());
        // Tolerate a UTF-8 BOM written by Windows tools / PowerShell pipes.
        if (all.size() >= 3 && static_cast<unsigned char>(all[0]) == 0xEF &&
            static_cast<unsigned char>(all[1]) == 0xBB &&
            static_cast<unsigned char>(all[2]) == 0xBF) {
            all.erase(0, 3);
        }
        std::string stripped;
        for (char ch : all) if (!std::isspace(static_cast<unsigned char>(ch))) stripped.push_back(ch);
        if (stripped.size() == 54 && stripped.find_first_not_of("URFDLB") == std::string::npos) {
            state = stripped;
        } else {
            scramble = all;
        }
    }

    try {
        Solver solver;
        SolveResult r;
        if (!state.empty()) r = solver.solveFacelets(state);
        else r = solver.solveScramble(scramble);

        if (!r.ok) {
            std::cerr << "error: " << r.error << "\n";
            return 2;
        }
        std::cout << "solution: " << (r.solution.empty() ? "(already solved)" : r.solution) << "\n";
        std::cout << "moves: " << r.length << "\n";
        std::cout << "table_build_ms: " << std::fixed << std::setprecision(2) << r.tableBuildMs << "\n";
        std::cout << "tables_memory_mb: " << std::fixed << std::setprecision(2)
                  << (r.tableBytes / (1024.0 * 1024.0)) << "\n";
        std::cout << "search_ms: " << std::fixed << std::setprecision(3) << r.searchMs << "\n";
        std::cout << "nodes: " << r.nodes << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 2;
    }
}

#endif  // KOCIEMBA_NO_MAIN
