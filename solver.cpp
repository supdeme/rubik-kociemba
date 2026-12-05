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

// ---------------------------------------------------------------------------
// Strong phase-2 table: exact distance for (4-corner placement 1680) x
// (U/D edge permutation 40320).  Every entry is <= 14, so the table is stored
// as packed 4-bit nibbles: 33,868,800 bytes instead of 67,737,600.  Halving
// the footprint cuts cache/TLB pressure in the phase-2 search and halves the
// binary-cache load time.
// ---------------------------------------------------------------------------
static const size_t CP4EP8_STATES = static_cast<size_t>(1680) * 40320;  // 67,737,600
static const size_t CP4EP8_PACKED_BYTES = CP4EP8_STATES / 2;            // 33,868,800
static const char* const CP4EP8_PACKED_FILE = "phase2_cp4ep8_dist4.bin";
static const char* const CP4EP8_LEGACY_FILE = "phase2_cp4ep8_dist.bin";

static bool readPackedCp4Table(const std::string& path, std::vector<uint8_t>& out) {
    if (path.empty()) return false;
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return false;
    std::streamoff size = in.tellg();
    if (size < 0 || static_cast<size_t>(size) != CP4EP8_PACKED_BYTES) return false;
    in.seekg(0, std::ios::beg);
    out.resize(CP4EP8_PACKED_BYTES);
    in.read(reinterpret_cast<char*>(out.data()),
            static_cast<std::streamsize>(CP4EP8_PACKED_BYTES));
    if (!in) {
        out.clear();
        return false;
    }
    return true;
}

static bool writeTableFile(const std::string& path, const void* data, size_t bytes) {
    if (path.empty()) return false;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(bytes));
    return static_cast<bool>(out);
}

static void writePackedCp4Table(const std::vector<uint8_t>& table) {
    const char* env = std::getenv("KOCIEMBA_CP4_V2");
    if (env && *env && writeTableFile(env, table.data(), table.size())) return;
    if (writeTableFile(joinPath(executableDirectory(), CP4EP8_PACKED_FILE),
                       table.data(), table.size())) return;
    writeTableFile(joinPath(currentDirectory(), CP4EP8_PACKED_FILE),
                   table.data(), table.size());
}

// Convert the legacy uint8 table (67,737,600 entries, values 0..14) into the
// packed nibble vector, streaming the source so peak RAM stays low.
static bool convertLegacyCp4Table(const std::string& path, std::vector<uint8_t>& out) {
    if (path.empty()) return false;
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return false;
    std::streamoff size = in.tellg();
    if (size < 0 || static_cast<size_t>(size) != CP4EP8_STATES) return false;
    in.seekg(0, std::ios::beg);
    out.resize(CP4EP8_PACKED_BYTES);
    const size_t CHUNK = 1u << 20;  // even, so nibble pairs stay aligned
    std::vector<uint8_t> buf(CHUNK);
    size_t produced = 0;
    while (produced < CP4EP8_PACKED_BYTES) {
        size_t want = std::min(CHUNK, (CP4EP8_PACKED_BYTES - produced) * 2);
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(want));
        std::streamsize got = in.gcount();
        if (got <= 0 || (got & 1)) { out.clear(); return false; }
        for (std::streamsize i = 0; i < got; i += 2) {
            out[produced++] = static_cast<uint8_t>(buf[i] | (buf[i + 1] << 4));
        }
        if (static_cast<size_t>(got) < want) break;
    }
    if (produced != CP4EP8_PACKED_BYTES) { out.clear(); return false; }
    return true;
}

void Tables::loadOptionalCp4() {
    buildCp4OfCp();
    cp4Ep8Dist.clear();
    hasCp4Ep8 = false;

    // 1) Native packed cache: executable directory, then cwd, then the
    //    environment overrides (which may point at either format).
    if (!readPackedCp4Table(findCacheForRead(CP4EP8_PACKED_FILE, nullptr), cp4Ep8Dist)) {
        const char* env2 = std::getenv("KOCIEMBA_CP4_V2");
        if (env2 && *env2) readPackedCp4Table(env2, cp4Ep8Dist);
        if (cp4Ep8Dist.empty()) {
            const char* env = std::getenv("KOCIEMBA_CP4");
            if (env && *env) readPackedCp4Table(env, cp4Ep8Dist);
        }
    }
    if (!cp4Ep8Dist.empty()) {
        hasCp4Ep8 = true;
        return;
    }

    // 2) Legacy 67.7 MB uint8 cache: convert once and write the packed cache.
    if (convertLegacyCp4Table(findCacheForRead(CP4EP8_LEGACY_FILE, "KOCIEMBA_CP4"),
                             cp4Ep8Dist)) {
        hasCp4Ep8 = true;
        writePackedCp4Table(cp4Ep8Dist);
        return;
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

    std::vector<uint8_t> dist(CP4EP8_STATES, 255);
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
    // Invariant relied on by phase2Prune(): every entry fits in a nibble AND
    // the maximum is <= 14, because the packed table is skipped entirely when
    // the remaining phase-2 depth is >= 14 (it could never prune there).
    static_assert(CP4EP8_PACKED_BYTES * 2 == CP4EP8_STATES, "packed size mismatch");
    constexpr int CP4EP8_MAX_DIST = 14;
    // The BFS depth counter is incremented at the top of each level, so after
    // the last (non-empty) level it ends at maxDistance + 1.
    const int maxDistance = depth - 1;
    if (maxDistance > CP4EP8_MAX_DIST) {
        throw std::runtime_error(
            "internal error: cp4+ep8 table max distance exceeds the 4-bit/14 invariant");
    }
    cp4Ep8Dist.resize(CP4EP8_PACKED_BYTES);
    for (size_t i = 0; i < CP4EP8_STATES; i += 2) {
        if (dist[i] == 255 || dist[i + 1] == 255) {
            throw std::runtime_error(
                "internal error: cp4+ep8 table is not fully connected");
        }
        cp4Ep8Dist[i >> 1] =
            static_cast<uint8_t>((dist[i] & 15u) | ((dist[i + 1] & 15u) << 4));
    }
    hasCp4Ep8 = true;
    writePackedCp4Table(cp4Ep8Dist);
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


// Longest move sequence ever held in a fixed search buffer: 12 phase-1 moves +
// 18 phase-2 moves, plus slack.  All hot-path buffers are sized with this single
// constant; env-tunable depths are clamped to P1_DEPTH_MAX so they cannot
// overflow it.
static constexpr int PATH_CAP = 40;

static std::string moveName(int mi) {
    int face = mi / 3;
    int power = mi % 3 + 1;
    std::string s(1, FACE_CHAR[face]);
    if (power == 2) s += '2';
    else if (power == 3) s += '\'';
    return s;
}

// Combine consecutive turns of the same face; e.g. R R2 -> R', U U -> remove.
// Fixed-size buffers: the search never touches the heap.
static int normalizePath(const int* raw, int n, int* out) {
    int faces[PATH_CAP];
    int powers[PATH_CAP];
    int m = 0;
    for (int k = 0; k < n; ++k) {
        int mi = raw[k];
        int face = mi / 3;
        int power = mi % 3 + 1;
        if (m > 0 && faces[m - 1] == face) {
            powers[m - 1] = (powers[m - 1] + power) & 3;
            if (powers[m - 1] == 0) --m;
        } else {
            faces[m] = face;
            powers[m] = power;
            ++m;
        }
    }
    for (int k = 0; k < m; ++k) out[k] = faces[k] * 3 + (powers[k] - 1);
    return m;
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

    // Runs `fn` on `activeThreads` pool lanes and returns when all are done.
    // Completion is tracked with atomics only: the old mutex+condition-variable
    // handshake cost 60-100 us per solve, which was a third of a whole solve at
    // these times.
    template <class F>
    void run(int activeThreads, F&& fn) {
        if (activeThreads > n_) activeThreads = n_;
        if (activeThreads < 1) activeThreads = 1;
        using Fn = typename std::remove_reference<F>::type;
        jobFn_ = &SearchPool::callJob<Fn>;
        jobArg_ = static_cast<void*>(&fn);
        active_.store(activeThreads, std::memory_order_relaxed);
        remaining_.store(activeThreads, std::memory_order_relaxed);
        epoch_.fetch_add(1, std::memory_order_release);
        if (blocked_.load(std::memory_order_relaxed) > 0) {
            std::lock_guard<std::mutex> lock(wakeMutex_);
            wakeCv_.notify_all();
        }
        while (remaining_.load(std::memory_order_acquire) != 0) cpuPause();
        jobArg_ = nullptr;
        jobFn_ = nullptr;
    }

    ~SearchPool() {
        stopping_.store(true, std::memory_order_release);
        epoch_.fetch_add(1, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(wakeMutex_);
            wakeCv_.notify_all();
        }
        for (auto& t : threads_) t.join();
    }

private:
    static void cpuPause() {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#elif defined(__aarch64__) || defined(__arm__)
        __asm__ __volatile__("yield" ::: "memory");
#endif
    }

    template <class Fn>
    static void callJob(int tid, void* p) {
        (*static_cast<Fn*>(p))(tid);
    }

    SearchPool() {
        unsigned hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 4;
        n_ = static_cast<int>(std::min<unsigned>(hw, 16));
        // Spin before blocking: benchmarks and batch solving run back-to-back
        // cubes with a ~150 us verification gap, so a full wake per solve would
        // dominate.  The spinner count is bounded so an idle process still
        // sleeps.
        spinLimit_ = 100000;
        if (const char* e = std::getenv("KOCIEMBA_SPIN")) {
            int v = std::atoi(e);
            if (v >= 0) spinLimit_ = v;
        }
        threads_.reserve(n_);
        for (int i = 0; i < n_; ++i) {
            threads_.emplace_back([this, i] { worker(i); });
        }
    }

    void worker(int lane) {
        int seen = 0;
        for (;;) {
            int e = epoch_.load(std::memory_order_acquire);
            int spin = 0;
            while (e == seen && spin < spinLimit_) {
                cpuPause();
                ++spin;
                e = epoch_.load(std::memory_order_acquire);
            }
            if (e == seen) {
                std::unique_lock<std::mutex> lock(wakeMutex_);
                blocked_.fetch_add(1, std::memory_order_relaxed);
                wakeCv_.wait(lock, [&] {
                    return epoch_.load(std::memory_order_acquire) != seen;
                });
                blocked_.fetch_sub(1, std::memory_order_relaxed);
                e = epoch_.load(std::memory_order_acquire);
            }
            if (stopping_.load(std::memory_order_relaxed)) return;
            seen = e;
            int act = active_.load(std::memory_order_relaxed);
            if (lane < act) {
                jobFn_(lane, jobArg_);
                remaining_.fetch_sub(1, std::memory_order_acq_rel);
            }
        }
    }

    int n_ = 0;
    int spinLimit_ = 0;
    alignas(64) std::atomic<int> epoch_{0};
    alignas(64) std::atomic<int> remaining_{0};
    alignas(64) std::atomic<int> active_{0};
    alignas(64) std::atomic<int> blocked_{0};
    alignas(64) std::atomic<bool> stopping_{false};
    void (*jobFn_)(int, void*) = nullptr;
    void* jobArg_ = nullptr;
    std::vector<std::thread> threads_;
    std::mutex wakeMutex_;
    std::condition_variable wakeCv_;
};

// A G1 exit recorded during the parallel phase-1 sweep.  When the 20-move
// search from that exit fails it stays in the candidate list so the 21/22
// tiers can re-use it: this is what removes the repeated phase-1 walk that the
// old per-target attempt list paid (it roughly halved the cost of 21/22-move
// solutions, which are 50% of random cubes).
struct ExitCandidate {
    uint16_t cp;    // corner permutation rank (40320)
    uint16_t ep8;   // U/D edge permutation rank (40320)
    uint8_t sp;     // middle-slice permutation rank (24)
    uint8_t depth;  // phase-1 depth (<= 12)
    uint8_t h2;     // phase-2 lower bound (<= 14)
    uint8_t path[12];
};

// State shared by all workers of one parallel pass.
struct SweepShared {
    alignas(64) std::atomic<int> nextTask{0};
    alignas(64) std::atomic<int> nextCand{0};
    alignas(64) std::atomic<bool> stop{false};
    alignas(64) std::atomic<uint64_t> totalNodes{0};
    alignas(64) std::atomic<int> bestLen{INT_MAX};
    std::mutex bestMutex;
    std::vector<int> bestPath;
    std::mutex candMutex;
    std::vector<ExitCandidate> candidates;
};

class Solver {
public:
    Solver() {
        Tables::get().build();
        // Create the worker threads while the tables are being loaded, so the
        // first solve of a process does not pay ~1.5 ms of thread startup.
        warmPool();
    }

    static void warmPool() {
        static const bool once = [] {
            SearchPool::get().run(SearchPool::get().size(), [](int) {});
            return true;
        }();
        (void)once;
    }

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

    // One task of a phase-1 sweep: walk the subtree with exactly this phase-1
    // depth, starting with this first move (-1 for the empty path).
    struct ParallelTask {
        int d1;
        int firstMove;
        int secondMove;   // -1 when only one prefix move is fixed
    };

    // Task list for a phase-1 sweep: one task per (depth, first move).  Built
    // once so the per-solve path stays heap-free.
    static std::vector<ParallelTask> buildSweepTasks(int lo, int hi) {
        std::vector<ParallelTask> out;
        if (lo <= 0) out.push_back({0, -1, -1});
        for (int d1 = std::max(1, lo); d1 <= hi; ++d1) {
            // Deep subtrees are huge; split them by a second move so that 16
            // workers get an even share and the critical path stays short.
            if (d1 >= 11) {
                for (int m1 = 0; m1 < 18; ++m1) {
                    for (int m2 = 0; m2 < 18; ++m2) {
                        if (m2 / 3 == m1 / 3) continue;
                        if (isOppositeFace(m2 / 3, m1 / 3) && m2 / 3 < m1 / 3) continue;
                        out.push_back({d1, m1, m2});
                    }
                }
            } else {
                for (int m = 0; m < 18; ++m) out.push_back({d1, m, -1});
            }
        }
        return out;
    }

    static const std::vector<ParallelTask>& sweepTasksFirst(int maxD1) {
        static const std::vector<ParallelTask> t =
            buildSweepTasks(0, std::min(11, std::max(0, maxD1)));
        return t;
    }

    static const std::vector<ParallelTask>& sweepTasksDepth12() {
        static const std::vector<ParallelTask> t = buildSweepTasks(12, 12);
        return t;
    }

    // One parallel phase-1 walk over every G1 exit with depth <= d1Max.  At each
    // exit it tries the 20-move target; exits that fail are recorded as
    // candidates for the 21/22 tiers.  This is the only phase-1 walk that a
    // solve needs.
    void runSweep(const Cube& start, const std::vector<ParallelTask>& tasks,
                  uint64_t nodeBudget, int nthreads, double maxMs,
                  SweepShared& sh, int sweepMode) {
        nthreads = std::min(nthreads, SearchPool::get().size());
        if (nthreads < 1) nthreads = 1;
        std::vector<std::unique_ptr<Solver>> workers(nthreads);
        for (auto& wp : workers) wp.reset(new Solver());
        auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::microseconds(static_cast<long long>(maxMs * 1000.0));
        for (auto& wp : workers) {
            Solver& w = *wp;
            w.useDeadline_ = maxMs > 0;
            w.parallelDeadline_ = deadline;
            w.mode_ = sweepMode;
            w.p2NodeCap_ = (sweepMode == MODE_SWEEP) ? p2Cap_ : UINT64_MAX;
            w.sh_ = &sh;
            w.sharedStop_ = &sh.stop;
            w.sharedNodes_ = &sh.totalNodes;
            w.sharedBudget_ = nodeBudget;
            w.nodes_ = 0;
            w.reportedNodes_ = 0;
            w.stop_ = false;
            w.aborted_ = false;
            w.nodeDeadline_ = UINT64_MAX;
            w.root_ = &start;
        }
        const int tw = twistOf(start);
        const int fl = flipOf(start);
        const int sl = sliceOf(start);
        auto workerFn = [&](int tid) {
            Solver& w = *workers[tid];
            std::vector<int> unused;
            int h0 = w.phase1H(tw, fl, sl);
            int path[PATH_CAP];
            while (!sh.stop.load(std::memory_order_relaxed)) {
                int idx = sh.nextTask.fetch_add(1, std::memory_order_relaxed);
                if (idx >= static_cast<int>(tasks.size())) break;
                const ParallelTask& t = tasks[idx];
                if (t.d1 == 0) {
                    if (h0 != 0) continue;
                    w.phase1Dfs(tw, fl, sl, 0, -1, h0, path, 0, unused);
                } else {
                    int m1 = t.firstMove;
                    int ntw = w.T.twistMove[tw * 18 + m1];
                    int nfl = w.T.flipMove[fl * 18 + m1];
                    int nsl = w.T.sliceMove[sl * 18 + m1];
                    if (t.secondMove < 0) {
                        if (w.phase1Prune(ntw, nfl, nsl, t.d1 - 1)) continue;
                        int nh = w.phase1H(ntw, nfl, nsl);
                        path[0] = m1;
                        w.phase1Dfs(ntw, nfl, nsl, t.d1 - 1, m1 / 3, nh, path, 1,
                                    unused);
                    } else {
                        int m2 = t.secondMove;
                        int ntw2 = w.T.twistMove[ntw * 18 + m2];
                        int nfl2 = w.T.flipMove[nfl * 18 + m2];
                        int nsl2 = w.T.sliceMove[nsl * 18 + m2];
                        if (w.phase1Prune(ntw2, nfl2, nsl2, t.d1 - 2)) continue;
                        int nh2 = w.phase1H(ntw2, nfl2, nsl2);
                        path[0] = m1;
                        path[1] = m2;
                        w.phase1Dfs(ntw2, nfl2, nsl2, t.d1 - 2, m2 / 3, nh2,
                                    path, 2, unused);
                    }
                }
            }
        };
        SearchPool::get().run(nthreads, workerFn);
        lastParallelNodes_ += sh.totalNodes.load(std::memory_order_relaxed);
        for (auto& wp : workers) lastParallelPhase2Nodes_ += wp->phase2Nodes_;
    }

    // Phase-2-only pass over the collected G1 exits for one total-move tier.
    // Stops at the first solution; the tier bound guarantees the recorded
    // length, and no shorter total exists because lower tiers already failed.
    void runCandidateTier(const Cube& start, std::vector<ExitCandidate>& cands,
                          int tier, int nthreads, double maxMs, SweepShared& sh) {
        if (cands.empty()) return;
        sh.nextCand.store(0, std::memory_order_relaxed);
        nthreads = std::min(nthreads, SearchPool::get().size());
        if (nthreads < 1) nthreads = 1;
        std::vector<std::unique_ptr<Solver>> workers(nthreads);
        for (auto& wp : workers) wp.reset(new Solver());
        for (auto& wp : workers) {
            Solver& w = *wp;
            w.mode_ = MODE_SERIAL;
            w.sh_ = &sh;
            w.sharedStop_ = &sh.stop;
            w.nodes_ = 0;
            w.stop_ = false;
            w.root_ = &start;
        }
        auto workerFn = [&](int tid) {
            Solver& w = *workers[tid];
            for (;;) {
                if (sh.stop.load(std::memory_order_relaxed)) break;
                int idx = sh.nextCand.fetch_add(1, std::memory_order_relaxed);
                if (idx >= static_cast<int>(cands.size())) break;
                const ExitCandidate& c = cands[idx];
                if (static_cast<int>(c.depth) + static_cast<int>(c.h2) > tier) continue;
                int maxd = std::min(18, tier - static_cast<int>(c.depth));
                if (static_cast<int>(c.h2) > maxd) continue;
                int full[PATH_CAP];
                for (int i = 0; i < c.depth; ++i) full[i] = c.path[i];
                int len = c.depth;
                bool ok = w.solvePhase2(c.cp, c.ep8, c.sp, c.h2, maxd, full,
                                        c.depth, len);
                if (!ok) continue;
                // Internal invariant: the recorded sequence solves the cube.
                int cpath[12];
                for (int i = 0; i < c.depth; ++i) cpath[i] = c.path[i];
                Cube cur;
                w.rebuildG1(cpath, c.depth, cur);
                for (int z = c.depth; z < len; ++z) cur = applyMove(cur, full[z]);
                if (!isSolved(cur)) {
                    throw std::runtime_error(
                        "internal error: candidate phase-2 sequence does not solve");
                }
                {
                    std::lock_guard<std::mutex> lock(sh.bestMutex);
                    if (len < sh.bestLen.load(std::memory_order_relaxed)) {
                        sh.bestLen.store(len, std::memory_order_relaxed);
                        sh.bestPath.assign(full, full + len);
                    }
                }
                sh.stop.store(true, std::memory_order_relaxed);
                break;
            }
        };
        SearchPool::get().run(nthreads, workerFn);
        for (auto& wp : workers) lastParallelPhase2Nodes_ += wp->phase2Nodes_;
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
    enum { MODE_SERIAL = 0, MODE_SWEEP = 1, MODE_DEEP = 2 };
    int mode_ = MODE_SERIAL;
    int deepTarget_ = 22;
    uint64_t p2NodeCap_ = UINT64_MAX;   // per phase-2 search cap (sweep only)
    uint64_t p2Cap_ = 12000;            // per-search phase-2 cap for the sweep
    int serialTarget_ = 22;
    SweepShared* sh_ = nullptr;
    uint64_t lastParallelNodes_ = 0;
    uint64_t lastParallelPhase2Nodes_ = 0;
    bool parallel_ = false;
    std::atomic<bool>* sharedStop_ = nullptr;
    std::atomic<uint64_t>* sharedNodes_ = nullptr;
    uint64_t sharedBudget_ = 0;
    uint64_t reportedNodes_ = 0;
    bool useDeadline_ = false;
    std::chrono::steady_clock::time_point parallelDeadline_;
    // Root of the current phase-1 search.  The DFS only carries coordinates;
    // the cubie state is rebuilt from this root at G1 exits.
    const Cube* root_ = nullptr;

    // Phase-1 heuristic: three combined tables, each the exact distance in the
    // corresponding 2-coordinate projection, so their max is admissible and
    // much tighter than the three single-coordinate tables.
    int phase1H(int tw, int fl, int sl) const {
        int a = static_cast<int>(T.coSliceDist[tw * 495 + sl]);
        int b = static_cast<int>(T.eoSliceDist[fl * 495 + sl]);
        int c = static_cast<int>(T.coEoDist[tw * 2048 + fl]);
        return std::max(a, std::max(b, c));
    }

    // True iff the phase-1 heuristic at (tw,fl,sl) already exceeds `limit`.
    // Short-circuits: a large fraction of children is rejected by the first
    // table alone, which skips the other two random lookups.
    inline bool phase1Prune(int tw, int fl, int sl, int limit) const {
        if (static_cast<int>(T.coSliceDist[tw * 495 + sl]) > limit) return true;
        if (static_cast<int>(T.eoSliceDist[fl * 495 + sl]) > limit) return true;
        return static_cast<int>(T.coEoDist[tw * 2048 + fl]) > limit;
    }

    // Phase-2 heuristic.  cpSpDist is the exact distance in the (cp,sp)
    // projection and therefore dominates cpDist and spDist; likewise ep8SpDist
    // dominates ep8Dist.  So only two small lookups plus the strong packed
    // cp4+ep8 table are needed (was five small + one big).
    int phase2H(int cp, int ep8, int sp) const {
        int h = static_cast<int>(T.cpSpDist[cp * 24 + sp]);
        int q = static_cast<int>(T.ep8SpDist[ep8 * 24 + sp]);
        if (q > h) h = q;
        if (T.hasCp4Ep8) {
            const uint8_t* row = T.cp4Ep8Dist.data() +
                                 static_cast<size_t>(g_cp4OfCp[cp]) * (40320 / 2);
            q = (row[ep8 >> 1] >> ((ep8 & 1) << 2)) & 15;
            if (q > h) h = q;
        }
        return h;
    }

    // Prune-only variant: true iff some component of the heuristic is > rem.
    // The packed cp4+ep8 table maxes out at 14, so for rem >= 14 it can never
    // prune and the (expensive) random lookup is skipped entirely.
    inline bool phase2Prune(int cp, int ep8, int sp, int rem) const {
        if (static_cast<int>(T.cpSpDist[cp * 24 + sp]) > rem) return true;
        if (static_cast<int>(T.ep8SpDist[ep8 * 24 + sp]) > rem) return true;
        if (rem >= 14 || !T.hasCp4Ep8) return false;
        const uint8_t* row = T.cp4Ep8Dist.data() +
                             static_cast<size_t>(g_cp4OfCp[cp]) * (40320 / 2);
        return ((row[ep8 >> 1] >> ((ep8 & 1) << 2)) & 15) > rem;
    }

    bool phase2Dfs(int cp, int ep8, int sp, int rem, int lastFace,
                   int* path, int depth) {
        ++nodes_;
        if (rem == 0) return cp == 0 && ep8 == 0 && sp == 0;
        if (sharedStop_ && sharedStop_->load(std::memory_order_relaxed)) return false;
        if (nodes_ > nodeDeadline_) { aborted_ = true; return false; }
        if (phase2Prune(cp, ep8, sp, rem)) return false;
        int allowedIdx = lastFace + 1;
        int allowedCount = g_p2AllowedCount[allowedIdx];
        const uint8_t* allowed = g_p2Allowed[allowedIdx];
        const uint16_t* cpm = &T.cpMove[cp * 10];
        const uint16_t* epm = &T.ep8Move[ep8 * 10];
        const uint16_t* spm = &T.spMove[sp * 10];
        for (int k = 0; k < allowedCount; ++k) {
            int j = allowed[k];
            int mi = PHASE2_MOVES[j];
            path[depth] = mi;
            if (phase2Dfs(cpm[j], epm[j], spm[j], rem - 1, mi / 3, path,
                          depth + 1)) {
                return true;
            }
        }
        return false;
    }

    // Iterative deepening inside G1.  Returns the shortest phase-2 sequence for
    // this particular G1 state within maxDepth, appended at path[depth..].
    bool solvePhase2(int cp, int ep8, int sp, int h, int maxDepth,
                     int* path, int depth, int& len) {
        if (h > maxDepth) return false;
        const uint64_t start = nodes_;
        for (int d = h; d <= maxDepth; ++d) {
            if (phase2Dfs(cp, ep8, sp, d, -1, path, depth)) {
                len = depth + d;
                return true;
            }
            // Keep any single phase-2 search from becoming a serial long pole
            // inside the phase-1 sweep; the exit will be retried by the
            // load-balanced tier passes.
            if (nodes_ - start > p2NodeCap_) return false;
        }
        return false;
    }

    // Rebuild the cubie state at a phase-1 exit.  In G1 every corner/edge
    // orientation is zero, so applying the phase-1 path to the start state's
    // permutations is enough; the search never carries a Cube.
    void rebuildG1(const int* path, int depth, Cube& out) const {
        std::memcpy(out.cp, root_->cp, 8);
        std::memcpy(out.ep, root_->ep, 12);
        std::memset(out.co, 0, 8);
        std::memset(out.eo, 0, 12);
        for (int k = 0; k < depth; ++k) {
            int mi = path[k];
            const uint8_t* cpp = g_moves.cpPerm[mi];
            const uint8_t* epp = g_moves.epPerm[mi];
            uint8_t ncp[8];
            uint8_t nep[12];
            for (int i = 0; i < 8; ++i) ncp[i] = out.cp[cpp[i]];
            for (int i = 0; i < 12; ++i) nep[i] = out.ep[epp[i]];
            std::memcpy(out.cp, ncp, 8);
            std::memcpy(out.ep, nep, 12);
        }
    }

    bool phase1Dfs(int tw, int fl, int sl, int rem, int lastFace, int h,
                   int* path, int depth, std::vector<int>& found) {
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
            Cube cur;
            rebuildG1(path, depth, cur);
            // G1 invariant: the four slice cubies must sit in the slice layer.
            if (sliceOf(cur) != SOLVED_SLICE) {
                throw std::runtime_error(
                    "internal error: phase-1 exit is not in the G1 subgroup");
            }
            // Reached G1.
            int cp = permRank(cur.cp, 8);
            int ep8 = permRank(cur.ep, 8);
            int sp = permRank(cur.ep + 8, 4);
            int h2 = phase2H(cp, ep8, sp);
            int full[PATH_CAP];
            std::memcpy(full, path, static_cast<size_t>(depth) * sizeof(int));
            if (mode_ == MODE_SERIAL) {
                // Serial fallback: first solution with total <= serialTarget_.
                int max2 = std::min(18, serialTarget_ - depth);
                if (h2 > max2) return false;
                ++phase2Calls_;
                uint64_t p2start = nodes_;
                int len = depth;
                bool ok = solvePhase2(cp, ep8, sp, h2, max2, full, depth, len);
                phase2Nodes_ += nodes_ - p2start;
                if (!ok) return false;
                Cube p2check = cur;
                for (int z = depth; z < len; ++z) p2check = applyMove(p2check, full[z]);
                if (!isSolved(p2check)) {
                    throw std::runtime_error(
                        "internal error: phase-2 sequence does not solve G1 state");
                }
                found.assign(full, full + len);
                stop_ = true;
                return false;
            }
            if (mode_ == MODE_DEEP) {
                // Depth-12 sweep: look for any total <= deepTarget_ and stop at
                // the first one.  The first pass uses 22 (matching the old
                // 22-move attempt); the rare cubes that need 23/24 get a second
                // pass with deepTarget_ = 24 instead of a slow serial search.
                int max2 = std::min(18, deepTarget_ - depth);
                if (h2 > max2) return false;
                ++phase2Calls_;
                uint64_t p2start = nodes_;
                int len = depth;
                bool ok = solvePhase2(cp, ep8, sp, h2, max2, full, depth, len);
                phase2Nodes_ += nodes_ - p2start;
                if (!ok) return false;
                Cube p2check = cur;
                for (int z = depth; z < len; ++z) p2check = applyMove(p2check, full[z]);
                if (!isSolved(p2check)) {
                    throw std::runtime_error(
                        "internal error: phase-2 sequence does not solve G1 state");
                }
                std::lock_guard<std::mutex> lock(sh_->bestMutex);
                if (len < sh_->bestLen.load(std::memory_order_relaxed)) {
                    sh_->bestLen.store(len, std::memory_order_relaxed);
                    sh_->bestPath.assign(full, full + len);
                }
                sh_->stop.store(true, std::memory_order_relaxed);
                stop_ = true;
                return false;
            }
            // Sweep mode.  Tier 20: does this exit give a <= 20-move solution?
            int max20 = std::min(18, 20 - depth);
            if (h2 <= max20) {
                ++phase2Calls_;
                uint64_t p2start = nodes_;
                int len = depth;
                bool ok = solvePhase2(cp, ep8, sp, h2, max20, full, depth, len);
                phase2Nodes_ += nodes_ - p2start;
                if (ok) {
                    Cube p2check = cur;
                    for (int z = depth; z < len; ++z) p2check = applyMove(p2check, full[z]);
                    if (!isSolved(p2check)) {
                        throw std::runtime_error(
                            "internal error: phase-2 sequence does not solve G1 state");
                    }
                    std::lock_guard<std::mutex> lock(sh_->bestMutex);
                    if (len < sh_->bestLen.load(std::memory_order_relaxed)) {
                        sh_->bestLen.store(len, std::memory_order_relaxed);
                        sh_->bestPath.assign(full, full + len);
                    }
                    sh_->stop.store(true, std::memory_order_relaxed);
                    stop_ = true;
                    return false;
                }
            }
            // No 20-move solution from this exit: keep it for the 21..24 tiers.
            if (depth + h2 <= 24) {
                ExitCandidate c;
                c.cp = static_cast<uint16_t>(cp);
                c.ep8 = static_cast<uint16_t>(ep8);
                c.sp = static_cast<uint8_t>(sp);
                c.depth = static_cast<uint8_t>(depth);
                c.h2 = static_cast<uint8_t>(h2);
                const int pd = depth < 12 ? depth : 12;  // phase-1 depth <= 12
                for (int i = 0; i < pd; ++i) {
                    c.path[i] = static_cast<uint8_t>(path[i]);
                }
                std::lock_guard<std::mutex> lock(sh_->candMutex);
                sh_->candidates.push_back(c);
            }
            return false;
        }
        struct Child {
            uint16_t ntw, nfl, nsl;
            uint8_t h, mi, face;
        };
        Child children[18];
        Child ordered[18];
        int childCount = 0;
        int bucketCount[14] = {};
        int allowedIdx = lastFace + 1;
        int allowedCount = g_p1AllowedCount[allowedIdx];
        const uint8_t* allowed = g_p1Allowed[allowedIdx];
        const uint16_t* twm = &T.twistMove[tw * 18];
        const uint16_t* flm = &T.flipMove[fl * 18];
        const uint16_t* slm = &T.sliceMove[sl * 18];
        int childRem = rem - 1;
        for (int miIdx = 0; miIdx < allowedCount; ++miIdx) {
            int mi = allowed[miIdx];
            int ntw = static_cast<int>(twm[mi]);
            int nfl = static_cast<int>(flm[mi]);
            int nsl = static_cast<int>(slm[mi]);
            int b = static_cast<int>(T.coSliceDist[ntw * 495 + nsl]);
            if (b > childRem) continue;
            int c = static_cast<int>(T.eoSliceDist[nfl * 495 + nsl]);
            if (c > childRem) continue;
            int d = static_cast<int>(T.coEoDist[ntw * 2048 + nfl]);
            if (d > childRem) continue;
            int nh = std::max(b, std::max(c, d));
            if (nh > 13) nh = 13;
            children[childCount].ntw = static_cast<uint16_t>(ntw);
            children[childCount].nfl = static_cast<uint16_t>(nfl);
            children[childCount].nsl = static_cast<uint16_t>(nsl);
            children[childCount].h = static_cast<uint8_t>(nh);
            children[childCount].mi = static_cast<uint8_t>(mi);
            children[childCount].face = static_cast<uint8_t>(mi / 3);
            ++bucketCount[nh];
            ++childCount;
        }
        // Counting-sort the children by their phase-1 heuristic.  Trying the
        // most promising branches first does not change completeness, but it
        // hugely improves the first-solution time of the outer two-phase
        // search.  Buckets are much cheaper here than std::sort.
        int bucketPos[14];
        int acc = 0;
        for (int hh = 0; hh <= 13; ++hh) {
            bucketPos[hh] = acc;
            acc += bucketCount[hh];
        }
        for (int k = 0; k < childCount; ++k) {
            ordered[bucketPos[children[k].h]++] = children[k];
        }
        for (int k = 0; k < childCount; ++k) {
            const Child& c = ordered[k];
            path[depth] = c.mi;
            phase1Dfs(c.ntw, c.nfl, c.nsl, childRem, c.face, c.h, path,
                      depth + 1, found);
            if (stop_) return false;
        }
        return false;
    }

    bool runTarget(const Cube& start, int targetTotal, std::vector<int>& found) {
        int tw = twistOf(start);
        int fl = flipOf(start);
        int sl = sliceOf(start);
        int h0 = phase1H(tw, fl, sl);
        if (trace_) {
            std::cerr << "runTarget target=" << targetTotal << " h1=" << h0 << "\n";
        }
        if (h0 > 12) return false;
        int d1Limit = (targetTotal == 21) ? 11 : 12;
        if (targetTotal == 21) {
            if (const char* e = std::getenv("KOCIEMBA_D1MAX")) {
                int v = std::atoi(e);
                if (v >= 0 && v <= 12) d1Limit = v;
            }
        }
        mode_ = MODE_SERIAL;
        serialTarget_ = targetTotal;
        aborted_ = false;
        stop_ = false;
        nodeDeadline_ = UINT64_MAX;
        root_ = &start;
        int path[PATH_CAP];
        for (int d1 = 0; d1 <= d1Limit; ++d1) {
            if (aborted_ || stop_ || d1 > targetTotal) break;
            phase1Dfs(tw, fl, sl, d1, -1, h0, path, 0, found);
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
        lastParallelNodes_ = 0;
        lastParallelPhase2Nodes_ = 0;
        uint64_t parBudget = 400000;
        int parThreads = 16;
        if (const char* e = std::getenv("KOCIEMBA_PAR_BUDGET")) {
            long long v = std::atoll(e);
            if (v > 0) parBudget = static_cast<uint64_t>(v);
        }
        if (const char* e = std::getenv("KOCIEMBA_THREADS")) {
            int v = std::atoi(e);
            if (v > 0 && v <= 64) parThreads = v;
        }
        double parMaxMs = 5.0;
        if (const char* e = std::getenv("KOCIEMBA_PAR_MS")) {
            double v = std::atof(e);
            if (v >= 0.0) parMaxMs = v;
        }
        int d1Par = 11;
        if (const char* e = std::getenv("KOCIEMBA_D1PAR")) {
            int v = std::atoi(e);
            if (v >= 0 && v <= 12) d1Par = v;
        }
        uint64_t deepBudget = 3000000;
        double deepMaxMs = 1.2;
        if (const char* e = std::getenv("KOCIEMBA_DEEP_MS")) {
            double v = std::atof(e);
            if (v > 0.0) deepMaxMs = v;
        }
        if (const char* e = std::getenv("KOCIEMBA_DEEP_BUDGET")) {
            long long v = std::atoll(e);
            if (v > 0) deepBudget = static_cast<uint64_t>(v);
        }
        double fastMs = 0.6;   // phase-A wall budget; calibrated below
        if (const char* e = std::getenv("KOCIEMBA_TFAST")) {
            double v = std::atof(e);
            if (v > 0.0) fastMs = v;
        }
        if (const char* e = std::getenv("KOCIEMBA_P2CAP")) {
            long long v = std::atoll(e);
            if (v > 0) p2Cap_ = static_cast<uint64_t>(v);
        }
        if (!std::getenv("KOCIEMBA_NOPAR")) {
            SweepShared sh;
            SweepShared sh12;
            SweepShared* hit = nullptr;
            // ---- fast path: parallel phase-1 sweep + 21/22 tiers -----------
            runSweep(start, sweepTasksFirst(d1Par), parBudget, parThreads,
                     fastMs, sh, MODE_SWEEP);
            bool aborted = sh.stop.load(std::memory_order_relaxed) &&
                           sh.bestLen.load(std::memory_order_relaxed) == INT_MAX;
            if (sh.bestLen.load(std::memory_order_relaxed) == INT_MAX && !aborted) {
                runCandidateTier(start, sh.candidates, 21, parThreads, parMaxMs, sh);
                if (sh.bestLen.load(std::memory_order_relaxed) == INT_MAX) {
                    runCandidateTier(start, sh.candidates, 22, parThreads, parMaxMs, sh);
                }
            }
            if (sh.bestLen.load(std::memory_order_relaxed) != INT_MAX) {
                hit = &sh;
            } else {
                // ---- tail path: re-use the G1 exits, do not re-walk phase 1 --
                sh.stop.store(false, std::memory_order_relaxed);
                for (int tier : {20, 21, 22}) {
                    if (sh.bestLen.load(std::memory_order_relaxed) != INT_MAX) break;
                    runCandidateTier(start, sh.candidates, tier, parThreads,
                                     parMaxMs, sh);
                    if (sh.bestLen.load(std::memory_order_relaxed) != INT_MAX) {
                        hit = &sh;
                    }
                }
                // Still nothing: the solution needs a 12-move phase 1.
                if (sh.bestLen.load(std::memory_order_relaxed) == INT_MAX &&
                    d1Par < 12) {
                    deepTarget_ = 22;
                    runSweep(start, sweepTasksDepth12(), deepBudget, parThreads,
                             deepMaxMs, sh12, MODE_DEEP);
                    SweepShared sh12b;
                    SweepShared* deepHit = &sh12;
                    if (sh12.bestLen.load(std::memory_order_relaxed) == INT_MAX) {
                        // 3) accept 23/24 only after the depth-12 <=22 pass.
                        for (int tier : {23, 24}) {
                            if (sh.bestLen.load(std::memory_order_relaxed) != INT_MAX) break;
                            runCandidateTier(start, sh.candidates, tier, parThreads,
                                             parMaxMs, sh);
                        }
                        if (sh.bestLen.load(std::memory_order_relaxed) != INT_MAX) {
                            deepHit = &sh;
                        }
                    }
                    if (sh12.bestLen.load(std::memory_order_relaxed) == INT_MAX &&
                        deepHit == &sh12) {
                        deepTarget_ = 24;
                        runSweep(start, sweepTasksDepth12(), deepBudget,
                                 parThreads, deepMaxMs, sh12b, MODE_DEEP);
                            if (sh12b.bestLen.load(std::memory_order_relaxed) != INT_MAX) {
                            deepHit = &sh12b;
                        }
                    }
                    if (deepHit->bestLen.load(std::memory_order_relaxed) != INT_MAX) {
                        hit = deepHit;
                    }
                }
            }
            if (hit != nullptr) {
                found = hit->bestPath;
                int norm[PATH_CAP];
                int nn = normalizePath(found.data(), static_cast<int>(found.size()), norm);
                found.assign(norm, norm + nn);
            }
        }
        // Complete serial fallback for pathological inputs (also the only path
        // under KOCIEMBA_NOPAR).  Phase-1 depth <= 12 plus the phase-2 diameter
        // covers every legal cube.
        if (found.empty()) {
            std::vector<int> targets = {22, 23, 24, 30};
            if (const char* e = std::getenv("KOCIEMBA_TARGET")) {
                int first = std::atoi(e);
                if (first >= 1 && first <= 30) {
                    targets.clear();
                    targets.push_back(first);
                    for (int t : {22, 23, 24, 30}) {
                        if (t != first) targets.push_back(t);
                    }
                }
            }
            for (int target : targets) {
                if (runTarget(start, target, found)) break;
            }
            if (!found.empty()) {
                int norm[PATH_CAP];
                int nn = normalizePath(found.data(), static_cast<int>(found.size()), norm);
                found.assign(norm, norm + nn);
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
