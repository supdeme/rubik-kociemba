// bench.cpp
// -----------------------------------------------------------------------------
// Independent correctness + timing benchmark for solver.cpp.
//
// The verifier below is deliberately a *facelet* model: it stores the 54
// stickers and applies the 18 geometric face turns directly.  It never uses
// the solver's cubie state (cp/co/ep/eo) to certify a solution.  A solution is
// correct iff applying it to the scrambled facelet array makes every face
// monochromatic with the correct centre colour.
//
// Build (Windows, static to avoid needing MinGW DLLs on PATH):
//   g++ -O2 -march=native -std=c++17 -static bench.cpp -o bench
// Linux/macOS:
//   g++ -O2 -march=native -std=c++17 bench.cpp -o bench
//
// Run:
//   ./bench 1000
// -----------------------------------------------------------------------------

#define KOCIEMBA_NO_MAIN
#include "solver.cpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace bench {

using kociemba::Vec3;

// --- Independent facelet geometry -------------------------------------------
struct FaceletModel {
    char f[54];

    FaceletModel() {
        for (int face = 0; face < 6; ++face)
            for (int i = 0; i < 9; ++i) f[face * 9 + i] = kociemba::FACE_CHAR[face];
    }

    // Return the 3D position and normal of facelet index i.  This duplicates
    // the public facelet layout, but not the solver's cubie representation.
    static void geometry(int i, Vec3& p, Vec3& n) {
        int face = i / 9;
        int r = (i % 9) / 3, c = (i % 9) % 3;
        switch (face) {
            case kociemba::U: p = {-1 + c, 1, -1 + r}; n = {0, 1, 0}; break;
            case kociemba::R: p = {1, 1 - r, 1 - c}; n = {1, 0, 0}; break;
            case kociemba::F: p = {-1 + c, 1 - r, 1}; n = {0, 0, 1}; break;
            case kociemba::D: p = {-1 + c, -1, 1 - r}; n = {0, -1, 0}; break;
            case kociemba::L: p = {-1, 1 - r, -1 + c}; n = {-1, 0, 0}; break;
            default:          p = {1 - c, 1 - r, -1}; n = {0, 0, -1}; break;
        }
    }

    static int locate(const Vec3& p, const Vec3& n) {
        for (int i = 0; i < 54; ++i) {
            Vec3 q, m;
            geometry(i, q, m);
            if (q.x == p.x && q.y == p.y && q.z == p.z &&
                m.x == n.x && m.y == n.y && m.z == n.z) return i;
        }
        return -1;
    }

    static void rot(int face, Vec3& p, Vec3& n) {
        auto r = [face](Vec3& v) {
            int x = v.x, y = v.y, z = v.z;
            switch (face) {
                case kociemba::U: v = {z, y, -x}; break;
                case kociemba::R: v = {x, -z, y}; break;
                case kociemba::F: v = {y, -x, z}; break;
                case kociemba::D: v = {-z, y, x}; break;
                case kociemba::L: v = {x, z, -y}; break;
                case kociemba::B: v = {-y, x, z}; break;
            }
        };
        r(p);
        r(n);
    }

    static bool inLayer(int face, const Vec3& p) {
        switch (face) {
            case kociemba::U: return p.y == 1;
            case kociemba::R: return p.x == 1;
            case kociemba::F: return p.z == 1;
            case kociemba::D: return p.y == -1;
            case kociemba::L: return p.x == -1;
            default:          return p.z == -1;
        }
    }

    void move(int mi) {
        char out[54];
        int face = mi / 3;
        int power = mi % 3 + 1;
        for (int old = 0; old < 54; ++old) {
            Vec3 p, n;
            geometry(old, p, n);
            if (inLayer(face, p)) {
                for (int q = 0; q < power; ++q) rot(face, p, n);
            }
            int ni = locate(p, n);
            out[ni] = f[old];
        }
        std::copy(out, out + 54, f);
    }

    bool solved() const {
        for (int face = 0; face < 6; ++face) {
            char c = kociemba::FACE_CHAR[face];
            for (int i = 0; i < 9; ++i) {
                if (f[face * 9 + i] != c) return false;
            }
        }
        return true;
    }

    std::string str() const { return std::string(f, f + 54); }
};

static bool applySolution(FaceletModel& cube, const std::string& solution,
                          int* appliedOut = nullptr) {
    int applied = 0;
    std::string tok;
    auto flush = [&]() -> bool {
        if (tok.empty()) return true;
        const char* p = std::strchr("URFDLB", tok[0]);
        if (!p) return false;
        int face = static_cast<int>(p - "URFDLB");
        int power = 1;
        if (tok.size() == 2) {
            if (tok[1] == '2') power = 2;
            else if (tok[1] == '\'') power = 3;
            else return false;
        } else if (tok.size() != 1) {
            return false;
        }
        cube.move(face * 3 + power - 1);
        ++applied;
        tok.clear();
        return true;
    };
    for (char ch : solution) {
        if (std::isspace(static_cast<unsigned char>(ch))) {
            if (!flush()) return false;
        } else {
            tok.push_back(ch);
        }
    }
    if (!flush()) return false;
    if (appliedOut) *appliedOut = applied;
    return true;
}

static double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    if (q <= 0.0) return v.front();
    if (q >= 1.0) return v.back();
    double pos = q * static_cast<double>(v.size() - 1);
    size_t lo = static_cast<size_t>(std::floor(pos));
    size_t hi = static_cast<size_t>(std::ceil(pos));
    double t = pos - static_cast<double>(lo);
    return v[lo] * (1.0 - t) + v[hi] * t;
}

}  // namespace bench

int main(int argc, char** argv) {
    using namespace bench;
#ifdef _WIN32
    // Benchmark process priority only; the solver itself does not touch it.
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
#endif
    int N = 1000;
    if (argc > 1) N = std::max(1, std::atoi(argv[1]));
    uint64_t seed = 20261201ULL;
    if (argc > 2) seed = std::strtoull(argv[2], nullptr, 10);

    std::cout << "Kociemba two-phase solver benchmark\n";
    std::cout << "N=" << N << "  seed=" << seed << "\n";

    kociemba::Solver solver;
    const auto& tables = kociemba::Tables::get();
    std::cout << "table build: " << std::fixed << std::setprecision(2)
              << tables.buildMs << " ms, " << std::setprecision(2)
              << (tables.memoryBytes / (1024.0 * 1024.0)) << " MiB"
              << (tables.cacheLoaded ? " (loaded from binary cache)" : " (BFS built)")
              << "\n";
    std::cout << "phase-1 tables: twist 2187, flip 2048, slice 495, "
                 "twist-slice 1,082,565, flip-slice 1,013,760, "
                 "twist-flip 4,478,976\n";
    std::cout << "phase-2 tables: cp 40320, ep8 40320, sp 24, "
                 "cp-sp 967,680, ep8-sp 967,680\n";
    std::cout << "optional cp4+ep8 table: "
              << (tables.hasCp4Ep8 ? "loaded (67,737,600 entries)" : "absent")
              << "\n\n";

    // Warm up caches and branch predictors.
    {
        FaceletModel warm;
        for (int i = 0; i < 5; ++i) {
            auto r = solver.solveFacelets(warm.str());
            if (!r.ok) { std::cerr << "warmup failed: " << r.error << "\n"; return 2; }
            (void)r;
        }
    }

    std::mt19937_64 rng(seed);
    std::vector<double> times;
    std::vector<int> lengths;
    times.reserve(N);
    lengths.reserve(N);
    int failures = 0;
    int solveErrors = 0;
    int maxLen = 0;
    long long totalNodes = 0;
    long long totalPhase2Nodes = 0;
    double maxTime = 0.0;

    for (int i = 0; i < N; ++i) {
        FaceletModel cube;
        int scrambleLen = 20 + static_cast<int>(rng() % 6);  // 20..25
        int lastFace = -1;
        for (int k = 0; k < scrambleLen; ++k) {
            int face;
            do { face = static_cast<int>(rng() % 6); } while (face == lastFace);
            int power = 1 + static_cast<int>(rng() % 3);
            cube.move(face * 3 + power - 1);
            lastFace = face;
        }
        std::string state = cube.str();
        if (cube.solved()) { --i; continue; }  // practically impossible, but be safe

        auto t0 = std::chrono::steady_clock::now();
        kociemba::SolveResult r = solver.solveFacelets(state);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        if (!r.ok) {
            ++solveErrors;
            if (solveErrors <= 5) std::cerr << "solve error: " << r.error << "\n";
            continue;
        }
        FaceletModel check = cube;
        int applied = 0;
        if (!applySolution(check, r.solution, &applied) || !check.solved() ||
            applied != r.length) {
            ++failures;
            if (failures <= 5) {
                std::cerr << "VERIFY FAILED state=" << state
                          << " solution=" << r.solution << "\n";
            }
            continue;
        }
        if (std::getenv("KOCIEMBA_SLOW")) {
            std::cerr << "state i=" << i << " ms=" << std::fixed << std::setprecision(3)
                      << ms << " len=" << r.length << " nodes=" << r.nodes
                      << " " << state << "\n";
        }
        times.push_back(ms);
        lengths.push_back(r.length);
        maxLen = std::max(maxLen, r.length);
        maxTime = std::max(maxTime, ms);
        totalNodes += r.nodes;
        totalPhase2Nodes += r.phase2Nodes;
    }

    std::sort(lengths.begin(), lengths.end());
    double avgLen = 0.0, avgTime = 0.0;
    for (int x : lengths) avgLen += x;
    for (double x : times) avgTime += x;
    if (!lengths.empty()) avgLen /= lengths.size();
    if (!times.empty()) avgTime /= times.size();
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "------------------------------------------------------------\n";
    std::cout << "validated successes : " << lengths.size() << "\n";
    std::cout << "failed verification : " << failures << "\n";
    std::cout << "solve errors        : " << solveErrors << "\n";
    std::cout << "average moves       : " << avgLen << "\n";
    std::cout << "max moves           : " << maxLen << "\n";
    std::cout << "average time (ms)   : " << avgTime << "\n";
    std::cout << "median time (ms)    : " << percentile(times, 0.50) << "\n";
    std::cout << "P95 time (ms)       : " << percentile(times, 0.95) << "\n";
    std::cout << "P99 time (ms)       : " << percentile(times, 0.99) << "\n";
    std::cout << "max time (ms)       : " << maxTime << "\n";
    std::cout << "average nodes       : "
              << (times.empty() ? 0 : totalNodes / static_cast<long long>(times.size())) << "\n";
    std::cout << "average phase2 nodes: "
              << (times.empty() ? 0 : totalPhase2Nodes / static_cast<long long>(times.size())) << "\n";
    std::cout << "total table memory  : "
              << (tables.memoryBytes / (1024.0 * 1024.0)) << " MiB\n";
    std::cout << "------------------------------------------------------------\n";
    return (failures == 0 && solveErrors == 0) ? 0 : 1;
}
