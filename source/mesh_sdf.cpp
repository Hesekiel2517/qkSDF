// mesh_sdf.cpp -- qkSDF: triangle mesh -> signed distance grid (see mesh_sdf.hpp)
#include "mesh_sdf.hpp"

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <thread>

namespace qksdf {

namespace {

struct V3 { float x, y, z; };
inline V3 sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline V3 madd(V3 a, V3 b, float s) { return {a.x + b.x * s, a.y + b.y * s, a.z + b.z * s}; }
inline float comp(V3 v, int i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

// squared distance point-triangle (Ericson, Real-Time Collision Detection 5.1.5)
float distSqPointTri(V3 p, V3 a, V3 b, V3 c) {
    const V3 ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const float d1 = dot(ab, ap), d2 = dot(ac, ap);
    V3 q;
    if (d1 <= 0.0f && d2 <= 0.0f) q = a;
    else {
        const V3 bp = sub(p, b);
        const float d3 = dot(ab, bp), d4 = dot(ac, bp);
        if (d3 >= 0.0f && d4 <= d3) q = b;
        else {
            const float vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) q = madd(a, ab, d1 / (d1 - d3));
            else {
                const V3 cp = sub(p, c);
                const float d5 = dot(ab, cp), d6 = dot(ac, cp);
                if (d6 >= 0.0f && d5 <= d6) q = c;
                else {
                    const float vb = d5 * d2 - d1 * d6;
                    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) q = madd(a, ac, d2 / (d2 - d6));
                    else {
                        const float va = d3 * d6 - d5 * d4;
                        if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
                            const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                            q = madd(b, sub(c, b), w);
                        } else {
                            const float denom = 1.0f / (va + vb + vc);
                            const float v = vb * denom, w = vc * denom;
                            q = madd(madd(a, ab, v), ac, w);
                        }
                    }
                }
            }
        }
    }
    const V3 d = sub(p, q);
    return dot(d, d);
}

unsigned threadCount() { return std::max(1u, std::min(16u, std::thread::hardware_concurrency())); }

template <class F> void parallelFor(int n, F f) {
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    const unsigned nt = threadCount();
    for (unsigned t = 0; t < nt; ++t)
        th.emplace_back([&]() { for (int i; (i = next.fetch_add(1)) < n;) f(i); });
    for (auto& t : th) t.join();
}

} // namespace

float MeshSdfGrid::sample(const float p[3]) const {
    if (d.empty()) {
        // no grid: distance to the tight bounds
        float out = 0.0f;
        for (int i = 0; i < 3; ++i) {
            const float c = 0.5f * (bmin[i] + bmax[i]), e = 0.5f * (bmax[i] - bmin[i]);
            const float q = std::max(std::fabs(p[i] - c) - e, 0.0f);
            out += q * q;
        }
        return std::sqrt(out);
    }
    // Outside the grid box: with x the closest point of the box,
    // |p - s|^2 >= |p - x|^2 + |x - s|^2 for every s inside the box (projection
    // onto a convex set), so sqrt(t^2 + d(x)^2) is a lower bound of the true
    // distance that joins the inside values without a step.
    float g[3], t2 = 0.0f;
    for (int i = 0; i < 3; ++i) {
        g[i] = (p[i] - origin[i]) / h;
        const float c = std::max(0.0f, std::min(float(n[i] - 1), g[i]));
        t2 += (g[i] - c) * (g[i] - c) * h * h;
        g[i] = c;
    }
    int i0[3]; float f[3];
    for (int i = 0; i < 3; ++i) {
        i0[i] = std::min(int(g[i]), n[i] - 2);
        f[i] = g[i] - float(i0[i]);
    }
    auto L = [](float a, float b, float t) { return a + (b - a) * t; };
    const int x = i0[0], y = i0[1], z = i0[2];
    const float c00 = L(at(x, y, z),         at(x + 1, y, z),         f[0]);
    const float c10 = L(at(x, y + 1, z),     at(x + 1, y + 1, z),     f[0]);
    const float c01 = L(at(x, y, z + 1),     at(x + 1, y, z + 1),     f[0]);
    const float c11 = L(at(x, y + 1, z + 1), at(x + 1, y + 1, z + 1), f[0]);
    const float s = L(L(c00, c10, f[1]), L(c01, c11, f[1]), f[2]);
    return t2 > 0.0f ? std::sqrt(t2 + s * std::max(s, 0.0f)) : s;
}

bool buildMeshSdf(const std::vector<float>& tris, int resolution, MeshSdfGrid& out) {
    const auto t0 = std::chrono::steady_clock::now();
    out = MeshSdfGrid();
    const size_t nt = tris.size() / 9;
    if (nt == 0) return false;
    const V3* T = reinterpret_cast<const V3*>(tris.data());

    float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (size_t i = 0; i < nt * 3; ++i)
        for (int a = 0; a < 3; ++a) { lo[a] = std::min(lo[a], comp(T[i], a)); hi[a] = std::max(hi[a], comp(T[i], a)); }
    float ext = 0.0f;
    for (int a = 0; a < 3; ++a) ext = std::max(ext, hi[a] - lo[a]);
    if (!(ext > 0.0f)) return false;

    const int pad = 3;
    resolution = std::max(16, std::min(512, resolution));
    const float h = ext / float(resolution - 1 - 2 * pad);
    for (int a = 0; a < 3; ++a) {
        out.n[a] = std::min(512, int(std::ceil((hi[a] - lo[a]) / h)) + 1 + 2 * pad);
        out.origin[a] = lo[a] - pad * h;
        out.bmin[a] = lo[a]; out.bmax[a] = hi[a];
    }
    out.h = h;
    out.triangles = long(nt);
    const int nx = out.n[0], ny = out.n[1], nz = out.n[2];
    const size_t N = size_t(nx) * ny * nz;
    std::vector<float> mag(N, FLT_MAX);
    auto idx = [&](int x, int y, int z) { return (size_t(z) * ny + y) * nx + x; };
    auto pos = [&](int x, int y, int z) { return V3{out.origin[0] + x * h, out.origin[1] + y * h, out.origin[2] + z * h}; };

    // 1. exact distances in a band of 2.5 samples, threads own z-slabs
    const float band = 2.5f * h;
    const int slabs = int(threadCount()) * 4;
    parallelFor(slabs, [&](int s) {
        const int z0 = nz * s / slabs, z1 = nz * (s + 1) / slabs;
        for (size_t t = 0; t < nt; ++t) {
            const V3 a = T[3 * t], b = T[3 * t + 1], c = T[3 * t + 2];
            int r0[3], r1[3];
            for (int k = 0; k < 3; ++k) {
                const float mn = std::min({comp(a, k), comp(b, k), comp(c, k)}) - band;
                const float mx = std::max({comp(a, k), comp(b, k), comp(c, k)}) + band;
                r0[k] = std::max(0, int(std::ceil((mn - out.origin[k]) / h)));
                r1[k] = std::min(out.n[k] - 1, int(std::floor((mx - out.origin[k]) / h)));
            }
            r0[2] = std::max(r0[2], z0); r1[2] = std::min(r1[2], z1 - 1);
            for (int z = r0[2]; z <= r1[2]; ++z)
                for (int y = r0[1]; y <= r1[1]; ++y)
                    for (int x = r0[0]; x <= r1[0]; ++x) {
                        const float d2 = distSqPointTri(pos(x, y, z), a, b, c);
                        float& m = mag[idx(x, y, z)];
                        if (d2 < m * m || m == FLT_MAX) m = std::min(m, std::sqrt(d2));
                    }
        }
    });

    // 2. inside/outside: ray parity along each axis, majority vote
    std::vector<uint8_t> votes(N, 0);
    const float jit[3] = {0.000113f * h, 0.000271f * h, 0.000197f * h};   // keeps sample rays off shared edges
    for (int axis = 0; axis < 3; ++axis) {
        const int b = (axis + 1) % 3, c = (axis + 2) % 3;
        const int nb = out.n[b], nc = out.n[c], na = out.n[axis];
        std::vector<std::vector<float>> cols(size_t(nb) * nc);
        std::vector<std::vector<float>> parts(threadCount());
        // gather crossings: columns split among threads by c-range
        const int chunks = int(threadCount()) * 4;
        parallelFor(chunks, [&](int ch) {
            const int c0 = nc * ch / chunks, c1 = nc * (ch + 1) / chunks;
            for (size_t t = 0; t < nt; ++t) {
                const V3 A = T[3 * t], B = T[3 * t + 1], C = T[3 * t + 2];
                const V3 nrm = cross(sub(B, A), sub(C, A));
                const float na_ = comp(nrm, axis);
                if (std::fabs(na_) < 1e-20f) continue;
                const float ab[3] = {comp(A, b), comp(B, b), comp(C, b)}, ac[3] = {comp(A, c), comp(B, c), comp(C, c)};
                const int jb0 = std::max(0, int(std::ceil((std::min({ab[0], ab[1], ab[2]}) - out.origin[b]) / h)));
                const int jb1 = std::min(nb - 1, int(std::floor((std::max({ab[0], ab[1], ab[2]}) - out.origin[b]) / h)));
                const int jc0 = std::max(c0, int(std::ceil((std::min({ac[0], ac[1], ac[2]}) - out.origin[c]) / h)));
                const int jc1 = std::min(c1 - 1, int(std::floor((std::max({ac[0], ac[1], ac[2]}) - out.origin[c]) / h)));
                if (jb0 > jb1 || jc0 > jc1) continue;
                const float off = dot(nrm, A);
                for (int jc = jc0; jc <= jc1; ++jc)
                    for (int jb = jb0; jb <= jb1; ++jb) {
                        const float pb = out.origin[b] + jb * h + jit[b], pc = out.origin[c] + jc * h + jit[c];
                        // 2D point in triangle (edge functions, either winding)
                        const float e0 = (ab[1] - ab[0]) * (pc - ac[0]) - (ac[1] - ac[0]) * (pb - ab[0]);
                        const float e1 = (ab[2] - ab[1]) * (pc - ac[1]) - (ac[2] - ac[1]) * (pb - ab[1]);
                        const float e2 = (ab[0] - ab[2]) * (pc - ac[2]) - (ac[0] - ac[2]) * (pb - ab[2]);
                        if (!((e0 > 0 && e1 > 0 && e2 > 0) || (e0 < 0 && e1 < 0 && e2 < 0))) continue;
                        const float pa = (off - comp(nrm, b) * pb - comp(nrm, c) * pc) / na_;
                        cols[size_t(jc) * nb + jb].push_back(pa);
                    }
            }
        });
        parallelFor(nc, [&](int jc) {
            for (int jb = 0; jb < nb; ++jb) {
                std::vector<float>& v = cols[size_t(jc) * nb + jb];
                if (v.empty()) continue;
                std::sort(v.begin(), v.end());
                size_t k = 0;
                for (int ja = 0; ja < na; ++ja) {
                    const float pa = out.origin[axis] + ja * h + jit[axis];
                    while (k < v.size() && v[k] < pa) ++k;
                    if (k & 1) {
                        int p[3]; p[axis] = ja; p[b] = jb; p[c] = jc;
                        ++votes[idx(p[0], p[1], p[2])];
                    }
                }
            }
        });
    }

    // 3. far field: chamfer sweeps from the band outwards (upper bound of the
    //    true distance), then scaled to stay below it
    std::vector<uint8_t> known(N);
    for (size_t i = 0; i < N; ++i) known[i] = mag[i] != FLT_MAX;
    const float w1 = h, w2 = h * 1.41421356f, w3 = h * 1.73205081f;
    for (int iter = 0; iter < 2; ++iter) {
        for (int dir = 0; dir < 2; ++dir) {
            const int s = dir == 0 ? 1 : -1;
            const int zb = dir == 0 ? 0 : nz - 1, ze = dir == 0 ? nz : -1;
            const int yb = dir == 0 ? 0 : ny - 1, ye = dir == 0 ? ny : -1;
            const int xb = dir == 0 ? 0 : nx - 1, xe = dir == 0 ? nx : -1;
            for (int z = zb; z != ze; z += s)
                for (int y = yb; y != ye; y += s)
                    for (int x = xb; x != xe; x += s) {
                        float m = mag[idx(x, y, z)];
                        // the 13 neighbours already visited in this sweep direction
                        for (int dz = -1; dz <= 0; ++dz)
                            for (int dy = -1; dy <= 1; ++dy)
                                for (int dx = -1; dx <= 1; ++dx) {
                                    if (dz == 0 && (dy > 0 || (dy == 0 && dx >= 0))) continue;
                                    const int qx = x + s * dx, qy = y + s * dy, qz = z + s * dz;
                                    if (qx < 0 || qy < 0 || qz < 0 || qx >= nx || qy >= ny || qz >= nz) continue;
                                    const float q = mag[idx(qx, qy, qz)];
                                    if (q == FLT_MAX) continue;
                                    const int o = (dx != 0) + (dy != 0) + (dz != 0);
                                    m = std::min(m, q + (o == 1 ? w1 : (o == 2 ? w2 : w3)));
                                }
                        mag[idx(x, y, z)] = m;
                    }
        }
    }

    out.d.resize(N);
    for (size_t i = 0; i < N; ++i) {
        float m = mag[i] == FLT_MAX ? 1e3f * h : mag[i];
        if (!known[i]) m *= 0.92f;           // chamfer overestimates by up to ~8 %
        out.d[i] = votes[i] >= 2 ? -m : m;
    }
    out.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return true;
}

} // namespace qksdf
