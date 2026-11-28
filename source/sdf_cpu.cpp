// sdf_cpu.cpp -- qkSDF: CPU evaluation of the tree and baking to a mesh
//
// evalCPU() is the exact twin of the generated GLSL (same shape functions,
// same blend formula), so a bake matches what the viewport shows.
//
// Bake: block-sparse surface nets. The bounding box is split into blocks of
// 8^3 cells; a block is sampled only when the distance at its centre is
// within half its diagonal (plus a margin) of the surface. One vertex per
// cell that the surface crosses, projected onto the surface with two Newton
// steps; one quad per crossed grid edge. Colours go into an RGB vertex map.
#include "qksdf.hpp"
#include "mesh_sdf.hpp"

#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_layer.hpp>
#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lx_select.hpp>
#include <lxsdk/lxmesh.h>
#include <lxsdk/lx_value.hpp>

#include <algorithm>
#include <functional>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace qksdf {

namespace {

inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
inline float len2(float a, float b) { return std::sqrt(a * a + b * b); }
inline float len3(float a, float b, float c) { return std::sqrt(a * a + b * b + c * c); }

inline float sminf(float a, float b, float k, float* h = nullptr) {
    const float hh = clampf(0.5f + 0.5f * (b - a) / k, 0.0f, 1.0f);
    if (h) *h = hh;
    return b + (a - b) * hh - k * hh * (1.0f - hh);
}
inline float smaxf(float a, float b, float k) { return -sminf(-a, -b, k); }

inline float sgnf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

// round cone between spheres (a, r1) and (b, r2) -- same as sdSeg in the GLSL
float roundCone(const float p[3], const float* A, const float* B) {
    const float r1 = std::fabs(A[3]), r2 = B[3];
    const float ba[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]}, pa[3] = {p[0] - A[0], p[1] - A[1], p[2] - A[2]};
    const float l2 = ba[0] * ba[0] + ba[1] * ba[1] + ba[2] * ba[2], rr = r1 - r2, a2 = l2 - rr * rr;
    if (a2 <= 1e-12f) return r1 > r2 ? len3(pa[0], pa[1], pa[2]) - r1 : len3(p[0] - B[0], p[1] - B[1], p[2] - B[2]) - r2;
    const float il2 = 1.0f / l2, y = pa[0] * ba[0] + pa[1] * ba[1] + pa[2] * ba[2], z = y - l2;
    const float xv[3] = {pa[0] * l2 - ba[0] * y, pa[1] * l2 - ba[1] * y, pa[2] * l2 - ba[2] * y};
    const float x2 = xv[0] * xv[0] + xv[1] * xv[1] + xv[2] * xv[2], y2 = y * y * l2, z2 = z * z * l2;
    const float k = sgnf(rr) * rr * rr * x2;
    if (sgnf(z) * a2 * z2 > k) return std::sqrt(x2 + z2) * il2 - r2;
    if (sgnf(y) * a2 * y2 < k) return std::sqrt(x2 + y2) * il2 - r1;
    return (std::sqrt(x2 * a2 * il2) + y * rr) * il2 - r1;
}

float shapeDist(const Node& n, const float pw[3]) {
    float p[3];
    for (int c = 0; c < 3; ++c) p[c] = pw[0] * n.inv[c] + pw[1] * n.inv[3 + c] + pw[2] * n.inv[6 + c] + n.inv[9 + c];
    float q[4]; shapeParamsOf(n, q);
    float d = 0.0f;
    switch (n.shape) {
    case kSphere: {
        if (std::fabs(q[0] - q[1]) + std::fabs(q[1] - q[2]) < 1e-6f) { d = len3(p[0], p[1], p[2]) - q[0]; break; }
        const float k0 = len3(p[0] / q[0], p[1] / q[1], p[2] / q[2]);
        const float k1 = len3(p[0] / (q[0] * q[0]), p[1] / (q[1] * q[1]), p[2] / (q[2] * q[2]));
        d = k0 * (k0 - 1.0f) / std::max(k1, 1e-8f); break; }
    case kBox: {
        const float a = std::fabs(p[0]) - q[0], b = std::fabs(p[1]) - q[1], c = std::fabs(p[2]) - q[2];
        d = len3(std::max(a, 0.f), std::max(b, 0.f), std::max(c, 0.f)) + std::min(std::max(a, std::max(b, c)), 0.0f) - q[3]; break; }
    case kCylinder: {
        const float rm = std::min(q[0], q[1]);
        const float l = len2(p[0] * rm / q[0], p[2] * rm / q[1]);
        const float dx = l - rm + q[3], dy = std::fabs(p[1]) - q[2] + q[3];
        d = std::min(std::max(dx, dy), 0.0f) + len2(std::max(dx, 0.f), std::max(dy, 0.f)) - q[3]; break; }
    case kCapsule: {
        const float y = p[1] - clampf(p[1], -q[1], q[1]);
        d = len3(p[0], y, p[2]) - q[0]; break; }
    case kTorus:
        d = len2(len2(p[0], p[2]) - q[0], p[1]) - q[1]; break;
    case kMesh: {
        if (n.field && q[3] > 0.5f) { d = n.field->sample(p); break; }
        const float a = std::fabs(p[0] - 0.5f * (n.lmin[0] + n.lmax[0])) - q[0];
        const float b = std::fabs(p[1] - 0.5f * (n.lmin[1] + n.lmax[1])) - q[1];
        const float c = std::fabs(p[2] - 0.5f * (n.lmin[2] + n.lmax[2])) - q[2];
        d = len3(std::max(a, 0.f), std::max(b, 0.f), std::max(c, 0.f)) + std::min(std::max(a, std::max(b, c)), 0.0f); break; }
    case kCurve: {
        d = 1e10f;
        for (size_t i = 4; i + 3 < n.curve.size(); i += 4)
            if (n.curve[i + 3] > 0.0f) d = std::min(d, roundCone(p, &n.curve[i - 4], &n.curve[i]));
        break; }
    case kCone: {
        const float h = q[0] - q[3], r1 = std::max(q[1] - q[3], 0.0f), r2 = q[2];
        const float qx = len2(p[0], p[2]), qy = p[1];
        const float cax = qx - std::min(qx, qy < 0.0f ? r1 : r2), cay = std::fabs(qy) - h;
        const float k2x = r2 - r1, k2y = 2.0f * h;
        const float t = clampf(((r2 - qx) * k2x + (h - qy) * k2y) / (k2x * k2x + k2y * k2y), 0.0f, 1.0f);
        const float cbx = qx - r2 + k2x * t, cby = qy - h + k2y * t;
        const float s = (cbx < 0.0f && cay < 0.0f) ? -1.0f : 1.0f;
        d = s * std::sqrt(std::min(cax * cax + cay * cay, cbx * cbx + cby * cby)) - q[3]; break; }
    }
    d *= n.scale;
    return n.shell > 0.0f ? std::fabs(d) - n.shell : d;
}

float evalGroup(const Node& g, const float pw[3], float* col, int* mat);

// ms: material of the incoming surface (-1 none); for cutters and intersectors
// it is only taken where they make the surface
void combine(int op, float k, float& d, float* col, int* mat, float ds, const float* cs, int ms) {
    if (op == kAdd) {
        if (k > 0.0f) {
            float h; d = sminf(d, ds, k, &h);    // h: weight of the accumulator
            if (col) for (int i = 0; i < 3; ++i) col[i] = cs[i] + (col[i] - cs[i]) * h;
            if (mat && h < 0.5f) *mat = ms;
        } else if (ds < d) { d = ds; if (col) for (int i = 0; i < 3; ++i) col[i] = cs[i]; if (mat) *mat = ms; }
    } else if (op == kSubtract) {
        if (mat && ms >= 0 && -ds > d) *mat = ms;
        d = k > 0.0f ? smaxf(d, -ds, k) : std::max(d, -ds);
    } else {
        if (mat && ms >= 0 && ds > d) *mat = ms;
        d = k > 0.0f ? smaxf(d, ds, k) : std::max(d, ds);
    }
}

float evalChildren(const Node& g, const float p[3], float* col, int* mat) {
    float d = 1e10f;
    if (col) col[0] = col[1] = col[2] = 0.7f;
    if (mat) *mat = -1;
    for (const Node& c : g.children) {
        if (c.group) {
            float cc[3]; int cm = -1;
            const float dg = evalGroup(c, p, col ? cc : nullptr, mat ? &cm : nullptr);
            // a cutting or intersecting group makes its surface in its own material (if any)
            combine(c.op, c.k, d, col, mat, dg, cc, c.op == kAdd ? cm : c.mat);
        } else {
            if (c.op == kAdd && d < 1e9f && len3(p[0] - c.bcenter[0], p[1] - c.bcenter[1], p[2] - c.bcenter[2]) - c.bradius > d + c.k) continue;
            combine(c.op, c.k, d, col, mat, shapeDist(c, p), c.color, c.mat);
        }
    }
    return d;
}

float evalGroup(const Node& g, const float pw[3], float* col, int* mat) {
    float d;
    if (g.mirror || g.repeats()) {
        float l[3];
        for (int c = 0; c < 3; ++c) l[c] = pw[0] * g.inv[c] + pw[1] * g.inv[3 + c] + pw[2] * g.inv[6 + c] + g.inv[9 + c];
        auto cell = [&](const float lq[3], float* cc, int* cm) {
            float q[3] = {lq[0], lq[1], lq[2]}, p[3];
            if (g.mirror) q[g.mirror - 1] = std::fabs(q[g.mirror - 1]);
            for (int c = 0; c < 3; ++c) p[c] = q[0] * g.fwd[c] + q[1] * g.fwd[3 + c] + q[2] * g.fwd[6 + c] + g.fwd[9 + c];
            return evalChildren(g, p, cc, cm);
        };
        if (g.repeats()) {
            // the two cells nearest to the point, hard union (same as the GLSL)
            const int a = g.repAxis - 1;
            const float u = (l[a] - g.repCenter) / g.repStep, top = float(g.repCount - 1);
            const float i0 = clampf(std::floor(u + 0.5f), 0.0f, top);
            const float i1 = clampf(i0 + (u > i0 ? 1.0f : -1.0f), 0.0f, top);
            float q0[3] = {l[0], l[1], l[2]}, q1[3] = {l[0], l[1], l[2]};
            q0[a] -= g.repStep * i0; q1[a] -= g.repStep * i1;
            float c1[3]; int m1 = -1;
            d = cell(q0, col, mat);
            const float d1 = cell(q1, col ? c1 : nullptr, mat ? &m1 : nullptr);
            if (d1 < d) { d = d1; if (col) for (int i = 0; i < 3; ++i) col[i] = c1[i]; if (mat) *mat = m1; }
        } else {
            d = cell(l, col, mat);
        }
    } else {
        d = evalChildren(g, pw, col, mat);
    }
    return g.shell > 0.0f ? std::fabs(d) - g.shell : d;
}

} // namespace

float evalCPU(const Node& n, const float p[3], float* rgb, int* mat) { return evalGroup(n, p, rgb, mat); }

// ---------------------------------------------------------------------------
// surface nets
// ---------------------------------------------------------------------------
namespace {

constexpr int B = 8;   // cells per block edge

struct Key3 { int x, y, z; bool operator==(const Key3& o) const { return x == o.x && y == o.y && z == o.z; } };
struct Key3Hash { size_t operator()(const Key3& k) const { return (size_t(uint32_t(k.x)) * 73856093u) ^ (size_t(uint32_t(k.y)) * 19349663u) ^ (size_t(uint32_t(k.z)) * 83492791u); } };

} // namespace

void bake(const Solid& s, float voxel, BakeResult& out) {
    const float v = voxel;
    const float o[3] = {s.bmin[0] - 2 * v, s.bmin[1] - 2 * v, s.bmin[2] - 2 * v};
    int nc[3];
    for (int i = 0; i < 3; ++i) nc[i] = std::max(2, int(std::ceil((s.bmax[i] - s.bmin[i] + 4 * v) / v)));
    int nb[3];
    for (int i = 0; i < 3; ++i) nb[i] = (nc[i] + B - 1) / B;
    out.blocksTotal = long(nb[0]) * nb[1] * nb[2];

    // 1. active blocks
    const float halfDiag = 0.5f * std::sqrt(3.0f) * B * v;
    std::vector<Key3> active;
    for (int bz = 0; bz < nb[2]; ++bz) for (int by = 0; by < nb[1]; ++by) for (int bx = 0; bx < nb[0]; ++bx) {
        const float c[3] = {o[0] + (bx + 0.5f) * B * v, o[1] + (by + 0.5f) * B * v, o[2] + (bz + 0.5f) * B * v};
        // the ellipsoid and blends are not exact distances: generous margin
        if (std::fabs(evalCPU(s.root, c)) <= halfDiag * 1.3f + 2 * v) active.push_back({bx, by, bz});
    }
    out.blocksActive = long(active.size());

    // 2. per block: corner samples and one vertex per crossed cell
    struct BlockOut { std::vector<std::pair<Key3, int>> cells; std::vector<float> pos, col; std::vector<int> mat; };
    std::vector<BlockOut> outs(active.size());
    std::atomic<size_t> next{0};
    auto worker = [&]() {
        std::vector<float> val((B + 1) * (B + 1) * (B + 1));
        for (;;) {
            const size_t bi = next.fetch_add(1);
            if (bi >= active.size()) break;
            const Key3 b = active[bi];
            auto idx = [](int i, int j, int k) { return (k * (B + 1) + j) * (B + 1) + i; };
            for (int k = 0; k <= B; ++k) for (int j = 0; j <= B; ++j) for (int i = 0; i <= B; ++i) {
                const float p[3] = {o[0] + (b.x * B + i) * v, o[1] + (b.y * B + j) * v, o[2] + (b.z * B + k) * v};
                val[idx(i, j, k)] = evalCPU(s.root, p);
            }
            BlockOut& bo = outs[bi];
            for (int k = 0; k < B; ++k) for (int j = 0; j < B; ++j) for (int i = 0; i < B; ++i) {
                const int gx = b.x * B + i, gy = b.y * B + j, gz = b.z * B + k;
                if (gx >= nc[0] || gy >= nc[1] || gz >= nc[2]) continue;
                float c[8]; int inside = 0;
                for (int n = 0; n < 8; ++n) { c[n] = val[idx(i + (n & 1), j + ((n >> 1) & 1), k + ((n >> 2) & 1))]; inside += c[n] < 0.0f; }
                if (inside == 0 || inside == 8) continue;
                // average of the edge crossings
                static const int E[12][2] = {{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
                float acc[3] = {0, 0, 0}; int cnt = 0;
                for (auto& e : E) {
                    const float a = c[e[0]], bb = c[e[1]];
                    if ((a < 0.0f) == (bb < 0.0f)) continue;
                    const float t = a / (a - bb);
                    for (int ax = 0; ax < 3; ++ax) {
                        const float pa = float((e[0] >> ax) & 1), pb = float((e[1] >> ax) & 1);
                        acc[ax] += pa + (pb - pa) * t;
                    }
                    ++cnt;
                }
                float p[3] = {o[0] + (gx + acc[0] / cnt) * v, o[1] + (gy + acc[1] / cnt) * v, o[2] + (gz + acc[2] / cnt) * v};
                // two Newton steps onto the surface, kept inside the cell's neighbourhood
                const float cmin[3] = {o[0] + gx * v, o[1] + gy * v, o[2] + gz * v};
                for (int it = 0; it < 2; ++it) {
                    const float h = 0.25f * v;
                    const float d0 = evalCPU(s.root, p);
                    float g[3];
                    for (int ax = 0; ax < 3; ++ax) {
                        float pp[3] = {p[0], p[1], p[2]}, pm[3] = {p[0], p[1], p[2]};
                        pp[ax] += h; pm[ax] -= h;
                        g[ax] = (evalCPU(s.root, pp) - evalCPU(s.root, pm)) / (2 * h);
                    }
                    const float gl = g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
                    if (gl < 1e-12f) break;
                    for (int ax = 0; ax < 3; ++ax) p[ax] = clampf(p[ax] - d0 * g[ax] / gl, cmin[ax] - 0.5f * v, cmin[ax] + 1.5f * v);
                }
                float rgb[3]; int vm = -1;
                evalCPU(s.root, p, rgb, &vm);
                bo.mat.push_back(vm);
                bo.cells.push_back({{gx, gy, gz}, int(bo.pos.size() / 3)});
                bo.pos.insert(bo.pos.end(), p, p + 3);
                bo.col.insert(bo.col.end(), rgb, rgb + 3);
            }
        }
    };
    const unsigned nt = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (unsigned t = 0; t < nt; ++t) th.emplace_back(worker);
    for (auto& t : th) t.join();

    // 3. merge vertices into one map
    std::unordered_map<Key3, int, Key3Hash> cellVert;
    for (auto& bo : outs) {
        const int base = int(out.pos.size() / 3);
        out.pos.insert(out.pos.end(), bo.pos.begin(), bo.pos.end());
        out.col.insert(out.col.end(), bo.col.begin(), bo.col.end());
        out.mat.insert(out.mat.end(), bo.mat.begin(), bo.mat.end());
        for (auto& c : bo.cells) cellVert[c.first] = base + c.second;
    }

    // 4. one quad per crossed edge (edge from corner (x,y,z) along +axis; the
    //    four cells around it all carry a vertex)
    auto sample = [&](int x, int y, int z) { const float p[3] = {o[0] + x * v, o[1] + y * v, o[2] + z * v}; return evalCPU(s.root, p); };
    std::mutex m;
    next = 0;
    std::vector<Key3> cells;
    cells.reserve(cellVert.size());
    for (auto& kv : cellVert) cells.push_back(kv.first);
    auto quadWorker = [&]() {
        std::vector<int> local;
        for (;;) {
            const size_t ci = next.fetch_add(1);
            if (ci >= cells.size()) break;
            const Key3 c = cells[ci];
            // the cell's minimum corner starts three edges; the four cells
            // sharing an edge along axis a are offset in the other two axes
            const float d0 = sample(c.x, c.y, c.z);
            for (int a = 0; a < 3; ++a) {
                const int dx = a == 0, dy = a == 1, dz = a == 2;
                const float d1 = sample(c.x + dx, c.y + dy, c.z + dz);
                if ((d0 < 0.0f) == (d1 < 0.0f)) continue;
                const int b1 = (a + 1) % 3, b2 = (a + 2) % 3;
                Key3 q[4];
                for (int n = 0; n < 4; ++n) {
                    int off[3] = {0, 0, 0};
                    off[b1] = -((n == 1 || n == 2) ? 1 : 0);
                    off[b2] = -((n >= 2) ? 1 : 0);
                    q[n] = {c.x + off[0], c.y + off[1], c.z + off[2]};
                }
                int ids[4]; bool ok = true;
                for (int n = 0; n < 4; ++n) { auto it = cellVert.find(q[n]); if (it == cellVert.end()) { ok = false; break; } ids[n] = it->second; }
                if (!ok) continue;
                if (d0 < 0.0f) { local.push_back(ids[0]); local.push_back(ids[1]); local.push_back(ids[2]); local.push_back(ids[3]); }
                else           { local.push_back(ids[3]); local.push_back(ids[2]); local.push_back(ids[1]); local.push_back(ids[0]); }
            }
        }
        std::lock_guard<std::mutex> lk(m);
        out.quads.insert(out.quads.end(), local.begin(), local.end());
    };
    th.clear();
    for (unsigned t = 0; t < nt; ++t) th.emplace_back(quadWorker);
    for (auto& t : th) t.join();
}

// ---------------------------------------------------------------------------
// qksdf.bake -- polygonize the selected solid into a new mesh item
// ---------------------------------------------------------------------------
size_t writeBake(CLxUser_Mesh& mesh, const Solid& s, const BakeResult& r, bool flip, std::vector<size_t>& matUse) {
    CLxUser_Point   pt;  pt.fromMesh(mesh);
    CLxUser_Polygon pol; pol.fromMesh(mesh);
    CLxUser_MeshMap map; map.fromMesh(mesh);
    CLxUser_StringTag ptag; ptag.set(pol);
    LXtMeshMapID colMap = nullptr;
    if (LXx_FAIL(map.SelectByName(LXi_VMAP_RGB, "SDF Color"))) map.New(LXi_VMAP_RGB, "SDF Color", &colMap);
    else colMap = map.ID();

    const size_t nv = r.pos.size() / 3;
    std::vector<LXtPointID> ids(nv);
    for (size_t i = 0; i < nv; ++i) {
        LXtVector p = {r.pos[3 * i], r.pos[3 * i + 1], r.pos[3 * i + 2]};
        pt.New(p, &ids[i]);
        if (colMap) { pt.Select(ids[i]); pt.SetMapValue(colMap, &r.col[3 * i]); }
    }
    const size_t nq = r.quads.size() / 4;
    matUse.assign(s.matNames.size(), 0);
    size_t tagged = 0;
    for (size_t q = 0; q < nq; ++q) {
        LXtPointID v4[4];
        for (int k = 0; k < 4; ++k) v4[k] = ids[r.quads[4 * q + (flip ? 3 - k : k)]];
        LXtPolygonID pid;
        if (LXx_FAIL(pol.New(LXiPTYP_FACE, v4, 4, 0, &pid))) continue;
        // material: the one most of its corners carry
        int best = -1, bestN = 0;
        for (int a = 0; a < 4; ++a) {
            const int m = r.mat[r.quads[4 * q + a]];
            int n = 0;
            for (int b = 0; b < 4; ++b) n += r.mat[r.quads[4 * q + b]] == m;
            if (n > bestN) { bestN = n; best = m; }
        }
        if (best >= 0 && best < int(s.matNames.size())) {
            pol.Select(pid);
            ptag.Set(LXi_PTAG_MATR, s.matNames[best].c_str());
            ++matUse[best];
            ++tagged;
        }
    }
    return tagged;
}

std::string materialSpec(const Solid& s, const std::vector<size_t>& matUse) {
    std::string spec;
    for (size_t m = 0; m < matUse.size() && m < s.matNames.size(); ++m) {
        if (!matUse[m]) continue;
        char c[64];
        std::snprintf(c, sizeof(c), "|%.4f %.4f %.4f", s.matColors[3 * m], s.matColors[3 * m + 1], s.matColors[3 * m + 2]);
        if (!spec.empty()) spec += ";";
        spec += s.matNames[m] + c;
    }
    return spec;
}

namespace {

class CCmdBake : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("voxel", LXsTYPE_DISTANCE);
        desc.default_val(0.0);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        desc.add("flip", LXsTYPE_BOOLEAN);
        desc.default_val(false);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
    }
    void execute() override {
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (!ss.Get(scene)) return;
        CLxItemSelection sel;
        CLxItemSelection::ItemList list;
        sel.GetList(list);
        std::string want;
        for (auto& it : list) { CLxUser_Item top; if (topObjectOf(it, top)) { want = itemIdent(top); break; } }
        CLxUser_SelectionService svc;
        CLxUser_ChannelRead chan;
        if (!chan.from(scene, svc.GetTime())) return;
        std::vector<Solid> solids;
        gatherSolids(scene, chan, solids);
        Solid* s = nullptr;
        for (auto& x : solids) if (want.empty() || x.ident == want) { s = &x; break; }
        if (!s) { logError("qksdf.bake: select an SDF object or one of its shapes"); return; }
        // mesh shapes: bake from the current mesh, building its grid now if needed
        std::function<void(Node&)> fill = [&](Node& n) {
            if (n.group) { for (auto& c : n.children) fill(c); return; }
            if (n.shape == kMesh && !n.meshIdent.empty())
                if (auto g = meshFieldBlocking(n.meshIdent)) n.field = g;
        };
        fill(s->root);

        double voxel = 0.0; cmd_read_arg("voxel", voxel);
        int flip = 0;  cmd_read_arg("flip", flip);
        if (voxel <= 0.0) voxel = s->voxel;
        // keep it sane: at most ~1500 cells along the longest side
        const float ext = std::max({s->bmax[0] - s->bmin[0], s->bmax[1] - s->bmin[1], s->bmax[2] - s->bmin[2]});
        voxel = std::max(voxel, double(ext) / 1500.0);

        const auto t0 = std::chrono::steady_clock::now();
        BakeResult r;
        bake(*s, float(voxel), r);
        const double msPoly = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (r.quads.empty()) { logError("qksdf.bake: no surface found"); return; }

        // new mesh item, made the primary layer, then filled
        CLxUser_CommandService cmd;
        cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, "item.create mesh name:{SDF Bake}");
        CLxUser_LayerService ls;
        CLxUser_LayerScan scan;
        if (!ls.BeginScan(LXf_LAYERSCAN_PRIMARY | LXf_LAYERSCAN_WRITEMESH, scan)) { logError("qksdf.bake: no layer to write"); return; }
        CLxUser_Mesh mesh;
        if (!scan.EditMeshByIndex(0, mesh)) { logError("qksdf.bake: cannot edit the new mesh"); return; }
        std::vector<size_t> matUse;
        const size_t tagged = writeBake(mesh, *s, r, flip != 0, matUse);
        const size_t nv = r.pos.size() / 3, nq = r.quads.size() / 4;
        scan.SetMeshChange(0, LXf_MESHEDIT_GEOMETRY | LXf_MESHEDIT_MAP_OTHER | LXf_MESHEDIT_POL_TAGS);
        scan.Apply();
        scan.clear();

        // shader tree: a mask + material for every used tag that has none yet
        // (Python command, kit lxserv/qksdf_cmds.py), coloured like its shape
        const std::string spec = materialSpec(*s, matUse);
        if (!spec.empty()) {
            const std::string c = "qksdf.ensureMaterials {" + spec + "}";
            if (LXx_FAIL(cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, c.c_str()))) logError("qksdf.bake: %s failed", c.c_str());
        }
        const double msAll = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        logInfo("qkSDF bake %s: voxel %.4f, %zu points, %zu quads (%zu with %zu materials), blocks %ld of %ld sampled, polygonize %.0f ms, total %.0f ms",
                s->ident.c_str(), voxel, nv, nq, tagged, s->matNames.size(), r.blocksActive, r.blocksTotal, msPoly, msAll);
        fileLog("bake %s: voxel %.4f, %zu points, %zu quads (%zu tagged: %s), blocks %ld/%ld, polygonize %.0f ms, total %.0f ms",
                s->ident.c_str(), voxel, nv, nq, tagged, spec.c_str(), r.blocksActive, r.blocksTotal, msPoly, msAll);
    }
};

CLxMeta_Command<CCmdBake> g_cmdBake("qksdf.bake");

} // namespace

void setupBakeCommand(CLxMeta& root) {
    g_cmdBake.set_type_model();
    root.add(&g_cmdBake);
}

} // namespace qksdf
