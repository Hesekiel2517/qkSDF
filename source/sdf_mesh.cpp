// sdf_mesh.cpp -- qkSDF: mesh items as SDF shapes
//
// A shape of type "mesh" takes the first mesh item among its children. The
// mesh is read (evaluated, deformers included) on the main thread, its
// triangles are handed to a background thread that builds the distance grid
// (mesh_sdf.cpp), and a timer on the main thread swaps the finished grid in
// and asks the viewport to redraw. Until the first grid exists the shape is
// drawn as its bounding box.
//
// Change detection: Modo has no mesh revision counter in the SDK, so every
// pass takes a fingerprint -- point and polygon counts plus up to 2048 points
// spread over the mesh. A rebuild starts only when it differs.
#include "qksdf.hpp"
#include "mesh_sdf.hpp"

#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lx_surface.hpp>
#include <lxsdk/lx_scripts.hpp>
#include <lxsdk/lx_vp.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lxmesh.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>

namespace qksdf {

namespace {

struct Job {
    std::atomic<bool> done{false};
    std::shared_ptr<MeshSdfGrid> result;
};

struct Entry {
    uint64_t fingerprint = 0;
    int      resolution = 0;
    float    bmin[3] = {0, 0, 0}, bmax[3] = {0, 0, 0};   // of the current triangles
    bool     haveBounds = false;
    std::shared_ptr<const MeshSdfGrid> grid;               // last finished grid
    uint64_t gridFingerprint = 0;                           // the state that grid was built from
    int      gridResolution = 0;
    uint32_t version = 0;
    std::shared_ptr<Job> job;                               // running build
    uint64_t jobFingerprint = 0;
    int      jobResolution = 0;
    std::vector<float> tris;                                // triangles of the last read (for a blocking build)
};

std::mutex& mtx() { static std::mutex m; return m; }
std::map<std::string, Entry>& entries() { static std::map<std::string, Entry> m; return m; }

LXtItemType meshType() { static LXtItemType t = [] { CLxUser_SceneService s; return s.ItemType(LXsITYPE_MESH); }(); return t; }

uint64_t fingerprint(CLxUser_Mesh& mesh) {
    unsigned np = 0, npol = 0;
    mesh.PointCount(&np);
    mesh.PolygonCount(&npol);
    uint64_t h = 1469598103934665603ull;
    auto mix = [&h](const void* p, size_t n) { const uint8_t* b = (const uint8_t*) p; for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull; };
    mix(&np, sizeof(np));
    mix(&npol, sizeof(npol));
    CLxUser_Point pt;
    pt.fromMesh(mesh);
    const unsigned step = np > 2048 ? np / 2048 : 1;
    for (unsigned i = 0; i < np; i += step) {
        LXtFVector p;
        if (LXx_OK(pt.SelectByIndex(i)) && LXx_OK(pt.Pos(p))) mix(p, sizeof(p));
    }
    return h;
}

void readTriangles(CLxUser_Mesh& mesh, std::vector<float>& tris, float bmin[3], float bmax[3]) {
    tris.clear();
    for (int a = 0; a < 3; ++a) { bmin[a] = 1e30f; bmax[a] = -1e30f; }
    unsigned npol = 0;
    mesh.PolygonCount(&npol);
    CLxUser_Polygon pol;
    CLxUser_Point   pt;
    pol.fromMesh(mesh);
    pt.fromMesh(mesh);
    tris.reserve(size_t(npol) * 18);
    for (unsigned i = 0; i < npol; ++i) {
        if (LXx_FAIL(pol.SelectByIndex(i))) continue;
        LXtID4 type = 0;
        pol.Type(&type);
        if (type != LXiPTYP_FACE && type != LXiPTYP_SUBD && type != LXiPTYP_PSUB) continue;   // curves, text ...
        unsigned nt = 0;
        if (LXx_FAIL(pol.GenerateTriangles(&nt))) continue;
        for (unsigned t = 0; t < nt; ++t) {
            LXtPointID v[3];
            if (LXx_FAIL(pol.TriangleByIndex(t, &v[0], &v[1], &v[2]))) continue;
            for (int k = 0; k < 3; ++k) {
                LXtFVector p = {0, 0, 0};
                if (LXx_OK(pt.Select(v[k]))) pt.Pos(p);
                for (int a = 0; a < 3; ++a) { tris.push_back(p[a]); bmin[a] = std::min(bmin[a], p[a]); bmax[a] = std::max(bmax[a], p[a]); }
            }
        }
    }
}

// --- main-thread poll: swaps finished grids in, redraws --------------------
bool g_pollArmed = false;
void armPoll();

class CPoll : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CPoll() { AddInterface(new CLxIfc_Visitor<CPoll>); }
    LxResult vis_Evaluate() override {
        g_pollArmed = false;
        bool changed = false, pending = false;
        {
            std::lock_guard<std::mutex> lk(mtx());
            for (auto& kv : entries()) {
                Entry& e = kv.second;
                if (!e.job) continue;
                if (!e.job->done.load()) { pending = true; continue; }
                if (e.job->result) {
                    e.grid = e.job->result;
                    e.gridFingerprint = e.jobFingerprint;
                    e.gridResolution = e.jobResolution;
                    ++e.version;
                    fileLog("mesh field %s: %dx%dx%d, %ld triangles, %.0f ms", kv.first.c_str(),
                            e.grid->n[0], e.grid->n[1], e.grid->n[2], e.grid->triangles, e.grid->ms);
                }
                e.job.reset();
                changed = true;
            }
        }
        if (changed) {
            CLxSceneSelection ss;
            CLxUser_Scene scene;
            if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
        }
        if (pending) armPoll();
        return LXe_OK;
    }
};

void armPoll() {
    if (g_pollArmed) return;
    static CPoll* v = new CPoll;
    CLxUser_PlatformService pf;
    g_pollArmed = LXx_OK(pf.TimerStart((ILxUnknownID) *v, 60, 0));
}

void startJob(const std::string& key, Entry& e) {
    auto job = std::make_shared<Job>();
    e.job = job;
    e.jobFingerprint = e.fingerprint;
    e.jobResolution = e.resolution;
    std::vector<float> tris = e.tris;
    const int res = e.resolution;
    std::thread([job, tris = std::move(tris), res]() {
        auto g = std::make_shared<MeshSdfGrid>();
        if (buildMeshSdf(tris, res, *g)) job->result = g;
        job->done.store(true);
    }).detach();
    armPoll();
}

} // namespace

bool isMeshItem(CLxUser_Item& item) { return item.test() && item.IsA(meshType()); }

bool findMeshChild(CLxUser_Item& shape, CLxUser_Item& mesh) {
    unsigned n = 0;
    if (LXx_FAIL(shape.SubCount(&n))) return false;
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item c;
        if (shape.GetSubItem(i, c) && isMeshItem(c)) { mesh.set(c); return true; }
    }
    return false;
}

void meshField(ChanSource& src, CLxUser_Item& meshItem, int resolution, Node& n) {
    const std::string key = itemIdent(meshItem);
    n.meshIdent = key;
    CLxUser_Mesh mesh;
    const bool haveMesh = src.mesh(meshItem, mesh);
    std::unique_lock<std::mutex> lk(mtx());
    Entry& e = entries()[key];
    if (haveMesh) {
        const uint64_t fp = fingerprint(mesh);
        if (fp != e.fingerprint || resolution != e.resolution || !e.haveBounds) {
            readTriangles(mesh, e.tris, e.bmin, e.bmax);
            e.fingerprint = fp;
            e.resolution = resolution;
            e.haveBounds = !e.tris.empty();
        }
        // one build at a time per mesh: a newer state starts once the running
        // build has been swapped in (the poll keeps running meanwhile)
        const bool stale = !e.grid || e.gridFingerprint != e.fingerprint || e.gridResolution != e.resolution;
        if (e.haveBounds && stale && !e.job) startJob(key, e);
    }
    n.field = e.grid;
    n.fieldVersion = e.version;
    n.fieldPending = bool(e.job);
    if (e.haveBounds) {
        for (int a = 0; a < 3; ++a) { n.lmin[a] = e.bmin[a]; n.lmax[a] = e.bmax[a]; }
        n.hasBounds = true;
    }
    // evaluation (live mesh): the current grid now, not when the background job is done
    const bool current = e.grid && e.gridFingerprint == e.fingerprint && e.gridResolution == e.resolution;
    if (src.blocking() && e.haveBounds && !current) {
        lk.unlock();
        if (auto g = meshFieldBlocking(key)) { n.field = g; n.fieldPending = false; }
    }
}

std::shared_ptr<const MeshSdfGrid> meshFieldBlocking(const std::string& key) {
    std::vector<float> tris;
    int res = 0;
    uint64_t fp = 0;
    {
        std::lock_guard<std::mutex> lk(mtx());
        auto it = entries().find(key);
        if (it == entries().end()) return nullptr;
        Entry& e = it->second;
        if (e.grid && e.gridFingerprint == e.fingerprint && e.gridResolution == e.resolution) return e.grid;
        tris = e.tris;
        res = e.resolution;
        fp = e.fingerprint;
    }
    auto g = std::make_shared<MeshSdfGrid>();
    if (!buildMeshSdf(tris, res, *g)) return nullptr;
    {
        // keep it: the drawing and later evaluations use it too
        std::lock_guard<std::mutex> lk(mtx());
        auto it = entries().find(key);
        if (it != entries().end() && it->second.fingerprint == fp && it->second.resolution == res) {
            Entry& e = it->second;
            e.grid = g;
            e.gridFingerprint = fp;
            e.gridResolution = res;
            ++e.version;
        }
    }
    return g;
}

namespace {
// affine map from a child item's local space into the shape's own space
// (rows 0..2: linear part, row 3: offset)
bool childToShape(CLxUser_Item& shape, CLxUser_Item& child, CLxUser_ChannelRead& chan, double T[4][3]) {
    CLxUser_Locator lm(child), ls(shape);
    LXtMatrix4 M, S;
    if (!lm.test() || !ls.test() || LXx_FAIL(lm.WorldTransform4(chan, M)) || LXx_FAIL(ls.WorldTransform4(chan, S))) return false;
    double A[3][3], I[3][3];
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) A[r][c] = S[r][c];
    const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (std::fabs(det) < 1e-12) return false;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
        const int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
        I[r][c] = (A[r1][c1] * A[r2][c2] - A[r1][c2] * A[r2][c1]) / det;   // adjugate (transposed cofactors)
    }
    // p_shape = (p M - S[3]) S^-1  (row vectors)
    for (int r = 0; r < 4; ++r) {
        double w[3];
        for (int c = 0; c < 3; ++c) w[c] = r < 3 ? M[r][c] : M[3][c] - S[3][c];
        for (int c = 0; c < 3; ++c) T[r][c] = w[0] * I[0][c] + w[1] * I[1][c] + w[2] * I[2][c];
    }
    return true;
}
void apply(const double T[4][3], const double p[3], double o[3]) {
    for (int c = 0; c < 3; ++c) o[c] = p[0] * T[0][c] + p[1] * T[1][c] + p[2] * T[2][c] + T[3][c];
}
} // namespace

// Tight bounds of a mesh shape's source, as 8 corners in the shape's own
// space (for its wireframe). False while the mesh has not been read yet.
bool meshBoxInShapeSpace(CLxUser_Item& shape, CLxUser_ChannelRead& chan, double corners[8][3]) {
    CLxUser_Item mesh;
    if (!findMeshChild(shape, mesh)) return false;
    float lo[3], hi[3];
    {
        std::lock_guard<std::mutex> lk(mtx());
        auto it = entries().find(itemIdent(mesh));
        if (it == entries().end() || !it->second.haveBounds) return false;
        std::memcpy(lo, it->second.bmin, sizeof(lo));
        std::memcpy(hi, it->second.bmax, sizeof(hi));
    }
    double T[4][3];
    if (!childToShape(shape, mesh, chan, T)) return false;
    for (int i = 0; i < 8; ++i) {
        const double p[3] = {(i & 1) ? hi[0] : lo[0], (i & 2) ? hi[1] : lo[1], (i & 4) ? hi[2] : lo[2]};
        apply(T, p, corners[i]);
    }
    return true;
}

// --- curve shapes -------------------------------------------------------------
namespace {
struct CurveEntry {
    uint64_t fingerprint = 0;
    bool     valid = false;
    std::vector<float> samples;        // 4 per sample: xyz (item space), t along its curve (-1 - t: first sample)
};
std::map<std::string, CurveEntry>& curves() { static std::map<std::string, CurveEntry> m; return m; }

void sampleCurves(CLxUser_Mesh& mesh, std::vector<float>& out) {
    out.clear();
    CLxUser_MeshService ms;
    LXtMatrix4 I;
    for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) I[r][c] = r == c ? 1.0 : 0.0;
    CLxUser_CurveGroup group;
    if (!ms.CurveGroupFromMesh(mesh, I, group).ok() || !group.test()) return;
    unsigned nc = 0;
    group.Count(&nc);
    std::vector<CLxUser_Curve> list;
    std::vector<double> len;
    double total = 0.0;
    for (unsigned i = 0; i < nc && list.size() < QKSDF_MAX_CURVE_PTS / 2; ++i) {
        CLxUser_Curve c;
        if (!group.ByIndex(i, c).ok() || !c.test()) continue;
        const double l = c.Length();
        if (!(l > 1e-9)) continue;
        list.push_back(c);
        len.push_back(l);
        total += l;
    }
    // the sample budget is shared by length, at least two per curve
    int budget = QKSDF_MAX_CURVE_PTS - 2 * int(list.size());
    for (size_t i = 0; i < list.size(); ++i) {
        CLxUser_Curve& c = list[i];
        const bool closed = c.IsClosed() == LXe_TRUE;
        int n = 2 + int(std::floor(budget * len[i] / total));
        n = std::min(n, QKSDF_MAX_CURVE_PTS - int(out.size() / 4));
        if (n < 2) break;
        for (int k = 0; k < n; ++k) {
            const double t = double(k) / double(n - 1);
            LXtVector p = {0, 0, 0};
            c.SetLenFraction(closed && k == n - 1 ? 0.0 : t);
            c.Position(p);
            out.push_back(float(p[0])); out.push_back(float(p[1])); out.push_back(float(p[2]));
            out.push_back(k == 0 ? float(-1.0 - t) : float(t));
        }
    }
}
} // namespace

void readCurve(ChanSource& src, CLxUser_Item& curveItem, float rStart, float rEnd, Node& n) {
    const std::string key = itemIdent(curveItem);
    n.meshIdent = key;
    CLxUser_Mesh mesh;
    std::vector<float> smp;
    {
        const bool haveMesh = src.mesh(curveItem, mesh);
        std::lock_guard<std::mutex> lk(mtx());
        CurveEntry& e = curves()[key];
        if (haveMesh) {
            const uint64_t fp = fingerprint(mesh);
            if (!e.valid || fp != e.fingerprint) {
                sampleCurves(mesh, e.samples);
                e.fingerprint = fp;
                e.valid = true;
            }
        }
        smp = e.samples;
    }
    n.curve.clear();
    n.hasBounds = false;
    if (smp.size() < 8) return;
    const float sc = n.scale > 1e-9f ? n.scale : 1.0f;
    float rmax = 0.0f;
    for (int a = 0; a < 3; ++a) { n.lmin[a] = 1e30f; n.lmax[a] = -1e30f; }
    for (size_t i = 0; i + 3 < smp.size(); i += 4) {
        const bool first = smp[i + 3] < 0.0f;
        const float t = first ? -1.0f - smp[i + 3] : smp[i + 3];
        const float r = std::max(1e-4f, (rStart + (rEnd - rStart) * t) / sc);
        rmax = std::max(rmax, r);
        for (int a = 0; a < 3; ++a) { n.lmin[a] = std::min(n.lmin[a], smp[i + a]); n.lmax[a] = std::max(n.lmax[a], smp[i + a]); }
        n.curve.insert(n.curve.end(), {smp[i], smp[i + 1], smp[i + 2], first ? -r : r});
    }
    for (int a = 0; a < 3; ++a) { n.lmin[a] -= rmax; n.lmax[a] += rmax; }
    n.hasBounds = true;
}

bool curveInShapeSpace(CLxUser_Item& shape, CLxUser_ChannelRead& chan, std::vector<double>& xyz, std::vector<int>& starts) {
    xyz.clear(); starts.clear();
    CLxUser_Item item;
    if (!findMeshChild(shape, item)) return false;
    std::vector<float> smp;
    {
        std::lock_guard<std::mutex> lk(mtx());
        auto it = curves().find(itemIdent(item));
        if (it == curves().end() || !it->second.valid) return false;
        smp = it->second.samples;
    }
    double T[4][3];
    if (smp.empty() || !childToShape(shape, item, chan, T)) return false;
    for (size_t i = 0; i + 3 < smp.size(); i += 4) {
        if (smp[i + 3] < 0.0f) starts.push_back(int(xyz.size() / 3));
        const double p[3] = {smp[i], smp[i + 1], smp[i + 2]};
        double o[3]; apply(T, p, o);
        xyz.insert(xyz.end(), o, o + 3);
    }
    return true;
}

// qksdf.refreshMeshes -- forget all mesh fields (rebuilt on the next draw)
namespace {
class CCmdRefresh : public CLxCommand {
public:
    void execute() override {
        {
            std::lock_guard<std::mutex> lk(mtx());
            for (auto& kv : entries()) { kv.second.fingerprint = 0; kv.second.haveBounds = false; }
            curves().clear();
        }
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
    }
};
CLxMeta_Command<CCmdRefresh> g_cmdRefresh("qksdf.refreshMeshes");
} // namespace

void setupMeshCommands(CLxMeta& root) {
    g_cmdRefresh.set_type_UI();
    root.add(&g_cmdRefresh);
}

} // namespace qksdf
