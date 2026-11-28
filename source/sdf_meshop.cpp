// sdf_meshop.cpp -- qkSDF live mesh: a mesh operation that polygonizes an SDF
// object whenever it changes, so the surface exists as real geometry (Advanced
// viewport, renders, other mesh operations) without a manual bake.
//
//   SDF object --(graph qkSDF.liveSource)--> qkSDF.liveMesh (mesh operation of a mesh item)
//
// The eval modifier binds every channel of the SDF object's tree (and of the
// source meshes of mesh/curve shapes), reads them through a ChanSource into the
// same Solid the viewport draws, and hands it to the mesh operation, which runs
// the surface-nets bake (sdf_cpu.cpp) into the mesh. Results are cached per
// mesh operation item by value hash, so re-evaluations with unchanged inputs
// (time changes, other items) cost nothing.
#include "qksdf.hpp"

#include <lxsdk/lxu_meta.hpp>
#include <lxsdk/lxu_package.hpp>
#include <lxsdk/lxu_modifier.hpp>
#include <lxsdk/lxu_schematic.hpp>
#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lx_value.hpp>
#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_scripts.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lx_vp.hpp>
#include <lxsdk/lxpmodel.h>
#include <lxsdk/lxidef.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <unordered_map>

#define QKSDF_LIVE        "qkSDF.liveMesh"
#define QKSDF_LIVE_OP     "qkSDF.liveMesh.op"
#define QKSDF_LIVE_MOD    "qkSDF.liveMesh.mod"
#define QKSDF_LIVE_GRAPH  "qkSDF.liveSource"
#define QKSDF_CH_LIVEVOX  "sdfLiveVoxel"
#define QKSDF_CH_LIVEON   "sdfLiveEnable"
#define QKSDF_CH_LIVEPROG "sdfLiveProgressive"

namespace qksdf {

namespace {

// ---------------------------------------------------------------------------
// result cache: one entry per live mesh item
// ---------------------------------------------------------------------------
struct LiveResult {
    uint64_t hash = 0;
    std::shared_ptr<const BakeResult> bake;
    std::vector<std::string> matNames;
    std::vector<float> matColors;
    double ms = 0.0;
};
using Clock = std::chrono::steady_clock;

// Progressive updates: while inputs change in quick succession (dragging a
// shape, scrubbing), a coarse surface is made at a voxel size that keeps it
// around kCoarseMs; once nothing changed for kSettle the full surface is made.
const double kRapid = 0.5, kSettle = 0.3;      // seconds
const double kCoarseMs = 35.0, kCoarseFrom = 60.0;

struct LiveState {
    LiveResult full, coarse;
    uint64_t lastHash = 0;
    Clock::time_point lastChange;
    double fullMs = 0.0;            // bake + write of the last full surface
    bool refine = false;            // a coarse surface is showing
};
std::mutex& cacheMtx() { static std::mutex m; return m; }
std::unordered_map<std::string, LiveState>& cache() { static std::unordered_map<std::string, LiveState> c; return c; }

double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

// main-thread timer: re-evaluates live meshes whose coarse surface has settled
bool g_refineArmed = false;
void armRefine();
class CRefine : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CRefine() { AddInterface(new CLxIfc_Visitor<CRefine>); }
    LxResult vis_Evaluate() override {
        g_refineArmed = false;
        bool due = false, waiting = false;
        {
            std::lock_guard<std::mutex> lk(cacheMtx());
            for (auto& kv : cache()) {
                LiveState& st = kv.second;
                if (!st.refine) continue;
                if (since(st.lastChange) >= kSettle) { due = true; st.refine = false; }
                else waiting = true;
            }
        }
        if (due) {
            CLxSceneSelection ss;
            CLxUser_Scene scene;
            if (ss.Get(scene)) {
                scene.EvalModReset(QKSDF_LIVE_MOD);         // Invalidate alone keeps the cached output
                CLxUser_View3DportService vps;          // redraw, so the mesh is evaluated again
                vps.InvalidateOverrider(scene, QKSDF_OBJECT);
            }
        }
        if (waiting) armRefine();
        return LXe_OK;
    }
};
void armRefine() {
    if (g_refineArmed) return;
    static CRefine* v = new CRefine;
    CLxUser_PlatformService pf;
    g_refineArmed = LXx_OK(pf.TimerStart((ILxUnknownID) *v, 120, 0));
}

void hashNode(const Node& n, uint64_t& h) {
    auto mix = [&](uint64_t x) { h = (h ^ x) * 1099511628211ull; };
    if (n.group) { for (auto& c : n.children) hashNode(c, h); return; }
    if (n.shape == kMesh) {
        mix(uint64_t(n.fieldVersion));
        mix(uint64_t(reinterpret_cast<uintptr_t>(n.field.get())));
    }
}

// ---------------------------------------------------------------------------
// the mesh operation: writes a finished bake into the mesh
// ---------------------------------------------------------------------------
class CLiveOp : public CLxImpl_MeshOperation {
public:
    std::shared_ptr<const BakeResult> bake;
    Solid matSolid;                 // only matNames / matColors are used
    bool haveXfrm = false;
    double inv[4][3] = {};          // world -> mesh local (rows 0..2 linear, row 3 offset)

    static void initialize() {
        CLxGenericPolymorph* srv = new CLxPolymorph<CLiveOp>;
        srv->AddInterface(new CLxIfc_MeshOperation<CLiveOp>);
        lx::AddSpawner(QKSDF_LIVE_OP, srv);
    }
    static CLiveOp* spawn(void** ppvObj) {
        static CLxSpawner<CLiveOp> sp(QKSDF_LIVE_OP);
        return sp.Alloc(ppvObj);
    }

    LxResult mop_SetTransform(const LXtMatrix4 m) override {
        // the mesh item's world transform: results are made in world space
        double A[3][3];
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) A[r][c] = m[r][c];
        const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
        if (std::fabs(det) < 1e-12) { haveXfrm = false; return LXe_OK; }
        double I[3][3];
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
            const int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
            I[r][c] = (A[r1][c1] * A[r2][c2] - A[r1][c2] * A[r2][c1]) / det;
        }
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) inv[r][c] = I[r][c];
        for (int c = 0; c < 3; ++c) inv[3][c] = -(m[3][0] * I[0][c] + m[3][1] * I[1][c] + m[3][2] * I[2][c]);
        bool ident = true;
        for (int r = 0; r < 4; ++r) for (int c = 0; c < 3; ++c)
            if (std::fabs(inv[r][c] - (r == c ? 1.0 : 0.0)) > 1e-9) ident = false;
        haveXfrm = !ident;
        return LXe_OK;
    }

    LxResult mop_Evaluate(ILxUnknownID meshObj, LXtID4, LXtMarkMode) override {
        if (!bake || bake->quads.empty()) return LXe_OK;
        CLxUser_Mesh mesh(meshObj);
        if (!mesh.test()) return LXe_FAILED;
        const auto t0 = Clock::now();
        struct Done {
            Clock::time_point t0; size_t n;
            ~Done() {
                const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
                if (ms > 20.0) fileLog("live write: %zu quads in %.0f ms", n, ms);
            }
        } done{t0, bake->quads.size() / 4};
        std::vector<size_t> matUse;
        if (haveXfrm) {
            BakeResult local = *bake;
            for (size_t i = 0; i + 2 < local.pos.size(); i += 3) {
                const double w[3] = {local.pos[i], local.pos[i + 1], local.pos[i + 2]};
                for (int c = 0; c < 3; ++c)
                    local.pos[i + c] = float(w[0] * inv[0][c] + w[1] * inv[1][c] + w[2] * inv[2][c] + inv[3][c]);
            }
            writeBake(mesh, matSolid, local, false, matUse);
        } else {
            writeBake(mesh, matSolid, *bake, false, matUse);
        }
        return LXe_OK;
    }
};

// ---------------------------------------------------------------------------
// channels read through the modifier's attributes
// ---------------------------------------------------------------------------
class AttrSource : public ChanSource {
public:
    CLxEvalModifier* mod = nullptr;
    std::map<std::string, unsigned>* index = nullptr;    // "ident|channel" -> custom index

    bool find(CLxUser_Item& item, const char* name, unsigned& idx) {
        auto it = index->find(itemIdent(item) + "|" + name);
        if (it == index->end()) return false;
        idx = mod->mod_cust_index(it->second);
        return true;
    }
    bool has(CLxUser_Item& item, const char* name) override { unsigned i; return find(item, name, i); }
    int ival(CLxUser_Item& item, const char* name, int def) override {
        unsigned i; return find(item, name, i) ? mod->mod_attr()->Int(i, def) : def;
    }
    double fval(CLxUser_Item& item, const char* name, double def) override {
        unsigned i; return find(item, name, i) ? mod->mod_attr()->Float(i, def) : def;
    }
    std::string sval(CLxUser_Item& item, const char* name) override {
        unsigned i; std::string s;
        if (find(item, name, i)) mod->mod_attr()->String(i, s);
        return s;
    }
    bool world(CLxUser_Item& item, LXtMatrix4 m) override {
        unsigned i;
        if (!find(item, LXsICHAN_XFRMCORE_WORLDMATRIX, i)) return false;
        CLxUser_Matrix mat;
        if (!mod->mod_attr()->ObjectRO(i, mat)) return false;
        return LXx_OK(mat.Get4(m));
    }
    bool mesh(CLxUser_Item& item, CLxUser_Mesh& mesh) override {
        unsigned i;
        if (!find(item, LXsICHAN_MESH_MESH, i)) return false;
        CLxUser_MeshFilter filter;
        if (!mod->mod_attr()->ObjectRO(i, filter)) return false;
        return filter.GetMesh(mesh) && mesh.test();
    }
    bool blocking() const override { return true; }
};

bool linkedObject(CLxUser_Item& live, CLxUser_Item& obj) {
    CLxUser_ItemGraph graph;
    if (!live.test() || !graph.from(live, QKSDF_LIVE_GRAPH)) return false;
    for (unsigned i = 0, n = graph.Reverse(live); i < n; ++i)
        if (graph.Reverse(live, i, obj) && isObject(obj)) {
            CLxUser_Item top;
            if (topObjectOf(obj, top)) obj.set(top);
            return true;
        }
    return false;
}

// every item whose channels shape the surface, in a stable order
void collect(CLxUser_Item& item, std::vector<CLxUser_Item>& sdf, std::vector<CLxUser_Item>& meshes, int depth) {
    if (depth > 64) return;
    if (isShape(item) || isObject(item)) {
        sdf.push_back(item);
        CLxUser_Item m;
        if (isShape(item) && findMeshChild(item, m)) meshes.push_back(m);
    }
    unsigned count = 0;
    if (LXx_FAIL(item.SubCount(&count))) return;
    for (unsigned i = 0; i < count; ++i) {
        CLxUser_Item child;
        if (item.GetSubItem(i, child)) collect(child, sdf, meshes, depth + 1);
    }
}

std::string structureKey(CLxUser_Item& live) {
    CLxUser_Item obj;
    if (!linkedObject(live, obj)) return "-";
    std::vector<CLxUser_Item> sdf, meshes;
    collect(obj, sdf, meshes, 0);
    std::string k;
    for (auto& i : sdf) { k += itemIdent(i); k += ','; }
    k += '/';
    for (auto& i : meshes) { k += itemIdent(i); k += ','; }
    return k;
}

// ---------------------------------------------------------------------------
// item channels + eval modifier
// ---------------------------------------------------------------------------
class CLiveChannels : public CLxChannels {
public:
    void init_chan(CLxAttributeDesc& desc) override {
        desc.add(QKSDF_CH_LIVEON, LXsTYPE_BOOLEAN);
        desc.default_val(true);
        desc.add(QKSDF_CH_LIVEVOX, LXsTYPE_DISTANCE);
        desc.default_val(0.0);
        desc.add(QKSDF_CH_LIVEPROG, LXsTYPE_BOOLEAN);
        desc.default_val(true);
    }
};

class CLivePackage : public CLxPackage {
public:
    void synth_name(std::string& name) override { name = "SDF Live Mesh"; }
};

class CLiveEval : public CLxEvalModifier {
public:
    CLxUser_Item live;
    std::string structure;
    std::map<std::string, unsigned> index;
    unsigned nextCust = 0;
    unsigned outIdx = 0, onIdx = 0, voxIdx = 0, progIdx = 0;

    void add(CLxUser_Item& item, const char* name, unsigned type = LXfECHAN_READ) {
        const std::string key = itemIdent(item) + "|" + name;
        if (index.count(key) || item.ChannelIndex(name) < 0) return;
        mod_add_chan(item, name, type);
        index[key] = nextCust++;
    }

    void bind(CLxUser_Item& item, unsigned) override {
        live.set(item);
        mod_add_chan(item, LXsICHAN_MESHOP_OBJ, LXfECHAN_WRITE); outIdx = nextCust++;
        mod_add_chan(item, QKSDF_CH_LIVEON);                     onIdx  = nextCust++;
        mod_add_chan(item, QKSDF_CH_LIVEVOX);                    voxIdx = nextCust++;
        mod_add_chan(item, QKSDF_CH_LIVEPROG);                   progIdx = nextCust++;
        structure = structureKey(item);
        CLxUser_Item obj;
        if (!linkedObject(item, obj)) { fileLog("live bind %s: no SDF object linked", itemIdent(item).c_str()); return; }
        std::vector<CLxUser_Item> sdf, meshes;
        collect(obj, sdf, meshes, 0);
        for (auto& it : sdf) {
            unsigned n = 0;
            it.ChannelCount(&n);
            for (unsigned c = 0; c < n; ++c) {
                const char* name = nullptr;
                if (LXx_FAIL(it.ChannelName(c, &name)) || !name) continue;
                if (std::strncmp(name, "sdf", 3) == 0) add(it, name);
            }
            add(it, "visible");
            add(it, LXsICHAN_XFRMCORE_WORLDMATRIX);
        }
        for (auto& m : meshes) {
            add(m, LXsICHAN_MESH_MESH);
            add(m, LXsICHAN_XFRMCORE_WORLDMATRIX);
        }
        fileLog("live bind %s <- %s: %zu items, %zu source meshes, %u channels", itemIdent(item).c_str(), itemIdent(obj).c_str(),
                sdf.size(), meshes.size(), nextCust);
    }

    bool change_test() override {
        // still valid while the linked tree is made of the same items
        return structureKey(live) == structure;
    }

    void eval() override {
        CLxUser_Attributes& attr = *mod_attr();
        ILxUnknownID obj = nullptr;
        CLiveOp* op = CLiveOp::spawn(reinterpret_cast<void**>(&obj));
        if (!op) return;

        bool on = true; mod_cust_val(onIdx, &on);
        double vox = 0.0; mod_cust_val(voxIdx, &vox);
        bool progressive = true; mod_cust_val(progIdx, &progressive);
        CLxUser_Item src;
        if (!on) {
        } else if (!linkedObject(live, src)) {
            fileLog("live eval %s: no SDF object linked", itemIdent(live).c_str());
        } else {
            AttrSource as; as.mod = this; as.index = &index;
            Solid s;
            if (gatherSolid(as, src, s, false)) {
                double voxel = vox > 0.0 ? vox : s.voxel;
                const float ext = std::max({s.bmax[0] - s.bmin[0], s.bmax[1] - s.bmin[1], s.bmax[2] - s.bmin[2]});
                voxel = std::max(voxel, double(ext) / 1500.0);

                uint64_t h = s.valueHash;
                h = (h ^ uint64_t(std::llround(voxel * 1e7))) * 1099511628211ull;
                hashNode(s.root, h);

                const std::string key = itemIdent(live);
                LiveResult res;
                bool coarse = false;
                double coarseVoxel = voxel;
                {
                    std::lock_guard<std::mutex> lk(cacheMtx());
                    LiveState& st = cache()[key];
                    bool rapid;
                    if (h != st.lastHash) {
                        rapid = st.lastHash != 0 && since(st.lastChange) < kRapid;
                        st.lastHash = h;
                        st.lastChange = Clock::now();
                    } else {
                        rapid = since(st.lastChange) < kSettle;     // same state again, still settling
                    }
                    if (st.full.bake && st.full.hash == h) {
                        res = st.full;
                        st.refine = false;
                    } else if (progressive && rapid && st.fullMs > kCoarseFrom) {
                        coarse = true;
                        coarseVoxel = voxel * std::min(5.0, std::max(1.5, std::sqrt(st.fullMs / kCoarseMs)));
                        if (st.coarse.bake && st.coarse.hash == h) res = st.coarse;
                        st.refine = true;
                    }
                }
                if (coarse) armRefine();
                if (!res.bake) {
                    const auto t0 = Clock::now();
                    auto b = std::make_shared<BakeResult>();
                    bake(s, float(coarse ? coarseVoxel : voxel), *b);
                    res.hash = h;
                    res.bake = b;
                    res.matNames = s.matNames;
                    res.matColors = s.matColors;
                    res.ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
                    {
                        std::lock_guard<std::mutex> lk(cacheMtx());
                        LiveState& st = cache()[key];
                        if (coarse) st.coarse = res;
                        else {
                            st.full = res;
                            // writing into the mesh costs about 60 % of the bake (panda: 237 + 139 ms)
                            st.fullMs = res.ms * 1.6;
                        }
                    }
                    fileLog("live %s <- %s: %s voxel %.4f, %zu quads, %.0f ms", key.c_str(), s.ident.c_str(),
                            coarse ? "coarse" : "full", coarse ? coarseVoxel : voxel, b->quads.size() / 4, res.ms);
                }
                op->bake = res.bake;
                op->matSolid.matNames = res.matNames;
                op->matSolid.matColors = res.matColors;
            } else {
                fileLog("live eval %s: %s is empty or disabled", itemIdent(live).c_str(), itemIdent(src).c_str());
            }
        }
        attr.SetRef(mod_cust_index(outIdx), obj);
        lx::UnkRelease(obj);
    }
};

CLxMeta_Channels<CLiveChannels>                 g_liveChan;
CLxMeta_Package<CLivePackage>                   g_livePkg(QKSDF_LIVE);
CLxMeta_SchematicConnection<CLxSchematicConnection> g_liveConn(QKSDF_LIVE_GRAPH);
CLxMeta_EvalModifier<CLiveEval>                 g_liveMod(QKSDF_LIVE_MOD);

// ---------------------------------------------------------------------------
// qksdf.syncMaterials: masks + materials for every material of the selected
// SDF object (the live mesh cannot run commands while it evaluates)
// ---------------------------------------------------------------------------
class CCmdSyncMaterials : public CLxCommand {
public:
    void execute() override {
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (!ss.Get(scene)) return;
        CLxItemSelection sel;
        CLxItemSelection::ItemList list;
        sel.GetList(list);
        CLxUser_Item target;
        for (auto& it : list) {
            CLxUser_Item top, o;
            if (topObjectOf(it, top)) { target.set(top); break; }
            if (linkedObject(it, o)) { target.set(o); break; }
            // a mesh fed by a live mesh operation
            CLxUser_ItemGraph dg;
            if (dg.from(it, LXsGRAPH_DEFORMERS)) {
                CLxUser_Item op;
                for (unsigned k = 0, n = dg.Reverse(it); k < n && !target.test(); ++k)
                    if (dg.Reverse(it, k, op) && linkedObject(op, o)) target.set(o);
                if (target.test()) break;
            }
        }
        if (!target.test()) { logError("qksdf.syncMaterials: select an SDF object, a shape or a live mesh"); return; }
        CLxUser_SelectionService svc;
        CLxUser_ChannelRead chan;
        if (!chan.from(scene, svc.GetTime())) return;
        ChanReadSource src(chan);
        Solid s;
        if (!gatherSolid(src, target, s, false)) return;       // hidden objects too: the live mesh may stand in for them
        std::vector<size_t> use(s.matNames.size(), 1);
        const std::string spec = materialSpec(s, use);
        if (spec.empty()) return;
        CLxUser_CommandService cmd;
        const std::string c = "qksdf.ensureMaterials {" + spec + "}";
        cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, c.c_str());
    }
};
CLxMeta_Command<CCmdSyncMaterials> g_cmdSync("qksdf.syncMaterials");

} // namespace

void setupLiveMesh(CLxMeta& root) {
    CLiveOp::initialize();
    g_livePkg.set_supertype(LXsITYPE_MESHOP);
    g_livePkg.add_tag(LXsPMODEL_SELECTIONTYPES, LXsSELOP_TYPE_NONE);
    g_livePkg.add_tag(LXsPKG_GRAPHS, QKSDF_LIVE_GRAPH);
    g_livePkg.add(&g_liveChan);
    root.add(&g_livePkg);

    g_liveConn.set_itemtype(QKSDF_LIVE);
    g_liveConn.set_graph(QKSDF_LIVE_GRAPH);
    root.add(&g_liveConn);

    g_liveMod.set_itemtype(QKSDF_LIVE);
    g_liveMod.add_dependent_graph(QKSDF_LIVE_GRAPH);
    g_liveMod.add_dependent_graph(LXsGRAPH_PARENT);
    g_liveMod.add_dependent_type(QKSDF_OBJECT);
    g_liveMod.add_dependent_type(QKSDF_SHAPE);
    g_liveMod.add_dependent_type(LXsITYPE_MESH);
    root.add(&g_liveMod);

    g_cmdSync.set_type_model();
    root.add(&g_cmdSync);
}

} // namespace qksdf
