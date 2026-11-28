// sdf_scene.cpp -- qkSDF: read the CSG tree of every top-level object
#include "qksdf.hpp"

#include <lxsdk/lx_log.hpp>
#include <lxsdk/lxu_scene.hpp>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace qksdf {

// ---------------------------------------------------------------------------
// logging
// ---------------------------------------------------------------------------
namespace {
void vlog(bool error, const char* fmt, va_list ap) {
    char buf[2048];
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    CLxUser_LogService svc;
    CLxUser_Log        log;
    CLxUser_LogEntry   entry;
    if (!svc.GetSubSystem(QKSDF_LOG, log)) return;
    if (!svc.NewEntry(error ? LXe_WARNING : LXe_INFO, buf, entry)) return;
    log.AddEntry(entry);
}
} // namespace

void logInfo(const char* fmt, ...)  { va_list ap; va_start(ap, fmt); vlog(false, fmt, ap); va_end(ap); }
void logError(const char* fmt, ...) { va_list ap; va_start(ap, fmt); vlog(true,  fmt, ap); va_end(ap); }

void fileLog(const char* fmt, ...) {
    static FILE* f = nullptr;
    if (!f) {
        f = std::fopen("/tmp/qksdf.log", "a");
        if (!f) return;
        std::fprintf(f, "===== qkSDF %s loaded (built %s %s) =====\n", QKSDF_VERSION, __DATE__, __TIME__);
    }
    va_list ap; va_start(ap, fmt);
    std::vfprintf(f, fmt, ap);
    va_end(ap);
    std::fputc('\n', f);
    std::fflush(f);
}

std::string itemIdent(CLxUser_Item& item) {
    const char* id = item.IdentPtr();
    return id ? std::string(id) : std::string();
}

// ---------------------------------------------------------------------------
// item types
// ---------------------------------------------------------------------------
namespace {
LXtItemType typeOf(const char* name) { CLxUser_SceneService s; return s.ItemType(name); }
LXtItemType objType()   { static LXtItemType t = typeOf(QKSDF_OBJECT); return t; }
LXtItemType shapeType() { static LXtItemType t = typeOf(QKSDF_SHAPE);  return t; }
} // namespace

bool isObject(CLxUser_Item& item) { return item.test() && item.IsA(objType()); }
bool isShape(CLxUser_Item& item)  { return item.test() && item.IsA(shapeType()); }

bool topObjectOf(CLxUser_Item& item, CLxUser_Item& top) {
    bool found = false;
    CLxUser_Item cur(item);
    for (int guard = 0; guard < 256 && cur.test(); ++guard) {
        if (isObject(cur)) { top.set(cur); found = true; }
        CLxUser_Item parent;
        if (!cur.GetParent(parent)) break;
        cur.set(parent);
    }
    return found;
}

// ---------------------------------------------------------------------------
// reading
// ---------------------------------------------------------------------------
namespace {

int ival(ChanSource& chan, CLxUser_Item& item, const char* name, int def) { return chan.ival(item, name, def); }
double fval(ChanSource& chan, CLxUser_Item& item, const char* name, double def) { return chan.fval(item, name, def); }

bool visible(ChanSource& chan, CLxUser_Item& item) {
    const int v = ival(chan, item, "visible", 0);   // 2 = off, 3 = all off
    return v != 2 && v != 3;
}

void readTransform(ChanSource& chan, CLxUser_Item& item, Node& n) {
    LXtMatrix4 m;
    if (!chan.world(item, m)) return;
    // Modo: row vectors, p' = p * A + t  (A = m[0..2][0..2], t = m[3][0..2])
    double A[3][3], t[3];
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) A[r][c] = m[r][c];
    for (int c = 0; c < 3; ++c) t[c] = m[3][c];

    const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
                     - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
                     + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (std::fabs(det) < 1e-12) return;
    const double id = 1.0 / det;
    double I[3][3];
    I[0][0] =  (A[1][1] * A[2][2] - A[1][2] * A[2][1]) * id;
    I[0][1] = -(A[0][1] * A[2][2] - A[0][2] * A[2][1]) * id;
    I[0][2] =  (A[0][1] * A[1][2] - A[0][2] * A[1][1]) * id;
    I[1][0] = -(A[1][0] * A[2][2] - A[1][2] * A[2][0]) * id;
    I[1][1] =  (A[0][0] * A[2][2] - A[0][2] * A[2][0]) * id;
    I[1][2] = -(A[0][0] * A[1][2] - A[0][2] * A[1][0]) * id;
    I[2][0] =  (A[1][0] * A[2][1] - A[1][1] * A[2][0]) * id;
    I[2][1] = -(A[0][0] * A[2][1] - A[0][1] * A[2][0]) * id;
    I[2][2] =  (A[0][0] * A[1][1] - A[0][1] * A[1][0]) * id;
    // local = (world - t) * I = world * I + (-t * I)
    double ti[3];
    for (int c = 0; c < 3; ++c) ti[c] = -(t[0] * I[0][c] + t[1] * I[1][c] + t[2] * I[2][c]);

    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { n.inv[r * 3 + c] = float(I[r][c]); n.fwd[r * 3 + c] = float(A[r][c]); }
    for (int c = 0; c < 3; ++c) { n.inv[9 + c] = float(ti[c]); n.fwd[9 + c] = float(t[c]); }

    double smin = 1e30, smax = 0.0;
    for (int r = 0; r < 3; ++r) {
        const double l = std::sqrt(A[r][0] * A[r][0] + A[r][1] * A[r][1] + A[r][2] * A[r][2]);
        smin = std::min(smin, l); smax = std::max(smax, l);
    }
    n.scale = float(smin);
    n.bradius = float(smax);   // temporarily: max scale, finished in shape bounds
}

void xform(const float m[12], const float p[3], float o[3]) {
    for (int c = 0; c < 3; ++c) o[c] = p[0] * m[c] + p[1] * m[3 + c] + p[2] * m[6 + c] + m[9 + c];
}

struct Box {
    float lo[3] = { 1e30f,  1e30f,  1e30f};
    float hi[3] = {-1e30f, -1e30f, -1e30f};
    bool  valid() const { return lo[0] <= hi[0]; }
    void  add(const float p[3]) { for (int i = 0; i < 3; ++i) { lo[i] = std::min(lo[i], p[i]); hi[i] = std::max(hi[i], p[i]); } }
    void  add(const Box& b) { if (b.valid()) { add(b.lo); add(b.hi); } }
    void  grow(float g) { for (int i = 0; i < 3; ++i) { lo[i] -= g; hi[i] += g; } }
};

void localHalf(const Node& n, float h[3]) {
    h[0] = 0.5f * n.size[0]; h[1] = 0.5f * n.size[1]; h[2] = 0.5f * n.size[2];
    if (n.shape == kCylinder || n.shape == kCapsule || n.shape == kCone) h[2] = h[0];
    if (n.shape == kTorus) { h[2] = h[0]; }
}

// World box of a node; also fills the bounding sphere of shapes.
Box nodeBounds(Node& n) {
    Box b;
    if (!n.group) {
        float lo[3], hi[3];
        if (n.shape == kMesh || n.shape == kCurve) {
            for (int a = 0; a < 3; ++a) { lo[a] = n.lmin[a]; hi[a] = n.lmax[a]; }
        } else {
            float h[3]; localHalf(n, h);
            for (int a = 0; a < 3; ++a) { lo[a] = -h[a]; hi[a] = h[a]; }
        }
        for (int i = 0; i < 8; ++i) {
            const float lp[3] = {(i & 1) ? hi[0] : lo[0], (i & 2) ? hi[1] : lo[1], (i & 4) ? hi[2] : lo[2]};
            float wp[3]; xform(n.fwd, lp, wp); b.add(wp);
        }
        const float c[3] = {0.5f * (lo[0] + hi[0]), 0.5f * (lo[1] + hi[1]), 0.5f * (lo[2] + hi[2])};
        xform(n.fwd, c, n.bcenter);
        const float e[3] = {0.5f * (hi[0] - lo[0]), 0.5f * (hi[1] - lo[1]), 0.5f * (hi[2] - lo[2])};
        n.bradius = n.bradius * std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) + n.shell;
        if (n.op != kAdd) return Box();    // cutters do not grow the solid
        b.grow(n.shell);
        return b;
    }
    Box inner;
    for (auto& c : n.children) inner.add(nodeBounds(c));
    if (inner.valid() && n.mirror) {
        // mirror the box corners through the group's own plane
        Box m;
        for (int i = 0; i < 8; ++i) {
            const float wp[3] = {(i & 1) ? inner.hi[0] : inner.lo[0], (i & 2) ? inner.hi[1] : inner.lo[1], (i & 4) ? inner.hi[2] : inner.lo[2]};
            float lp[3]; xform(n.inv, wp, lp);
            lp[n.mirror - 1] = -lp[n.mirror - 1];
            float rp[3]; xform(n.fwd, lp, rp); m.add(rp);
        }
        inner.add(m);
    }
    if (inner.valid() && n.repeats()) {
        // the first cell's box, copied to the last cell along the array axis
        Box m;
        float alo = 1e30f, ahi = -1e30f;
        for (int i = 0; i < 8; ++i) {
            const float wp[3] = {(i & 1) ? inner.hi[0] : inner.lo[0], (i & 2) ? inner.hi[1] : inner.lo[1], (i & 4) ? inner.hi[2] : inner.lo[2]};
            float lp[3]; xform(n.inv, wp, lp);
            alo = std::min(alo, lp[n.repAxis - 1]); ahi = std::max(ahi, lp[n.repAxis - 1]);
            lp[n.repAxis - 1] += n.repStep * float(n.repCount - 1);
            float rp[3]; xform(n.fwd, lp, rp); m.add(rp);
        }
        inner.add(m);
        n.repCenter = 0.5f * (alo + ahi);
    }
    float kmax = 0.0f;
    for (auto& c : n.children) kmax = std::max(kmax, c.k);
    if (inner.valid()) inner.grow(0.25f * kmax + n.shell);
    if (n.op != kAdd) return Box();
    return inner;
}

// bake materials of one solid; children inherit the material of their object
struct Mats {
    Solid* solid = nullptr;
    std::vector<bool> placeholder;     // registered by an object, no shape colour yet
    // rgb null: an object's own material, coloured by the first shape that uses it
    int id(const std::string& name, const float* rgb) {
        if (name.empty()) return -1;
        for (size_t i = 0; i < solid->matNames.size(); ++i) {
            if (solid->matNames[i] != name) continue;
            if (rgb && placeholder[i]) {
                for (int c = 0; c < 3; ++c) solid->matColors[3 * i + c] = rgb[c];
                placeholder[i] = false;
            }
            return int(i);
        }
        static const float kGrey[3] = {0.72f, 0.72f, 0.72f};
        const float* c = rgb ? rgb : kGrey;
        solid->matNames.push_back(name);
        solid->matColors.insert(solid->matColors.end(), c, c + 3);
        placeholder.push_back(rgb == nullptr);
        return int(solid->matNames.size()) - 1;
    }
};

std::string sval(ChanSource& chan, CLxUser_Item& item, const char* name) {
    std::string r = chan.sval(item, name);
    while (!r.empty() && (r.back() == ' ' || r.back() == '\t')) r.pop_back();
    size_t b = 0; while (b < r.size() && (r[b] == ' ' || r[b] == '\t')) ++b;
    return r.substr(b);
}

void readNode(ChanSource& chan, CLxUser_Item& item, Node& n, int depth, Mats& mats, const std::string& inherited);

void readChildren(ChanSource& chan, CLxUser_Item& item, Node& n, int depth, Mats& mats, const std::string& inherited) {
    unsigned count = 0;
    if (LXx_FAIL(item.SubCount(&count))) return;
    for (unsigned i = 0; i < count; ++i) {
        CLxUser_Item child;
        if (!item.GetSubItem(i, child)) continue;
        if (isShape(child) || isObject(child)) {
            if (!ival(chan, child, QKSDF_CH_ENABLE, 1) || !visible(chan, child)) continue;
            Node c;
            readNode(chan, child, c, depth + 1, mats, inherited);
            if (c.group && c.children.empty()) continue;
            if (!c.group && (c.shape == kMesh || c.shape == kCurve) && !c.hasBounds) continue;   // no source (yet)
            n.children.push_back(std::move(c));
        } else if (depth < 64) {
            // any other item (plain locator, group locator ...) is transparent
            Node tmp;
            readChildren(chan, child, tmp, depth + 1, mats, inherited);
            for (auto& c : tmp.children) n.children.push_back(std::move(c));
        }
    }
}

void readNode(ChanSource& chan, CLxUser_Item& item, Node& n, int depth, Mats& mats, const std::string& inherited) {
    n.ident = itemIdent(item);
    const std::string own = sval(chan, item, QKSDF_CH_MATERIAL);
    // added shapes take their own or the inherited material; cutters and
    // intersectors only colour the surface they make when they have their own
    const std::string matName = !own.empty() ? own : (n.group ? std::string() : inherited);
    n.group = isObject(item);
    n.op    = std::max(0, std::min(2, ival(chan, item, QKSDF_CH_OP, 0)));
    n.k     = float(std::max(0.0, fval(chan, item, QKSDF_CH_BLEND, 0.0)));
    n.shell = float(std::max(0.0, fval(chan, item, QKSDF_CH_SHELL, 0.0)));
    if (!n.group && ival(chan, item, QKSDF_CH_SHAPE, 0) == kMesh) {
        // the source mesh is a child of the shape; its own transform places it
        n.shape = kMesh;
        CLxUser_Item mesh;
        if (!findMeshChild(item, mesh)) return;
        readTransform(chan, mesh, n);
        meshField(chan, mesh, std::max(16, std::min(384, ival(chan, item, QKSDF_CH_MESHRES, 128))), n);
        n.color[0] = float(fval(chan, item, QKSDF_CH_COLOR ".R", 0.72));
        n.color[1] = float(fval(chan, item, QKSDF_CH_COLOR ".G", 0.72));
        n.color[2] = float(fval(chan, item, QKSDF_CH_COLOR ".B", 0.72));
        n.mat = (n.op == kAdd || !own.empty()) ? mats.id(matName, n.color) : -1;
        return;
    }
    if (!n.group && ival(chan, item, QKSDF_CH_SHAPE, 0) == kCurve) {
        // the curves are a child mesh item of the shape, placed by its own transform;
        // Size X = thickness at the start of each curve, Size Y = at its end
        n.shape = kCurve;
        CLxUser_Item src;
        if (!findMeshChild(item, src)) return;
        readTransform(chan, src, n);
        readCurve(chan, src, float(std::max(1e-5, fval(chan, item, QKSDF_CH_SIZEX, 0.2))) * 0.5f,
                  float(std::max(1e-5, fval(chan, item, QKSDF_CH_SIZEY, 0.2))) * 0.5f, n);
        n.color[0] = float(fval(chan, item, QKSDF_CH_COLOR ".R", 0.72));
        n.color[1] = float(fval(chan, item, QKSDF_CH_COLOR ".G", 0.72));
        n.color[2] = float(fval(chan, item, QKSDF_CH_COLOR ".B", 0.72));
        n.mat = (n.op == kAdd || !own.empty()) ? mats.id(matName, n.color) : -1;
        return;
    }
    readTransform(chan, item, n);
    if (n.group) {
        n.mirror = std::max(0, std::min(3, ival(chan, item, QKSDF_CH_MIRROR, 0)));
        n.repAxis  = std::max(0, std::min(3, ival(chan, item, QKSDF_CH_REPAXIS, 0)));
        n.repCount = std::max(1, std::min(1000, ival(chan, item, QKSDF_CH_REPCOUNT, 1)));
        n.repStep  = float(fval(chan, item, QKSDF_CH_REPSTEP, 1.0));
        if (std::fabs(n.repStep) < 1e-5f) n.repCount = 1;
        n.mat = own.empty() ? -1 : mats.id(own, nullptr);   // groups: only for the surface they cut
        if (depth < 64) readChildren(chan, item, n, depth, mats, own.empty() ? inherited : own);
        return;
    }
    n.shape   = std::max(0, std::min(int(kShapeCount) - 1, ival(chan, item, QKSDF_CH_SHAPE, 0)));
    n.size[0] = float(std::max(1e-5, fval(chan, item, QKSDF_CH_SIZEX, 1.0)));
    n.size[1] = float(std::max(1e-5, fval(chan, item, QKSDF_CH_SIZEY, 1.0)));
    n.size[2] = float(std::max(1e-5, fval(chan, item, QKSDF_CH_SIZEZ, 1.0)));
    n.round   = float(std::max(0.0, fval(chan, item, QKSDF_CH_ROUND, 0.0)));
    n.color[0] = float(fval(chan, item, QKSDF_CH_COLOR ".R", 0.72));
    n.color[1] = float(fval(chan, item, QKSDF_CH_COLOR ".G", 0.72));
    n.color[2] = float(fval(chan, item, QKSDF_CH_COLOR ".B", 0.72));
    n.mat = (n.op == kAdd || !own.empty()) ? mats.id(matName, n.color) : -1;
}

void signature(const Node& n, std::string& s) {
    char buf[48];
    if (n.group) {
        std::snprintf(buf, sizeof(buf), "G%d%c%d%c%d(", n.op, n.k > 0.0f ? 's' : 'h', n.mirror,
                      n.shell > 0.0f ? 'o' : '-', n.repeats() ? n.repAxis : 0);
        s += buf;
        for (auto& c : n.children) signature(c, s);
        s += ")";
    } else {
        std::snprintf(buf, sizeof(buf), "S%d%d%c%c%zu", n.shape, n.op, n.k > 0.0f ? 's' : 'h', n.shell > 0.0f ? 'o' : '-',
                      n.shape == kCurve ? n.curve.size() / 4 : size_t(0));
        s += buf;
    }
}

} // namespace

// --- channel sources -----------------------------------------------------------
bool ChanReadSource::has(CLxUser_Item& item, const char* name) { return item.ChannelIndex(name) >= 0; }
int ChanReadSource::ival(CLxUser_Item& item, const char* name, int def) {
    const int idx = item.ChannelIndex(name);
    return idx < 0 ? def : chan.IValue(item, unsigned(idx));
}
double ChanReadSource::fval(CLxUser_Item& item, const char* name, double def) {
    const int idx = item.ChannelIndex(name);
    return idx < 0 ? def : chan.FValue(item, unsigned(idx));
}
std::string ChanReadSource::sval(CLxUser_Item& item, const char* name) {
    const int idx = item.ChannelIndex(name);
    if (idx < 0) return std::string();
    const char* str = nullptr;
    if (LXx_FAIL(chan.String(item, unsigned(idx), &str)) || !str) return std::string();
    return std::string(str);
}
bool ChanReadSource::world(CLxUser_Item& item, LXtMatrix4 m) {
    CLxUser_Locator loc(item);
    return loc.test() && LXx_OK(loc.WorldTransform4(chan, m));
}
bool ChanReadSource::mesh(CLxUser_Item& item, CLxUser_Mesh& mesh) {
    CLxUser_MeshFilter filter;
    if (!chan.Object(item, LXsICHAN_MESH_MESH, filter)) return false;
    return filter.GetMesh(mesh) && mesh.test();
}

bool gatherSolid(ChanSource& chan, CLxUser_Item& it, Solid& s, bool needVisible) {
    if (!ival(chan, it, QKSDF_CH_ENABLE, 1) || (needVisible && !visible(chan, it))) return false;
    s = Solid();
    s.ident = itemIdent(it);
    s.quality = std::max(0, std::min(2, ival(chan, it, QKSDF_CH_QUALITY, 1)));
    s.shading = std::max(0, std::min(2, ival(chan, it, QKSDF_CH_SHADING, 0)));
    s.interactScale = float(std::max(0.1, std::min(1.0, fval(chan, it, QKSDF_CH_INTERACT, 0.5))));
    s.voxel = float(std::max(0.0005, fval(chan, it, QKSDF_CH_VOXEL, 0.01)));
    Mats mats; mats.solid = &s;
    readNode(chan, it, s.root, 0, mats, std::string());
    s.root.op = kAdd;    // a top-level object is always "the solid"
    if (s.root.children.empty()) return false;

    Box b = nodeBounds(s.root);
    if (!b.valid()) return false;
    b.grow(1e-3f);
    for (int k = 0; k < 3; ++k) { s.bmin[k] = b.lo[k]; s.bmax[k] = b.hi[k]; }
    s.empty = false;

    if (useInterpreter(s)) {
        char bf[48]; std::snprintf(bf, sizeof(bf), "interp%d", interpreterRows(s));
        s.signature = bf;               // one program for every large solid of this tier
    } else {
        signature(s.root, s.signature);
    }
    char q[32]; std::snprintf(q, sizeof(q), "|q%d|sh%d", s.quality, s.shading);
    s.signature += q;

    std::vector<float> u;
    packUniforms(s, u);
    uint64_t h = 1469598103934665603ull;
    for (float f : u) { uint32_t x; std::memcpy(&x, &f, 4); h = (h ^ x) * 1099511628211ull; }
    for (char c : s.signature) h = (h ^ uint8_t(c)) * 1099511628211ull;
    s.valueHash = h;
    return true;
}

void gatherSolids(CLxUser_Scene& scene, CLxUser_ChannelRead& chan, std::vector<Solid>& out) {
    out.clear();
    ChanReadSource src(chan);
    const int n = scene.NItems(objType());
    for (int i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (!scene.GetItem(objType(), unsigned(i), it)) continue;
        CLxUser_Item top;
        if (!topObjectOf(it, top) || itemIdent(top) != itemIdent(it)) continue;  // nested: part of its top object
        Solid s;
        if (gatherSolid(src, it, s)) out.push_back(std::move(s));
    }
}

} // namespace qksdf
