// sdf_items.cpp -- qkSDF: item types (object, shape), their wireframes, commands
#include "qksdf.hpp"

#include <lxsdk/lxu_package.hpp>
#include <lxsdk/lxu_attrdesc.hpp>
#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_draw.hpp>
#include <lxsdk/lx_select.hpp>
#include <lxsdk/lx_log.hpp>
#include <lxsdk/lxidef.h>

#include <cmath>
#include <cstdio>

#ifndef M_PI
#define M_PI 3.14159265358979323846   // MSVC/MinGW: not in <cmath> by default
#endif

namespace qksdf {

CLxMeta* drawOverrideMeta();          // sdf_draw.cpp
void setupDrawCommands(CLxMeta& root);
void setupBakeCommand(CLxMeta& root); // sdf_cpu.cpp
void setupMeshCommands(CLxMeta& root); // sdf_mesh.cpp
void setupLiveMesh(CLxMeta& root);     // sdf_meshop.cpp

namespace {

LXtTextValueHint kOpHints[]     = {{kAdd, "add"}, {kSubtract, "subtract"}, {kIntersect, "intersect"}, {-1, "=qksdf-op"}, {-1, nullptr}};
LXtTextValueHint kShapeHints[]  = {{kSphere, "sphere"}, {kBox, "box"}, {kCylinder, "cylinder"}, {kCapsule, "capsule"},
                                   {kTorus, "torus"}, {kCone, "cone"}, {kMesh, "mesh"}, {kCurve, "curve"}, {-1, "=qksdf-shape"}, {-1, nullptr}};
LXtTextValueHint kMirrorHints[] = {{0, "none"}, {1, "x"}, {2, "y"}, {3, "z"}, {-1, "=qksdf-mirror"}, {-1, nullptr}};
LXtTextValueHint kQualHints[]   = {{0, "draft"}, {1, "normal"}, {2, "high"}, {-1, "=qksdf-quality"}, {-1, nullptr}};
LXtTextValueHint kShadeHints[]  = {{0, "clay"}, {1, "color"}, {2, "normals"}, {-1, "=qksdf-shading"}, {-1, nullptr}};

// ---------------------------------------------------------------------------
// channels
// ---------------------------------------------------------------------------
struct CObjectChannels {
    void init_chan(CLxAttributeDesc& desc) {
        desc.add_channel(QKSDF_CH_ENABLE, LXsTYPE_BOOLEAN, true);
        desc.add_channel(QKSDF_CH_OP, LXsTYPE_INTEGER, 0);
        desc.set_hint(kOpHints);
        desc.add_channel(QKSDF_CH_BLEND, LXsTYPE_DISTANCE, 0.0);
        desc.set_min(0.0);
        desc.add_channel(QKSDF_CH_MIRROR, LXsTYPE_INTEGER, 0);
        desc.set_hint(kMirrorHints);
        desc.add_channel(QKSDF_CH_QUALITY, LXsTYPE_INTEGER, 1);
        desc.set_hint(kQualHints);
        desc.add_channel(QKSDF_CH_SHADING, LXsTYPE_INTEGER, 1);
        desc.set_hint(kShadeHints);
        desc.add_channel(QKSDF_CH_INTERACT, LXsTYPE_PERCENT, 0.5);
        desc.set_min(0.1);
        desc.set_max(1.0);
        desc.add_channel(QKSDF_CH_VOXEL, LXsTYPE_DISTANCE, 0.01);
        desc.set_min(0.0005);
        desc.add_channel(QKSDF_CH_SHELL, LXsTYPE_DISTANCE, 0.0);
        desc.set_min(0.0);
        desc.add_channel(QKSDF_CH_REPAXIS, LXsTYPE_INTEGER, 0);
        desc.set_hint(kMirrorHints);
        desc.add_channel(QKSDF_CH_REPCOUNT, LXsTYPE_INTEGER, 3);
        desc.set_min(1);
        desc.set_max(1000);
        desc.add_channel(QKSDF_CH_REPSTEP, LXsTYPE_DISTANCE, 1.0);
        desc.add(QKSDF_CH_MATERIAL, LXsTYPE_STRING);
        desc.default_val("");
    }
};

struct CShapeChannels {
    void init_chan(CLxAttributeDesc& desc) {
        desc.add_channel(QKSDF_CH_ENABLE, LXsTYPE_BOOLEAN, true);
        desc.add_channel(QKSDF_CH_SHAPE, LXsTYPE_INTEGER, 0);
        desc.set_hint(kShapeHints);
        desc.add_channel(QKSDF_CH_OP, LXsTYPE_INTEGER, 0);
        desc.set_hint(kOpHints);
        desc.add_channel(QKSDF_CH_BLEND, LXsTYPE_DISTANCE, 0.1);
        desc.set_min(0.0);
        desc.add_channel(QKSDF_CH_SIZEX, LXsTYPE_DISTANCE, 1.0);
        desc.set_min(0.0001);
        desc.add_channel(QKSDF_CH_SIZEY, LXsTYPE_DISTANCE, 1.0);
        desc.set_min(0.0001);
        desc.add_channel(QKSDF_CH_SIZEZ, LXsTYPE_DISTANCE, 1.0);
        desc.set_min(0.0001);
        desc.add_channel(QKSDF_CH_ROUND, LXsTYPE_DISTANCE, 0.0);
        desc.set_min(0.0);
        desc.add_channel(QKSDF_CH_MESHRES, LXsTYPE_INTEGER, 128);   // mesh shapes: grid samples along the longest side
        desc.set_min(16);
        desc.set_max(384);
        static double kColor[3] = {0.72, 0.72, 0.72};
        desc.add(QKSDF_CH_COLOR, LXsTYPE_COLOR1);
        desc.vector_type(LXsCHANVEC_RGB);
        desc.default_val(kColor);
        desc.add_channel(QKSDF_CH_SHELL, LXsTYPE_DISTANCE, 0.0);
        desc.set_min(0.0);
        desc.add(QKSDF_CH_MATERIAL, LXsTYPE_STRING);
        desc.default_val("");
    }
};

// ---------------------------------------------------------------------------
// wireframes -- the locator drawing of each item, and its pick shape
// ---------------------------------------------------------------------------
int readI(CLxUser_ChannelRead& chan, CLxUser_Item& item, const char* name, int def) {
    const int i = item.ChannelIndex(name);
    return i < 0 ? def : chan.IValue(item, unsigned(i));
}
double readF(CLxUser_ChannelRead& chan, CLxUser_Item& item, const char* name, double def) {
    const int i = item.ChannelIndex(name);
    return i < 0 ? def : chan.FValue(item, unsigned(i));
}

void circle(CLxUser_StrokeDraw& s, int axis, double r, double off, int seg = 48) {
    for (int i = 0; i <= seg; ++i) {
        const double a = 2.0 * M_PI * i / seg, c = r * std::cos(a), d = r * std::sin(a);
        double p[3];
        if (axis == 0)      { p[0] = off; p[1] = c; p[2] = d; }
        else if (axis == 1) { p[0] = c; p[1] = off; p[2] = d; }
        else                { p[0] = c; p[1] = d; p[2] = off; }
        s.Vertex3(p[0], p[1], p[2], LXiSTROKE_ABSOLUTE);
    }
}

void ellipse(CLxUser_StrokeDraw& s, int axis, double ra, double rb, int seg = 48) {
    for (int i = 0; i <= seg; ++i) {
        const double a = 2.0 * M_PI * i / seg, c = ra * std::cos(a), d = rb * std::sin(a);
        if (axis == 0)      s.Vertex3(0, c, d, LXiSTROKE_ABSOLUTE);
        else if (axis == 1) s.Vertex3(c, 0, d, LXiSTROKE_ABSOLUTE);
        else                s.Vertex3(c, d, 0, LXiSTROKE_ABSOLUTE);
    }
}

void line(CLxUser_StrokeDraw& s, double a0, double a1, double a2, double b0, double b1, double b2) {
    s.Vertex3(a0, a1, a2, LXiSTROKE_ABSOLUTE);
    s.Vertex3(b0, b1, b2, LXiSTROKE_ABSOLUTE);
}

void drawShapeWire(CLxUser_Item& item, CLxUser_ChannelRead& chan, CLxUser_StrokeDraw& stroke, int selFlags, const CLxVector& color) {
    const int    shape = readI(chan, item, QKSDF_CH_SHAPE, 0);
    const int    op    = readI(chan, item, QKSDF_CH_OP, 0);
    const double hx = 0.5 * readF(chan, item, QKSDF_CH_SIZEX, 1.0);
    const double hy = 0.5 * readF(chan, item, QKSDF_CH_SIZEY, 1.0);
    const double hz = 0.5 * readF(chan, item, QKSDF_CH_SIZEZ, 1.0);
    const bool   sel = (selFlags & LXiSELECTION_SELECTED) != 0;

    // Added shapes are visible as the raymarched surface: their wire is faint
    // until selected. Cutters are invisible otherwise: always drawn, dashed,
    // in the operation's colour.
    LXtVector col;
    double alpha;
    int dash = 0;
    if (op == kSubtract)       { col[0] = 1.0; col[1] = 0.35; col[2] = 0.3; alpha = sel ? 1.0 : 0.7; dash = LXiLPAT_DASH; }
    else if (op == kIntersect) { col[0] = 0.4; col[1] = 0.75; col[2] = 1.0; alpha = sel ? 1.0 : 0.7; dash = LXiLPAT_DASH; }
    else                       { col[0] = color[0]; col[1] = color[1]; col[2] = color[2]; alpha = sel ? 0.95 : 0.18; }
    const double width = sel ? 1.5 : 1.0;

    auto strip = [&]() { if (dash) stroke.BeginWD(LXiSTROKE_LINE_STRIP, col, alpha, width, dash); else stroke.BeginW(LXiSTROKE_LINE_STRIP, col, alpha, width); };
    auto lines = [&]() { if (dash) stroke.BeginWD(LXiSTROKE_LINES, col, alpha, width, dash); else stroke.BeginW(LXiSTROKE_LINES, col, alpha, width); };

    switch (shape) {
    case kSphere:
        strip(); ellipse(stroke, 0, hy, hz);
        strip(); ellipse(stroke, 1, hx, hz);
        strip(); ellipse(stroke, 2, hx, hy);
        break;
    case kBox: {
        lines();
        for (int a = 0; a < 3; ++a) for (int i = 0; i < 4; ++i) {
            const double s1 = (i & 1) ? 1 : -1, s2 = (i & 2) ? 1 : -1;
            double p[3], q[3];
            const int b = (a + 1) % 3, c = (a + 2) % 3;
            const double h[3] = {hx, hy, hz};
            p[a] = -h[a]; q[a] = h[a]; p[b] = q[b] = s1 * h[b]; p[c] = q[c] = s2 * h[c];
            line(stroke, p[0], p[1], p[2], q[0], q[1], q[2]);
        }
        break; }
    case kCylinder:
        strip(); { for (int i = 0; i <= 48; ++i) { const double a = 2 * M_PI * i / 48; stroke.Vertex3(hx * std::cos(a), hy, hz * std::sin(a), LXiSTROKE_ABSOLUTE); } }
        strip(); { for (int i = 0; i <= 48; ++i) { const double a = 2 * M_PI * i / 48; stroke.Vertex3(hx * std::cos(a), -hy, hz * std::sin(a), LXiSTROKE_ABSOLUTE); } }
        lines(); line(stroke, hx, -hy, 0, hx, hy, 0); line(stroke, -hx, -hy, 0, -hx, hy, 0); line(stroke, 0, -hy, hz, 0, hy, hz); line(stroke, 0, -hy, -hz, 0, hy, -hz);
        break;
    case kCapsule: {
        const double r = hx, hl = std::max(0.0, hy - r);
        strip(); circle(stroke, 1, r, hl);
        strip(); circle(stroke, 1, r, -hl);
        lines(); line(stroke, r, -hl, 0, r, hl, 0); line(stroke, -r, -hl, 0, -r, hl, 0); line(stroke, 0, -hl, r, 0, hl, r); line(stroke, 0, -hl, -r, 0, hl, -r);
        for (int axis = 0; axis < 2; ++axis) {   // end caps, XY and ZY half circles
            for (int end = -1; end <= 1; end += 2) {
                strip();
                for (int i = 0; i <= 24; ++i) {
                    const double a = M_PI * i / 24, c = r * std::cos(a), d = end * r * std::sin(a);
                    if (axis == 0) stroke.Vertex3(c, end * hl + d, 0, LXiSTROKE_ABSOLUTE);
                    else           stroke.Vertex3(0, end * hl + d, c, LXiSTROKE_ABSOLUTE);
                }
            }
        }
        break; }
    case kTorus: {
        const double rt = std::min(hy, hx), R = std::max(0.0, hx - rt);
        strip(); circle(stroke, 1, R + rt, 0);
        strip(); circle(stroke, 1, std::max(0.0, R - rt), 0);
        strip(); circle(stroke, 1, R, rt);
        strip(); circle(stroke, 1, R, -rt);
        break; }
    case kMesh: {
        // the source mesh's bounds; a small cross until the mesh has been read
        double c[8][3];
        if (!dash) dash = LXiLPAT_DOTS;
        if (meshBoxInShapeSpace(item, chan, c)) {
            lines();
            static const int E[12][2] = {{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
            for (auto& e : E) line(stroke, c[e[0]][0], c[e[0]][1], c[e[0]][2], c[e[1]][0], c[e[1]][1], c[e[1]][2]);
        } else {
            lines();
            line(stroke, -0.1, 0, 0, 0.1, 0, 0); line(stroke, 0, -0.1, 0, 0, 0.1, 0); line(stroke, 0, 0, -0.1, 0, 0, 0.1);
        }
        break; }
    case kCurve: {
        // the sampled curves, with a thickness ring at both ends of each
        std::vector<double> xyz; std::vector<int> starts;
        if (!curveInShapeSpace(item, chan, xyz, starts)) {
            lines();
            line(stroke, -0.1, 0, 0, 0.1, 0, 0); line(stroke, 0, -0.1, 0, 0, 0.1, 0); line(stroke, 0, 0, -0.1, 0, 0, 0.1);
            break;
        }
        const int np = int(xyz.size() / 3);
        starts.push_back(np);
        for (size_t c = 0; c + 1 < starts.size(); ++c) {
            const int a = starts[c], b = starts[c + 1];
            if (b - a < 2) continue;
            strip();
            for (int i = a; i < b; ++i) stroke.Vertex3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2], LXiSTROKE_ABSOLUTE);
            for (int end = 0; end < 2; ++end) {
                const int i = end ? b - 1 : a, j = end ? b - 2 : a + 1;
                const double r = end ? hy : hx;
                double t[3] = {xyz[3 * j] - xyz[3 * i], xyz[3 * j + 1] - xyz[3 * i + 1], xyz[3 * j + 2] - xyz[3 * i + 2]};
                const double tl = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
                if (tl < 1e-12) continue;
                for (double& v : t) v /= tl;
                double u[3] = {0, 1, 0};
                if (std::fabs(t[1]) > 0.9) { u[0] = 1; u[1] = 0; }
                double e1[3] = {t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]};
                const double el = std::sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
                for (double& v : e1) v /= el;
                const double e2[3] = {t[1] * e1[2] - t[2] * e1[1], t[2] * e1[0] - t[0] * e1[2], t[0] * e1[1] - t[1] * e1[0]};
                strip();
                for (int k = 0; k <= 24; ++k) {
                    const double ang = 2 * M_PI * k / 24, cs = r * std::cos(ang), sn = r * std::sin(ang);
                    stroke.Vertex3(xyz[3 * i] + cs * e1[0] + sn * e2[0], xyz[3 * i + 1] + cs * e1[1] + sn * e2[1], xyz[3 * i + 2] + cs * e1[2] + sn * e2[2], LXiSTROKE_ABSOLUTE);
                }
            }
        }
        break; }
    case kCone:
        strip(); { for (int i = 0; i <= 48; ++i) { const double a = 2 * M_PI * i / 48; stroke.Vertex3(hx * std::cos(a), -hy, hx * std::sin(a), LXiSTROKE_ABSOLUTE); } }
        lines(); line(stroke, hx, -hy, 0, 0, hy, 0); line(stroke, -hx, -hy, 0, 0, hy, 0); line(stroke, 0, -hy, hx, 0, hy, 0); line(stroke, 0, -hy, -hx, 0, hy, 0);
        break;
    }
}

// Pick surface: Modo hit-tests an item through what drawtest() draws. Added
// shapes get a coarse filled version of their primitive, so a click on the
// raymarched surface selects the shape under the mouse; cutters keep only
// their wire (they are empty space, clicks there should reach what is behind).
void tri(CLxUser_StrokeDraw& s, const double a[3], const double b[3], const double c[3]) {
    s.Vertex3(a[0], a[1], a[2], LXiSTROKE_ABSOLUTE);
    s.Vertex3(b[0], b[1], b[2], LXiSTROKE_ABSOLUTE);
    s.Vertex3(c[0], c[1], c[2], LXiSTROKE_ABSOLUTE);
}
template <class F> void gridSurface(CLxUser_StrokeDraw& s, int nu, int nv, F f) {
    for (int i = 0; i < nu; ++i)
        for (int j = 0; j < nv; ++j) {
            double a[3], b[3], c[3], d[3];
            f(i, j, a); f(i + 1, j, b); f(i + 1, j + 1, c); f(i, j + 1, d);
            tri(s, a, b, c); tri(s, a, c, d);
        }
}
void boxSurface(CLxUser_StrokeDraw& s, const double c[8][3]) {
    static const int F[6][4] = {{0,2,3,1},{4,5,7,6},{0,1,5,4},{2,6,7,3},{0,4,6,2},{1,3,7,5}};
    for (auto& f : F) { tri(s, c[f[0]], c[f[1]], c[f[2]]); tri(s, c[f[0]], c[f[2]], c[f[3]]); }
}

void drawShapePick(CLxUser_Item& item, CLxUser_ChannelRead& chan, CLxUser_StrokeDraw& stroke, int selFlags) {
    const int    shape = readI(chan, item, QKSDF_CH_SHAPE, 0);
    const int    op    = readI(chan, item, QKSDF_CH_OP, 0);
    const double hx = 0.5 * readF(chan, item, QKSDF_CH_SIZEX, 1.0);
    const double hy = 0.5 * readF(chan, item, QKSDF_CH_SIZEY, 1.0);
    const double hz = 0.5 * readF(chan, item, QKSDF_CH_SIZEZ, 1.0);
    if (op == kSubtract) return;
    LXtVector col = {1, 1, 1};
    stroke.Begin(LXiSTROKE_TRIANGLES, col, 1.0);
    const double PI = M_PI;
    switch (shape) {
    case kSphere:
        gridSurface(stroke, 16, 8, [&](int i, int j, double* o) { const double u = 2 * PI * i / 16, v = PI * j / 8;
            o[0] = hx * std::sin(v) * std::cos(u); o[1] = hy * std::cos(v); o[2] = hz * std::sin(v) * std::sin(u); });
        break;
    case kBox: {
        double c[8][3];
        for (int i = 0; i < 8; ++i) { c[i][0] = (i & 1) ? hx : -hx; c[i][1] = (i & 2) ? hy : -hy; c[i][2] = (i & 4) ? hz : -hz; }
        boxSurface(stroke, c);
        break; }
    case kCylinder: case kCapsule: case kCone: {
        const double rz = shape == kCylinder ? hz : hx;
        const bool cone = shape == kCone;
        gridSurface(stroke, 16, 1, [&](int i, int j, double* o) { const double u = 2 * PI * i / 16, k = (cone && j) ? 0.0 : 1.0;
            o[0] = k * hx * std::cos(u); o[1] = j ? hy : -hy; o[2] = k * rz * std::sin(u); });
        gridSurface(stroke, 16, 1, [&](int i, int j, double* o) { const double u = 2 * PI * i / 16, k = j ? 0.0 : 1.0;   // caps
            o[0] = k * hx * std::cos(u); o[1] = -hy; o[2] = k * rz * std::sin(u); });
        if (!cone) gridSurface(stroke, 16, 1, [&](int i, int j, double* o) { const double u = 2 * PI * i / 16, k = j ? 0.0 : 1.0;
            o[0] = k * hx * std::cos(u); o[1] = hy; o[2] = k * rz * std::sin(u); });
        break; }
    case kTorus: {
        const double rt = std::min(hy, hx), R = std::max(0.0, hx - rt);
        gridSurface(stroke, 24, 8, [&](int i, int j, double* o) { const double u = 2 * PI * i / 24, v = 2 * PI * j / 8;
            o[0] = (R + rt * std::cos(v)) * std::cos(u); o[1] = rt * std::sin(v); o[2] = (R + rt * std::cos(v)) * std::sin(u); });
        break; }
    case kMesh: {
        double c[8][3];
        if (meshBoxInShapeSpace(item, chan, c)) boxSurface(stroke, c);
        break; }
    case kCurve: {
        // a coarse 6-sided tube along each sampled curve
        std::vector<double> xyz; std::vector<int> starts;
        if (!curveInShapeSpace(item, chan, xyz, starts)) break;
        const int np = int(xyz.size() / 3);
        starts.push_back(np);
        for (size_t c = 0; c + 1 < starts.size(); ++c) {
            const int a = starts[c], b = starts[c + 1];
            for (int i = a; i + 1 < b; ++i) {
                const double* p0 = &xyz[3 * i]; const double* p1 = &xyz[3 * i + 3];
                double t[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
                const double tl = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
                if (tl < 1e-12) continue;
                for (double& v : t) v /= tl;
                double u[3] = {0, 1, 0};
                if (std::fabs(t[1]) > 0.9) { u[0] = 1; u[1] = 0; }
                double e1[3] = {t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]};
                const double el = std::sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
                for (double& v : e1) v /= el;
                const double e2[3] = {t[1] * e1[2] - t[2] * e1[1], t[2] * e1[0] - t[0] * e1[2], t[0] * e1[1] - t[1] * e1[0]};
                const double f0 = double(i - a) / std::max(1, b - a - 1), f1 = double(i + 1 - a) / std::max(1, b - a - 1);
                const double r0 = hx + (hy - hx) * f0, r1 = hx + (hy - hx) * f1;
                for (int k = 0; k < 6; ++k) {
                    const double a0 = 2 * PI * k / 6, a1 = 2 * PI * (k + 1) / 6;
                    double q[4][3];
                    for (int c2 = 0; c2 < 3; ++c2) {
                        q[0][c2] = p0[c2] + r0 * (std::cos(a0) * e1[c2] + std::sin(a0) * e2[c2]);
                        q[1][c2] = p0[c2] + r0 * (std::cos(a1) * e1[c2] + std::sin(a1) * e2[c2]);
                        q[2][c2] = p1[c2] + r1 * (std::cos(a1) * e1[c2] + std::sin(a1) * e2[c2]);
                        q[3][c2] = p1[c2] + r1 * (std::cos(a0) * e1[c2] + std::sin(a0) * e2[c2]);
                    }
                    tri(stroke, q[0], q[1], q[2]); tri(stroke, q[0], q[2], q[3]);
                }
            }
        }
        break; }
    }
}

class CShapeView : public CLxViewItem3D {
public:
    void draw(CLxUser_Item& item, CLxUser_ChannelRead& chan, CLxUser_StrokeDraw& stroke, int selFlags, const CLxVector& color) override {
        drawShapeWire(item, chan, stroke, selFlags, color);
    }
    void drawtest(CLxUser_Item& item, CLxUser_ChannelRead& chan, CLxUser_StrokeDraw& stroke, int selFlags) override {
        const CLxVector white(1.0, 1.0, 1.0);
        drawShapeWire(item, chan, stroke, selFlags, white);
        drawShapePick(item, chan, stroke, selFlags);
    }
};

class CObjectView : public CLxViewItem3D {
public:
    void draw(CLxUser_Item& item, CLxUser_ChannelRead& chan, CLxUser_StrokeDraw& stroke, int selFlags, const CLxVector& color) override {
        // a small pivot cross with a mirror plane hint; the solid itself is raymarched
        const bool sel = (selFlags & LXiSELECTION_SELECTED) != 0;
        LXtVector col = {color[0], color[1], color[2]};
        const double a = sel ? 1.0 : 0.6, s = 0.15;
        stroke.BeginW(LXiSTROKE_LINES, col, a, sel ? 2.0 : 1.0);
        line(stroke, -s, 0, 0, s, 0, 0); line(stroke, 0, -s, 0, 0, s, 0); line(stroke, 0, 0, -s, 0, 0, s);
        const int m = readI(chan, item, QKSDF_CH_MIRROR, 0);
        if (m && sel) {
            LXtVector mc = {0.95, 0.75, 0.2};
            stroke.BeginWD(LXiSTROKE_LINE_STRIP, mc, 0.8, 1.0, LXiLPAT_DASH);
            const double r = 0.5;
            for (int i = 0; i <= 4; ++i) {
                const double u = (i == 0 || i == 3 || i == 4) ? -r : r, v = (i < 2 || i == 4) ? -r : r;
                if (m == 1) stroke.Vertex3(0, u, v, LXiSTROKE_ABSOLUTE);
                else if (m == 2) stroke.Vertex3(u, 0, v, LXiSTROKE_ABSOLUTE);
                else stroke.Vertex3(u, v, 0, LXiSTROKE_ABSOLUTE);
            }
        }
    }
};

class CSdfPackage : public CLxPackage {};

CLxMeta_Channels<CObjectChannels> g_objChan;
CLxMeta_Channels<CShapeChannels>  g_shapeChan;
CLxMeta_Package<CSdfPackage>      g_objPkg(QKSDF_OBJECT);
CLxMeta_Package<CSdfPackage>      g_shapePkg(QKSDF_SHAPE);
CLxMeta_ViewItem3D<CObjectView>   g_objView;
CLxMeta_ViewItem3D<CShapeView>    g_shapeView;

// ---------------------------------------------------------------------------
// commands
// ---------------------------------------------------------------------------
bool currentScene(CLxUser_Scene& scene) { CLxSceneSelection ss; return ss.Get(scene); }

bool selectedSolid(Solid& out, std::string& why) {
    CLxUser_Scene scene;
    if (!currentScene(scene)) { why = "no scene"; return false; }
    CLxItemSelection sel;
    CLxItemSelection::ItemList list;
    sel.GetList(list);
    std::string want;
    for (auto& it : list) { CLxUser_Item top; if (topObjectOf(it, top)) { want = itemIdent(top); break; } }
    CLxUser_SelectionService ss;
    CLxUser_ChannelRead chan;
    if (!chan.from(scene, ss.GetTime())) { why = "no channels"; return false; }
    std::vector<Solid> solids;
    gatherSolids(scene, chan, solids);
    for (auto& s : solids) if (want.empty() || s.ident == want) { out = s; return true; }
    why = solids.empty() ? "no visible SDF object in the scene" : "select an SDF object or one of its shapes";
    return false;
}

// qksdf.dumpShader filename:string -- writes the GLSL of the selected solid
class CCmdDump : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override { desc.add("filename", LXsTYPE_STRING); desc.default_val("/tmp/qksdf_shader.glsl"); desc.arg_flag(LXfCMDARG_OPTIONAL); }
    void execute() override {
        Solid s; std::string why;
        if (!selectedSolid(s, why)) { logError("qksdf.dumpShader: %s", why.c_str()); return; }
        std::string path; cmd_read_arg("filename", path);
        if (path.empty()) path = "/tmp/qksdf_shader.glsl";
        const std::string src = buildFragmentShader(s);
        if (FILE* f = std::fopen(path.c_str(), "w")) { std::fputs(src.c_str(), f); std::fclose(f); }
        logInfo("qkSDF: %zu bytes of GLSL for %s -> %s", src.size(), s.ident.c_str(), path.c_str());
    }
};

// qksdf.exportVectron filename:string -- Octane Vectron OSL of the selected solid
class CCmdVectron : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override { desc.add("filename", LXsTYPE_STRING); desc.default_val("/tmp/qksdf_vectron.osl"); desc.arg_flag(LXfCMDARG_OPTIONAL); }
    void execute() override {
        Solid s; std::string why;
        if (!selectedSolid(s, why)) { logError("qksdf.exportVectron: %s", why.c_str()); return; }
        std::string path; cmd_read_arg("filename", path);
        if (path.empty()) path = "/tmp/qksdf_vectron.osl";
        const std::string src = buildVectronOSL(s);
        if (FILE* f = std::fopen(path.c_str(), "w")) { std::fputs(src.c_str(), f); std::fclose(f); }
        logInfo("qkSDF: Vectron OSL for %s -> %s", s.ident.c_str(), path.c_str());
    }
};

CLxMeta_Command<CCmdDump>    g_cmdDump("qksdf.dumpShader");
CLxMeta_Command<CCmdVectron> g_cmdVectron("qksdf.exportVectron");

} // namespace

void setupItemMeta(CLxMeta& root) {
    g_objPkg.set_supertype(LXsITYPE_LOCATOR);
    g_shapePkg.set_supertype(LXsITYPE_LOCATOR);
    g_objPkg.add_tag(LXsSRV_LOGSUBSYSTEM, QKSDF_LOG);

    g_objPkg.add(&g_objChan);
    g_objPkg.add(&g_objView);
    g_objPkg.add(drawOverrideMeta());
    g_shapePkg.add(&g_shapeChan);
    g_shapeView.enable_test();          // drawtest(): pick surfaces
    g_shapePkg.add(&g_shapeView);
    root.add(&g_objPkg);
    root.add(&g_shapePkg);

    g_cmdDump.set_type_UI();
    g_cmdVectron.set_type_UI();
    root.add(&g_cmdDump);
    root.add(&g_cmdVectron);
    setupDrawCommands(root);
    setupBakeCommand(root);
    setupMeshCommands(root);
    setupLiveMesh(root);
    fileLog("qkSDF %s registered", QKSDF_VERSION);
}

} // namespace qksdf
