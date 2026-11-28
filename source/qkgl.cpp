// qkgl.cpp -- shared viewport drawing layer (see qkgl.hpp)
#include "qkgl.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(_WIN32)
#define QKGL_DEFINE(type, name) type qkgl_##name = nullptr;
QKGL_FUNCS(QKGL_DEFINE)
#undef QKGL_DEFINE
#endif

namespace qkgl {

bool load() {
#if defined(_WIN32)
    static int state = 0;   // 0 not yet, 1 ok, -1 failed
    if (state) return state > 0;
    if (!wglGetCurrentContext()) return false;
    bool ok = true;
    auto get = [&ok](const char* name) -> PROC {
        PROC p = wglGetProcAddress(name);
        if (!p || p == (PROC) 1 || p == (PROC) 2 || p == (PROC) 3 || p == (PROC) -1) { ok = false; return nullptr; }
        return p;
    };
#define QKGL_LOAD(type, name) qkgl_##name = (type) get(#name);
    QKGL_FUNCS(QKGL_LOAD)
#undef QKGL_LOAD
    state = ok ? 1 : -1;
    return ok;
#else
    return true;
#endif
}

bool isCoreContext() {
    while (glGetError() != GL_NO_ERROR) {}
    GLdouble m[16];
    glGetDoublev(GL_MODELVIEW_MATRIX, m);
    const bool core = glGetError() != GL_NO_ERROR;
    return core;
}

void mul(const double a[16], const double b[16], double o[16]) {
    for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) {
        double s = 0; for (int k = 0; k < 4; ++k) s += a[k * 4 + r] * b[c * 4 + k];
        o[c * 4 + r] = s;
    }
}

bool invert(const double m[16], double inv[16]) {
    inv[0] = m[5]*m[10]*m[15]-m[5]*m[11]*m[14]-m[9]*m[6]*m[15]+m[9]*m[7]*m[14]+m[13]*m[6]*m[11]-m[13]*m[7]*m[10];
    inv[4] = -m[4]*m[10]*m[15]+m[4]*m[11]*m[14]+m[8]*m[6]*m[15]-m[8]*m[7]*m[14]-m[12]*m[6]*m[11]+m[12]*m[7]*m[10];
    inv[8] = m[4]*m[9]*m[15]-m[4]*m[11]*m[13]-m[8]*m[5]*m[15]+m[8]*m[7]*m[13]+m[12]*m[5]*m[11]-m[12]*m[7]*m[9];
    inv[12] = -m[4]*m[9]*m[14]+m[4]*m[10]*m[13]+m[8]*m[5]*m[14]-m[8]*m[6]*m[13]-m[12]*m[5]*m[10]+m[12]*m[6]*m[9];
    inv[1] = -m[1]*m[10]*m[15]+m[1]*m[11]*m[14]+m[9]*m[2]*m[15]-m[9]*m[3]*m[14]-m[13]*m[2]*m[11]+m[13]*m[3]*m[10];
    inv[5] = m[0]*m[10]*m[15]-m[0]*m[11]*m[14]-m[8]*m[2]*m[15]+m[8]*m[3]*m[14]+m[12]*m[2]*m[11]-m[12]*m[3]*m[10];
    inv[9] = -m[0]*m[9]*m[15]+m[0]*m[11]*m[13]+m[8]*m[1]*m[15]-m[8]*m[3]*m[13]-m[12]*m[1]*m[11]+m[12]*m[3]*m[9];
    inv[13] = m[0]*m[9]*m[14]-m[0]*m[10]*m[13]-m[8]*m[1]*m[14]+m[8]*m[2]*m[13]+m[12]*m[1]*m[10]-m[12]*m[2]*m[9];
    inv[2] = m[1]*m[6]*m[15]-m[1]*m[7]*m[14]-m[5]*m[2]*m[15]+m[5]*m[3]*m[14]+m[13]*m[2]*m[7]-m[13]*m[3]*m[6];
    inv[6] = -m[0]*m[6]*m[15]+m[0]*m[7]*m[14]+m[4]*m[2]*m[15]-m[4]*m[3]*m[14]-m[12]*m[2]*m[7]+m[12]*m[3]*m[6];
    inv[10] = m[0]*m[5]*m[15]-m[0]*m[7]*m[13]-m[4]*m[1]*m[15]+m[4]*m[3]*m[13]+m[12]*m[1]*m[7]-m[12]*m[3]*m[5];
    inv[14] = -m[0]*m[5]*m[14]+m[0]*m[6]*m[13]+m[4]*m[1]*m[14]-m[4]*m[2]*m[13]-m[12]*m[1]*m[6]+m[12]*m[2]*m[5];
    inv[3] = -m[1]*m[6]*m[11]+m[1]*m[7]*m[10]+m[5]*m[2]*m[11]-m[5]*m[3]*m[10]-m[9]*m[2]*m[7]+m[9]*m[3]*m[6];
    inv[7] = m[0]*m[6]*m[11]-m[0]*m[7]*m[10]-m[4]*m[2]*m[11]+m[4]*m[3]*m[10]+m[8]*m[2]*m[7]-m[8]*m[3]*m[6];
    inv[11] = -m[0]*m[5]*m[11]+m[0]*m[7]*m[9]+m[4]*m[1]*m[11]-m[4]*m[3]*m[9]-m[8]*m[1]*m[7]+m[8]*m[3]*m[5];
    inv[15] = m[0]*m[5]*m[10]-m[0]*m[6]*m[9]-m[4]*m[1]*m[10]+m[4]*m[2]*m[9]+m[8]*m[1]*m[6]-m[8]*m[2]*m[5];
    double det = m[0]*inv[0]+m[1]*inv[4]+m[2]*inv[8]+m[3]*inv[12];
    if (std::fabs(det) < 1e-300) return false;
    det = 1.0 / det;
    for (int i = 0; i < 16; ++i) inv[i] *= det;
    return true;
}

void mvp(const Camera& c, double out[16]) { mul(c.proj, c.view, out); }

bool cameraFromGL(Camera& c) {
    while (glGetError() != GL_NO_ERROR) {}
    glGetDoublev(GL_MODELVIEW_MATRIX, c.view);
    glGetDoublev(GL_PROJECTION_MATRIX, c.proj);
    if (glGetError() != GL_NO_ERROR) return false;
    c.ortho = std::fabs(c.proj[11]) < 0.5;   // proj(3,2): -1 for perspective
    double inv[16];
    if (invert(c.view, inv)) { c.eye[0] = inv[12]; c.eye[1] = inv[13]; c.eye[2] = inv[14]; }
    return true;
}

namespace {
// x' = view * p (affine part)
void toView(const double v[16], const double p[3], double o[3]) {
    for (int r = 0; r < 3; ++r) o[r] = v[r] * p[0] + v[4 + r] * p[1] + v[8 + r] * p[2] + v[12 + r];
}
}

// Rules found on the Mac (Modo 17.1), comparing ILxView3D with the GL matrices
// of the same view (tests/probes/camlog.jsonl):
//  - rotation: the rows of Matrix() are the view's right, up and back axes;
//  - eye: camera views (cam 7) sit at Center(); the perspective view (cam 6)
//    looks at Center() from EyeVector()'s distance; orthographic views (cam
//    0..5) put the eye 10000 pixels behind Center();
//  - frustum: To3D() maps the view's corners (0,0 top left, w,h bottom right)
//    onto the image corners exactly, which gives focal lengths and offsets of
//    any lens or film fit, and the ortho extents;
//  - depth: perspective view near = distance / 50, far = distance * 200;
//    camera views 0.04 / 400 (camera clipping off); ortho symmetric around the
//    eye, z_ndc = -(1.8501e-6 / pixel size) * z_eye.
bool cameraFromView(CLxUser_View3D& v, int w, int h, Camera& c) {
    if (!v.test() || w < 2 || h < 2) return false;
    LXtMatrix M;
    LXtVector ctr = {0, 0, 0}, dir = {0, 0, 0}, axis = {0, 0, 0};
    if (LXx_FAIL(v.Matrix(M, 0)) || LXx_FAIL(v.Center(ctr))) return false;
    const double dist = v.EyeVector(ctr, dir);
    int cam = -1;
    v.Axis(&cam, axis);
    const double px = v.PixelSize();
    c.kind = cam;
    c.ortho = cam >= 0 && cam <= 5;
    const double back[3] = {M[2][0], M[2][1], M[2][2]};
    if (c.ortho)          for (int k = 0; k < 3; ++k) c.eye[k] = ctr[k] + back[k] * 10000.0 * px;
    else if (cam == 6)    for (int k = 0; k < 3; ++k) c.eye[k] = ctr[k] - dir[k] * dist;
    else                  for (int k = 0; k < 3; ++k) c.eye[k] = ctr[k];

    // view: rows = M rows, translation = -M * eye
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k) c.view[k * 4 + r] = M[r][k];
        c.view[12 + r] = -(M[r][0] * c.eye[0] + M[r][1] * c.eye[1] + M[r][2] * c.eye[2]);
        c.view[r * 4 + 3] = 0.0;
    }
    c.view[15] = 1.0;

    // corners through To3D (view pixels: x right, y down)
    LXtVector tl = {0, 0, 0}, br = {0, 0, 0};
    if (LXx_FAIL(v.To3D(0.0f, 0.0f, tl, 0)) || LXx_FAIL(v.To3D(float(w), float(h), br, 0))) return false;
    double a[3], b[3];
    const double tlw[3] = {tl[0], tl[1], tl[2]}, brw[3] = {br[0], br[1], br[2]};
    toView(c.view, tlw, a);
    toView(c.view, brw, b);
    std::memset(c.proj, 0, sizeof(c.proj));
    if (c.ortho) {
        if (std::fabs(b[0] - a[0]) < 1e-12 || std::fabs(a[1] - b[1]) < 1e-12 || !(px > 0.0)) return false;
        const double sx = 2.0 / (b[0] - a[0]), tx = -1.0 - sx * a[0];
        const double sy = 2.0 / (a[1] - b[1]), ty = 1.0 - sy * a[1];
        const double k = 1.8501e-6 / px;
        c.proj[0] = sx; c.proj[12] = tx;
        c.proj[5] = sy; c.proj[13] = ty;
        c.proj[10] = -k;
        c.proj[15] = 1.0;
    } else {
        if (a[2] > -1e-12 || b[2] > -1e-12) return false;
        const double rxa = a[0] / -a[2], rya = a[1] / -a[2], rxb = b[0] / -b[2], ryb = b[1] / -b[2];
        if (std::fabs(rxb - rxa) < 1e-12 || std::fabs(rya - ryb) < 1e-12) return false;
        const double fx = 2.0 / (rxb - rxa), ox = -1.0 - fx * rxa;
        const double fy = 2.0 / (rya - ryb), oy = 1.0 - fy * rya;
        double n, f;
        if (cam == 6) { n = dist / 50.0; f = dist * 200.0; }
        else          { n = 0.04; f = 400.0; }
        c.proj[0] = fx;  c.proj[8] = -ox;
        c.proj[5] = fy;  c.proj[9] = -oy;
        c.proj[10] = -(f + n) / (f - n);
        c.proj[14] = -2.0 * f * n / (f - n);
        c.proj[11] = -1.0;
    }
    return true;
}

Diff compare(const Camera& a, const Camera& b, const double* points, int count) {
    double ma[16], mb[16];
    mvp(a, ma);
    mvp(b, mb);
    Diff d;
    for (int i = 0; i < count; ++i) {
        const double* p = points + 3 * i;
        double ca[4], cb[4];
        for (int r = 0; r < 4; ++r) {
            ca[r] = ma[r] * p[0] + ma[4 + r] * p[1] + ma[8 + r] * p[2] + ma[12 + r];
            cb[r] = mb[r] * p[0] + mb[4 + r] * p[1] + mb[8 + r] * p[2] + mb[12 + r];
        }
        if (ca[3] <= 1e-9 || cb[3] <= 1e-9) continue;      // behind the eye
        const double za = ca[2] / ca[3], zb = cb[2] / cb[3];
        if (za < -1.0 || za > 1.0) continue;               // outside Modo's depth range
        d.ndc = std::max(d.ndc, std::max(std::fabs(ca[0] / ca[3] - cb[0] / cb[3]), std::fabs(ca[1] / ca[3] - cb[1] / cb[3])));
        d.depth = std::max(d.depth, 0.5 * std::fabs(za - zb));
        ++d.points;
    }
    return d;
}

void StateSave::save() {
    glGetIntegerv(GL_CURRENT_PROGRAM, &prog);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &drawFbo);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readFbo);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &arrayBuf);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &active);
    glGetIntegerv(GL_VIEWPORT, viewport);
    glGetIntegerv(GL_SCISSOR_BOX, scissorBox);
    scissor = glIsEnabled(GL_SCISSOR_TEST);
    blend = glIsEnabled(GL_BLEND);
    depthTest = glIsEnabled(GL_DEPTH_TEST);
    cull = glIsEnabled(GL_CULL_FACE);
    stencil = glIsEnabled(GL_STENCIL_TEST);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &depthMask);
    glGetBooleanv(GL_COLOR_WRITEMASK, colorMask);
    glGetIntegerv(GL_DEPTH_FUNC, &depthFunc);
    glGetIntegerv(GL_BLEND_SRC_RGB, &blendSrcRGB);
    glGetIntegerv(GL_BLEND_DST_RGB, &blendDstRGB);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &blendSrcA);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &blendDstA);
    for (int i = 0; i < 12; ++i) {
        glActiveTexture(GLenum(GL_TEXTURE0 + i));
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &tex2D[i]);
        glGetIntegerv(GL_TEXTURE_BINDING_3D, &tex3D[i]);
    }
    glActiveTexture(GLenum(active));
}

void StateSave::restore() const {
    for (int i = 0; i < 12; ++i) {
        glActiveTexture(GLenum(GL_TEXTURE0 + i));
        glBindTexture(GL_TEXTURE_2D, GLuint(tex2D[i]));
        glBindTexture(GL_TEXTURE_3D, GLuint(tex3D[i]));
    }
    glActiveTexture(GLenum(active));
    glUseProgram(GLuint(prog));
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, GLuint(drawFbo));
    glBindFramebuffer(GL_READ_FRAMEBUFFER, GLuint(readFbo));
    glBindVertexArray(GLuint(vao));
    glBindBuffer(GL_ARRAY_BUFFER, GLuint(arrayBuf));
    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
    glScissor(scissorBox[0], scissorBox[1], scissorBox[2], scissorBox[3]);
    if (scissor) glEnable(GL_SCISSOR_TEST); else glDisable(GL_SCISSOR_TEST);
    if (blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
    if (depthTest) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
    if (cull) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
    if (stencil) glEnable(GL_STENCIL_TEST); else glDisable(GL_STENCIL_TEST);
    glDepthMask(depthMask);
    glColorMask(colorMask[0], colorMask[1], colorMask[2], colorMask[3]);
    glDepthFunc(GLenum(depthFunc));
    glBlendFuncSeparate(GLenum(blendSrcRGB), GLenum(blendDstRGB), GLenum(blendSrcA), GLenum(blendDstA));
}

} // namespace qkgl
