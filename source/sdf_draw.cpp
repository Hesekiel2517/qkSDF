// sdf_draw.cpp -- qkSDF: raymarch every solid straight into Modo's viewport
//
// Modo calls pass_draw() of a DrawingOverride in the solid pass of every 3D
// view, with its OpenGL 2.1 context current and its camera matrices loaded
// (same mechanism as qkDeformCache's fast playback).
//
// Performance design
//  1. Per view an offscreen buffer (colour + depth) holds the last raymarch.
//     Modo calls the pass several times per frame and redraws for hover,
//     selection highlights etc.: when neither the camera nor any SDF value
//     changed, the buffer is only copied (with its depth) -- no raymarching.
//  2. Only the screen rectangle of the solids' bounding boxes is marched, and
//     every ray starts and stops at the box.
//  3. Adaptive resolution: if a full-resolution march of this view took
//     longer than the frame budget, changes (dragging, orbiting) are marched
//     at a lower resolution; ~120 ms after the last change a timer refines
//     to full resolution.
//  4. Shapes far from the current surface are skipped through their bounding
//     sphere (exact for union and subtraction, see sdf_glsl.cpp).
//
// Renderers (Mac)
//  - core (default): the march runs in an own OpenGL 4.1 core context into
//    IOSurface-backed textures (colour + depth as R32F); Modo's 2.1 pass only
//    copies them in with gl_FragDepth. Same shaders as for Windows/Linux
//    (GLSL 4.10, translated from the generated 1.20 source).
//  - legacy: everything in Modo's 2.1 context (fallback; qksdf.renderer).
// Core contexts (Windows/Linux views, the Mac's Advanced view): "direct" --
//    march and copy in Modo's own context with core-profile GL, the camera
//    rebuilt from ILxView3D (qkgl.cpp). On the Mac only on request
//    (qksdf.directCore): the Advanced view never shows what is drawn there.
#include "qksdf.hpp"
#include "mesh_sdf.hpp"

#include <lxsdk/lxu_drawover.hpp>
#include <lxsdk/lx_vp.hpp>
#include <lxsdk/lx_select.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lx_io.hpp>
#include <lxsdk/lx_scripts.hpp>
#include <lxsdk/lxu_command.hpp>

#include "qkgl.hpp"
#define QKSDF_CURRENT_CONTEXT() QKGL_CURRENT_CONTEXT()
#if defined(__APPLE__)
#include <OpenGL/CGLIOSurface.h>
#include <IOSurface/IOSurface.h>
#include <CoreFoundation/CoreFoundation.h>
#define QKSDF_CORE_RENDERER 1   // marching in an own GL 4.1 context, shown via IOSurface
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace qksdf {

namespace {

using clk = std::chrono::steady_clock;
double nowSec() { return std::chrono::duration<double>(clk::now().time_since_epoch()).count(); }

// ---------------------------------------------------------------------------
// statistics (qksdf.stats)
// ---------------------------------------------------------------------------
struct Stats {
    long   passes = 0, marches = 0, blits = 0, compiles = 0, compileErrors = 0, refines = 0;
    const char* bail = "";             // why the last pass drew nothing
    const char* renderer = "legacy";   // the one used by the last pass
    double lastMarchMs = 0, lastFullMs = 0, lastScale = 1, lastGatherMs = 0;
    int    lastW = 0, lastH = 0, lastRect[4] = {0, 0, 0, 0}, solids = 0, shapes = 0;
    std::string lastError;
} g_stats;

int countShapes(const Node& n) { if (!n.group) return 1; int c = 0; for (auto& ch : n.children) c += countShapes(ch); return c; }

// ---------------------------------------------------------------------------
// GL helpers
// ---------------------------------------------------------------------------
GLuint compile(GLenum type, const std::string& src, std::string& err) {
    GLuint sh = glCreateShader(type);
    const char* s = src.c_str();
    glShaderSource(sh, 1, &s, nullptr);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096] = {0};
        glGetShaderInfoLog(sh, sizeof(log) - 1, nullptr, log);
        err = log;
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

GLuint link(const std::string& vs, const std::string& fs, std::string& err) {
    GLuint v = compile(GL_VERTEX_SHADER, vs, err);
    if (!v) return 0;
    GLuint f = compile(GL_FRAGMENT_SHADER, fs, err);
    if (!f) { glDeleteShader(v); return 0; }
    GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[4096] = {0};
        glGetProgramInfoLog(p, sizeof(log) - 1, nullptr, log);
        err = log;
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

const char* kQuadVS = "#version 120\nvoid main(){gl_Position=gl_Vertex;}\n";

const char* kBlitFS = R"GLSL(
#version 120
uniform sampler2D uColor;
uniform sampler2D uDepth;
uniform vec4 uVP;
void main(){
  vec2 uv=(gl_FragCoord.xy-uVP.xy)/uVP.zw;
  vec4 c=texture2D(uColor,uv);
  if(c.a<0.5) discard;
  float z=texture2D(uDepth,uv).r;
  if(z>=1.0) discard;
  gl_FragDepth=z;
  gl_FragColor=vec4(c.rgb/max(c.a,1e-3),1.0);
}
)GLSL";

// GLSL 1.20 source of a march shader -> GLSL 4.10 with two outputs (colour,
// depth as a colour value: IOSurfaces cannot be depth attachments)
std::string toCoreFS(std::string src) {
    auto rep = [&src](const std::string& a, const std::string& b) {
        for (size_t p = src.find(a); p != std::string::npos; p = src.find(a, p + b.size())) src.replace(p, a.size(), b);
    };
    rep("#version 120\n", "#version 410\nlayout(location=0) out vec4 qkColor;\nlayout(location=1) out vec4 qkDepth;\n");
    rep("gl_FragDepth=gl_DepthRange.near+gl_DepthRange.diff*(clip.z/clip.w*0.5+0.5);", "qkDepth=vec4(clip.z/clip.w*0.5+0.5);");
    rep("gl_FragColor", "qkColor");
    rep("texture2D(", "texture(");
    rep("texture3D(", "texture(");
    return src;
}

const char* kCoreVS = "#version 410\nconst vec2 P[3]=vec2[3](vec2(-1.0,-1.0),vec2(3.0,-1.0),vec2(-1.0,3.0));\n"
                      "void main(){gl_Position=vec4(P[gl_VertexID],0.0,1.0);}\n";

#ifdef QKSDF_CORE_RENDERER
// legacy-side copy of a core-rendered slot (rectangle textures on IOSurfaces)
const char* kBlitRectFS = R"GLSL(
#version 120
#extension GL_ARB_texture_rectangle : enable
uniform sampler2DRect uColor;
uniform sampler2DRect uDepth;
uniform vec4 uVP;
uniform vec2 uSize;
void main(){
  vec2 uv=(gl_FragCoord.xy-uVP.xy)/uVP.zw*uSize;
  vec4 c=texture2DRect(uColor,uv);
  if(c.a<0.5) discard;
  float z=texture2DRect(uDepth,uv).r;
  if(z>=1.0) discard;
  gl_FragDepth=z;
  gl_FragColor=vec4(c.rgb/max(c.a,1e-3),1.0);
}
)GLSL";

bool g_useCore = true;                 // qksdf.renderer
struct CoreGL { CGLContextObj ctx = nullptr; GLuint vao = 0; bool failed = false; } g_core;
std::vector<GLuint> g_coreGarbageFbo, g_coreGarbageTex;   // core objects of pruned slots
std::vector<IOSurfaceRef> g_coreGarbageSurf;

bool coreReady() {
    if (g_core.ctx) return true;
    if (g_core.failed) return false;
    CGLPixelFormatAttribute attrs[] = {kCGLPFAOpenGLProfile, (CGLPixelFormatAttribute) kCGLOGLPVersion_3_2_Core,
                                       kCGLPFAAccelerated, (CGLPixelFormatAttribute) 0};
    CGLPixelFormatObj pf = nullptr; GLint npf = 0;
    if (CGLChoosePixelFormat(attrs, &pf, &npf) != kCGLNoError || !pf) { g_core.failed = true; fileLog("core renderer: no GL core pixel format"); return false; }
    const CGLError e = CGLCreateContext(pf, nullptr, &g_core.ctx);
    CGLReleasePixelFormat(pf);
    if (e != kCGLNoError || !g_core.ctx) { g_core.failed = true; g_core.ctx = nullptr; fileLog("core renderer: CGLCreateContext failed (%d)", int(e)); return false; }
    CGLContextObj prev = CGLGetCurrentContext();
    CGLSetCurrentContext(g_core.ctx);
    glGenVertexArrays(1, &g_core.vao);
    fileLog("core renderer: GL %s / GLSL %s", (const char*) glGetString(GL_VERSION), (const char*) glGetString(GL_SHADING_LANGUAGE_VERSION));
    CGLSetCurrentContext(prev);
    return true;
}

IOSurfaceRef makeSurface(int w, int h, int bpe, uint32_t fourcc) {
    CFMutableDictionaryRef d = CFDictionaryCreateMutable(nullptr, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    auto put = [d](CFStringRef key, int v) { CFNumberRef n = CFNumberCreate(nullptr, kCFNumberIntType, &v); CFDictionarySetValue(d, key, n); CFRelease(n); };
    put(kIOSurfaceWidth, w);
    put(kIOSurfaceHeight, h);
    put(kIOSurfaceBytesPerElement, bpe);
    // Metal (under Apple's GL) aborts on render targets whose rows are not aligned
    put(kIOSurfaceBytesPerRow, int(IOSurfaceAlignProperty(kIOSurfaceBytesPerRow, size_t(w) * size_t(bpe))));
    put(kIOSurfacePixelFormat, int(fourcc));
    IOSurfaceRef sf = IOSurfaceCreate(d);
    CFRelease(d);
    return sf;
}
#endif

struct MarchProgram {
    GLuint prog = 0;
    GLint  uD = -1, uInvMVP = -1, uMVP = -1, uViewport = -1, uBMin = -1, uBMax = -1, uFoot = -1, uSteps = -1;
    GLint  uM[QKSDF_MAX_MESHES] = {-1, -1, -1, -1, -1, -1, -1, -1};
    GLint  uProg = -1, uCount = -1, uRows = -1;      // interpreter programs
    bool   failed = false;
};

// Mesh grids as 3D textures (one per mesh and GL context)
struct MeshTex { const MeshSdfGrid* grid = nullptr; GLuint tex = 0; };

// One offscreen buffer per (GL context, viewport, solid): changing one solid
// re-marches only that solid; the others are copied from their buffers.
struct Slot {
    void*    ctx = nullptr;
    GLint    vp[4] = {0, 0, 0, 0};
    std::string solid;
    double   lastUsed = 0.0;
    GLuint   fbo = 0, color = 0, depth = 0;
    int      fw = 0, fh = 0;
    uint64_t key = 0;
    bool     valid = false;
    float    scale = 1.0f;
    int      rect[4] = {0, 0, 0, 0};     // drawn rectangle, viewport pixels
    double   lastChange = 0.0;
    double   fullMs = 0.0;               // estimated full-resolution march time
    bool     wantFull = false;           // refine timer: march this view at full resolution
    int      mode = 0;                   // last march: 0 legacy, 1 core + IOSurface, 2 direct (core context)
    GLuint   dFbo = 0, dTexC = 0, dTexD = 0;  // direct: in Modo's core context
    int      dw = 0, dh = 0;
#ifdef QKSDF_CORE_RENDERER
    IOSurfaceRef surfC = nullptr, surfD = nullptr;   // colour BGRA8, depth R32F
    GLuint   cFbo = 0, cTexC = 0, cTexD = 0;         // in the core context
    int      cw = 0, ch = 0;
    GLuint   lTexC = 0, lTexD = 0;                   // the same surfaces in Modo's context
    IOSurfaceRef lBoundC = nullptr, lBoundD = nullptr;
#endif
};

struct CtxState {
    std::map<std::string, MarchProgram> programs;   // by solid signature
    std::map<std::string, MeshTex> meshTex;         // by mesh item ident
    std::map<std::string, std::pair<GLuint, int>> progTex;   // interpreter program per solid (texture, rows)
    GLuint dummy3D = 0;                             // stands in while a grid is being built
    GLuint blit = 0;
    GLint  bColor = -1, bDepth = -1, bVP = -1;
    bool   blitFailed = false;
    bool   core = false;                            // a core-profile context (own or Modo's)
    GLuint vao = 0;                                 // direct: empty VAO for the full-screen triangle
    GLuint blitDirect = 0;                          // direct: copy into Modo's framebuffer
    GLint  dColor = -1, dDepth = -1, dVP = -1;
    bool   blitDirectFailed = false;
    GLuint blitRect = 0;                            // legacy: copy of core-rendered slots
    GLint  rColor = -1, rDepth = -1, rVP = -1, rSize = -1;
    bool   blitRectFailed = false;
};

std::map<void*, CtxState>& contexts() { static std::map<void*, CtxState> m; return m; }
std::vector<Slot>& slots() { static std::vector<Slot> v; return v; }

Slot& slotFor(void* ctx, const GLint vp[4], const std::string& solid) {
    auto& v = slots();
    for (auto& s : v)
        if (s.ctx == ctx && s.solid == solid && std::memcmp(s.vp, vp, sizeof(s.vp)) == 0) return s;
    Slot s; s.ctx = ctx; std::memcpy(s.vp, vp, sizeof(s.vp)); s.solid = solid;
    v.push_back(s);
    return v.back();
}

// Buffers of views or solids not drawn for a while (closed viewport, deleted
// solid): freed when their context is current again.
void pruneSlots(void* ctx, double now) {
    auto& v = slots();
    for (size_t i = 0; i < v.size();) {
        Slot& s = v[i];
        if (s.ctx == ctx && now - s.lastUsed > 10.0) {
            if (s.fbo) { glDeleteFramebuffersEXT(1, &s.fbo); glDeleteTextures(1, &s.color); glDeleteTextures(1, &s.depth); }
            if (s.dFbo) { glDeleteFramebuffers(1, &s.dFbo); glDeleteTextures(1, &s.dTexC); glDeleteTextures(1, &s.dTexD); }
#ifdef QKSDF_CORE_RENDERER
            if (s.lTexC) { glDeleteTextures(1, &s.lTexC); glDeleteTextures(1, &s.lTexD); }
            if (s.cFbo) { g_coreGarbageFbo.push_back(s.cFbo); g_coreGarbageTex.push_back(s.cTexC); g_coreGarbageTex.push_back(s.cTexD); }
            if (s.surfC) { g_coreGarbageSurf.push_back(s.surfC); g_coreGarbageSurf.push_back(s.surfD); }
#endif
            v.erase(v.begin() + long(i));
        } else ++i;
    }
}

bool ensureTarget(Slot& s, int w, int h) {
    if (s.fbo && s.fw == w && s.fh == h) return true;
    if (s.fbo) { glDeleteFramebuffersEXT(1, &s.fbo); glDeleteTextures(1, &s.color); glDeleteTextures(1, &s.depth); s.fbo = s.color = s.depth = 0; }
    glGenTextures(1, &s.color);
    glBindTexture(GL_TEXTURE_2D, s.color);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenTextures(1, &s.depth);
    glBindTexture(GL_TEXTURE_2D, s.depth);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glTexParameteri(GL_TEXTURE_2D, GL_DEPTH_TEXTURE_MODE, GL_LUMINANCE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, w, h, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glBindTexture(GL_TEXTURE_2D, 0);

    glGenFramebuffersEXT(1, &s.fbo);
    glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, s.fbo);
    glFramebufferTexture2DEXT(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT, GL_TEXTURE_2D, s.color, 0);
    glFramebufferTexture2DEXT(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT, GL_TEXTURE_2D, s.depth, 0);
    const GLenum st = glCheckFramebufferStatusEXT(GL_FRAMEBUFFER_EXT);
    if (st != GL_FRAMEBUFFER_COMPLETE_EXT) {
        g_stats.lastError = "framebuffer incomplete";
        fileLog("framebuffer incomplete: 0x%x (%dx%d)", st, w, h);
        return false;
    }
    s.fw = w; s.fh = h;
    return true;
}

#ifdef QKSDF_CORE_RENDERER
// core context current: colour + depth surfaces of a slot, as an FBO
bool ensureTargetCore(Slot& s, int w, int h) {
    if (s.cFbo && s.cw == w && s.ch == h) return true;
    if (s.surfC) { g_coreGarbageSurf.push_back(s.surfC); g_coreGarbageSurf.push_back(s.surfD); s.surfC = s.surfD = nullptr; }
    s.surfC = makeSurface(w, h, 4, 'BGRA');
    s.surfD = makeSurface(w, h, 4, 'L00f');   // kCVPixelFormatType_OneComponent32Float
    if (!s.surfC || !s.surfD) { g_stats.lastError = "IOSurfaceCreate failed"; return false; }
    if (!s.cTexC) glGenTextures(1, &s.cTexC);
    if (!s.cTexD) glGenTextures(1, &s.cTexD);
    glBindTexture(GL_TEXTURE_RECTANGLE_ARB, s.cTexC);
    const CGLError e1 = CGLTexImageIOSurface2D(g_core.ctx, GL_TEXTURE_RECTANGLE_ARB, GL_RGBA, w, h, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, s.surfC, 0);
    glBindTexture(GL_TEXTURE_RECTANGLE_ARB, s.cTexD);
    const CGLError e2 = CGLTexImageIOSurface2D(g_core.ctx, GL_TEXTURE_RECTANGLE_ARB, GL_R32F, w, h, GL_RED, GL_FLOAT, s.surfD, 0);
    glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
    if (!s.cFbo) glGenFramebuffers(1, &s.cFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s.cFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_RECTANGLE_ARB, s.cTexC, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_RECTANGLE_ARB, s.cTexD, 0);
    const GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (e1 != kCGLNoError || e2 != kCGLNoError || st != GL_FRAMEBUFFER_COMPLETE) {
        g_stats.lastError = "core target incomplete";
        fileLog("core target: bind %d %d, status 0x%x (%dx%d)", int(e1), int(e2), st, w, h);
        return false;
    }
    s.cw = w; s.ch = h;
    return true;
}

bool ensureBlitRect(CtxState& cs) {
    if (cs.blitRect) return true;
    if (cs.blitRectFailed) return false;
    std::string err;
    cs.blitRect = link(kQuadVS, kBlitRectFS, err);
    if (!cs.blitRect) { cs.blitRectFailed = true; fileLog("rect blit shader failed: %s", err.c_str()); return false; }
    cs.rColor = glGetUniformLocation(cs.blitRect, "uColor");
    cs.rDepth = glGetUniformLocation(cs.blitRect, "uDepth");
    cs.rVP    = glGetUniformLocation(cs.blitRect, "uVP");
    cs.rSize  = glGetUniformLocation(cs.blitRect, "uSize");
    return true;
}
#endif

// direct (Modo's core context): colour + depth (R32F) textures of a slot
bool ensureTargetDirect(Slot& s, int w, int h) {
    if (s.dFbo && s.dw == w && s.dh == h) return true;
    if (!s.dTexC) glGenTextures(1, &s.dTexC);
    if (!s.dTexD) glGenTextures(1, &s.dTexD);
    glBindTexture(GL_TEXTURE_2D, s.dTexC);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D, s.dTexD);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, w, h, 0, GL_RED, GL_FLOAT, nullptr);
    glBindTexture(GL_TEXTURE_2D, 0);
    if (!s.dFbo) glGenFramebuffers(1, &s.dFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s.dFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s.dTexC, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, s.dTexD, 0);
    const GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        g_stats.lastError = "direct target incomplete";
        fileLog("direct target incomplete: 0x%x (%dx%d)", st, w, h);
        return false;
    }
    s.dw = w; s.dh = h;
    return true;
}

const char* kBlitDirectFS = R"GLSL(#version 410
uniform sampler2D uColor;
uniform sampler2D uDepth;
uniform vec4 uVP;
out vec4 oColor;
void main(){
  vec2 uv=(gl_FragCoord.xy-uVP.xy)/uVP.zw;
  vec4 c=texture(uColor,uv);
  if(c.a<0.5) discard;
  float z=texture(uDepth,uv).r;
  if(z>=1.0) discard;
  gl_FragDepth=z;
  oColor=vec4(c.rgb/max(c.a,1e-3),1.0);
}
)GLSL";

bool ensureBlitDirect(CtxState& cs) {
    if (cs.blitDirect) return true;
    if (cs.blitDirectFailed) return false;
    std::string err;
    cs.blitDirect = link(kCoreVS, kBlitDirectFS, err);
    if (!cs.blitDirect) { cs.blitDirectFailed = true; fileLog("direct blit shader failed: %s", err.c_str()); return false; }
    cs.dColor = glGetUniformLocation(cs.blitDirect, "uColor");
    cs.dDepth = glGetUniformLocation(cs.blitDirect, "uDepth");
    cs.dVP    = glGetUniformLocation(cs.blitDirect, "uVP");
    return true;
}

MarchProgram& programFor(CtxState& cs, const Solid& solid) {
    MarchProgram& mp = cs.programs[solid.signature];
    if (mp.prog || mp.failed) return mp;
    const std::string fs = cs.core ? toCoreFS(buildFragmentShader(solid)) : buildFragmentShader(solid);
    std::string err;
    const auto t0 = clk::now();
    mp.prog = link(cs.core ? kCoreVS : kQuadVS, fs, err);
    const double ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
    ++g_stats.compiles;
    if (!mp.prog) {
        mp.failed = true;
        ++g_stats.compileErrors;
        g_stats.lastError = err;
        char path[256];
        std::snprintf(path, sizeof(path), "/tmp/qksdf_failed_%ld.glsl", g_stats.compileErrors);
        if (FILE* f = std::fopen(path, "w")) { std::fputs(fs.c_str(), f); std::fclose(f); }
        fileLog("shader compile FAILED (%s): %s", path, err.c_str());
        logError("qkSDF: shader compile failed, see %s", path);
        return mp;
    }
    fileLog("compiled solid %s (%s): %zu bytes GLSL, %.1f ms, signature %s", solid.ident.c_str(), cs.core ? "core 4.10" : "legacy 1.20", fs.size(), ms, solid.signature.c_str());
    mp.uD        = glGetUniformLocation(mp.prog, "uD");
    mp.uInvMVP   = glGetUniformLocation(mp.prog, "uInvMVP");
    mp.uMVP      = glGetUniformLocation(mp.prog, "uMVP");
    mp.uViewport = glGetUniformLocation(mp.prog, "uViewport");
    mp.uBMin     = glGetUniformLocation(mp.prog, "uBMin");
    mp.uBMax     = glGetUniformLocation(mp.prog, "uBMax");
    mp.uFoot     = glGetUniformLocation(mp.prog, "uFoot");
    mp.uSteps    = glGetUniformLocation(mp.prog, "uSteps");
    for (int m = 0; m < QKSDF_MAX_MESHES; ++m) {
        char nm[8]; std::snprintf(nm, sizeof(nm), "uM%d", m);
        mp.uM[m] = glGetUniformLocation(mp.prog, nm);
    }
    mp.uProg  = glGetUniformLocation(mp.prog, "uProg");
    mp.uCount = glGetUniformLocation(mp.prog, "uCount");
    mp.uRows  = glGetUniformLocation(mp.prog, "uRows");
    return mp;
}

void setup3D(GLuint tex) {
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
}

// Texture of a mesh shape's grid in this context; uploads a new grid once.
GLuint meshTexture(CtxState& cs, const Node& n) {
    if (!n.field) {
        if (!cs.dummy3D) {
            const float one = 1.0e3f;
            glGenTextures(1, &cs.dummy3D);
            setup3D(cs.dummy3D);
            if (cs.core) glTexImage3D(GL_TEXTURE_3D, 0, GL_R16F, 1, 1, 1, 0, GL_RED, GL_FLOAT, &one);
            else glTexImage3D(GL_TEXTURE_3D, 0, GL_LUMINANCE16F_ARB, 1, 1, 1, 0, GL_LUMINANCE, GL_FLOAT, &one);
        }
        return cs.dummy3D;
    }
    MeshTex& mt = cs.meshTex[n.meshIdent];
    if (mt.tex && mt.grid == n.field.get()) return mt.tex;
    if (!mt.tex) glGenTextures(1, &mt.tex);
    setup3D(mt.tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    const MeshSdfGrid& g = *n.field;
    while (glGetError() != GL_NO_ERROR) {}   // errors left by others are not ours
    const auto t0 = clk::now();
    if (cs.core) glTexImage3D(GL_TEXTURE_3D, 0, GL_R16F, g.n[0], g.n[1], g.n[2], 0, GL_RED, GL_FLOAT, g.d.data());
    else glTexImage3D(GL_TEXTURE_3D, 0, GL_LUMINANCE16F_ARB, g.n[0], g.n[1], g.n[2], 0, GL_LUMINANCE, GL_FLOAT, g.d.data());
    const GLenum err = glGetError();
    mt.grid = n.field.get();
    fileLog("mesh texture %s: %dx%dx%d uploaded in %.1f ms%s", n.meshIdent.c_str(), g.n[0], g.n[1], g.n[2],
            std::chrono::duration<double, std::milli>(clk::now() - t0).count(), err ? " (GL error)" : "");
    return mt.tex;
}

bool ensureBlit(CtxState& cs) {
    if (cs.blit) return true;
    if (cs.blitFailed) return false;
    std::string err;
    cs.blit = link(kQuadVS, kBlitFS, err);
    if (!cs.blit) { cs.blitFailed = true; fileLog("blit shader failed: %s", err.c_str()); return false; }
    cs.bColor = glGetUniformLocation(cs.blit, "uColor");
    cs.bDepth = glGetUniformLocation(cs.blit, "uDepth");
    cs.bVP    = glGetUniformLocation(cs.blit, "uVP");
    return true;
}

// ---------------------------------------------------------------------------
// matrices (column-major doubles, GL convention)
// ---------------------------------------------------------------------------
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
void unproject(const double inv[16], double x, double y, double z, double o[3]) {
    double v[4];
    for (int r = 0; r < 4; ++r) v[r] = inv[r] * x + inv[4 + r] * y + inv[8 + r] * z + inv[12 + r];
    for (int k = 0; k < 3; ++k) o[k] = v[k] / v[3];
}
double dist3(const double a[3], const double b[3]) { return std::sqrt((a[0]-b[0])*(a[0]-b[0]) + (a[1]-b[1])*(a[1]-b[1]) + (a[2]-b[2])*(a[2]-b[2])); }

// Screen rectangle (viewport pixels) of all solids; false = nothing visible.
bool screenRect(const std::vector<Solid>& solids, const double mvp[16], const GLint vp[4], int rect[4]) {
    double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
    bool full = false;
    for (auto& s : solids) {
        for (int i = 0; i < 8; ++i) {
            const double p[3] = {(i & 1) ? s.bmax[0] : s.bmin[0], (i & 2) ? s.bmax[1] : s.bmin[1], (i & 4) ? s.bmax[2] : s.bmin[2]};
            double c[4];
            for (int r = 0; r < 4; ++r) c[r] = mvp[r] * p[0] + mvp[4 + r] * p[1] + mvp[8 + r] * p[2] + mvp[12 + r];
            if (c[3] <= 1e-9) { full = true; break; }
            const double nx = c[0] / c[3], ny = c[1] / c[3];
            x0 = std::min(x0, nx); x1 = std::max(x1, nx); y0 = std::min(y0, ny); y1 = std::max(y1, ny);
        }
        if (full) break;
    }
    if (full) { rect[0] = 0; rect[1] = 0; rect[2] = vp[2]; rect[3] = vp[3]; return true; }
    if (x1 < -1 || x0 > 1 || y1 < -1 || y0 > 1) return false;
    const int px0 = std::max(0, int(std::floor((x0 * 0.5 + 0.5) * vp[2])) - 2);
    const int py0 = std::max(0, int(std::floor((y0 * 0.5 + 0.5) * vp[3])) - 2);
    const int px1 = std::min(int(vp[2]), int(std::ceil((x1 * 0.5 + 0.5) * vp[2])) + 2);
    const int py1 = std::min(int(vp[3]), int(std::ceil((y1 * 0.5 + 0.5) * vp[3])) + 2);
    if (px1 <= px0 || py1 <= py0) return false;
    rect[0] = px0; rect[1] = py0; rect[2] = px1 - px0; rect[3] = py1 - py0;
    return true;
}

bool screenRectOne(const Solid& s, const double mvp[16], const GLint vp[4], int rect[4]) {
    std::vector<Solid> one;
    one.reserve(1);
    Solid b;                       // bounds only: cheap copy
    std::memcpy(b.bmin, s.bmin, sizeof(b.bmin));
    std::memcpy(b.bmax, s.bmax, sizeof(b.bmax));
    one.push_back(b);
    return screenRect(one, mvp, vp, rect);
}

void quad() {
    glBegin(GL_QUADS);
    glVertex4f(-1.f, -1.f, 0.f, 1.f); glVertex4f(1.f, -1.f, 0.f, 1.f);
    glVertex4f(1.f, 1.f, 0.f, 1.f);   glVertex4f(-1.f, 1.f, 0.f, 1.f);
    glEnd();
}

// ---------------------------------------------------------------------------
// refinement timer
// ---------------------------------------------------------------------------
bool g_refineArmed = false;
bool g_camLog = false;                 // qksdf.cameraLog
bool g_camCheck = false;               // qksdf.cameraCheck
#if defined(__APPLE__)
bool g_directCore = false;             // Mac: only the Advanced view is core, and it shows nothing
#else
bool g_directCore = true;              // Windows/Linux: Modo's views are core contexts
#endif
void armRefine(int ms);

class CRefine : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CRefine() { AddInterface(new CLxIfc_Visitor<CRefine>); }
    LxResult vis_Evaluate() override {
        g_refineArmed = false;
        bool pending = false;
        const double now = nowSec();
        for (auto& s : slots()) if (s.valid && s.scale < 1.0f && !s.wantFull) {
            if (now - s.lastChange >= 0.11) { s.wantFull = true; ++g_stats.refines; }
            else pending = true;
        }
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
        if (pending) armRefine(60);
        return LXe_OK;
    }
};

void armRefine(int ms) {
    if (g_refineArmed) return;
    static CRefine* v = new CRefine;
    CLxUser_PlatformService pf;
    g_refineArmed = LXx_OK(pf.TimerStart((ILxUnknownID) *v, ms, LXfUSERIDLE_MOUSE_BUTTONS_UP));
}

// ---------------------------------------------------------------------------
// the pass
// ---------------------------------------------------------------------------
class CDrawOverride : public CLxDrawingOverride {
public:
    void pass_draw() override {
        if (!glGetString(GL_VERSION)) return;
        CLxUser_Scene& scene = pass_scene();
        if (!scene.test()) return;
        ++g_stats.passes;

        const auto tg = clk::now();
        CLxUser_SelectionService sel;
        CLxUser_ChannelRead chan;
        if (!chan.from(scene, sel.GetTime())) return;
        std::vector<Solid> solids;
        gatherSolids(scene, chan, solids);
        g_stats.lastGatherMs = std::chrono::duration<double, std::milli>(clk::now() - tg).count();
        if (solids.empty()) return;

        void* ctx = QKSDF_CURRENT_CONTEXT();
        CtxState& cs = contexts()[ctx];

        double mv[16], pr[16], mvp[16], inv[16];
        GLint vp[4];
        while (glGetError() != GL_NO_ERROR) {}
        glGetDoublev(GL_MODELVIEW_MATRIX, mv);
        glGetDoublev(GL_PROJECTION_MATRIX, pr);
        glGetIntegerv(GL_VIEWPORT, vp);
        const GLenum matErr = glGetError();
        {
            // diagnostics, once per context and viewport style: what kind of pass is this?
            CLxUser_View3D& v3 = pass_view();
            const int style = v3.test() ? v3.Style(LXi_VPSTYLE_SHADE) : -1;
            static std::map<std::pair<void*, int>, bool> seen;
            if (!seen[{ctx, style}]) {
                seen[{ctx, style}] = true;
                GLint prog = 0, fbo = 0, mask = 0;
                glGetIntegerv(GL_CURRENT_PROGRAM, &prog);
                glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT, &fbo);
#ifdef GL_CONTEXT_PROFILE_MASK
                glGetIntegerv(GL_CONTEXT_PROFILE_MASK, &mask);
#endif
                while (glGetError() != GL_NO_ERROR) {}
                fileLog("pass ctx %p style %d: GL %s / GLSL %s, profile 0x%x, matrix err 0x%x, viewport %d %d %d %d, program %d, fbo %d, "
                        "mv diag %.3g %.3g %.3g %.3g, pr diag %.3g %.3g %.3g %.3g",
                        ctx, style, (const char*) glGetString(GL_VERSION), (const char*) glGetString(GL_SHADING_LANGUAGE_VERSION),
                        mask, matErr, vp[0], vp[1], vp[2], vp[3], prog, fbo, mv[0], mv[5], mv[10], mv[15], pr[0], pr[5], pr[10], pr[15]);
                // depth attachment of the target (core: is it a texture we could sample?)
                if (fbo) {
                    GLint t = 0, n = 0;
                    glGetFramebufferAttachmentParameterivEXT(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE_EXT, &t);
                    glGetFramebufferAttachmentParameterivEXT(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME_EXT, &n);
                    const GLenum e = glGetError();
                    fileLog("  depth attachment: type 0x%x name %d (err 0x%x)", t, n, e);
                    while (glGetError() != GL_NO_ERROR) {}
                }
            }
        }
        if (g_camLog && !matErr) {
            // camera study: the view's own description next to Modo's GL matrices
            CLxUser_View3D& v3 = pass_view();
            if (v3.test()) {
                LXtMatrix M; LXtVector c = {0, 0, 0}, dir = {0, 0, 0}, axis = {0, 0, 0}, hpb = {0, 0, 0};
                v3.Matrix(M, 0); v3.Center(c); v3.Angles(hpb);
                const double dist = v3.EyeVector(c, dir);
                int cam = -1; const int ax = v3.Axis(&cam, axis);
                int bx = 0, by = 0, bw = 0, bh = 0; v3.Bounds(&bx, &by, &bw, &bh);
                char buf[2048];
                std::snprintf(buf, sizeof(buf), "CAM {\"M\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f],\"center\":[%.6f,%.6f,%.6f],\"hpb\":[%.6f,%.6f,%.6f],"
                              "\"dist\":%.6f,\"dir\":[%.6f,%.6f,%.6f],\"pixel\":%.9g,\"cam\":%d,\"axisret\":%d,\"axis\":[%.4f,%.4f,%.4f],\"bounds\":[%d,%d,%d,%d],\"vp\":[%d,%d,%d,%d],"
                              "\"pr\":[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g],\"mv\":[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g]}",
                              M[0][0], M[0][1], M[0][2], M[1][0], M[1][1], M[1][2], M[2][0], M[2][1], M[2][2], c[0], c[1], c[2], hpb[0], hpb[1], hpb[2],
                              dist, dir[0], dir[1], dir[2], v3.PixelSize(), cam, ax, axis[0], axis[1], axis[2], bx, by, bw, bh, vp[0], vp[1], vp[2], vp[3],
                              pr[0], pr[1], pr[2], pr[3], pr[4], pr[5], pr[6], pr[7], pr[8], pr[9], pr[10], pr[11], pr[12], pr[13], pr[14], pr[15],
                              mv[0], mv[1], mv[2], mv[3], mv[4], mv[5], mv[6], mv[7], mv[8], mv[9], mv[10], mv[11], mv[12], mv[13], mv[14], mv[15]);
                static std::string last;
                if (last != buf) { last = buf; fileLog("%s", buf); }
            }
        }
        if (vp[2] < 4 || vp[3] < 4) { g_stats.bail = "viewport"; return; }
        // core context (Windows/Linux views, the Mac's Advanced view): no matrix
        // stack -- the camera is rebuilt from the view (qkgl.cpp)
        const bool direct = matErr != GL_NO_ERROR;
        if (direct) {
            if (!g_directCore) {
                g_stats.bail = "core context (Mac Advanced view: what is drawn there is never shown; qksdf.directCore to test)";
                return;
            }
            if (!qkgl::load()) { g_stats.bail = "GL entry points missing"; return; }
            qkgl::Camera cam;
            if (!qkgl::cameraFromView(pass_view(), vp[2], vp[3], cam)) { g_stats.bail = "camera from view failed"; return; }
            std::memcpy(mv, cam.view, sizeof(mv));
            std::memcpy(pr, cam.proj, sizeof(pr));
        } else if (g_camCheck) {
            // the rebuilt camera against Modo's own matrices of this view
            qkgl::Camera gl, rec;
            if (qkgl::cameraFromGL(gl) && qkgl::cameraFromView(pass_view(), vp[2], vp[3], rec)) {
                std::vector<double> pts;
                for (auto& so : solids)
                    for (int i = 0; i < 9; ++i) {
                        if (i == 8) { for (int k = 0; k < 3; ++k) pts.push_back(0.5 * (so.bmin[k] + so.bmax[k])); continue; }
                        pts.push_back((i & 1) ? so.bmax[0] : so.bmin[0]); pts.push_back((i & 2) ? so.bmax[1] : so.bmin[1]); pts.push_back((i & 4) ? so.bmax[2] : so.bmin[2]);
                    }
                const qkgl::Diff d = qkgl::compare(gl, rec, pts.data(), int(pts.size() / 3));
                char buf[256];
                std::snprintf(buf, sizeof(buf), "camera check: view kind %d (%s), %d points, max ndc diff %.2e (%.3f px), max depth diff %.2e",
                              rec.kind, rec.ortho ? "ortho" : "perspective", d.points, d.ndc, d.ndc * 0.5 * std::max(vp[2], vp[3]), d.depth);
                static std::string last;
                if (last != buf) { last = buf; fileLog("%s", buf); }
            }
        }
        mul(pr, mv, mvp);
        if (!invert(mvp, inv)) { g_stats.bail = "matrix"; return; }

        // per solid: visible rectangle, key (camera, view, values), buffer
        struct Item { const Solid* s; Slot* slot; int rect[4]; uint64_t key; bool changed; };
        std::vector<Item> items;
        const double now = nowSec();
        for (auto& s : solids) {
            Item it;
            it.s = &s;
            if (!screenRectOne(s, mvp, vp, it.rect)) continue;
            uint64_t key = 1469598103934665603ull;
            auto mix = [&key](const void* p, size_t n) { const uint8_t* b = (const uint8_t*) p; for (size_t i = 0; i < n; ++i) key = (key ^ b[i]) * 1099511628211ull; };
            mix(mvp, sizeof(mvp));
            mix(vp, sizeof(vp));
            mix(&s.valueHash, sizeof(s.valueHash));
            it.key = key;
            it.slot = &slotFor(ctx, vp, s.ident);
            it.slot->lastUsed = now;
            it.changed = !it.slot->valid || it.slot->key != key;
            items.push_back(it);
        }
        if (items.empty()) { g_stats.bail = "off screen"; return; }
        g_stats.bail = "";

        // resolution for the changed solids: all of them together within budget
        const double budgetMs = 14.0;
        double estimate = 0.0;
        float interact = 1.0f;
        bool allKnown = true;
        for (auto& it : items) if (it.changed) {
            if (!it.slot->valid) allKnown = false;
            estimate += it.slot->fullMs;
            interact = std::min(interact, it.s->interactScale);
        }
        float scale = 1.0f;
        if (allKnown && estimate > budgetMs) {
            scale = float(std::max<double>(interact * 0.5, std::min<double>(interact, std::sqrt(budgetMs / estimate))));
            scale = std::max(0.2f, std::min(1.0f, scale));
        }

        // which renderer: the own GL 4.1 context (Mac), else Modo's 2.1 context
        bool core = false;
#ifdef QKSDF_CORE_RENDERER
        core = !direct && g_useCore && coreReady();
#endif
        g_stats.renderer = direct ? "direct core (camera from view)" : core ? "core 4.1 + IOSurface" : "legacy 2.1";

        // decides whether a slot needs a march (and at what scale), then marches
        bool armed = false;
        auto update = [&](CtxState& mcs, Item& it, int mode, GLint prevFbo) -> bool {
            Slot& slot = *it.slot;
            const bool other = slot.valid && slot.mode != mode;   // renderer switched
            bool ok = true;
            if (!it.changed && !other && slot.wantFull) {
                slot.wantFull = false;
                ok = march(mcs, slot, *it.s, mvp, inv, vp, it.rect, 1.0f, prevFbo, mode);
            } else if (it.changed || other) {
                slot.wantFull = false;
                const float sc = (slot.valid && !other) ? scale : 1.0f;    // a new solid starts sharp
                ok = march(mcs, slot, *it.s, mvp, inv, vp, it.rect, sc, prevFbo, mode);
                slot.key = it.key;
                slot.lastChange = now;
                if (ok && sc < 1.0f && !armed) { armRefine(120); armed = true; }
            }
            return ok;
        };
        std::vector<char> legacyToo(items.size(), core ? 0 : 1);

        if (direct) {
            // Modo's own core context: march and copy with core-profile GL only
            qkgl::StateSave st;
            st.save();
            cs.core = true;
            if (!cs.vao) glGenVertexArrays(1, &cs.vao);
            for (auto& it : items) {
                const bool ok = update(cs, it, 2, st.drawFbo);
                if (ok && it.slot->valid) blitDirect(cs, *it.slot, vp, st.drawFbo);
            }
            g_stats.solids = int(items.size());
            st.restore();
            pruneSlots(ctx, now);
            const GLenum e = glGetError();
            if (e != GL_NO_ERROR) { char b[64]; std::snprintf(b, sizeof(b), "GL error 0x%x in the direct pass", e); g_stats.lastError = b; }
            return;
        }

#ifdef QKSDF_CORE_RENDERER
        if (core) {
            // phase 1, own context: march what changed into the IOSurfaces
            CGLContextObj modo = CGLGetCurrentContext();
            CGLSetCurrentContext(g_core.ctx);
            CtxState& ccs = contexts()[(void*) g_core.ctx];
            ccs.core = true;
            if (!g_coreGarbageFbo.empty()) { glDeleteFramebuffers(GLsizei(g_coreGarbageFbo.size()), g_coreGarbageFbo.data()); g_coreGarbageFbo.clear(); }
            if (!g_coreGarbageTex.empty()) { glDeleteTextures(GLsizei(g_coreGarbageTex.size()), g_coreGarbageTex.data()); g_coreGarbageTex.clear(); }
            for (IOSurfaceRef sf : g_coreGarbageSurf) CFRelease(sf);
            g_coreGarbageSurf.clear();
            for (size_t i = 0; i < items.size(); ++i) {
                if (update(ccs, items[i], 1, 0)) continue;
                // no core shader for this solid (compile error): the legacy renderer takes it
                const MarchProgram& mp = ccs.programs[items[i].s->signature];
                if (mp.failed) legacyToo[i] = 1;
            }
            glFlush();   // the surfaces are read by Modo's context next
            CGLSetCurrentContext(modo);
        }
#endif

        // phase 2, Modo's context: legacy marches (if any) and the copies
        GLint prevProg = 0, prevFbo = 0, prevActive = 0, prevTex0 = 0, prevTex1 = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &prevProg);
        glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT, &prevFbo);
        glGetIntegerv(GL_ACTIVE_TEXTURE, &prevActive);
        glActiveTexture(GL_TEXTURE0); glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex0);
        glActiveTexture(GL_TEXTURE1); glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex1);
        GLint prev3D[QKSDF_MAX_MESHES], prevTex10 = 0, prevRect0 = 0, prevRect1 = 0;
        for (int m = 0; m < QKSDF_MAX_MESHES; ++m) { glActiveTexture(GLenum(GL_TEXTURE2 + m)); glGetIntegerv(GL_TEXTURE_BINDING_3D, &prev3D[m]); }
        glActiveTexture(GL_TEXTURE10); glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex10);
        glActiveTexture(GL_TEXTURE0); glGetIntegerv(GL_TEXTURE_BINDING_RECTANGLE_ARB, &prevRect0);
        glActiveTexture(GL_TEXTURE1); glGetIntegerv(GL_TEXTURE_BINDING_RECTANGLE_ARB, &prevRect1);
        glActiveTexture(GL_TEXTURE0);
        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);
        glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
        glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();

        for (size_t i = 0; i < items.size(); ++i) {
            Slot& slot = *items[i].slot;
            bool ok = true;
            if (legacyToo[i]) ok = update(cs, items[i], 0, prevFbo);
            if (ok && slot.valid) blit(cs, slot, vp);
        }
        g_stats.solids = int(items.size());
        pruneSlots(ctx, now);

        glMatrixMode(GL_PROJECTION); glPopMatrix();
        glMatrixMode(GL_MODELVIEW);  glPopMatrix();
        glPopClientAttrib();
        glPopAttrib();
        for (int m = 0; m < QKSDF_MAX_MESHES; ++m) { glActiveTexture(GLenum(GL_TEXTURE2 + m)); glBindTexture(GL_TEXTURE_3D, GLuint(prev3D[m])); }
        glActiveTexture(GL_TEXTURE10); glBindTexture(GL_TEXTURE_2D, GLuint(prevTex10));
        glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, GLuint(prevRect1)); glBindTexture(GL_TEXTURE_2D, GLuint(prevTex1));
        glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, GLuint(prevRect0)); glBindTexture(GL_TEXTURE_2D, GLuint(prevTex0));
        glActiveTexture(GLenum(prevActive));
        glUseProgram(GLuint(prevProg));
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, GLuint(prevFbo));
    }

private:
    // mode: 0 legacy (Modo's 2.1 context), 1 core + IOSurface (own context),
    //       2 direct (Modo's core context)
    bool march(CtxState& cs, Slot& slot, const Solid& s, const double mvp[16], const double inv[16],
               const GLint vp[4], const int rect[4], float scale, GLint prevFbo, int mode) {
        const bool core = mode != 0;
        const int fw = std::max(4, int(std::ceil(vp[2] * scale)));
        const int fh = std::max(4, int(std::ceil(vp[3] * scale)));
        const auto t0 = clk::now();
        auto unbind = [&]() {
            if (mode == 1) glBindFramebuffer(GL_FRAMEBUFFER, 0);
            else if (mode == 2) { glBindFramebuffer(GL_FRAMEBUFFER, GLuint(prevFbo)); glViewport(vp[0], vp[1], vp[2], vp[3]); }
            else { glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, GLuint(prevFbo)); glViewport(vp[0], vp[1], vp[2], vp[3]); }
        };
        if (core) {
            bool tgt = false;
            if (mode == 2) tgt = ensureTargetDirect(slot, fw, fh);
#ifdef QKSDF_CORE_RENDERER
            else tgt = ensureTargetCore(slot, fw, fh);
#endif
            if (!tgt) { unbind(); slot.valid = false; return false; }
#ifdef QKSDF_CORE_RENDERER
            glBindFramebuffer(GL_FRAMEBUFFER, mode == 2 ? slot.dFbo : slot.cFbo);
#else
            glBindFramebuffer(GL_FRAMEBUFFER, slot.dFbo);
#endif
            const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
            glDrawBuffers(2, bufs);
            glViewport(0, 0, fw, fh);
            glDisable(GL_SCISSOR_TEST);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            const GLfloat zero[4] = {0, 0, 0, 0}, far1[4] = {1, 1, 1, 1};
            glClearBufferfv(GL_COLOR, 0, zero);
            glClearBufferfv(GL_COLOR, 1, far1);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);
            glDisable(GL_CULL_FACE);
            glDisable(GL_STENCIL_TEST);
            glDepthMask(GL_TRUE);
        } else {
        if (!ensureTarget(slot, fw, fh)) { unbind(); slot.valid = false; return false; }
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, slot.fbo);
        glViewport(0, 0, fw, fh);
        glDisable(GL_SCISSOR_TEST);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glDepthMask(GL_TRUE);
        glClearColor(0, 0, 0, 0);
        glClearDepth(1.0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_BLEND);
        glDisable(GL_LIGHTING);
        glDisable(GL_CULL_FACE);
        glDisable(GL_TEXTURE_2D);
        glDisable(GL_ALPHA_TEST);
        glDisable(GL_STENCIL_TEST);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        }
        const int sx = int(std::floor(rect[0] * scale)), sy = int(std::floor(rect[1] * scale));
        const int sw = std::min(fw - sx, int(std::ceil(rect[2] * scale)) + 1), sh = std::min(fh - sy, int(std::ceil(rect[3] * scale)) + 1);
        glEnable(GL_SCISSOR_TEST);
        glScissor(sx, sy, sw, sh);

        // ray through the view centre: footprint of one pixel at the near
        // plane and its growth with distance (works for ortho and perspective)
        double a0[3], a1[3], b0[3], b1[3];
        const double dy = 2.0 / fh;
        unproject(inv, 0, 0, -1, a0); unproject(inv, 0, dy, -1, a1);
        unproject(inv, 0, 0, 0, b0);  unproject(inv, 0, dy, 0, b1);
        const double fn = dist3(a0, a1), fm = dist3(b0, b1), L = std::max(1e-12, dist3(a0, b0));
        const float foot[2] = {float(fn), float((fm - fn) / L)};

        float fm1[16], fi[16];
        for (int i = 0; i < 16; ++i) { fm1[i] = float(mvp[i]); fi[i] = float(inv[i]); }
        std::vector<float> u;
        int shapes = 0;
        const long compilesBefore = g_stats.compiles;
        {
            MarchProgram& mp = programFor(cs, s);
            if (!mp.prog) { unbind(); slot.valid = false; return false; }
            glUseProgram(mp.prog);
            std::vector<const Node*> meshes;
            collectMeshNodes(s.root, meshes);
            for (int m = 0; m < int(meshes.size()) && m < QKSDF_MAX_MESHES; ++m) {
                glActiveTexture(GLenum(GL_TEXTURE2 + m));
                glBindTexture(GL_TEXTURE_3D, meshTexture(cs, *meshes[m]));
                if (mp.uM[m] >= 0) glUniform1i(mp.uM[m], 2 + m);
            }
            glActiveTexture(GL_TEXTURE0);
            packUniforms(s, u);
            if (useInterpreter(s)) {
                // the tree as a float texture, 8 texels a row (sdf_glsl.cpp)
                const int rows = interpreterRows(s), used = int(u.size() / 32);
                u.resize(size_t(rows) * 32, 0.0f);
                auto& pt = cs.progTex[s.ident];
                glActiveTexture(GL_TEXTURE10);
                if (!pt.first) {
                    glGenTextures(1, &pt.first);
                    glBindTexture(GL_TEXTURE_2D, pt.first);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                }
                glBindTexture(GL_TEXTURE_2D, pt.first);
                if (pt.second != rows) { glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F_ARB, 8, rows, 0, GL_RGBA, GL_FLOAT, u.data()); pt.second = rows; }
                else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 8, rows, GL_RGBA, GL_FLOAT, u.data());
                glUniform1i(mp.uProg, 10);
                glUniform1i(mp.uCount, used);
                glUniform1f(mp.uRows, float(rows));
                glActiveTexture(GL_TEXTURE0);
            } else {
                glUniform4fv(mp.uD, GLsizei(u.size() / 4), u.data());
            }
            glUniformMatrix4fv(mp.uInvMVP, 1, GL_FALSE, fi);
            glUniformMatrix4fv(mp.uMVP, 1, GL_FALSE, fm1);
            glUniform4f(mp.uViewport, 0.f, 0.f, float(fw), float(fh));
            glUniform3f(mp.uBMin, s.bmin[0], s.bmin[1], s.bmin[2]);
            glUniform3f(mp.uBMax, s.bmax[0], s.bmax[1], s.bmax[2]);
            glUniform2f(mp.uFoot, foot[0], foot[1]);
            glUniform1i(mp.uSteps, s.quality == 0 ? 72 : s.quality == 1 ? 140 : 300);
            if (core) {
                GLuint vao = cs.vao;
#ifdef QKSDF_CORE_RENDERER
                if (mode == 1) vao = g_core.vao;
#endif
                glBindVertexArray(vao); glDrawArrays(GL_TRIANGLES, 0, 3); glBindVertexArray(0);
            } else {
                quad();
            }
            shapes += countShapes(s.root);
        }
        glFinish();   // honest timing of the march (only when something changed)
        const double ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
        unbind();

        slot.valid = true;
        slot.mode = mode;
        slot.scale = scale;
        std::memcpy(slot.rect, rect, sizeof(slot.rect));
        if (g_stats.compiles == compilesBefore)   // the first use of a new program includes driver warm-up
            slot.fullMs = scale >= 1.0f ? ms : ms / double(scale * scale);
        ++g_stats.marches;
        g_stats.lastMarchMs = ms;
        if (scale >= 1.0f) g_stats.lastFullMs = ms;
        g_stats.lastScale = scale;
        g_stats.lastW = vp[2]; g_stats.lastH = vp[3];
        std::memcpy(g_stats.lastRect, rect, sizeof(g_stats.lastRect));
        g_stats.shapes = shapes;
        return true;
    }

    void blit(CtxState& cs, Slot& slot, const GLint vp[4]) {
#ifdef QKSDF_CORE_RENDERER
        if (slot.mode == 1) { blitCore(cs, slot, vp); return; }
#endif
        if (!ensureBlit(cs)) { g_stats.bail = "blit shader"; return; }
        ++g_stats.blits;
        glViewport(vp[0], vp[1], vp[2], vp[3]);
        glEnable(GL_SCISSOR_TEST);
        glScissor(vp[0] + slot.rect[0], vp[1] + slot.rect[1], slot.rect[2], slot.rect[3]);
        glDisable(GL_BLEND);
        glDisable(GL_LIGHTING);
        glDisable(GL_CULL_FACE);
        glDisable(GL_ALPHA_TEST);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glUseProgram(cs.blit);
        glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, slot.depth);
        glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, slot.color);
        glUniform1i(cs.bColor, 0);
        glUniform1i(cs.bDepth, 1);
        glUniform4f(cs.bVP, float(vp[0]), float(vp[1]), float(vp[2]), float(vp[3]));
        quad();
    }

    // direct: copy a slot into Modo's framebuffer, core-profile calls only
    void blitDirect(CtxState& cs, Slot& slot, const GLint vp[4], GLint modoFbo) {
        if (!ensureBlitDirect(cs)) { g_stats.bail = "direct blit shader"; return; }
        ++g_stats.blits;
        glBindFramebuffer(GL_FRAMEBUFFER, GLuint(modoFbo));
        glViewport(vp[0], vp[1], vp[2], vp[3]);
        glEnable(GL_SCISSOR_TEST);
        glScissor(vp[0] + slot.rect[0], vp[1] + slot.rect[1], slot.rect[2], slot.rect[3]);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glDisable(GL_STENCIL_TEST);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glUseProgram(cs.blitDirect);
        glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, slot.dTexD);
        glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, slot.dTexC);
        glUniform1i(cs.dColor, 0);
        glUniform1i(cs.dDepth, 1);
        glUniform4f(cs.dVP, float(vp[0]), float(vp[1]), float(vp[2]), float(vp[3]));
        glBindVertexArray(cs.vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
    }

#ifdef QKSDF_CORE_RENDERER
    // Modo's context: the core-rendered surfaces as rectangle textures, copied with depth
    void blitCore(CtxState& cs, Slot& slot, const GLint vp[4]) {
        if (!ensureBlitRect(cs)) { g_stats.bail = "rect blit shader"; return; }
        CGLContextObj modo = CGLGetCurrentContext();
        if (slot.lBoundC != slot.surfC || slot.lBoundD != slot.surfD) {
            if (!slot.lTexC) glGenTextures(1, &slot.lTexC);
            if (!slot.lTexD) glGenTextures(1, &slot.lTexD);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_RECTANGLE_ARB, slot.lTexC);
            CGLError e1 = CGLTexImageIOSurface2D(modo, GL_TEXTURE_RECTANGLE_ARB, GL_RGBA, slot.cw, slot.ch, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, slot.surfC, 0);
            glTexParameteri(GL_TEXTURE_RECTANGLE_ARB, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_RECTANGLE_ARB, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glBindTexture(GL_TEXTURE_RECTANGLE_ARB, slot.lTexD);
            CGLError e2 = CGLTexImageIOSurface2D(modo, GL_TEXTURE_RECTANGLE_ARB, GL_R32F, slot.cw, slot.ch, GL_RED, GL_FLOAT, slot.surfD, 0);
            glTexParameteri(GL_TEXTURE_RECTANGLE_ARB, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_RECTANGLE_ARB, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
            if (e1 != kCGLNoError || e2 != kCGLNoError) { fileLog("core blit: IOSurface bind failed (%d %d)", int(e1), int(e2)); return; }
            slot.lBoundC = slot.surfC; slot.lBoundD = slot.surfD;
        }
        ++g_stats.blits;
        glViewport(vp[0], vp[1], vp[2], vp[3]);
        glEnable(GL_SCISSOR_TEST);
        glScissor(vp[0] + slot.rect[0], vp[1] + slot.rect[1], slot.rect[2], slot.rect[3]);
        glDisable(GL_BLEND);
        glDisable(GL_LIGHTING);
        glDisable(GL_CULL_FACE);
        glDisable(GL_ALPHA_TEST);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glUseProgram(cs.blitRect);
        glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, slot.lTexD);
        glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, slot.lTexC);
        glUniform1i(cs.rColor, 0);
        glUniform1i(cs.rDepth, 1);
        glUniform4f(cs.rVP, float(vp[0]), float(vp[1]), float(vp[2]), float(vp[3]));
        glUniform2f(cs.rSize, float(slot.cw), float(slot.ch));
        quad();
        glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
        glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
    }
#endif
};

CLxMeta_DrawingOverride<CDrawOverride> g_drawMeta;

// ---------------------------------------------------------------------------
// qksdf.stats -- numbers for tuning and for remote debugging (MCP)
// ---------------------------------------------------------------------------
class CCmdStats : public CLxCommand {
public:
    void execute() override {
        const Stats& s = g_stats;
        char buf[1024];
        std::snprintf(buf, sizeof(buf),
            "qkSDF %s (%s): passes %ld, marches %ld, blits %ld, refines %ld, compiles %ld (errors %ld)%s%s | last march %.2f ms at scale %.2f, last full %.2f ms, gather %.3f ms | view %dx%d, rect %d,%d %dx%d | solids %d, shapes %d%s%s",
            QKSDF_VERSION, s.renderer, s.passes, s.marches, s.blits, s.refines, s.compiles, s.compileErrors,
            *s.bail ? ", last pass skipped: " : "", s.bail, s.lastMarchMs, s.lastScale, s.lastFullMs, s.lastGatherMs, s.lastW, s.lastH,
            s.lastRect[0], s.lastRect[1], s.lastRect[2], s.lastRect[3], s.solids, s.shapes,
            s.lastError.empty() ? "" : " | last error: ", s.lastError.c_str());
        logInfo("%s", buf);
        fileLog("%s", buf);
    }
};

// qksdf.invalidate -- forget all buffers (forces a full march; for timing)
class CCmdInvalidate : public CLxCommand {
public:
    void execute() override {
        for (auto& s : slots()) { s.valid = false; s.fullMs = 0.0; }
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
    }
};

// qksdf.renderer -- toggles core (own GL 4.1 context) / legacy (Modo's 2.1 context)
class CCmdRenderer : public CLxCommand {
public:
    void execute() override {
#ifdef QKSDF_CORE_RENDERER
        g_useCore = !g_useCore;
        fileLog("renderer: %s", g_useCore ? "core" : "legacy");
        logInfo("qkSDF renderer: %s", g_useCore ? "core (GL 4.1 + IOSurface)" : "legacy (GL 2.1)");
#endif
        for (auto& s : slots()) s.valid = false;
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
    }
};

class CCmdCamLog : public CLxCommand {
public:
    void execute() override { g_camLog = !g_camLog; fileLog("camera log %s", g_camLog ? "on" : "off"); }
};
CLxMeta_Command<CCmdCamLog>     g_cmdCamLog("qksdf.cameraLog");

class CCmdCamCheck : public CLxCommand {
public:
    void execute() override { g_camCheck = !g_camCheck; fileLog("camera check %s", g_camCheck ? "on" : "off"); }
};
CLxMeta_Command<CCmdCamCheck>   g_cmdCamCheck("qksdf.cameraCheck");

class CCmdDirect : public CLxCommand {
public:
    void execute() override {
        g_directCore = !g_directCore;
        fileLog("direct core path %s", g_directCore ? "on" : "off");
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
    }
};
CLxMeta_Command<CCmdDirect>     g_cmdDirect("qksdf.directCore");
CLxMeta_Command<CCmdRenderer>   g_cmdRenderer("qksdf.renderer");
CLxMeta_Command<CCmdStats>      g_cmdStats("qksdf.stats");
CLxMeta_Command<CCmdInvalidate> g_cmdInvalidate("qksdf.invalidate");

} // namespace

CLxMeta* drawOverrideMeta() {
    g_drawMeta.set_flags(LXfDRAWOVER_PASS_SOLID);
    return &g_drawMeta;
}

void setupDrawCommands(CLxMeta& root) {
    g_cmdStats.set_type_UI();
    g_cmdInvalidate.set_type_UI();
    root.add(&g_cmdStats);
    root.add(&g_cmdInvalidate);
    g_cmdRenderer.set_type_UI();
    root.add(&g_cmdRenderer);
    g_cmdCamLog.set_type_UI();
    root.add(&g_cmdCamLog);
    g_cmdCamCheck.set_type_UI();
    root.add(&g_cmdCamCheck);
    g_cmdDirect.set_type_UI();
    root.add(&g_cmdDirect);

}

} // namespace qksdf
