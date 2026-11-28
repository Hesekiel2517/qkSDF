// sdf_iosprobe.cpp -- qkSDF: test of a GL 4.1 core renderer on the Mac
//
// Modo draws its normal viewports in a legacy GL 2.1 context; Windows and Linux
// need a core-profile renderer anyway. The idea under test: render in our own
// GL 4.1 core context into IOSurface-backed textures (colour + depth), then
// show the result in Modo's 2.1 pass with a small GLSL 1.20 blit that writes
// gl_FragDepth, so it is occluded by and occludes Modo's own drawing.
//
// qksdf.probeIOSurface toggles it. The core pass draws a test pattern:
//   - a soft tint over the whole view (alpha 0.18), at the far plane
//   - an opaque disc in the middle, near the camera (always in front)
//   - an opaque ring around it at depth 0.9995 (behind most scene geometry)
// and logs the timings of the core render and of the blit.
#include "qksdf.hpp"

#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_vp.hpp>

#ifdef __APPLE__
#include <OpenGL/OpenGL.h>
#include <OpenGL/CGLIOSurface.h>
#include <OpenGL/gl.h>
#include <OpenGL/glext.h>
#include <IOSurface/IOSurface.h>
#include <CoreFoundation/CoreFoundation.h>
#endif

#include <chrono>
#include <map>

namespace qksdf {

bool g_iosProbe = false;

#ifdef __APPLE__
extern "C" {
void glGenVertexArrays(GLsizei n, GLuint* arrays);
void glBindVertexArray(GLuint array);
}

namespace {

typedef std::chrono::steady_clock clk;
double msSince(clk::time_point t) { return std::chrono::duration<double, std::milli>(clk::now() - t).count(); }

#ifndef GL_TEXTURE_RECTANGLE
#define GL_TEXTURE_RECTANGLE 0x84F5
#endif
#ifndef GL_R32F
#define GL_R32F 0x822E
#endif
#ifndef GL_RED
#define GL_RED 0x1903
#endif

struct Core {
    CGLContextObj ctx = nullptr;
    GLuint prog = 0, vao = 0, fbo = 0, texC = 0, texD = 0;
    IOSurfaceRef surfC = nullptr, surfD = nullptr;
    int w = 0, h = 0;
    bool failed = false;
};
Core g_core;

// legacy side, per Modo context
struct Legacy { GLuint prog = 0, texC = 0, texD = 0; IOSurfaceRef boundC = nullptr, boundD = nullptr; int w = 0, h = 0; };
std::map<void*, Legacy> g_legacy;

IOSurfaceRef makeSurface(int w, int h, int bpe, uint32_t fourcc) {
    CFMutableDictionaryRef d = CFDictionaryCreateMutable(nullptr, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    auto put = [d](CFStringRef key, int v) { CFNumberRef n = CFNumberCreate(nullptr, kCFNumberIntType, &v); CFDictionarySetValue(d, key, n); CFRelease(n); };
    put(kIOSurfaceWidth, w);
    put(kIOSurfaceHeight, h);
    put(kIOSurfaceBytesPerElement, bpe);
    // Metal (under Apple's GL) asserts on render targets whose rows are not aligned
    put(kIOSurfaceBytesPerRow, int(IOSurfaceAlignProperty(kIOSurfaceBytesPerRow, size_t(w) * size_t(bpe))));
    put(kIOSurfacePixelFormat, int(fourcc));
    IOSurfaceRef s = IOSurfaceCreate(d);
    CFRelease(d);
    return s;
}

GLuint compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[1024] = {0}; glGetShaderInfoLog(s, sizeof(log), nullptr, log); fileLog("ios probe: shader error: %s", log); }
    return s;
}
GLuint link(const char* vs, const char* fs) {
    GLuint p = glCreateProgram();
    glAttachShader(p, compile(GL_VERTEX_SHADER, vs));
    glAttachShader(p, compile(GL_FRAGMENT_SHADER, fs));
    glLinkProgram(p);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { char log[1024] = {0}; glGetProgramInfoLog(p, sizeof(log), nullptr, log); fileLog("ios probe: link error: %s", log); return 0; }
    return p;
}

const char* kCoreVS = R"(#version 410
const vec2 P[3]=vec2[3](vec2(-1.0,-1.0),vec2(3.0,-1.0),vec2(-1.0,3.0));
void main(){gl_Position=vec4(P[gl_VertexID],0.0,1.0);}
)";
const char* kCoreFS = R"(#version 410
uniform vec2 uSize;
layout(location=0) out vec4 oCol;
layout(location=1) out vec4 oDep;
void main(){
  vec2 p=(gl_FragCoord.xy-0.5*uSize)/min(uSize.x,uSize.y);
  float r=length(p);
  if(r<0.12){ oCol=vec4(1.0,0.55,0.1,1.0); oDep=vec4(0.05); }            // disc: in front
  else if(r>0.2&&r<0.28){ oCol=vec4(0.25,0.75,1.0,1.0); oDep=vec4(0.9995); } // ring: far back
  else { oCol=vec4(0.4,0.2,0.8,0.18); oDep=vec4(1.0); }                   // tint: far plane
}
)";

bool coreSetup(int w, int h) {
    Core& c = g_core;
    if (c.failed) return false;
    if (!c.ctx) {
        CGLPixelFormatAttribute attrs[] = {kCGLPFAOpenGLProfile, (CGLPixelFormatAttribute) kCGLOGLPVersion_3_2_Core,
                                           kCGLPFAAccelerated, (CGLPixelFormatAttribute) 0};
        CGLPixelFormatObj pf = nullptr; GLint npf = 0;
        if (CGLChoosePixelFormat(attrs, &pf, &npf) != kCGLNoError || !pf) { fileLog("ios probe: no core pixel format"); c.failed = true; return false; }
        const CGLError e = CGLCreateContext(pf, nullptr, &c.ctx);
        CGLReleasePixelFormat(pf);
        if (e != kCGLNoError || !c.ctx) { fileLog("ios probe: CGLCreateContext failed (%d)", int(e)); c.failed = true; return false; }
        CGLSetCurrentContext(c.ctx);
        fileLog("ios probe: own context GL %s / GLSL %s", (const char*) glGetString(GL_VERSION), (const char*) glGetString(GL_SHADING_LANGUAGE_VERSION));
        c.prog = link(kCoreVS, kCoreFS);
        glGenVertexArrays(1, &c.vao);
        glGenFramebuffers(1, &c.fbo);
        if (!c.prog) { c.failed = true; return false; }
    } else {
        CGLSetCurrentContext(c.ctx);
    }
    if (c.w != w || c.h != h) {
        if (c.surfC) CFRelease(c.surfC);
        if (c.surfD) CFRelease(c.surfD);
        c.surfC = makeSurface(w, h, 4, 'BGRA');
        c.surfD = makeSurface(w, h, 4, 'L00f');   // kCVPixelFormatType_OneComponent32Float
        if (!c.surfC || !c.surfD) { fileLog("ios probe: IOSurfaceCreate failed"); c.failed = true; return false; }
        if (!c.texC) glGenTextures(1, &c.texC);
        if (!c.texD) glGenTextures(1, &c.texD);
        glBindTexture(GL_TEXTURE_RECTANGLE, c.texC);
        CGLError e1 = CGLTexImageIOSurface2D(c.ctx, GL_TEXTURE_RECTANGLE, GL_RGBA, w, h, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, c.surfC, 0);
        glBindTexture(GL_TEXTURE_RECTANGLE, c.texD);
        CGLError e2 = CGLTexImageIOSurface2D(c.ctx, GL_TEXTURE_RECTANGLE, GL_R32F, w, h, GL_RED, GL_FLOAT, c.surfD, 0);
        glBindTexture(GL_TEXTURE_RECTANGLE, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, c.fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_RECTANGLE, c.texC, 0);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_RECTANGLE, c.texD, 0);
        const GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        fileLog("ios probe: surfaces %dx%d, bind colour %d depth %d, fbo status 0x%x", w, h, int(e1), int(e2), st);
        if (e1 != kCGLNoError || e2 != kCGLNoError || st != GL_FRAMEBUFFER_COMPLETE) { c.failed = true; return false; }
        c.w = w; c.h = h;
    }
    return true;
}

const char* kLegacyVS = R"(#version 120
void main(){gl_Position=gl_Vertex;}
)";
const char* kLegacyFS = R"(#version 120
#extension GL_ARB_texture_rectangle : enable
uniform sampler2DRect uC;
uniform sampler2DRect uD;
uniform vec2 uOff;
void main(){
  vec2 t=gl_FragCoord.xy-uOff;
  vec4 c=texture2DRect(uC,t);
  if(c.a<0.004) discard;
  gl_FragColor=c;
  gl_FragDepth=texture2DRect(uD,t).r;
}
)";

} // namespace

void iosProbeDraw(const int vp[4]) {
    static int nlog = 0;
    CGLContextObj modo = CGLGetCurrentContext();
    const auto t0 = clk::now();

    // 1. our core context: render colour + depth into the IOSurfaces
    if (!coreSetup(vp[2], vp[3])) { CGLSetCurrentContext(modo); return; }
    Core& c = g_core;
    glBindFramebuffer(GL_FRAMEBUFFER, c.fbo);
    const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, bufs);
    glViewport(0, 0, c.w, c.h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glUseProgram(c.prog);
    glUniform2f(glGetUniformLocation(c.prog, "uSize"), float(c.w), float(c.h));
    glBindVertexArray(c.vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (nlog < 4) glFinish(); else glFlush();          // first frames: measure the full GPU time
    const GLenum coreErr = glGetError();
    const double msCore = msSince(t0);
    CGLSetCurrentContext(modo);

    // 2. Modo's 2.1 context: bind the same surfaces, blit with depth
    const auto t1 = clk::now();
    Legacy& L = g_legacy[(void*) modo];
    if (!L.prog) {
        L.prog = link(kLegacyVS, kLegacyFS);
        glGenTextures(1, &L.texC);
        glGenTextures(1, &L.texD);
    }
    if (!L.prog) return;
    if (L.boundC != c.surfC || L.boundD != c.surfD) {
        glBindTexture(GL_TEXTURE_RECTANGLE_ARB, L.texC);
        CGLError e1 = CGLTexImageIOSurface2D(modo, GL_TEXTURE_RECTANGLE_ARB, GL_RGBA, c.w, c.h, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, c.surfC, 0);
        glBindTexture(GL_TEXTURE_RECTANGLE_ARB, L.texD);
        CGLError e2 = CGLTexImageIOSurface2D(modo, GL_TEXTURE_RECTANGLE_ARB, GL_R32F, c.w, c.h, GL_RED, GL_FLOAT, c.surfD, 0);
        glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
        fileLog("ios probe: legacy bind colour %d depth %d", int(e1), int(e2));
        L.boundC = c.surfC; L.boundD = c.surfD;
    }
    GLint prevProg = 0, prevActive = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &prevProg);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &prevActive);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();
    glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LEQUAL); glDepthMask(GL_TRUE);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_CULL_FACE); glDisable(GL_LIGHTING); glDisable(GL_TEXTURE_2D);
    glUseProgram(L.prog);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, L.texC);
    glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, L.texD);
    glUniform1i(glGetUniformLocation(L.prog, "uC"), 0);
    glUniform1i(glGetUniformLocation(L.prog, "uD"), 1);
    glUniform2f(glGetUniformLocation(L.prog, "uOff"), float(vp[0]), float(vp[1]));
    glBegin(GL_QUADS);
    glVertex2f(-1, -1); glVertex2f(1, -1); glVertex2f(1, 1); glVertex2f(-1, 1);
    glEnd();
    glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_RECTANGLE_ARB, 0);
    glUseProgram(GLuint(prevProg));
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();
    glActiveTexture(GLenum(prevActive));
    const GLenum legErr = glGetError();
    if (nlog++ < 8)
        fileLog("ios probe: %dx%d, core render %.2f ms (err 0x%x), blit %.2f ms (err 0x%x)", c.w, c.h, msCore, coreErr, msSince(t1), legErr);
}

#else
void iosProbeDraw(const int*) {}
#endif

namespace {
class CCmdIosProbe : public CLxCommand {
public:
    void execute() override {
        g_iosProbe = !g_iosProbe;
        fileLog("ios probe %s", g_iosProbe ? "on" : "off");
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { CLxUser_View3DportService vps; vps.InvalidateOverrider(scene, QKSDF_OBJECT); }
    }
};
CLxMeta_Command<CCmdIosProbe> g_cmdIosProbe("qksdf.probeIOSurface");
} // namespace

void setupProbeCommand(CLxMeta& root) {
    g_cmdIosProbe.set_type_UI();
    root.add(&g_cmdIosProbe);
}

} // namespace qksdf
