// qkgl.hpp -- shared viewport drawing layer of the qk kits (qkSDF, qkDeformCache)
//
// Modo calls a DrawingOverride's pass with one of two kinds of OpenGL context:
//   - legacy (Mac default/shaded views): GL 2.1 compatibility, fixed-function
//     matrices loaded, GLSL 1.20;
//   - core (Mac Advanced view; per Foundry's feedback all views on Windows and
//     Linux): GL 4.1+ core profile, no matrix stack, no GLSL 1.20, no
//     glBegin/glPushAttrib.
// This layer gives both the same footing:
//   - entry points (Windows: loaded through wglGetProcAddress),
//   - the camera: from GL (legacy) or rebuilt from ILxView3D (core),
//   - state save/restore that is legal in core profiles.
// The camera rebuild was derived on the Mac by logging ILxView3D next to the
// GL matrices of the same view; qksdf.cameraCheck compares the two live.
#pragma once

#include <lxsdk/lx_vp.hpp>

#if defined(__APPLE__)
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#include <OpenGL/OpenGL.h>
#include <OpenGL/gl.h>
#include <OpenGL/glext.h>
#define QKGL_CURRENT_CONTEXT() ((void*) CGLGetCurrentContext())
extern "C" {   // core-profile entry points (not declared by the legacy headers)
void glGenVertexArrays(GLsizei n, GLuint* arrays);
void glBindVertexArray(GLuint array);
void glDeleteVertexArrays(GLsizei n, const GLuint* arrays);
void glClearBufferfv(GLenum buffer, GLint drawbuffer, const GLfloat* value);
}
#ifndef GL_VERTEX_ARRAY_BINDING
#define GL_VERTEX_ARRAY_BINDING 0x85B5
#endif

#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#include "third_party/GL/glext.h"     // Khronos (MSVC ships GL 1.1 only)
#define QKGL_CURRENT_CONTEXT() ((void*) wglGetCurrentContext())
// Everything past GL 1.1 is a function pointer, loaded by qkgl::load().
#define QKGL_FUNCS(X) \
    X(PFNGLCREATESHADERPROC, glCreateShader) X(PFNGLSHADERSOURCEPROC, glShaderSource) \
    X(PFNGLCOMPILESHADERPROC, glCompileShader) X(PFNGLGETSHADERIVPROC, glGetShaderiv) \
    X(PFNGLGETSHADERINFOLOGPROC, glGetShaderInfoLog) X(PFNGLDELETESHADERPROC, glDeleteShader) \
    X(PFNGLCREATEPROGRAMPROC, glCreateProgram) X(PFNGLATTACHSHADERPROC, glAttachShader) \
    X(PFNGLLINKPROGRAMPROC, glLinkProgram) X(PFNGLGETPROGRAMIVPROC, glGetProgramiv) \
    X(PFNGLGETPROGRAMINFOLOGPROC, glGetProgramInfoLog) X(PFNGLDELETEPROGRAMPROC, glDeleteProgram) \
    X(PFNGLUSEPROGRAMPROC, glUseProgram) X(PFNGLGETUNIFORMLOCATIONPROC, glGetUniformLocation) \
    X(PFNGLUNIFORM1IPROC, glUniform1i) X(PFNGLUNIFORM1FPROC, glUniform1f) X(PFNGLUNIFORM2FPROC, glUniform2f) \
    X(PFNGLUNIFORM3FPROC, glUniform3f) X(PFNGLUNIFORM4FPROC, glUniform4f) X(PFNGLUNIFORM4FVPROC, glUniform4fv) \
    X(PFNGLUNIFORMMATRIX4FVPROC, glUniformMatrix4fv) X(PFNGLACTIVETEXTUREPROC, glActiveTexture) \
    X(PFNGLTEXIMAGE3DPROC, glTexImage3D) X(PFNGLGENFRAMEBUFFERSPROC, glGenFramebuffers) \
    X(PFNGLBINDFRAMEBUFFERPROC, glBindFramebuffer) X(PFNGLFRAMEBUFFERTEXTURE2DPROC, glFramebufferTexture2D) \
    X(PFNGLCHECKFRAMEBUFFERSTATUSPROC, glCheckFramebufferStatus) X(PFNGLDELETEFRAMEBUFFERSPROC, glDeleteFramebuffers) \
    X(PFNGLGETFRAMEBUFFERATTACHMENTPARAMETERIVPROC, glGetFramebufferAttachmentParameteriv) \
    X(PFNGLDRAWBUFFERSPROC, glDrawBuffers) X(PFNGLGENVERTEXARRAYSPROC, glGenVertexArrays) \
    X(PFNGLBINDVERTEXARRAYPROC, glBindVertexArray) X(PFNGLDELETEVERTEXARRAYSPROC, glDeleteVertexArrays) \
    X(PFNGLCLEARBUFFERFVPROC, glClearBufferfv) X(PFNGLBLENDFUNCSEPARATEPROC, glBlendFuncSeparate) \
    X(PFNGLGENBUFFERSPROC, glGenBuffers) X(PFNGLBINDBUFFERPROC, glBindBuffer) X(PFNGLBUFFERDATAPROC, glBufferData) \
    X(PFNGLDELETEBUFFERSPROC, glDeleteBuffers) X(PFNGLVERTEXATTRIBPOINTERPROC, glVertexAttribPointer) \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray) X(PFNGLDISABLEVERTEXATTRIBARRAYPROC, glDisableVertexAttribArray)
#define QKGL_DECLARE(type, name) extern type qkgl_##name;
QKGL_FUNCS(QKGL_DECLARE)
#undef QKGL_DECLARE
#define glCreateShader qkgl_glCreateShader
#define glShaderSource qkgl_glShaderSource
#define glCompileShader qkgl_glCompileShader
#define glGetShaderiv qkgl_glGetShaderiv
#define glGetShaderInfoLog qkgl_glGetShaderInfoLog
#define glDeleteShader qkgl_glDeleteShader
#define glCreateProgram qkgl_glCreateProgram
#define glAttachShader qkgl_glAttachShader
#define glLinkProgram qkgl_glLinkProgram
#define glGetProgramiv qkgl_glGetProgramiv
#define glGetProgramInfoLog qkgl_glGetProgramInfoLog
#define glDeleteProgram qkgl_glDeleteProgram
#define glUseProgram qkgl_glUseProgram
#define glGetUniformLocation qkgl_glGetUniformLocation
#define glUniform1i qkgl_glUniform1i
#define glUniform1f qkgl_glUniform1f
#define glUniform2f qkgl_glUniform2f
#define glUniform3f qkgl_glUniform3f
#define glUniform4f qkgl_glUniform4f
#define glUniform4fv qkgl_glUniform4fv
#define glUniformMatrix4fv qkgl_glUniformMatrix4fv
#define glActiveTexture qkgl_glActiveTexture
#define glTexImage3D qkgl_glTexImage3D
#define glGenFramebuffers qkgl_glGenFramebuffers
#define glBindFramebuffer qkgl_glBindFramebuffer
#define glFramebufferTexture2D qkgl_glFramebufferTexture2D
#define glCheckFramebufferStatus qkgl_glCheckFramebufferStatus
#define glDeleteFramebuffers qkgl_glDeleteFramebuffers
#define glGetFramebufferAttachmentParameteriv qkgl_glGetFramebufferAttachmentParameteriv
#define glDrawBuffers qkgl_glDrawBuffers
#define glGenVertexArrays qkgl_glGenVertexArrays
#define glBindVertexArray qkgl_glBindVertexArray
#define glDeleteVertexArrays qkgl_glDeleteVertexArrays
#define glClearBufferfv qkgl_glClearBufferfv
#define glBlendFuncSeparate qkgl_glBlendFuncSeparate
#define glGenBuffers qkgl_glGenBuffers
#define glBindBuffer qkgl_glBindBuffer
#define glBufferData qkgl_glBufferData
#define glDeleteBuffers qkgl_glDeleteBuffers
#define glVertexAttribPointer qkgl_glVertexAttribPointer
#define glEnableVertexAttribArray qkgl_glEnableVertexAttribArray
#define glDisableVertexAttribArray qkgl_glDisableVertexAttribArray
// the legacy (EXT) names used by the 2.1 path map to the core functions
#define glGenFramebuffersEXT glGenFramebuffers
#define glBindFramebufferEXT glBindFramebuffer
#define glFramebufferTexture2DEXT glFramebufferTexture2D
#define glCheckFramebufferStatusEXT glCheckFramebufferStatus
#define glDeleteFramebuffersEXT glDeleteFramebuffers
#define glGetFramebufferAttachmentParameterivEXT glGetFramebufferAttachmentParameteriv

#else   // Linux and other GLX systems
#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES
#endif
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#define QKGL_CURRENT_CONTEXT() ((void*) glXGetCurrentContext())
#endif

namespace qkgl {

// Resolves the entry points (Windows; needs a current context). True elsewhere.
bool load();

// True when the current context has no fixed-function matrices (core profile).
bool isCoreContext();

// A view's camera, GL conventions: column-major, view = world -> eye space,
// proj = eye -> clip space with the same depth mapping as Modo's own drawing.
struct Camera {
    double view[16];
    double proj[16];
    double eye[3] = {0, 0, 0};
    bool   ortho = false;
    int    kind = -1;           // ILxView3D::Axis cam: 0..5 ortho, 6 perspective, 7 camera item
};

// From the current legacy context (false if it has no matrix stack).
bool cameraFromGL(Camera& c);

// Rebuilt from the view (any context). w, h: the GL viewport of the pass.
bool cameraFromView(CLxUser_View3D& view, int w, int h, Camera& c);

void mvp(const Camera& c, double out[16]);

// Largest difference of two cameras over a set of world points:
// ndc = in x/y (2 = full view width), depth = in window depth [0, 1].
struct Diff { double ndc = 0.0, depth = 0.0; int points = 0; };
Diff compare(const Camera& a, const Camera& b, const double* points, int count);

// Column-major 4x4 helpers.
void mul(const double a[16], const double b[16], double o[16]);
bool invert(const double m[16], double inv[16]);

// GL state a pass changes, saved and restored with core-profile calls only
// (no glPushAttrib): programs, framebuffer, viewport, scissor, blend, depth,
// colour mask, culling, VAO, texture units 0..11 (2D, 3D).
struct StateSave {
    GLint  prog = 0, drawFbo = 0, readFbo = 0, vao = 0, arrayBuf = 0, active = 0;
    GLint  viewport[4] = {0, 0, 0, 0}, scissorBox[4] = {0, 0, 0, 0};
    GLboolean scissor = 0, blend = 0, depthTest = 0, depthMask = 1, cull = 0, stencil = 0, colorMask[4] = {1, 1, 1, 1};
    GLint  depthFunc = 0, blendSrcRGB = 0, blendDstRGB = 0, blendSrcA = 0, blendDstA = 0;
    GLint  tex2D[12] = {0}, tex3D[12] = {0};
    void save();
    void restore() const;
};

} // namespace qkgl
