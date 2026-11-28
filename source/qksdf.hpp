// qksdf.hpp -- qkSDF: live SDF modelling for Modo (shared declarations)
//
// Scene model
//   qkSDF.object   locator. A CSG group: its children (shapes and nested
//                  objects, in hierarchy order) are combined top to bottom.
//                  A top-level object is one SDF solid, drawn by the plug-in.
//   qkSDF.shape    locator. One analytic primitive; its transform is the
//                  item's world transform, so Modo's own Move/Rotate/Scale
//                  tools are the gizmos.
//
// Drawing (sdf_draw.cpp): a DrawingOverride on the object package raymarches
// every top-level object straight into Modo's GL viewport. The GLSL is
// generated per object from its structure (sdf_glsl.cpp) and only rebuilt
// when the structure changes; transforms and sizes are uniforms.
#pragma once

#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_locator.hpp>
#include <lxsdk/lx_action.hpp>
#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lxu_math.hpp>

#include <cstdint>
#include <string>
#include <vector>
#include <memory>

#define QKSDF_VERSION     "0.8.0"
#define QKSDF_OBJECT      "qkSDF.object"
#define QKSDF_SHAPE       "qkSDF.shape"
#define QKSDF_LOG         "qkSDF"

// channel names
#define QKSDF_CH_ENABLE   "sdfEnable"
#define QKSDF_CH_OP       "sdfOp"
#define QKSDF_CH_BLEND    "sdfBlend"
#define QKSDF_CH_SHAPE    "sdfShape"
#define QKSDF_CH_SIZEX    "sdfSizeX"
#define QKSDF_CH_SIZEY    "sdfSizeY"
#define QKSDF_CH_SIZEZ    "sdfSizeZ"
#define QKSDF_CH_ROUND    "sdfRound"
#define QKSDF_CH_COLOR    "sdfColor"
#define QKSDF_CH_MIRROR   "sdfMirror"
#define QKSDF_CH_QUALITY  "sdfQuality"
#define QKSDF_CH_SHADING  "sdfShading"
#define QKSDF_CH_INTERACT "sdfInteractScale"
#define QKSDF_CH_VOXEL    "sdfVoxel"
#define QKSDF_CH_MESHRES  "sdfMeshRes"
#define QKSDF_CH_SHELL    "sdfShell"         // hollow: |d| - shell (shapes and objects)
#define QKSDF_CH_REPAXIS  "sdfRepeatAxis"    // objects: 0 off, 1 X, 2 Y, 3 Z (object space)
#define QKSDF_CH_REPCOUNT "sdfRepeatCount"
#define QKSDF_CH_REPSTEP  "sdfRepeatStep"
#define QKSDF_CH_MATERIAL "sdfMaterial"      // polygon material tag on bake (empty: inherit)
#define QKSDF_MAX_MESHES  8      // mesh shapes per solid (texture units)
#define QKSDF_MAX_CURVE_PTS 64   // samples per curve shape (all its curves together)

namespace qksdf {

enum ShapeType { kSphere = 0, kBox, kCylinder, kCapsule, kTorus, kCone, kMesh, kCurve, kShapeCount };

struct MeshSdfGrid;   // mesh_sdf.hpp
enum OpType    { kAdd = 0, kSubtract, kIntersect };

// One node of the CSG tree as read from the scene at one time.
struct Node {
    bool   group = false;
    int    shape = kSphere;
    int    op    = kAdd;
    float  k     = 0.0f;               // blend radius (world units)
    int    mirror = 0;                 // groups: 0 none, 1 X, 2 Y, 3 Z (object space)
    float  shell = 0.0f;               // > 0: hollow, wall thickness 2*shell around the surface
    int    repAxis = 0;                // groups: linear array along 1 X, 2 Y, 3 Z (object space)
    int    repCount = 1;
    float  repStep = 1.0f;
    float  repCenter = 0.0f;           // content centre along the axis (object space), from the bounds
    int    mat = -1;                   // bake material: index into Solid::matNames, -1 none
    bool   repeats() const { return group && repAxis > 0 && repCount > 1; }
    float  inv[12] = {1,0,0, 0,1,0, 0,0,1, 0,0,0};  // world -> local, rows of a 4x3 (p*M + t)
    float  fwd[12] = {1,0,0, 0,1,0, 0,0,1, 0,0,0};  // local -> world
    float  scale = 1.0f;               // smallest world scale (distance correction)
    float  size[3] = {1,1,1};          // full extents (local)
    float  round = 0.0f;
    float  color[3] = {0.72f, 0.72f, 0.72f};
    float  bcenter[3] = {0,0,0};       // world bounding sphere (shapes)
    float  bradius = 0.0f;
    std::string ident;
    std::vector<Node> children;

    // mesh shapes: the grid of the source mesh (local space of the mesh item)
    std::string meshIdent;
    std::shared_ptr<const MeshSdfGrid> field;
    std::vector<float> curve;          // curve shapes: 4 per sample, xyz in the curve item's space and the
                                       // radius there; negative radius = first sample of a curve
    uint32_t fieldVersion = 0;
    bool     fieldPending = false;
    bool     hasBounds = false;
    float    lmin[3] = {0, 0, 0}, lmax[3] = {0, 0, 0};
};

// A top-level object ready for drawing.
struct Solid {
    std::string ident;
    Node        root;
    float       bmin[3] = {0,0,0}, bmax[3] = {0,0,0};
    bool        empty = true;
    int         quality = 1;           // 0 draft, 1 normal, 2 high
    int         shading = 0;           // 0 clay, 1 color, 2 normals
    float       interactScale = 0.5f;  // resolution while the view changes
    float       voxel = 0.01f;         // bake resolution
    std::string signature;             // structure (rebuild GLSL when it changes)
    uint64_t    valueHash = 0;         // all uniform values (re-render when it changes)
    std::vector<std::string> matNames; // bake materials (polygon tags) used in this solid
    std::vector<float>       matColors;// 3 per material: colour of its first shape
};

// sdf_scene.cpp
bool isObject(CLxUser_Item& item);
bool isShape(CLxUser_Item& item);
// Where channel values come from: the scene at a time (drawing, commands) or a
// modifier's evaluation (the live mesh operation, sdf_meshop.cpp).
class ChanSource {
public:
    virtual ~ChanSource() {}
    virtual bool        has(CLxUser_Item& item, const char* name) = 0;
    virtual int         ival(CLxUser_Item& item, const char* name, int def) = 0;
    virtual double      fval(CLxUser_Item& item, const char* name, double def) = 0;
    virtual std::string sval(CLxUser_Item& item, const char* name) = 0;
    virtual bool        world(CLxUser_Item& item, LXtMatrix4 m) = 0;        // world transform, Modo layout
    virtual bool        mesh(CLxUser_Item& item, CLxUser_Mesh& mesh) = 0;  // evaluated mesh of a mesh item
    virtual bool        blocking() const { return false; }                  // mesh grids: build now instead of in the background
};

class ChanReadSource : public ChanSource {
public:
    explicit ChanReadSource(CLxUser_ChannelRead& c) : chan(c) {}
    bool        has(CLxUser_Item& item, const char* name) override;
    int         ival(CLxUser_Item& item, const char* name, int def) override;
    double      fval(CLxUser_Item& item, const char* name, double def) override;
    std::string sval(CLxUser_Item& item, const char* name) override;
    bool        world(CLxUser_Item& item, LXtMatrix4 m) override;
    bool        mesh(CLxUser_Item& item, CLxUser_Mesh& mesh) override;
    CLxUser_ChannelRead& chan;
};

void gatherSolids(CLxUser_Scene& scene, CLxUser_ChannelRead& chan, std::vector<Solid>& out);
// polygonized surface (sdf_cpu.cpp)
struct BakeResult {
    std::vector<float>   pos, col;     // 3 per vertex
    std::vector<int>     mat;          // 1 per vertex (-1 none)
    std::vector<int>     quads;        // 4 per quad
    long blocksTotal = 0, blocksActive = 0;
};
void bake(const Solid& s, float voxel, BakeResult& out);
// points, quads, "SDF Color" and material tags into an editable mesh; returns tagged polygons
size_t writeBake(CLxUser_Mesh& mesh, const Solid& s, const BakeResult& r, bool flip, std::vector<size_t>& matUse);
// "Name|r g b;..." for qksdf.ensureMaterials
std::string materialSpec(const Solid& s, const std::vector<size_t>& matUse);

// one top-level SDF object (false: disabled, hidden or empty)
bool gatherSolid(ChanSource& src, CLxUser_Item& object, Solid& s, bool needVisible = true);
bool topObjectOf(CLxUser_Item& item, CLxUser_Item& top);

// sdf_glsl.cpp
std::string buildFragmentShader(const Solid& s);
// packs per-node uniforms in the same order the generated code reads them
void packUniforms(const Solid& s, std::vector<float>& vec4s);
void shapeParamsOf(const Node& n, float p[4]);
std::string buildVectronOSL(const Solid& s);   // Octane Vectron export (experimental)
// Large solids (many shapes, no meshes) use one data-driven shader per size
// tier: the tree is a program in a float texture, so adding or removing shapes
// never recompiles. packUniforms() then returns that program (8 texels a row).
bool useInterpreter(const Solid& s);
extern bool g_interpreterOff;                 // tests: always generate code
int  interpreterRows(const Solid& s);         // texture height (tier)
#ifndef QKSDF_INTERP_MIN_SHAPES
#define QKSDF_INTERP_MIN_SHAPES 40
#endif

// sdf_mesh.cpp
bool isMeshItem(CLxUser_Item& item);
bool findMeshChild(CLxUser_Item& shape, CLxUser_Item& mesh);
void meshField(ChanSource& src, CLxUser_Item& meshItem, int resolution, Node& n);
std::shared_ptr<const MeshSdfGrid> meshFieldBlocking(const std::string& meshIdent);
bool meshBoxInShapeSpace(CLxUser_Item& shape, CLxUser_ChannelRead& chan, double corners[8][3]);
// curve shapes: samples the curves of the shape's child mesh item (Modo's own
// curve evaluation, all curve types) and sets n.curve, n.lmin/lmax, n.hasBounds.
// Thickness tapers from rStart to rEnd (world units) along each curve.
void readCurve(ChanSource& src, CLxUser_Item& curveItem, float rStart, float rEnd, Node& n);
// the sampled curves as polylines in the shape's own space (wireframe, picking)

bool curveInShapeSpace(CLxUser_Item& shape, CLxUser_ChannelRead& chan, std::vector<double>& xyz, std::vector<int>& starts);
void collectMeshNodes(const Node& n, std::vector<const Node*>& out);   // in shader order

// sdf_cpu.cpp
// rgb: blended shape colour; mat: material index (-1 none) of the shape that
// makes the surface at p (largest blend weight; a cutter or intersector only
// when it has its own material)
float evalCPU(const Node& n, const float p[3], float* rgb = nullptr, int* mat = nullptr);

// util
void logInfo(const char* fmt, ...);
void logError(const char* fmt, ...);
void fileLog(const char* fmt, ...);            // /tmp/qksdf.log
std::string itemIdent(CLxUser_Item& item);

} // namespace qksdf
