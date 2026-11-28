// sdf_glsl.cpp -- qkSDF: GLSL code generation for one solid
//
// The structure of a solid (which shapes, which operations, nesting, mirror)
// is compiled into straight-line GLSL; every number that can change while the
// user drags (matrices, sizes, blend radii, colours) is a uniform. Moving or
// resizing therefore never recompiles, adding a shape or changing an operation
// does (a few milliseconds).
//
// Uniform layout, vec4 uD[]:
//   shape : 3 x world->local columns, params, misc(k, scale), bound(c, r), colour
//   group : 3 x world->local columns, 3 x local->world columns (mirror only),
//           misc(k)
#include "qksdf.hpp"
#include "mesh_sdf.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace qksdf {

namespace {

void pushCols(const float m[12], std::vector<float>& u) {
    for (int c = 0; c < 3; ++c) { u.push_back(m[c]); u.push_back(m[3 + c]); u.push_back(m[6 + c]); u.push_back(m[9 + c]); }
}
void push4(std::vector<float>& u, float a, float b, float c, float d) { u.push_back(a); u.push_back(b); u.push_back(c); u.push_back(d); }

void shapeParams(const Node& n, float p[4]) {
    const float hx = 0.5f * n.size[0], hy = 0.5f * n.size[1], hz = 0.5f * n.size[2];
    p[0] = p[1] = p[2] = p[3] = 0.0f;
    switch (n.shape) {
    case kSphere:   p[0] = hx; p[1] = hy; p[2] = hz; break;
    case kBox: {
        const float r = std::min(n.round, std::min(hx, std::min(hy, hz)));
        p[0] = hx - r; p[1] = hy - r; p[2] = hz - r; p[3] = r; break; }
    case kCylinder: {
        const float r = std::min(n.round, std::min(hx, std::min(hy, hz)));
        p[0] = hx; p[1] = hz; p[2] = hy; p[3] = r; break; }
    case kCapsule: {
        const float r = hx;
        p[0] = r; p[1] = std::max(0.0f, hy - r); break; }
    case kTorus: {
        const float rt = std::min(hy, hx);
        p[0] = std::max(0.0f, hx - rt); p[1] = rt; break; }
    case kCone: {
        const float r = std::min(n.round, std::min(hx, hy) * 0.5f);
        p[0] = hy; p[1] = hx; p[2] = 0.0f; p[3] = r; break; }
    case kMesh:
        for (int a = 0; a < 3; ++a) p[a] = 0.5f * (n.lmax[a] - n.lmin[a]);
        p[3] = n.field ? 1.0f : 0.0f;
        break;
    case kCurve:
        p[0] = float(n.curve.size() / 4);
        break;
    }
}

// vec4 slots of one shape: transform 3, params, misc, bound, colour (+ extras)
int shapeSlots(const Node& n) {
    if (n.shape == kMesh) return 10;
    if (n.shape == kCurve) return 7 + int(n.curve.size() / 4);
    return 7;
}

void packNode(const Node& n, std::vector<float>& u, int& meshes) {
    if (n.group) {
        pushCols(n.inv, u);
        if (n.mirror || n.repeats()) pushCols(n.fwd, u);
        push4(u, n.k, n.shell, float(n.repCount - 1), n.repStep);
        if (n.repeats()) push4(u, n.repCenter, 0, 0, 0);
        for (auto& c : n.children) packNode(c, u, meshes);
        return;
    }
    pushCols(n.inv, u);
    float p[4]; shapeParams(n, p);
    if (n.shape == kMesh && meshes++ >= QKSDF_MAX_MESHES) p[3] = 0.0f;   // no texture unit left: its box
    push4(u, p[0], p[1], p[2], p[3]);
    push4(u, n.k, n.scale, n.shell, 0);
    push4(u, n.bcenter[0], n.bcenter[1], n.bcenter[2], n.bradius);
    push4(u, n.color[0], n.color[1], n.color[2], 1.0f);
    if (n.shape == kMesh) {
        // texture coordinate of sample i is (i + 0.5) / n: uvw = (q - (origin - h/2)) / (h n)
        const MeshSdfGrid* g = n.field.get();
        if (g) {
            push4(u, g->origin[0] - 0.5f * g->h, g->origin[1] - 0.5f * g->h, g->origin[2] - 0.5f * g->h, float(n.fieldVersion));
            push4(u, 1.0f / (g->h * g->n[0]), 1.0f / (g->h * g->n[1]), 1.0f / (g->h * g->n[2]), g->h);
        } else {
            push4(u, 0, 0, 0, float(n.fieldVersion));
            push4(u, 0, 0, 0, 0);
        }
        push4(u, 0.5f * (n.lmin[0] + n.lmax[0]), 0.5f * (n.lmin[1] + n.lmax[1]), 0.5f * (n.lmin[2] + n.lmax[2]), 0.0f);
    }
    if (n.shape == kCurve) u.insert(u.end(), n.curve.begin(), n.curve.end());
}

// ---------------------------------------------------------------------------
// code emitters
// ---------------------------------------------------------------------------
struct Emitter {
    std::ostringstream o;
    int  slot = 0;          // running vec4 index into uD
    int  var  = 0;          // running variable id
    int  mesh = 0;          // running mesh texture index
    bool color = false;     // emit colour tracking

    std::string U(int i) { return "uD[" + std::to_string(i) + "]"; }

    // emits code for node n combining into accumulator (d, c) using point pv
    void node(const Node& n, const std::string& pv, const std::string& d, const std::string& c) {
        if (n.group) { group(n, pv, d, c); return; }
        const int b = slot; slot += shapeSlots(n);
        const std::string P = "vec4(" + pv + ",1.0)";
        const std::string q = "vec3(dot(" + P + "," + U(b) + "),dot(" + P + "," + U(b + 1) + "),dot(" + P + "," + U(b + 2) + "))";
        static const char* fn[] = {"sdEll", "sdRBox", "sdRCyl", "sdCaps", "sdTorus", "sdRCone"};
        std::string ds;
        if (n.shape == kMesh) {
            const int m = std::min(mesh++, QKSDF_MAX_MESHES - 1);
            ds = "(sdMeshT(" + q + ",uM" + std::to_string(m) + "," + U(b + 3) + "," + U(b + 7) + "," + U(b + 8) + "," + U(b + 9) + ")*" + U(b + 4) + ".y)";
        } else if (n.shape == kCurve) {
            ds = "(sdCurve(" + q + "," + std::to_string(b + 7) + "," + std::to_string(n.curve.size() / 4) + ")*" + U(b + 4) + ".y)";
        } else {
            ds = "(" + std::string(fn[n.shape]) + "(" + q + "," + U(b + 3) + ")*" + U(b + 4) + ".y)";
        }
        if (n.shell > 0.0f) ds = "(abs" + ds + "-" + U(b + 4) + ".z)";
        const std::string k = U(b + 4) + ".x";
        const std::string bs = "(length(" + pv + "-" + U(b + 5) + ".xyz)-" + U(b + 5) + ".w)";
        const bool smooth = n.k > 0.0f;
        const int id = var++;
        const std::string sv = "s" + std::to_string(id);
        switch (n.op) {
        case kAdd:
            o << "  if(" << bs << "<" << d << "+" << k << "){float " << sv << "=" << ds << ";";
            if (color) {
                if (smooth) o << "float h" << id << "=clamp(0.5+0.5*(" << sv << "-" << d << ")/" << k << ",0.0,1.0);"
                              << c << "=mix(" << U(b + 6) << ".rgb," << c << ",h" << id << ");"
                              << d << "=mix(" << sv << "," << d << ",h" << id << ")-" << k << "*h" << id << "*(1.0-h" << id << ");";
                else o << "if(" << sv << "<" << d << "){" << d << "=" << sv << ";" << c << "=" << U(b + 6) << ".rgb;}";
            } else {
                o << d << "=" << (smooth ? "smin(" : "min(") << d << "," << sv << (smooth ? "," + k : "") << ");";
            }
            o << "}\n";
            break;
        case kSubtract:
            o << "  if(" << bs << "<" << k << "-" << d << "){" << d << "=" << (smooth ? "smax(" : "max(") << d << ",-" << ds << (smooth ? "," + k : "") << ");}\n";
            break;
        default:
            o << "  " << d << "=" << (smooth ? "smax(" : "max(") << d << "," << ds << (smooth ? "," + k : "") << ");\n";
            break;
        }
    }

    void group(const Node& n, const std::string& pv, const std::string& d, const std::string& c) {
        const bool xf = n.mirror || n.repeats();
        const int b = slot; slot += 3 + (xf ? 3 : 0) + 1 + (n.repeats() ? 1 : 0);
        const int kslot = b + 3 + (xf ? 3 : 0);
        const int id = var++;
        const std::string I = std::to_string(id);
        const std::string gp = "p" + I, gd = "d" + I, gc = "c" + I;
        const std::string P = "vec4(" + pv + ",1.0)";
        auto toWorld = [&](const std::string& l) {
            const std::string L = "vec4(" + l + ",1.0)";
            return "vec3(dot(" + L + "," + U(b + 3) + "),dot(" + L + "," + U(b + 4) + "),dot(" + L + "," + U(b + 5) + "))";
        };
        o << "  {vec3 " << gp << "=" << pv << ";";
        if (n.repeats()) {
            // linear array: the two cells nearest to the point (content may reach
            // into the neighbour cell), hard union of the two results
            const char ax = "xyz"[n.repAxis - 1];
            const std::string m = U(kslot), l = "l" + I, u = "u" + I, i0 = "i" + I + "a", i1 = "i" + I + "b";
            o << "float R" << I << "=1e10;";
            if (color) o << "vec3 C" << I << "=vec3(0.7);";
            o << "vec3 " << l << "=vec3(dot(" << P << "," << U(b) << "),dot(" << P << "," << U(b + 1) << "),dot(" << P << "," << U(b + 2) << "));";
            o << "float " << u << "=(" << l << "." << ax << "-" << U(kslot + 1) << ".x)/" << m << ".w;";
            o << "float " << i0 << "=clamp(floor(" << u << "+0.5),0.0," << m << ".z);";
            o << "float " << i1 << "=clamp(" << i0 << "+(" << u << ">" << i0 << "?1.0:-1.0),0.0," << m << ".z);\n";
            o << "  for(int j" << I << "=0;j" << I << "<2;j" << I << "++){vec3 q" << I << "=" << l << ";q" << I << "." << ax << "-=" << m << ".w*(j" << I << "==0?" << i0 << ":" << i1 << ");";
            if (n.mirror) { const char mx = "xyz"[n.mirror - 1]; o << "q" << I << "." << mx << "=abs(q" << I << "." << mx << ");"; }
            o << gp << "=" << toWorld("q" + I) << ";";
        } else if (n.mirror) {
            const std::string l = "l" + I;
            const char ax = "xyz"[n.mirror - 1];
            o << "vec3 " << l << "=vec3(dot(" << P << "," << U(b) << "),dot(" << P << "," << U(b + 1) << "),dot(" << P << "," << U(b + 2) << "));";
            o << l << "." << ax << "=abs(" << l << "." << ax << ");";
            o << gp << "=" << toWorld(l) << ";";
        }
        o << "float " << gd << "=1e10;";
        if (color) o << "vec3 " << gc << "=vec3(0.7);";
        o << "\n";
        for (auto& ch : n.children) node(ch, gp, gd, gc);
        if (n.repeats()) {
            o << "  if(" << gd << "<R" << I << "){R" << I << "=" << gd << ";";
            if (color) o << "C" << I << "=" << gc << ";";
            o << "}}\n  float " << gd << "=R" << I << ";";
            if (color) o << "vec3 " << gc << "=C" << I << ";";
            o << "\n";
        }
        if (n.shell > 0.0f) o << "  " << gd << "=abs(" << gd << ")-" << U(kslot) << ".y;\n";
        // combine the group into the parent accumulator
        const std::string k = U(kslot) + ".x";
        const bool smooth = n.k > 0.0f;
        if (d.empty()) {   // root
            o << "  res=" << gd << ";";
            if (color) o << "col=" << gc << ";";
            o << "}\n";
            return;
        }
        switch (n.op) {
        case kAdd:
            if (color) {
                if (smooth) o << "  float h" << id << "=clamp(0.5+0.5*(" << gd << "-" << d << ")/" << k << ",0.0,1.0);"
                              << c << "=mix(" << gc << "," << c << ",h" << id << ");"
                              << d << "=mix(" << gd << "," << d << ",h" << id << ")-" << k << "*h" << id << "*(1.0-h" << id << ");";
                else o << "  if(" << gd << "<" << d << "){" << d << "=" << gd << ";" << c << "=" << gc << ";}";
            } else o << "  " << d << "=" << (smooth ? "smin(" : "min(") << d << "," << gd << (smooth ? "," + k : "") << ");";
            break;
        case kSubtract:
            o << "  " << d << "=" << (smooth ? "smax(" : "max(") << d << ",-" << gd << (smooth ? "," + k : "") << ");";
            break;
        default:
            o << "  " << d << "=" << (smooth ? "smax(" : "max(") << d << "," << gd << (smooth ? "," + k : "") << ");";
            break;
        }
        o << "}\n";
    }
};

int countVec4(const Node& n) {
    if (n.group) { int c = 3 + (n.mirror || n.repeats() ? 3 : 0) + 1 + (n.repeats() ? 1 : 0); for (auto& ch : n.children) c += countVec4(ch); return c; }
    return shapeSlots(n);
}

bool hasCurve(const Node& n) {
    if (!n.group) return n.shape == kCurve;
    for (auto& ch : n.children) if (hasCurve(ch)) return true;
    return false;
}

int countMeshes(const Node& n) {
    if (!n.group) return n.shape == kMesh ? 1 : 0;
    int c = 0; for (auto& ch : n.children) c += countMeshes(ch); return c;
}

const char* kLib = R"GLSL(
float smin(float a,float b,float k){float h=clamp(0.5+0.5*(b-a)/k,0.0,1.0);return mix(b,a,h)-k*h*(1.0-h);}
float smax(float a,float b,float k){return -smin(-a,-b,k);}
float sdEll(vec3 p,vec4 r){
  if(abs(r.x-r.y)+abs(r.y-r.z)<1e-6) return length(p)-r.x;
  float k0=length(p/r.xyz);float k1=length(p/(r.xyz*r.xyz));return k0*(k0-1.0)/max(k1,1e-8);}
float sdRBox(vec3 p,vec4 b){vec3 q=abs(p)-b.xyz;return length(max(q,0.0))+min(max(q.x,max(q.y,q.z)),0.0)-b.w;}
float sdRCyl(vec3 p,vec4 c){
  float rm=min(c.x,c.y);vec2 xz=p.xz*vec2(rm/c.x,rm/c.y);
  vec2 d=vec2(length(xz)-rm+c.w,abs(p.y)-c.z+c.w);
  return min(max(d.x,d.y),0.0)+length(max(d,0.0))-c.w;}
float sdCaps(vec3 p,vec4 c){p.y-=clamp(p.y,-c.y,c.y);return length(p)-c.x;}
float sdTorus(vec3 p,vec4 t){vec2 q=vec2(length(p.xz)-t.x,p.y);return length(q)-t.y;}
float sdRCone(vec3 p,vec4 c){
  float h=c.x-c.w,r1=max(c.y-c.w,0.0),r2=c.z;
  vec2 q=vec2(length(p.xz),p.y);vec2 k1=vec2(r2,h);vec2 k2=vec2(r2-r1,2.0*h);
  vec2 ca=vec2(q.x-min(q.x,(q.y<0.0)?r1:r2),abs(q.y)-h);
  vec2 cb=q-k1+k2*clamp(dot(k1-q,k2)/dot(k2,k2),0.0,1.0);
  float s=(cb.x<0.0&&ca.y<0.0)?-1.0:1.0;
  return s*sqrt(min(dot(ca,ca),dot(cb,cb)))-c.w;}
)GLSL";

const char* kMeshLib = R"GLSL(
float sdMeshT(vec3 q,sampler3D t,vec4 hb,vec4 g0,vec4 gi,vec4 tc){
  vec3 d=abs(q-tc.xyz)-hb.xyz;
  float box=length(max(d,0.0))+min(max(d.x,max(d.y,d.z)),0.0);
  if(hb.w<0.5) return box;
  vec3 uvw=(q-g0.xyz)*gi.xyz;
  vec3 e=0.5*gi.w*gi.xyz;
  vec3 uc=clamp(uvw,e,1.0-e);
  float s=texture3D(t,uc).r;
  float o=length((uvw-uc)/gi.xyz);
  return o>0.0?sqrt(o*o+s*max(s,0.0)):s;}
)GLSL";

// tapered tube along sampled curves: round cones between consecutive samples
// (w = radius, negative on the first sample of a curve: no segment into it)
const char* kCurveLib = R"GLSL(
float sdSeg(vec3 p,vec4 A,vec4 B){
  vec3 a=A.xyz,b=B.xyz;float r1=abs(A.w),r2=B.w;
  vec3 ba=b-a;float l2=dot(ba,ba);float rr=r1-r2;float a2=l2-rr*rr;
  if(a2<=1e-12) return r1>r2?length(p-a)-r1:length(p-b)-r2;
  float il2=1.0/l2;vec3 pa=p-a;float y=dot(pa,ba);float z=y-l2;
  vec3 xv=pa*l2-ba*y;float x2=dot(xv,xv);float y2=y*y*l2;float z2=z*z*l2;
  float k=sign(rr)*rr*rr*x2;
  if(sign(z)*a2*z2>k) return sqrt(x2+z2)*il2-r2;
  if(sign(y)*a2*y2<k) return sqrt(x2+y2)*il2-r1;
  return (sqrt(x2*a2*il2)+y*rr)*il2-r1;}
float sdCurve(vec3 p,int b,int n){
  float d=1e10;
  for(int i=0;i<CURVE_MAX;i++){
    if(i>=n-1) break;
    vec4 B=uD[b+i+1];
    if(B.w<=0.0) continue;
    vec4 A=uD[b+i];
    // bounding sphere of the segment first: most segments are far away
    if(length(p-0.5*(A.xyz+B.xyz))-0.5*length(B.xyz-A.xyz)-max(abs(A.w),B.w)<d) d=min(d,sdSeg(p,A,B));}
  return d;}
)GLSL";

const char* kMain = R"GLSL(
uniform mat4 uInvMVP;
uniform mat4 uMVP;
uniform vec4 uViewport;   // x y w h of the target, in pixels
uniform vec3 uBMin;
uniform vec3 uBMax;
uniform vec2 uFoot;       // pixel footprint: at t=0, growth per unit t
uniform int  uSteps;

vec2 boxHit(vec3 ro,vec3 rd){
  vec3 inv=1.0/rd;vec3 t0=(uBMin-ro)*inv;vec3 t1=(uBMax-ro)*inv;
  vec3 tn=min(t0,t1),tf=max(t0,t1);
  return vec2(max(max(tn.x,tn.y),tn.z),min(min(tf.x,tf.y),tf.z));}

vec3 calcNormal(vec3 p,float h){
  const vec2 e=vec2(1.0,-1.0);
  return normalize(e.xyy*map(p+e.xyy*h)+e.yyx*map(p+e.yyx*h)+e.yxy*map(p+e.yxy*h)+e.xxx*map(p+e.xxx*h));}

void main(){
  vec2 ndc=((gl_FragCoord.xy-uViewport.xy)/uViewport.zw)*2.0-1.0;
  vec4 pn=uInvMVP*vec4(ndc,-1.0,1.0);
  vec4 pf=uInvMVP*vec4(ndc, 1.0,1.0);
  vec3 ro=pn.xyz/pn.w;vec3 re=pf.xyz/pf.w;
  vec3 rd=normalize(re-ro);
  float tmax=length(re-ro);
  vec2 bh=boxHit(ro,rd);
  if(bh.x>bh.y||bh.y<0.0) discard;
  float t=max(bh.x,0.0);float tend=min(bh.y,tmax);
  bool hit=false;float d=0.0;
  for(int i=0;i<512;i++){
    if(i>=uSteps) break;
    d=map(ro+rd*t);
    float eps=0.5*(uFoot.x+uFoot.y*t);
    if(d<eps){hit=true;break;}
    t+=d;
    if(t>tend) break;
  }
  if(!hit) discard;
  vec3 p=ro+rd*t;
  float fp=max(uFoot.x+uFoot.y*t,1e-5);
  vec3 n=calcNormal(p,fp*0.5);
  vec3 base=SHADE_BASE;
  vec3 v=-rd;
  // studio clay: key from upper left of the view, hemisphere fill, rim
  vec3 key=normalize(v+vec3(0.0,0.6,0.0)+0.3*normalize(cross(v,vec3(0.0,1.0,0.0))+1e-4));
  float dif=clamp(dot(n,key),0.0,1.0);
  float hemi=0.5+0.5*n.y;
  float ao=1.0;
  AO_CODE
  float rim=pow(1.0-clamp(dot(n,v),0.0,1.0),4.0);
  float spec=pow(clamp(dot(reflect(-key,n),v),0.0,1.0),24.0);
  vec3 col=base*(0.18+0.62*dif+0.28*hemi)*ao+vec3(0.16)*spec*ao+rim*vec3(0.10,0.12,0.14);
  NORMAL_VIEW
  vec4 clip=uMVP*vec4(p,1.0);
  gl_FragDepth=gl_DepthRange.near+gl_DepthRange.diff*(clip.z/clip.w*0.5+0.5);
  gl_FragColor=vec4(pow(col,vec3(0.4545)),1.0);
}
)GLSL";

void replaceAll(std::string& s, const std::string& a, const std::string& b) {
    for (size_t pos = 0; (pos = s.find(a, pos)) != std::string::npos; pos += b.size()) s.replace(pos, a.size(), b);
}

} // namespace

void shapeParamsOf(const Node& n, float p[4]) { shapeParams(n, p); }

namespace { void packProgram(const Node& n, std::vector<float>& u); }

void packUniforms(const Solid& s, std::vector<float>& u) {
    u.clear();
    if (useInterpreter(s)) { packProgram(s.root, u); return; }
    int meshes = 0;
    packNode(s.root, u, meshes);
}

// ---------------------------------------------------------------------------
// interpreter program: rows of 8 RGBA texels
//   shape : (0, op, k, type) inv0 inv1 inv2 params bound(c,r) colour(rgb,scale) (shell)
//   push  : (1, mirror, 0, 0) inv0 inv1 inv2 fwd0 fwd1 fwd2 -    (arrays: code generation only)
//   pop   : (2, op, k, shell) ...
// ---------------------------------------------------------------------------
namespace {
int countShapesG(const Node& n) { if (!n.group) return 1; int c = 0; for (auto& ch : n.children) c += countShapesG(ch); return c; }
int countRows(const Node& n) { if (!n.group) return 1; int c = 2; for (auto& ch : n.children) c += countRows(ch); return c; }
void row(std::vector<float>& u, const float a[4], const float* cols /*12 or null*/, const float* more /*16 or null*/) {
    u.insert(u.end(), a, a + 4);
    for (int c = 0; c < 3; ++c) { if (cols) { u.push_back(cols[c]); u.push_back(cols[3 + c]); u.push_back(cols[6 + c]); u.push_back(cols[9 + c]); } else u.insert(u.end(), 4, 0.0f); }
    for (int i = 0; i < 16; ++i) u.push_back(more ? more[i] : 0.0f);
}
void packProgram(const Node& n, std::vector<float>& u) {
    if (n.group) {
        const float h[4] = {1.0f, float(n.mirror), 0.0f, 0.0f};
        float fwd[16] = {0};
        for (int c = 0; c < 3; ++c) { fwd[4 * c] = n.fwd[c]; fwd[4 * c + 1] = n.fwd[3 + c]; fwd[4 * c + 2] = n.fwd[6 + c]; fwd[4 * c + 3] = n.fwd[9 + c]; }
        row(u, h, n.inv, fwd);
        for (auto& c : n.children) packProgram(c, u);
        const float e[4] = {2.0f, float(n.op), n.k, n.shell};
        row(u, e, nullptr, nullptr);
        return;
    }
    const float h[4] = {0.0f, float(n.op), n.k, float(n.shape)};
    float p[4]; shapeParams(n, p);
    const float more[16] = {p[0], p[1], p[2], p[3],
                            n.bcenter[0], n.bcenter[1], n.bcenter[2], n.bradius,
                            n.color[0], n.color[1], n.color[2], n.scale,
                            n.shell, 0, 0, 0};
    row(u, h, n.inv, more);
}
// meshes (3D textures) and arrays (two-cell loop) exist in generated code only
bool needsCodegen(const Node& n) { if (!n.group) return n.shape == kMesh || n.shape == kCurve; if (n.repeats()) return true; for (auto& c : n.children) if (needsCodegen(c)) return true; return false; }
} // namespace

bool g_interpreterOff = false;
bool useInterpreter(const Solid& s) { return !g_interpreterOff && countShapesG(s.root) >= QKSDF_INTERP_MIN_SHAPES && !needsCodegen(s.root); }
int interpreterRows(const Solid& s) { int r = 64; const int need = countRows(s.root); while (r < need) r *= 2; return r; }

void collectMeshNodes(const Node& n, std::vector<const Node*>& out) {
    if (!n.group) { if (n.shape == kMesh) out.push_back(&n); return; }
    for (auto& c : n.children) collectMeshNodes(c, out);
}


namespace {
const char* kInterp = R"GLSL(
uniform sampler2D uProg;
uniform int   uCount;
uniform float uRows;
vec4 F(int i,int j){return texture2D(uProg,vec2((float(j)+0.5)*0.125,(float(i)+0.5)/uRows));}
float shapeDist(int t,vec3 q,vec4 a){
  if(t==0) return sdEll(q,a);
  if(t==1) return sdRBox(q,a);
  if(t==2) return sdRCyl(q,a);
  if(t==3) return sdCaps(q,a);
  if(t==4) return sdTorus(q,a);
  return sdRCone(q,a);}
void comb(int op,float k,inout float d,inout vec3 c,float ds,vec3 cs){
  if(op==0){
    if(k>0.0){float h=clamp(0.5+0.5*(ds-d)/k,0.0,1.0);COLMIX d=mix(ds,d,h)-k*h*(1.0-h);}
    else if(ds<d){d=ds;COLSET}
  }else if(op==1){d=k>0.0?smax(d,-ds,k):max(d,-ds);}
  else{d=k>0.0?smax(d,ds,k):max(d,ds);}}
FUNC(vec3 p0){
  float sd[8];vec3 sp[8];vec3 sc[8];
  int top=-1;vec3 p=p0;float d=1e10;vec3 c=vec3(0.7);
  for(int i=0;i<ROWS;i++){
    if(i>=uCount) break;
    vec4 h=F(i,0);int kind=int(h.x+0.5);
    if(kind==0){
      vec4 b=F(i,5);float k=h.z;int op=int(h.y+0.5);
      float bs=length(p-b.xyz)-b.w;
      bool need=(op==0)?(bs<d+k):((op==1)?(bs<k-d):true);
      if(need){
        vec4 P=vec4(p,1.0);vec3 q=vec3(dot(P,F(i,1)),dot(P,F(i,2)),dot(P,F(i,3)));
        vec4 cl=F(i,6);
        float ds=shapeDist(int(h.w+0.5),q,F(i,4))*cl.w;float sh=F(i,7).x;
        comb(op,k,d,c,sh>0.0?abs(ds)-sh:ds,cl.rgb);
      }
    }else if(kind==1){
      if(top<7){top++;sp[top]=p;sd[top]=d;sc[top]=c;}
      int m=int(h.y+0.5);
      if(m>0){
        vec4 P=vec4(p,1.0);vec3 l=vec3(dot(P,F(i,1)),dot(P,F(i,2)),dot(P,F(i,3)));
        if(m==1) l.x=abs(l.x); else if(m==2) l.y=abs(l.y); else l.z=abs(l.z);
        vec4 L=vec4(l,1.0);p=vec3(dot(L,F(i,4)),dot(L,F(i,5)),dot(L,F(i,6)));
      }
      d=1e10;c=vec3(0.7);
    }else{
      float gd=h.w>0.0?abs(d)-h.w:d;vec3 gc=c;
      if(top>=0){d=sd[top];c=sc[top];p=sp[top];top--;}
      comb(int(h.y+0.5),h.z,d,c,gd,gc);
    }
  }
  RET}
)GLSL";
} // namespace

std::string buildInterpreter(const Solid& s) {
    const int rows = interpreterRows(s);
    std::string src = "#version 120\n";
    src += kLib;
    std::string body = kInterp;
    std::string withColor = body, plain = body;
    replaceAll(plain, "COLMIX", ""); replaceAll(plain, "COLSET", ""); replaceAll(plain, "FUNC", "float map"); replaceAll(plain, "RET", "return d;");
    replaceAll(withColor, "uniform sampler2D uProg;\nuniform int   uCount;\nuniform float uRows;\nvec4 F(int i,int j){return texture2D(uProg,vec2((float(j)+0.5)*0.125,(float(i)+0.5)/uRows));}\n", "");
    replaceAll(withColor, "float shapeDist(", "float shapeDistC(");
    replaceAll(withColor, "return shapeDist", "return shapeDistC"); // not used, keeps names unique
    replaceAll(withColor, "void comb(", "void combC(");
    replaceAll(withColor, "float ds=shapeDist(", "float ds=shapeDistC(");
    replaceAll(withColor, "comb(op,k,d,c,sh>0.0", "combC(op,k,d,c,sh>0.0");
    replaceAll(withColor, "comb(int(h.y+0.5)", "combC(int(h.y+0.5)");
    replaceAll(withColor, "COLMIX", "c=mix(cs,c,h);"); replaceAll(withColor, "COLSET", "c=cs;");
    replaceAll(withColor, "FUNC", "vec3 mapColor"); replaceAll(withColor, "RET", "return c;");
    replaceAll(plain, "ROWS", std::to_string(rows)); replaceAll(withColor, "ROWS", std::to_string(rows));
    src += plain;
    if (s.shading == 1) src += withColor;
    return src;
}

std::string buildFragmentShader(const Solid& s) {
    if (useInterpreter(s)) {
        std::string m = kMain;
        replaceAll(m, "SHADE_BASE", s.shading == 1 ? "pow(mapColor(p),vec3(2.2))" : "vec3(0.42,0.42,0.44)");
        replaceAll(m, "AO_CODE", s.quality >= 1
            ? "{float S=length(uBMax-uBMin);float occ=0.0;float sc=1.0;for(int j=1;j<=4;j++){float hh=fp*2.0+0.012*S*float(j);occ+=max(hh-map(p+n*hh),0.0)*sc;sc*=0.6;}ao=clamp(1.0-2.5*occ/(0.03*S+fp),0.3,1.0);}"
            : "");
        replaceAll(m, "NORMAL_VIEW", s.shading == 2 ? "col=pow(n*0.5+0.5,vec3(2.2));" : "");
        return buildInterpreter(s) + m;
    }
    const int nvec = std::max(1, countVec4(s.root));
    std::ostringstream src;
    src << "#version 120\n";
    src << "uniform vec4 uD[" << nvec << "];\n";
    const int nm = std::min(countMeshes(s.root), int(QKSDF_MAX_MESHES));
    for (int m = 0; m < nm; ++m) src << "uniform sampler3D uM" << m << ";\n";
    src << kLib;
    if (nm) src << kMeshLib;
    if (hasCurve(s.root)) { std::string c = kCurveLib; replaceAll(c, "CURVE_MAX", std::to_string(QKSDF_MAX_CURVE_PTS)); src << c; }

    Emitter e;
    e.color = false;
    e.o << "float map(vec3 p){float res=1e10;\n";
    e.group(s.root, "p", "", "");
    e.o << "  return res;}\n";
    src << e.o.str();

    if (s.shading == 1) {
        Emitter c;
        c.color = true;
        c.o << "vec3 mapColor(vec3 p){float res=1e10;vec3 col=vec3(0.7);\n";
        c.group(s.root, "p", "", "");
        c.o << "  return col;}\n";
        src << c.o.str();
    }

    std::string m = kMain;
    replaceAll(m, "SHADE_BASE", s.shading == 1 ? "pow(mapColor(p),vec3(2.2))" : "vec3(0.42,0.42,0.44)");
    replaceAll(m, "AO_CODE", s.quality >= 1
        ? "{float S=length(uBMax-uBMin);float occ=0.0;float sc=1.0;for(int j=1;j<=4;j++){float hh=fp*2.0+0.012*S*float(j);occ+=max(hh-map(p+n*hh),0.0)*sc;sc*=0.6;}ao=clamp(1.0-2.5*occ/(0.03*S+fp),0.3,1.0);}"
        : "");
    replaceAll(m, "NORMAL_VIEW", s.shading == 2 ? "col=pow(n*0.5+0.5,vec3(2.2));" : "");
    src << m;
    return src.str();
}

// ---------------------------------------------------------------------------
// Octane Vectron (OSL) -- same tree, for rendering without meshing.
// Experimental: emitted as text, values baked in (re-export after edits).
// ---------------------------------------------------------------------------
namespace {
struct OslEmitter {
    std::ostringstream o;
    int var = 0;
    static std::string f(float v) { char b[32]; std::snprintf(b, sizeof(b), "%.6g", double(v)); return b; }
    static std::string loc(const float m[12], const std::string& pv) {
        std::string s = "point(";
        for (int c = 0; c < 3; ++c) {
            if (c) s += ",";
            s += pv + "[0]*" + f(m[c]) + "+" + pv + "[1]*" + f(m[3 + c]) + "+" + pv + "[2]*" + f(m[6 + c]) + "+" + f(m[9 + c]);
        }
        return s + ")";
    }
    void node(const Node& n, const std::string& pv, const std::string& d) {
        if (n.group) { group(n, pv, d); return; }
        float p[4]; shapeParams(n, p);
        static const char* fn[] = {"sdEll", "sdRBox", "sdRCyl", "sdCaps", "sdTorus", "sdRCone"};
        std::string ds;
        if (n.shape == kMesh) {   // Vectron has no access to the grid: its bounding box stands in
            const float c[3] = {0.5f * (n.lmin[0] + n.lmax[0]), 0.5f * (n.lmin[1] + n.lmax[1]), 0.5f * (n.lmin[2] + n.lmax[2])};
            ds = "sdRBox(" + loc(n.inv, pv) + "-point(" + f(c[0]) + "," + f(c[1]) + "," + f(c[2]) + ")," + f(p[0]) + "," + f(p[1]) + "," + f(p[2]) + ",0)*" + f(n.scale) + " /* mesh " + n.meshIdent + ": bounding box only */";
        } else if (n.shape == kCurve) {
            // the samples are baked in: one round cone per segment
            const int id = var++;
            const std::string q = "cq" + std::to_string(id), cd = "cd" + std::to_string(id);
            o << "    point " << q << " = " << loc(n.inv, pv) << ";\n    float " << cd << " = 1e10;\n";
            const std::vector<float>& c = n.curve;
            for (size_t i = 4; i + 3 < c.size(); i += 4) {
                if (c[i + 3] < 0.0f) continue;
                o << "    " << cd << " = min(" << cd << ", sdSeg(" << q << ", point(" << f(c[i - 4]) << "," << f(c[i - 3]) << "," << f(c[i - 2]) << "), " << f(std::fabs(c[i - 1]))
                  << ", point(" << f(c[i]) << "," << f(c[i + 1]) << "," << f(c[i + 2]) << "), " << f(c[i + 3]) << "));\n";
            }
            ds = cd + "*" + f(n.scale);
        } else {
            ds = std::string(fn[n.shape]) + "(" + loc(n.inv, pv) + "," + f(p[0]) + "," + f(p[1]) + "," + f(p[2]) + "," + f(p[3]) + ")*" + f(n.scale);
        }
        if (n.shell > 0.0f) ds = "(fabs(" + ds + ") - " + f(n.shell) + ")";
        const bool sm = n.k > 0.0f;
        if (n.op == kAdd)           o << "    " << d << " = " << (sm ? "smin(" : "min(") << d << ", " << ds << (sm ? ", " + f(n.k) : "") << ");\n";
        else if (n.op == kSubtract) o << "    " << d << " = " << (sm ? "smax(" : "max(") << d << ", -" << ds << (sm ? ", " + f(n.k) : "") << ");\n";
        else                        o << "    " << d << " = " << (sm ? "smax(" : "max(") << d << ", " << ds << (sm ? ", " + f(n.k) : "") << ");\n";
    }
    void group(const Node& n, const std::string& pv, const std::string& d) {
        const int id = var++;
        const std::string gp = "gp" + std::to_string(id), gd = "gd" + std::to_string(id);
        const std::string I = std::to_string(id);
        if (n.repeats()) {
            const int a = n.repAxis - 1;
            o << "    float gR" << I << " = 1e10;\n";
            o << "    point gl" << I << " = " << loc(n.inv, pv) << ";\n";
            o << "    float gu" << I << " = (gl" << I << "[" << a << "] - " << f(n.repCenter) << ") / " << f(n.repStep) << ";\n";
            o << "    float gi" << I << " = clamp(floor(gu" << I << " + 0.5), 0.0, " << f(float(n.repCount - 1)) << ");\n";
            o << "    float gk" << I << " = clamp(gi" << I << " + (gu" << I << " > gi" << I << " ? 1.0 : -1.0), 0.0, " << f(float(n.repCount - 1)) << ");\n";
            o << "    for (int j" << I << " = 0; j" << I << " < 2; j" << I << "++) {\n";
            o << "    point gq" << I << " = gl" << I << ";\n";
            o << "    gq" << I << "[" << a << "] -= " << f(n.repStep) << " * (j" << I << " == 0 ? gi" << I << " : gk" << I << ");\n";
            if (n.mirror) o << "    gq" << I << "[" << (n.mirror - 1) << "] = fabs(gq" << I << "[" << (n.mirror - 1) << "]);\n";
            o << "    point " << gp << " = " << loc(n.fwd, "gq" + I) << ";\n";
        } else {
            o << "    point " << gp << " = " << pv << ";\n";
            if (n.mirror) {
                o << "    point gl" << I << " = " << loc(n.inv, pv) << ";\n";
                o << "    gl" << I << "[" << (n.mirror - 1) << "] = fabs(gl" << I << "[" << (n.mirror - 1) << "]);\n";
                o << "    " << gp << " = " << loc(n.fwd, "gl" + I) << ";\n";
            }
        }
        const std::string gdi = n.repeats() ? gd + "c" : gd;    // one name per scope
        o << "    float " << gdi << " = 1e10;\n";
        for (auto& c : n.children) node(c, gp, gdi);
        if (n.repeats()) o << "    gR" << I << " = min(gR" << I << ", " << gdi << ");\n    }\n    float " << gd << " = gR" << I << ";\n";
        if (n.shell > 0.0f) o << "    " << gd << " = fabs(" << gd << ") - " << f(n.shell) << ";\n";
        if (d.empty()) { o << "    res = " << gd << ";\n"; return; }
        const bool sm = n.k > 0.0f;
        if (n.op == kAdd)           o << "    " << d << " = " << (sm ? "smin(" : "min(") << d << ", " << gd << (sm ? ", " + f(n.k) : "") << ");\n";
        else if (n.op == kSubtract) o << "    " << d << " = " << (sm ? "smax(" : "max(") << d << ", -" << gd << (sm ? ", " + f(n.k) : "") << ");\n";
        else                        o << "    " << d << " = " << (sm ? "smax(" : "max(") << d << ", " << gd << (sm ? ", " + f(n.k) : "") << ");\n";
    }
};
} // namespace

std::string buildVectronOSL(const Solid& s) {
    OslEmitter e;
    e.group(s.root, "P", "");
    std::ostringstream o;
    o << "// qkSDF " << QKSDF_VERSION << " -- Octane Vectron export of " << s.ident << "\n"
      << "#include <octane-oslintrin.h>\n\n"
      << "float smin(float a, float b, float k) { float h = clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0); return mix(b, a, h) - k * h * (1.0 - h); }\n"
      << "float smax(float a, float b, float k) { return -smin(-a, -b, k); }\n"
      << "float sdEll(point p, float a, float b, float c, float w) { vector r = vector(a, b, c); float k0 = length(p / r); float k1 = length(p / (r * r)); return k0 * (k0 - 1.0) / max(k1, 1e-8); }\n"
      << "float sdRBox(point p, float a, float b, float c, float r) { vector q = vector(fabs(p[0]) - a, fabs(p[1]) - b, fabs(p[2]) - c); return length(max(q, vector(0))) + min(max(q[0], max(q[1], q[2])), 0.0) - r; }\n"
      << "float sdRCyl(point p, float rx, float rz, float h, float r) { float rm = min(rx, rz); float l = hypot(p[0] * rm / rx, p[2] * rm / rz); float dx = l - rm + r, dy = fabs(p[1]) - h + r; return min(max(dx, dy), 0.0) + hypot(max(dx, 0.0), max(dy, 0.0)) - r; }\n"
      << "float sdCaps(point p, float r, float h, float u, float v) { return length(vector(p[0], p[1] - clamp(p[1], -h, h), p[2])) - r; }\n"
      << "float sdTorus(point p, float R, float r, float u, float v) { return hypot(hypot(p[0], p[2]) - R, p[1]) - r; }\n"
      << "float sdRCone(point p, float hh, float r1, float r2, float rr) { float h = hh - rr; float rb = max(r1 - rr, 0.0); float qx = hypot(p[0], p[2]), qy = p[1];\n"
      << "    float cax = qx - min(qx, qy < 0.0 ? rb : r2), cay = fabs(qy) - h; float k2x = r2 - rb, k2y = 2.0 * h;\n"
      << "    float tt = clamp(((r2 - qx) * k2x + (h - qy) * k2y) / (k2x * k2x + k2y * k2y), 0.0, 1.0);\n"
      << "    float cbx = qx - r2 + k2x * tt, cby = qy - h + k2y * tt; float s = (cbx < 0.0 && cay < 0.0) ? -1.0 : 1.0;\n"
      << "    return s * sqrt(min(cax * cax + cay * cay, cbx * cbx + cby * cby)) - rr; }\n"
      << "float sdSeg(point p, point a, float r1, point b, float r2) { vector ba = b - a; float l2 = dot(ba, ba); float rr = r1 - r2; float a2 = l2 - rr * rr;\n"
      << "    if (a2 <= 1e-12) return r1 > r2 ? length(p - a) - r1 : length(p - b) - r2;\n"
      << "    float il2 = 1.0 / l2; vector pa = p - a; float y = dot(pa, ba); float z = y - l2; vector xv = pa * l2 - ba * y; float x2 = dot(xv, xv);\n"
      << "    float y2 = y * y * l2, z2 = z * z * l2; float k = sign(rr) * rr * rr * x2;\n"
      << "    if (sign(z) * a2 * z2 > k) return sqrt(x2 + z2) * il2 - r2;\n"
      << "    if (sign(y) * a2 * y2 < k) return sqrt(x2 + y2) * il2 - r1;\n"
      << "    return (sqrt(x2 * a2 * il2) + y * rr) * il2 - r1; }\n\n"
      << "shader qkSDF_" << "Vectron(\n"
      << "    float bounds = " << OslEmitter::f(std::max({s.bmax[0] - s.bmin[0], s.bmax[1] - s.bmin[1], s.bmax[2] - s.bmin[2]})) << ",\n"
      << "    output _sdf out = _SDFDEF)\n{\n"
      << "    float res = 1e10;\n"
      << e.o.str()
      << "    out.dist = res;\n}\n";
    return o.str();
}

} // namespace qksdf
