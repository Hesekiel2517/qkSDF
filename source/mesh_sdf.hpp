// mesh_sdf.hpp -- qkSDF: triangle mesh -> signed distance grid (no SDK, no OpenVDB)
//
// Used for mesh shapes: the mesh is converted once, in its own local space,
// into a dense grid of signed distances. The raymarcher samples it as a 3D
// texture; moving, rotating or scaling the mesh item never recomputes it.
//
//  1. exact point-triangle distances in a narrow band around the surface
//  2. inside/outside by ray parity along X, Y and Z, majority of the three
//     (tolerates small holes and stray triangles)
//  3. distances outside the band by a 3x3x3 chamfer sweep, scaled down so
//     the field never overestimates (safe for sphere tracing)
#pragma once

#include <cstdint>
#include <vector>

namespace qksdf {

struct MeshSdfGrid {
    int   n[3] = {0, 0, 0};          // samples per axis
    float origin[3] = {0, 0, 0};     // position of sample (0,0,0), local space
    float h = 1.0f;                  // spacing
    float bmin[3] = {0, 0, 0}, bmax[3] = {0, 0, 0};   // tight bounds of the triangles
    std::vector<float> d;            // n[0]*n[1]*n[2], x fastest; negative inside
    long  triangles = 0;
    double ms = 0.0;                 // build time

    bool  valid() const { return !d.empty(); }
    float at(int x, int y, int z) const { return d[(size_t(z) * n[1] + y) * n[0] + x]; }
    // trilinear sample in local space; outside the grid: distance to the
    // tight bounds (a lower bound of the true distance)
    float sample(const float p[3]) const;
};

// tris: 9 floats per triangle (local space). resolution: samples along the
// longest side (16..512). Runs on any thread.
bool buildMeshSdf(const std::vector<float>& tris, int resolution, MeshSdfGrid& out);

} // namespace qksdf
