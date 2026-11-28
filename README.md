# qkSDF

Live SDF modelling for Modo: analytic primitives that blend, cut, intersect
and mirror, raymarched straight into the GL viewport, baked to a quad mesh on
demand or kept as a live mesh that follows every change. Version 0.8, a
prototype.

![A figure built from blended SDF primitives, raymarched live in the Modo viewport](docs/images/sdf_figure.png)

## Requirements

- Modo 17.1, macOS (Apple Silicon)
- The classic (Default/Shaded) viewport; the Advanced viewport does not show
  plug-in drawing

## Installation

1. Download `qkSDF_0.8.0.lpk` from the [latest release](https://github.com/Hesekiel2517/qkSDF/releases/latest).
2. Drag the `.lpk` into the Modo viewport and confirm.
3. Restart Modo.

The **SDF** button in the top bar opens the popover.

## Model

| Item | What it is |
|---|---|
| **SDF Object** (`qkSDF.object`) | Locator. Its children are combined **top to bottom in the item list**, like a layer stack. Nested SDF Objects are groups: combined first, then added/cut/intersected as one. Mirror X/Y/Z in its own space. |
| **SDF Shape** (`qkSDF.shape`) | Locator. Sphere/ellipsoid, box, cylinder, capsule, torus, cone with size, rounding, operation, blend radius and colour. Move/rotate/scale it with Modo's own tools. Cutters are drawn as dashed red wires. |
| **Shell** (shapes and objects) | *Shell* > 0 makes the surface a wall of thickness 2 x Shell around it (`abs(d) - shell`): hollow shapes, or a hollow group when set on an SDF Object. Combine with a cutter to open it. |
| **Array** (objects) | *Array Axis/Count/Step*: linear copies of the object's content along its own X, Y or Z. Each point looks at the two nearest copies, so content may overlap into the neighbour cell. Applied before the mirror. `qksdf.array [x|y|z]` toggles it and fits the step to the content. |
| **Bake Material** (shapes and objects) | Polygon material tag in the baked mesh. Empty: the material of the SDF object above. A cutter or intersector with its own material gives the faces it cuts that material (e.g. an inner material); without one the cut faces keep the material around them. Each quad takes the material that most of its corners carry; at each corner it is the shape with the largest blend weight. The bake adds a shader tree mask + material for every tag that has none yet, coloured like the first shape that uses it, directly above Base Material (masks above the Base Shader are not applied); existing masks are kept. |
| **Curve shape** | A tapered tube along the curves of a child mesh item (Curve, Bezier, B-Spline; Modo's own curve evaluation). *Size X* = thickness at the start of each curve, *Size Y* = at its end. Up to 64 samples per shape (shared by length between its curves), drawn as round cones; edits of the curve show up live. `qksdf.addCurve [op]` turns selected curve items into such shapes (the curve item is parented in place and hidden). Selected: the sampled curve with thickness rings at both ends. |
| **Mesh shape** (shape type *Mesh*) | Takes the first mesh item among its children (`qksdf.addMesh` sets it up). The mesh is converted once into a signed distance grid in its own space (`mesh_sdf.cpp`, no OpenVDB), on a background thread; moving it is free, editing its geometry rebuilds the grid. Resolution per shape (*Mesh Resolution*, samples along the longest side). |

Commands: `qksdf.newObject`, `qksdf.addMesh [op]`, `qksdf.refreshMeshes`, `qksdf.addShape <shape> <add|subtract|intersect>`,
`qksdf.group`, `qksdf.mirror [x|y|z]`, `qksdf.array [x|y|z]`, `qksdf.bake [voxel:] [flip:]`,
`qksdf.exportVectron [filename:]`, `qksdf.stats`, `qksdf.invalidate`,
`qksdf.dumpShader [filename:]`.
UI: **SDF** button in the top bar (next to MCP) opens the popover.

## Viewport drawing

`sdf_draw.cpp` — a DrawingOverride on the object package (the mechanism of
qkDeformCache's fast playback):

1. GLSL generated per solid from its structure (`sdf_glsl.cpp`); moving or
   resizing changes only uniforms, adding a shape or changing an operation
   recompiles.
2. Offscreen buffer per view (colour + depth): Modo calls the pass several
   times per frame; unchanged camera + values = copy only, no raymarch.
3. Only the screen rectangle of the bounding box is marched; rays start and
   end at the box.
4. Adaptive resolution: when a full march of the view exceeds 14 ms, changes
   are marched at lower resolution and refined ~120 ms after the last change.
5. Bounding-sphere skipping per shape, exact for union and subtraction.
6. One buffer per solid: when one solid changes, only that solid is
   re-marched; the others are copied.
7. Solids with 40+ shapes (no meshes, no arrays) use one data-driven
   shader per size tier: the tree is a program in a float texture, so adding
   shapes never recompiles (5.5 ms instead of 858 ms for 96 shapes).

Depth is written per pixel, so the solid intersects real geometry and grid.

## Picking

Added shapes draw a coarse filled version of their primitive in `drawtest()`,
so a click on the raymarched surface selects the shape under the mouse.
Cutters are picked by their wire.

## Bake

`sdf_cpu.cpp` — CPU twin of the shader; block-sparse surface nets (8^3
blocks, only near the surface), two Newton steps per vertex, one quad per
crossed edge, RGB vertex map "SDF Color", material tags (Bake Material) with
masks created by `qksdf.ensureMaterials`. Multithreaded.

## Live mesh (0.8)

`qksdf.liveMesh` (button "Live Mesh"): a mesh item with the mesh operation
`qkSDF.liveMesh` (`sdf_meshop.cpp`), linked to the SDF object through the
graph `qkSDF.liveSource` (rewire in the schematic). Its eval modifier binds
every channel of the object's tree plus world matrices and the evaluated
meshes of mesh/curve shapes, reads them through a `ChanSource` into the same
`Solid` the viewport draws (mesh grids built on the spot) and hands the
surface-nets result to the mesh operation: points, quads, "SDF Color" and
material tags. So SDFs show up in the Advanced viewport, in renders and under
further mesh operations without baking. The result stays in place in the
world when the mesh item moves (its transform is undone). Channels: Enable,
Voxel Size (0: the object's Bake Voxel), Coarse While Editing (default on):
while inputs change in quick succession (< 0.5 s apart: dragging, scrubbing)
a surface whose last full update took over ~60 ms is made at a coarser voxel
chosen to cost ~35 ms; 0.3 s after the last change a main-thread timer resets
the modifier (`EvalModReset` -- `EvalModInvalidate` alone keeps the cached
output) and the full surface follows. The first change of a drag is full. Adding, removing or re-parenting
shapes rebinds automatically; an unchanged state re-uses the last surface.
Hide the SDF object to see only the mesh (hidden objects still feed it).
`qksdf.syncMaterials` makes masks for all its material tags (run by
`qksdf.liveMesh`; the mesh operation itself cannot run commands).

## Build / debug (also through the MCP bridge)

```
./build_mac.sh            # -> extra/macos/qkSDF.lx, log in build.log (last line OK/FAILED)
```

Restart Modo after a build. Runtime log: `/tmp/qksdf.log` (compile times,
shader errors, march statistics); failing shaders are written to
`/tmp/qksdf_failed_<n>.glsl`. `qksdf.stats` prints the current numbers.

Icons: `icons/make_icons.py <icons dir>` renders the SVG sources to the
13/20/32 px sheets; `icons/make_ui_cfg.py` writes `configs/qkSDF_ui.cfg`.

## Measured (M1 Max, Modo 17.1, view 527x554)

| Case | Shader compile | Full march |
|---|---|---|
| 5 shapes, mirror, colours | 6.5 ms | 2.9 ms |
| 101 shapes (2 solids) | 858 ms | 20.8 ms |
| Bake, 1 cm voxels | — | 102k quads in 259 ms |
| pixelfondue panda: 18 shapes, nested group, quality high | 13 ms | 8.7 ms |
| Teapot (2,882 tris) + ring (2,304 tris) as mesh shapes | 5.3 ms | 1.3 ms; grids built in 91 / 71 ms |
| 96 shapes, interpreter shader | 5.5 ms | 20.8 ms (rect 169x166) |
| Array (4 x sphere+capsule, two-cell loop) + hollow box | 3.8 ms | 0.5 ms; bake 255k quads in 613 ms |
| Curve tube (64 samples) blended into a sphere (`tests/qksdf_test_curve.lxo`) | 4.5 ms | bake 70k quads in 332 ms |
| Panda bake with 8 materials (test scene not included) | – | 187k quads, tags + masks in 586 ms |
| Live mesh, panda (1 cm voxels) | – | full: 187k quads, bake 233 ms + write 154 ms; while dragging: 16.5k quads (3.4 cm), 37 ms per step incl. write, full again 0.3 s after the last step |
| Live mesh, sphere + box cut + torus + mesh cube (2 cm, `tests/qksdf_test_live.lxo`) | – | 10-23k quads in 5-14 ms |

## Known limits

- Live mesh: every change re-polygonizes the whole object; Coarse While
  Editing keeps drags fluid, the first step of a drag still costs a full
  update. Writing into Modo's mesh (points, colour map, polygon tags one by
  one) costs ~60 % of the bake itself. Python's `MeshFilter.Generate()` returns its points at the origin
  (counts right; display, Advanced viewport and Freeze are correct).

- macOS / classic GL viewport only (OpenGL framework, no loader yet).
- Picking by clicking the surface is built but not yet tried with a real
  click (the viewport cannot be captured by background computer use).
- Mesh grids are not saved with the scene; they are rebuilt on load (fast).
- Large solids with an array, a mesh or a curve shape still use generated code
  (recompile time grows with shape count).
- Vectron: mesh shapes export as their bounding box (curves export exactly).
- **Renderer (0.6):** on the Mac the march runs in an own OpenGL 4.1 core
  context into IOSurface textures (colour + R32F depth); Modo's 2.1 pass only
  copies them in with gl_FragDepth. The shaders are the generated GLSL 1.20
  translated to 4.10 (`toCoreFS`), i.e. the ones Windows/Linux will need.
  `qksdf.renderer` toggles back to the legacy renderer (everything in Modo's
  2.1 context); a solid whose 4.10 shader fails to compile falls back to it
  automatically. Measured on the curve scene (527x431 rect): core 7.2-11.3
  ms, legacy 7.7-9.3 ms per full march -- the same within noise. Meshes (R16F
  3D textures), curves, arrays and the interpreter (60 shapes) all run in
  core. IOSurface rows must be aligned with IOSurfaceAlignProperty, or Metal
  aborts Modo.
- **Core contexts / Windows & Linux (0.7):** `qkgl.hpp/.cpp` is a small
  shared layer (no qkSDF dependencies, meant for qkDeformCache too): GL entry
  points (Windows via wglGetProcAddress, Khronos glext.h in third_party/),
  core-safe state save/restore, and the camera of a view -- from GL in legacy
  contexts, rebuilt from ILxView3D in core contexts. The rebuild rules were
  found by logging ILxView3D next to Modo's GL matrices (`qksdf.cameraLog`,
  `tests/probes/camlog.jsonl`) and are checked live by `qksdf.cameraCheck`:
  camera view, perspective view (zoomed, rotated) and top/front/right ortho
  all match Modo's matrices to 1e-7 in position and 2e-7 in depth. With that,
  qkSDF has a "direct" path for core contexts: march and copy in Modo's own
  context with core-profile GL only. On by default on Windows/Linux; on the
  Mac only via `qksdf.directCore` (it then runs in the Advanced view without
  GL errors, but that view never shows what plug-ins draw). Windows: sources
  pass a MinGW syntax check; neither Windows nor Linux has run in Modo yet.
- **Advanced viewport (gnzgl): not drawn.** Modo calls the drawing override
  there too, but in a separate GL 4.1 core context: no fixed-function
  matrices (the camera would have to be rebuilt from ILxView3D), no GLSL
  1.20, no reachable depth buffer -- and a core-profile test quad drawn
  there lands in an internal colour texture that never reaches the visible
  image. Use Default/Shaded views for SDF work; a procedural proxy mesh
  would be the way to see SDFs in Advanced.
- Curve shapes: tested with Modo "Curve" polygons; Bezier and B-Spline go
  through the same Modo curve evaluation but are not tested yet.
- Vectron export is untested in Octane.

## License

MIT © 2026 Leonard Billeke. See [LICENSE](LICENSE).
Bundled third-party components keep their own licenses; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
