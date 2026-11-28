# qksdf_cmds.py -- qkSDF convenience commands (Python, no rebuild needed)
#
#   qksdf.newObject [shape]        new SDF object with one shape, shape selected
#   qksdf.addShape shape op        shape under the selected object (or after the
#                                  selected shape, in its group), selected
#   qksdf.group                    selected shapes into a new nested object
#   qksdf.mirror [x|y|z]           toggles the mirror of the selection's SDF object
#   qksdf.array [x|y|z]            toggles a linear array (3 copies) of the selection's
#                                  SDF object; the step fits the object's extent
#   qksdf.ensureMaterials spec     (called by qksdf.bake) a shader tree mask +
#                                  material for each "name|r g b;..." tag that has none
#   qksdf.addCurve [op]            the same for mesh items with curves: tube shapes
#   qksdf.addMesh [op]             selected meshes become SDF shapes (mesh parented
#                                  under a new shape of type "mesh", hidden)
#   qksdf.liveMesh                 a mesh item that follows the selected SDF object
#                                  (mesh operation qkSDF.liveMesh, linked through the
#                                  graph qkSDF.liveSource), plus its materials
#
# Shapes: sphere box cylinder capsule torus cone. Ops: add subtract intersect.
import lx
import lxu.command
import modo

SHAPES = ["sphere", "box", "cylinder", "capsule", "torus", "cone", "mesh", "curve"]
OPS = ["add", "subtract", "intersect"]
NICE = {"sphere": "Sphere", "box": "Box", "cylinder": "Cylinder", "capsule": "Capsule",
        "torus": "Torus", "cone": "Cone"}
# sensible default sizes per shape (X, Y, Z, round)
SIZES = {"sphere": (1, 1, 1, 0), "box": (1, 1, 1, 0.05), "cylinder": (1, 1, 1, 0.05),
         "capsule": (0.5, 1.5, 0.5, 0), "torus": (1.2, 0.3, 1.2, 0), "cone": (1, 1.2, 1, 0)}
OBJ = "qkSDF.object"
SHP = "qkSDF.shape"


def _type(item):
    try:
        return item.type
    except Exception:
        return ""


def _top_object(item):
    top = None
    cur = item
    while cur is not None:
        if _type(cur) == OBJ:
            top = cur
        cur = cur.parent
    return top


def _set_shape(item, shape, op):
    sx, sy, sz, rnd = SIZES[shape]
    item.channel("sdfShape").set(SHAPES.index(shape))
    item.channel("sdfOp").set(OPS.index(op))
    item.channel("sdfSizeX").set(sx)
    item.channel("sdfSizeY").set(sy)
    item.channel("sdfSizeZ").set(sz)
    item.channel("sdfRound").set(rnd)
    if op == "subtract":
        item.channel("sdfColor.R").set(0.85)
        item.channel("sdfColor.G").set(0.35)
        item.channel("sdfColor.B").set(0.30)


def _children(item):
    try:
        return list(item.children())
    except Exception:
        return []


class _Base(lxu.command.BasicCommand):
    def basic_ButtonName(self):
        return None

    def cmd_Flags(self):
        return lx.symbol.fCMD_MODEL | lx.symbol.fCMD_UNDO


class NewObject(_Base):
    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("shape", lx.symbol.sTYPE_STRING)
        self.basic_SetFlags(0, lx.symbol.fCMDARG_OPTIONAL)

    def basic_Execute(self, msg, flags):
        shape = self.dyna_String(0, "sphere") if self.dyna_IsSet(0) else "sphere"
        if shape not in SHAPES:
            shape = "sphere"
        scene = modo.Scene()
        obj = scene.addItem(OBJ, "SDF Object")
        shp = scene.addItem(SHP, NICE[shape])
        shp.setParent(obj)
        _set_shape(shp, shape, "add")
        scene.select(shp)


class AddShape(_Base):
    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("shape", lx.symbol.sTYPE_STRING)
        self.dyna_Add("op", lx.symbol.sTYPE_STRING)
        self.basic_SetFlags(1, lx.symbol.fCMDARG_OPTIONAL)

    def basic_Execute(self, msg, flags):
        shape = self.dyna_String(0, "sphere")
        op = self.dyna_String(1, "add") if self.dyna_IsSet(1) else "add"
        if shape not in SHAPES or op not in OPS:
            lx.out("qksdf.addShape: unknown shape or op")
            return
        scene = modo.Scene()
        sel = scene.selected
        parent, index, ref = None, None, None
        for it in reversed(sel):
            t = _type(it)
            if t == OBJ:
                parent = it
                break
            if t == SHP and it.parent is not None:
                parent, ref = it.parent, it
                sibs = _children(parent)
                index = sibs.index(it) + 1 if it in sibs else None
                break
        if parent is None:
            lx.eval("qksdf.newObject %s" % shape)
            return
        if index is None:
            index = len(_children(parent))     # the list is evaluated top to bottom: new shapes go last
        shp = scene.addItem(SHP, NICE[shape] if op == "add" else NICE[shape] + " Cut")
        shp.setParent(parent, index)
        _set_shape(shp, shape, op)
        # start where the reference shape is (same parent: same local space)
        if ref is not None:
            scene.select(ref)
            pos = [lx.eval("transform.channel pos.%s ?" % a) for a in "XYZ"]
            scene.select(shp)
            for a, v in zip("XYZ", pos):
                lx.eval("transform.channel pos.%s %f" % (a, v))
        scene.select(shp)


class Group(_Base):
    def basic_Execute(self, msg, flags):
        scene = modo.Scene()
        shapes = [it for it in scene.selected if _type(it) == SHP and it.parent is not None]
        if not shapes:
            lx.out("qksdf.group: select shapes first")
            return
        parent = shapes[0].parent
        sibs = _children(parent)
        shapes.sort(key=lambda s: sibs.index(s) if s in sibs else 0)
        index = min(sibs.index(s) for s in shapes if s in sibs) if sibs else None
        grp = scene.addItem(OBJ, "SDF Group")
        grp.setParent(parent, index)
        for n, s in enumerate(shapes):
            s.setParent(grp, n)
        scene.select(grp)


class Mirror(_Base):
    """Toggles the mirror of the SDF object that holds the selection (X by default)."""
    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("axis", lx.symbol.sTYPE_STRING)
        self.basic_SetFlags(0, lx.symbol.fCMDARG_OPTIONAL)

    def basic_Execute(self, msg, flags):
        axis = self.dyna_String(0, "x") if self.dyna_IsSet(0) else "x"
        val = {"x": 1, "y": 2, "z": 3}.get(axis, 1)
        scene = modo.Scene()
        done = set()
        for it in scene.selected:
            cur = it
            target = None
            while cur is not None:            # the nearest SDF object above (or the item itself)
                if _type(cur) == OBJ:
                    target = cur
                    break
                cur = cur.parent
            if target is None or target.id in done:
                continue
            done.add(target.id)
            ch = target.channel("sdfMirror")
            ch.set(0 if ch.get() in (val, ["none", "x", "y", "z"][val]) else val)


def _owner_objects(scene):
    """The nearest SDF object above each selected item (or the item itself)."""
    out, done = [], set()
    for it in scene.selected:
        cur = it
        while cur is not None:
            if _type(cur) == OBJ:
                if cur.id not in done:
                    done.add(cur.id)
                    out.append(cur)
                break
            cur = cur.parent
    return out


def _world(item):
    return lx.object.Matrix(item.channel("worldMatrix").get()).Get4()   # rows; row 3 = position


def _extent_along(obj, axis):
    """Extent of the object's added shapes along its own axis (projected boxes)."""
    m = _world(obj)
    a = m[axis][:3]
    la = max(1e-9, sum(c * c for c in a) ** 0.5)
    a = [c / la for c in a]
    lo, hi = 1e30, -1e30
    stack = list(_children(obj))
    while stack:
        it = stack.pop()
        stack.extend(_children(it))
        if _type(it) != SHP:
            continue
        if it.channel("sdfOp").get() not in (0, "add"):
            continue
        w = _world(it)
        try:
            h = [0.5 * it.channel(c).get() for c in ("sdfSizeX", "sdfSizeY", "sdfSizeZ")]
        except Exception:
            h = [0.5, 0.5, 0.5]
        # the shape's local box projected onto the axis (rows of w carry its scale)
        half = sum(abs(sum(w[r][c] * a[c] for c in range(3))) * h[r] for r in range(3))
        t = sum(w[3][c] * a[c] for c in range(3))
        lo, hi = min(lo, t - half), max(hi, t + half)
    return (hi - lo) / la if hi > lo else 1.0


class Array(_Base):
    """Toggles a linear array of the SDF object that holds the selection."""
    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("axis", lx.symbol.sTYPE_STRING)
        self.basic_SetFlags(0, lx.symbol.fCMDARG_OPTIONAL)

    def basic_Execute(self, msg, flags):
        axis = self.dyna_String(0, "x") if self.dyna_IsSet(0) else "x"
        val = {"x": 1, "y": 2, "z": 3}.get(axis, 1)
        scene = modo.Scene()
        for obj in _owner_objects(scene):
            ch = obj.channel("sdfRepeatAxis")
            if ch.get() in (val, ["none", "x", "y", "z"][val]):
                ch.set(0)
                continue
            obj.channel("sdfRepeatStep").set(round(_extent_along(obj, val - 1) * 1.15, 4))
            if obj.channel("sdfRepeatCount").get() < 2:
                obj.channel("sdfRepeatCount").set(3)
            ch.set(val)


def _material_tags(scene):
    tags = set()
    for m in scene.items("mask"):
        try:
            if m.channel("ptyp").get() in ("Material", "material", ""):
                tags.add(m.channel("ptag").get())
        except Exception:
            pass
    return tags


class EnsureMaterials(_Base):
    """Mask + Material in the shader tree for each bake material tag that has
    none yet, coloured like the shape it came from. Existing masks are left
    alone, so re-baking keeps the user's material settings."""
    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("spec", lx.symbol.sTYPE_STRING)

    def basic_Execute(self, msg, flags):
        spec = self.dyna_String(0, "")
        scene = modo.Scene()
        have = _material_tags(scene)
        sel = list(scene.selected)
        render = scene.renderItem
        made = []
        for entry in spec.split(";"):
            name, _, rgb = entry.partition("|")
            name = name.strip()
            if not name or name in have or name == "Default":
                continue
            try:
                col = [max(0.0, min(1.0, float(v))) for v in rgb.split()][:3]
            except ValueError:
                col = []
            if len(col) != 3:
                col = [0.72, 0.72, 0.72]
            mask = scene.addItem("mask", name + " (Material)")
            mask.channel("ptyp").set("Material")
            mask.channel("ptag").set(name)
            mat = scene.addItem("advancedMaterial", name + " Material")
            mat.setParent(mask)
            for c, v in zip("RGB", col):
                mat.channel("diffCol." + c).set(v)
            # directly above Base Material, like poly.setMaterial: masks above
            # the Base Shader or the outputs are not applied
            kids = [k for k in _children(render) if k.id != mask.id]
            pos = next((i + 1 for i, k in enumerate(kids) if k.type == "advancedMaterial"), 0)
            mask.setParent(render, pos)
            have.add(name)
            made.append(name)
        if sel:
            scene.select(sel)
        if made:
            lx.out("qkSDF: new materials " + ", ".join(made))


class AddMesh(_Base):
    """Each selected mesh item goes under a new mesh-type shape at the end of
    the selected SDF object (or of a new one); the mesh keeps its place in the
    world and is hidden, the SDF draws it from then on."""
    KIND = "mesh"

    def __init__(self):
        lxu.command.BasicCommand.__init__(self)
        self.dyna_Add("op", lx.symbol.sTYPE_STRING)
        self.basic_SetFlags(0, lx.symbol.fCMDARG_OPTIONAL)

    def basic_Execute(self, msg, flags):
        op = self.dyna_String(0, "add") if self.dyna_IsSet(0) else "add"
        if op not in OPS:
            op = "add"
        scene = modo.Scene()
        sel = scene.selected
        meshes = [it for it in sel if _type(it) == "mesh"]
        if not meshes:
            lx.out("qksdf.add%s: select one or more mesh items (and optionally an SDF object)" % self.KIND.capitalize())
            return
        target = None
        for it in sel:
            if _type(it) == OBJ:
                target = it
                break
            if _type(it) == SHP and it.parent is not None and _type(it.parent) == OBJ:
                target = it.parent
                break
        if target is None:
            target = scene.addItem(OBJ, "SDF Object")
        last = None
        for m in meshes:
            shp = scene.addItem(SHP, m.name + " SDF")
            shp.setParent(target, len(_children(target)))
            shp.channel("sdfShape").set(SHAPES.index(self.KIND))
            shp.channel("sdfOp").set(OPS.index(op))
            shp.channel("sdfBlend").set(0.05)
            if self.KIND == "curve":
                # thickness at the start and at the end of each curve
                shp.channel("sdfSizeX").set(0.1)
                shp.channel("sdfSizeY").set(0.1)
            lx.eval("item.parent item:{%s} parent:{%s} position:0 inPlace:1" % (m.id, shp.id))
            try:
                m.channel("visible").set("off")
            except Exception:
                pass
            last = shp
        if last is not None:
            scene.select(last)


class AddCurve(AddMesh):
    """Like qksdf.addMesh, for mesh items holding curves (Curve, Bezier,
    B-Spline): a tube along each curve, Size X thick at its start and Size Y
    at its end."""
    KIND = "curve"


class LiveMesh(_Base):
    """A mesh item with a qkSDF.liveMesh mesh operation linked to the selected
    SDF object: real geometry that follows every change (Advanced viewport,
    renders, further mesh operations), polygonized at the object's Bake Voxel
    unless the mesh operation sets its own."""

    def basic_Execute(self, msg, flags):
        scene = modo.Scene()
        obj = None
        for it in scene.selected:
            obj = _top_object(it)
            if obj is not None:
                break
        if obj is None:
            lx.out("qksdf.liveMesh: select an SDF object or one of its shapes")
            return
        mesh = scene.addItem("mesh", obj.name + " Live")
        before = set(it.id for it in scene.items("qkSDF.liveMesh"))
        scene.select(mesh)
        lx.eval("meshop.create qkSDF.liveMesh")
        sc = lx.object.Scene(scene)
        new = [it for it in scene.items("qkSDF.liveMesh") if it.id not in before]
        if not new:
            lx.out("qksdf.liveMesh: the mesh operation could not be created")
            return
        op = new[0]
        graph = lx.object.ItemGraph(sc.GraphLookup("qkSDF.liveSource"))
        graph.AddLink(obj, op)
        scene.select(obj)
        try:
            lx.eval("qksdf.syncMaterials")
        except Exception:
            pass
        scene.select(mesh)


lx.bless(LiveMesh, "qksdf.liveMesh")
lx.bless(AddMesh, "qksdf.addMesh")
lx.bless(AddCurve, "qksdf.addCurve")
lx.bless(Mirror, "qksdf.mirror")
lx.bless(Array, "qksdf.array")
lx.bless(EnsureMaterials, "qksdf.ensureMaterials")
lx.bless(NewObject, "qksdf.newObject")
lx.bless(AddShape, "qksdf.addShape")
lx.bless(Group, "qksdf.group")
