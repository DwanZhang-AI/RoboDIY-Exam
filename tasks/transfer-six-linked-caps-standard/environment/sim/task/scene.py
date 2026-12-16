TASK_ID = "transfer-six-linked-caps"
TITLE = "Transfer six linked caps"
GOAL = "Move the entire flexible strip of six caps into the empty row of sockets."
LEVEL = "easy"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.8
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, 0.65, 1.43), (0.46, -0.06, 0.85), 35)
PIP_OFF = (0.14, -0.12, 0.08)
PIP_FOCAL = 45
FAST_CONTACTS = True
IK_SMOOTH = True


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.8, 0.8], "z": [TABLE_Z, TABLE_Z + 0.7]}


def CAMERAS(spec):
    return {"overview": MAIN_CAM, "detail": ((0.53, -0.31, 1.11), (0.46, -0.07, 0.83), 43)}


def add_lights(A, spec):
    return S.add_rect_lights(
        A,
        [
            ("Main", (0.4, -0.4, 2), (0.9, 0.7), 1700.0, 5800.0),
            ("Fill", (1, 0.7, 1.6), (0.6, 0.6), 800.0, 5800.0),
        ],
        (0.47, -0.06, 0.86),
    )


def name_of(path):
    if path.endswith("/RackCollider"):
        return "rack"
    if "/Bench" in path:
        return "bench"
    if "/Fixtures/" in path:
        return "fixture"
    if path.startswith(ROOT + "/TrayWall"):
        return "tray"
    return None


def public_inventory(open_set=True):
    return [
        {
            "id": "T00",
            "name": "stock fingers",
            "kind": "parallel_jaw",
            "notes": "Franka Hand, 0-80 mm opening",
        },
        {"id": "printer", "form": "open-set 3D printer"},
    ]


def extra_state(env):
    return {}


def pip_focus(env):
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.01]


def privileged_observation(env):
    s = env.spec
    fixtures = {
        "source_xy": s["source_xy"],
        "destination_xy": s["destination_xy"],
        "worktop_z": TABLE_Z,
        "tray_half": s["tray_half"],
    }
    objects = {n: env.part_state(n) for n in PARTS}
    fixtures.update(s["dimensions"])
    return {"objects": objects, "fixtures": fixtures}


def physx(prim, schema, attrs):
    prim.AddAppliedSchema(schema)
    for name, (typ, value) in attrs.items():
        prim.CreateAttribute(name, typ, custom=False).Set(value)


def body(stage, path, pos, mass):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    p = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p).CreateRigidBodyEnabledAttr(True)
    UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(mass)
    physx(
        p,
        "PhysxRigidBodyAPI",
        {
            "physxRigidBody:angularDamping": (Sdf.ValueTypeNames.Float, 2.0),
            "physxRigidBody:disableGravity": (Sdf.ValueTypeNames.Bool, False),
            "physxRigidBody:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 64),
            "physxRigidBody:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 0),
        },
    )
    physx(p, "PhysxContactReportAPI", {"physxContactReport:threshold": (Sdf.ValueTypeNames.Float, 0.0)})
    return p


def material(stage, name, mu):
    m = UsdShade.Material.Define(stage, ROOT + "/Looks/" + name)
    p = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    p.CreateStaticFrictionAttr(mu)
    p.CreateDynamicFrictionAttr(mu)
    p.CreateRestitutionAttr(0.0)
    return m


def shape(stage, path, pos, size, mat, kind="box", yaw=0.0, axis="Z", color=(0.15, 0.55, 0.75)):
    if kind == "box":
        s = UsdGeom.Cube.Define(stage, path)
        s.CreateSizeAttr(1.0)
    elif kind in ("cylinder", "capsule"):
        s = (UsdGeom.Cylinder if kind == "cylinder" else UsdGeom.Capsule).Define(stage, path)
        s.CreateRadiusAttr(float(size[0]))
        s.CreateHeightAttr(float(size[1]))
        s.CreateAxisAttr(axis)
    else:
        raise ValueError(kind)
    x = UsdGeom.Xformable(s)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    if yaw:
        x.AddRotateZOp().Set(float(yaw))
    if kind == "box":
        x.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    s.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    p = s.GetPrim()
    UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr(True)
    physx(
        p,
        "PhysxCollisionAPI",
        {
            "physxCollision:contactOffset": (Sdf.ValueTypeNames.Float, 0.0001),
            "physxCollision:restOffset": (Sdf.ValueTypeNames.Float, 0.0),
        },
    )
    UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, materialPurpose="physics")
    return p


def bench(stage, spec):
    m = material(stage, "Support", 0.5)
    shape(stage, ROOT + "/Bench", [0.35, 0, TABLE_Z - 0.02], [1.2, 0.94, 0.04], m, color=(0.55, 0.57, 0.59))
    shape(stage, ROOT + "/Ground", [0, 0, -0.025], [8, 8, 0.05], m)
    x, y = spec["destination_xy"]
    hx, hy = spec["tray_half"]
    for i, (pos, size) in enumerate(
        [
            ([x - hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x + hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x, y - hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
            ([x, y + hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
        ]
    ):
        shape(stage, ROOT + f"/TrayWall{i}", pos, size, m, color=(0.4, 0.5, 0.55))


class Author:

    def __init__(self, stage, spec):
        self.stage = stage
        self.spec = spec
        self.positions = {}
        self.joints = []
        self.counter = 0
        self.mat = material(stage, "Workpiece", spec["friction"])

    def world(self, p):
        return np.asarray(p, float) + [*self.spec["source_xy"], Z]

    def body(self, n, p, m):
        p = self.world(p)
        self.positions[n] = p
        return body(self.stage, ROOT + "/" + n, p, m)

    def geom(self, n, p, size, kind="box", yaw=0.0, rotation=None):
        self.counter += 1
        parent = ROOT + "/" + n if n else ROOT + "/Fixtures"
        p = np.asarray(p, float) if n else self.world(p)
        path = parent + f"/g{self.counter}"
        if kind in ("box", "cylinder", "capsule"):
            prim = shape(self.stage, path, p, size, self.mat, kind, yaw=yaw)
        else:
            if kind == "sphere":
                s = UsdGeom.Sphere.Define(self.stage, path)
                s.CreateRadiusAttr(float(size[0]))
                UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(*p))
            elif kind == "ellipsoid":
                from scipy.spatial import ConvexHull

                vertices = np.array(
                    [
                        [math.cos(u) * math.cos(v), math.sin(u) * math.cos(v), math.sin(v)]
                        for u in np.arange(24) * math.pi / 12
                        for v in np.linspace(-math.pi / 2, math.pi / 2, 13)
                    ]
                )
                faces = ConvexHull(vertices).simplices
                s = UsdGeom.Mesh.Define(self.stage, path)
                s.CreatePointsAttr([Gf.Vec3f(*v) for v in vertices * np.array(size)])
                s.CreateFaceVertexCountsAttr([3] * len(faces))
                s.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
                UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(*p))
                UsdPhysics.MeshCollisionAPI.Apply(s.GetPrim()).CreateApproximationAttr("convexHull")
            else:
                raise ValueError(kind)
            prim = s.GetPrim()
            UsdPhysics.CollisionAPI.Apply(prim)
            physx(
                prim,
                "PhysxCollisionAPI",
                {
                    "physxCollision:contactOffset": (Sdf.ValueTypeNames.Float, 0.0001),
                    "physxCollision:restOffset": (Sdf.ValueTypeNames.Float, 0.0),
                },
            )
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.mat, materialPurpose="physics")
            s.CreateDisplayColorAttr([Gf.Vec3f(0.25, 0.65, 0.72)])
        if rotation is not None:
            UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(rotation))
        return prim

    def joint(
        self,
        n,
        parent,
        child,
        anchor,
        axis=(0, 1, 0),
        limits=(-2.8, 2.8),
        k=0.0,
        d=0.002,
        linear=False,
        plastic=None,
    ):
        path = ROOT + "/Joints/" + n
        cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
        j = cls.Define(self.stage, path)
        if parent:
            j.CreateBody0Rel().SetTargets([ROOT + "/" + parent])
        j.CreateBody1Rel().SetTargets([ROOT + "/" + child])
        world = self.world(anchor)
        p0 = world - self.positions[parent] if parent else world
        j.CreateLocalPos0Attr(Gf.Vec3f(*p0))
        j.CreateLocalPos1Attr(Gf.Vec3f(*world - self.positions[child]))
        q = Gf.Quatf(Gf.Rotation(Gf.Vec3d(1, 0, 0), Gf.Vec3d(*axis)).GetQuat())
        j.CreateLocalRot0Attr(q)
        j.CreateLocalRot1Attr(q)
        j.CreateAxisAttr("X")
        factor = 1.0 if linear else 180 / math.pi
        j.CreateLowerLimitAttr(limits[0] * factor)
        j.CreateUpperLimitAttr(limits[1] * factor)
        j.CreateCollisionEnabledAttr(False)
        if not linear:
            # Small reflected inertia on the sub-gram web hinges keeps the
            # reduced-coordinate solve finite during simultaneous contacts.
            physx(j.GetPrim(), "PhysxJointAPI", {
                "physxJoint:armature": (Sdf.ValueTypeNames.Float, 1e-7),
                "physxJoint:maxJointVelocity": (Sdf.ValueTypeNames.Float, 3000.0),
            })
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(k / factor)
        drive.CreateDampingAttr(d / factor)
        drive.CreateTargetPositionAttr(0.0)
        drive.CreateTargetVelocityAttr(0.0)
        if plastic is not None:
            drive.CreateMaxForceAttr(float(plastic))
        self.joints.append(
            {
                "path": path,
                "parent": parent,
                "child": child,
                "axis": list(axis),
                "linear": linear,
                "k": k,
                "yield_torque": plastic,
            }
        )

    def ring(self, center, inner, outer, height):
        x, y, z = center
        for i in range(24):
            t = 2 * math.pi * i / 24
            r = (inner + outer) / 2
            self.geom(
                None,
                [x + r * math.cos(t), y + r * math.sin(t), z],
                [outer - inner, 2 * r * math.tan(math.pi / 24), height],
                yaw=math.degrees(t),
            )


MAIN = "cap0"
PARTS = {
    n: ROOT + "/" + n
    for n in [
        "cap0",
        "cap1",
        "cap2",
        "cap3",
        "cap4",
        "cap5",
        "det0_0",
        "det0_1",
        "det1_0",
        "det1_1",
        "det2_0",
        "det2_1",
        "det3_0",
        "det3_1",
        "det4_0",
        "det4_1",
        "det5_0",
        "det5_1",
    ]
}
SEALABLE = dict.fromkeys(PARTS, False)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = np.array([0.42, -0.08]) + rng.uniform(-0.002, 0.002, 2)
    dest = [0.125, 0.015]
    s = dict(
        seed=int(seed),
        source_xy=xy.tolist(),
        destination_xy=(xy + dest).tolist(),
        destination_local=dest,
        worktop_z=Z,
        robot_base=[0, 0, Z + 0.012],
        clear_top_z=Z + 0.25,
        station=dict(center_xy=[0.12, -0.6], top_z=Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        tray_half=[0.037, 0.013],
        friction=0.35,
        part_names=list(PARTS),
        main_part=MAIN,
        physics_dt=1 / 240,
    )
    s.update(
        radii=rng.uniform(0.00355, 0.00418, 6).tolist(),
        # The central three living hinges use half the thickness of the end webs.
        # Bending stiffness scales with the third power of thickness.
        web_k=(rng.uniform(0.004, 0.009, 5) * np.array([1, 0.125, 0.125, 0.125, 1])).tolist(),
        detent_k=rng.uniform(1600, 3200, 12).tolist(),
    )
    s["dimensions"] = dict(cap_radius=s["radii"], pitch=0.01, socket_radius=0.00355)
    s["hidden"] = ["web_k", "detent_k"]
    s["mechanism_joints"] = [
        ROOT + "/Joints/" + n
        for n in [
            "web1",
            "web2",
            "web3",
            "web4",
            "web5",
            "det0_0",
            "det0_1",
            "det1_0",
            "det1_1",
            "det2_0",
            "det2_1",
            "det3_0",
            "det3_1",
            "det4_0",
            "det4_1",
            "det5_0",
            "det5_1",
        ]
    ]
    return s


def build(stage, s):
    bench(stage, s)
    a = Author(stage, s)
    dx, dy = s["destination_local"]
    for i in range(6):
        x = (i - 2.5) * 0.01
        n = f"cap{i}"
        a.body(n, [x, 0, 0.02], 0.0038)
        a.geom(n, [0, 0, 0], [s["radii"][i], 0.0025], "cylinder")
        a.geom(n, [0, 0, -0.0053], [0.0033], "sphere")
        a.geom(n, [0, 0, -0.0025], [0.0016, 0.004], "cylinder")
        if i < 5:
            a.geom(n, [0.0035, 0, 0], [0.003, 0.0034, 0.00075 if 1 <= i <= 3 else 0.0015])
        if i:
            a.geom(n, [-0.0035, 0, 0], [0.003, 0.0034, 0.00075 if 2 <= i <= 4 else 0.0015])
            # Root the strip near its centre so neither end is five joints
            # away from the floating base. Web geometry is symmetric.
            ends = (n, f"cap{i - 1}") if i <= 2 else (f"cap{i - 1}", n)
            a.joint(f"web{i}", *ends, [x - 0.005, 0, 0.02], k=s["web_k"][i - 1], d=0.00004)
        a.ring([dx + x, dy, 0.003], 0.00355, 0.0046, 0.006)
        a.geom(None, [x, 0, 0.00575], [0.0036, 0.0115], "cylinder")
        for j, sign in enumerate((-1, 1)):
            n = f"det{i}_{j}"
            p = [x, sign * 0.0038, 0.0167]
            a.body(n, p, 0.0004)
            a.geom(n, [0, 0, 0], [0.0011], "sphere")
            a.joint(
                n,
                None,
                n,
                p,
                axis=(0, sign, 0),
                limits=(0, 0.002),
                k=s["detent_k"][2 * i + j],
                d=0.4,
                linear=True,
            )

    # Solve the connected links in reduced coordinates while keeping the base free.
    root = stage.GetPrimAtPath(ROOT + "/cap2")
    UsdPhysics.ArticulationRootAPI.Apply(root)
    physx(
        root,
        "PhysxArticulationAPI",
        {
            "physxArticulation:enabledSelfCollisions": (Sdf.ValueTypeNames.Bool, True),
            "physxArticulation:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 64),
            "physxArticulation:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 0),
        },
    )


DECLARED_JOINTS = [ROOT + "/Joints/"]


def build_scene(A, spec, backdrop=True):
    build(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    return {"seed": spec["seed"]}
