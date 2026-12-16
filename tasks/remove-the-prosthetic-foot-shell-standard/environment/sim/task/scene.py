TASK_ID = "remove-the-prosthetic-foot-shell"
TITLE = "Remove the prosthetic foot shell"
GOAL = "Slide the prosthetic foot shell off the fitting block and leave it sole down in the tray."
LEVEL = "hard"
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
            "physxRigidBody:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 32),
            "physxRigidBody:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 8),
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


MAIN = "shell"
PARTS = {n: ROOT + "/" + n for n in ["shell", "heel"]}
SEALABLE = dict.fromkeys(PARTS, False)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = np.array([0.42, -0.08]) + rng.uniform(-0.002, 0.002, 2)
    dest = [0.16, 0.025]
    s = dict(
        seed=int(seed),
        source_xy=xy.tolist(),
        destination_xy=(xy + dest).tolist(),
        destination_local=dest,
        worktop_z=Z,
        robot_base=[0, 0, Z + 0.012],
        clear_top_z=Z + 0.25,
        station=dict(center_xy=[0.12, -0.6], top_z=Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        tray_half=[0.055, 0.035],
        friction=0.35,
        part_names=list(PARTS),
        main_part=MAIN,
        physics_dt=1 / 240,
    )
    s.update(heel_k=float(rng.uniform(0.08, 0.12)))
    s["dimensions"] = dict(sole_size=[0.092, 0.05, 0.006], heel_span=0.048, block_radii=[0.036, 0.02, 0.016])
    s["hidden"] = ["heel_k"]
    s["mechanism_joints"] = [ROOT + "/Joints/" + n for n in ["heel_flex"]]
    return s


def build(stage, s):
    bench(stage, s)
    a = Author(stage, s)
    dx, dy = s["destination_local"]
    a.body("shell", [0, 0, 0.092], 0.078)
    a.geom("shell", [0, 0, 0], [0.092, 0.05, 0.006])
    for sign in (-1, 1):
        a.geom("shell", [0, sign * 0.024, 0.018], [0.092, 0.003, 0.036])
    a.geom("shell", [-0.044, 0, 0.018], [0.004, 0.048, 0.036])
    a.geom("shell", [-0.039, 0, 0.033], [0.012, 0.048, 0.004])
    a.body("heel", [0.044, 0, 0.095], 0.016)
    a.geom("heel", [0, 0, 0.018], [0.003, 0.048, 0.036])
    a.geom("heel", [-0.004, 0, 0.033], [0.01, 0.048, 0.004])
    a.joint("heel_flex", "shell", "heel", [0.044, 0, 0.095], limits=(-0.55, 0.55), k=s["heel_k"], d=0.004)
    a.geom(None, [-0.003, 0, 0.109], [0.036, 0.02, 0.016], "ellipsoid")
    for x in (-0.032, 0.032):
        a.geom(None, [x, 0, 0.117], [0.008, 0.032, 0.008])

    # Solve the connected links in reduced coordinates while keeping the base free.
    root = stage.GetPrimAtPath(ROOT + "/shell")
    UsdPhysics.ArticulationRootAPI.Apply(root)
    physx(
        root,
        "PhysxArticulationAPI",
        {
            "physxArticulation:enabledSelfCollisions": (Sdf.ValueTypeNames.Bool, True),
            "physxArticulation:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 64),
            "physxArticulation:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 16),
        },
    )


DECLARED_JOINTS = [ROOT + "/Joints/"]


def build_scene(A, spec, backdrop=True):
    build(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    return {"seed": spec["seed"]}
