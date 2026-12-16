TASK_ID = "release-the-cpap-elbow"
TITLE = "Release the CPAP elbow"
GOAL = "Remove the breathing circuit elbow from its retaining socket and leave it in the tray."
LEVEL = "medium"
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


PARTS = {"elbow": ROOT + "/Elbow", **{f"tab{i}": ROOT + f"/Tab{i}" for i in range(2)}}
SEALABLE = dict.fromkeys(PARTS, False)
MAIN = "elbow"


def spring(stage, path, parent, child, offset, sign, stroke, stiffness, collisions=False, damping=0.6):
    j = UsdPhysics.PrismaticJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, offset)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateAxisAttr("Y")
    j.CreateLowerLimitAttr(-stroke if sign == 1 else 0.0)
    j.CreateUpperLimitAttr(0.0 if sign == 1 else stroke)
    j.CreateCollisionEnabledAttr(collisions)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force")
    d.CreateTargetPositionAttr(0.0)
    d.CreateTargetVelocityAttr(0.0)
    d.CreateStiffnessAttr(float(stiffness))
    d.CreateDampingAttr(float(damping))
    return j


def author_cpap(stage, spec):
    bench(stage, spec)
    m = material(stage, "Contact", 0.35)
    x, y = spec["source_xy"]
    base = ROOT + "/Elbow"
    body(stage, base, [x, y, TABLE_Z + 0.009], 0.062)
    shape(stage, base + "/Base", [0, 0, 0.004], [0.01, 0.016], m, "cylinder")
    shape(stage, base + "/Neck", [0, 0, 0.022], [0.008, 0.028], m, "cylinder")
    shape(stage, base + "/Outlet", [0.0115, 0, 0.03], [0.007, 0.023], m, "capsule", axis="X")
    for i, s in enumerate([-1, 1]):
        path = ROOT + f"/Tab{i}"
        offset = [0, s * 0.016, 0.006]
        body(stage, path, [x, y + s * 0.016, TABLE_Z + 0.015], 0.006)
        shape(stage, path + "/Pad", [0, 0, 0], [0.01, 0.0036, 0.014], m)
        shape(stage, path + "/Hook", [0, s * 0.002, 0.001], [0.01, 0.006, 0.003], m)
        spring(
            stage, ROOT + f"/Joints/Tab{i}", base, path, offset, s, 0.0045, spec["springs"][i], damping=0.5
        )
        shape(stage, ROOT + f"/Bridge{i}", [x, y + s * 0.0205, TABLE_Z + 0.019], [0.014, 0.006, 0.003], m)
    for i in range(16):
        a = 2 * math.pi * i / 16
        if abs(math.sin(a)) > 0.8:
            continue
        shape(
            stage,
            ROOT + f"/Guide{i}",
            [x + 0.015 * math.cos(a), y + 0.015 * math.sin(a), TABLE_Z + 0.008],
            [0.003, 0.006, 0.016],
            m,
            yaw=math.degrees(a),
        )


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-0.002, 0.002, 2) + [0.42, -0.08]
    spec = {
        "task": TASK_ID,
        "kind": "cpap",
        "seed": seed,
        "units": "m",
        "source_xy": xy.tolist(),
        "worktop_z": TABLE_Z,
        "robot_base": [0, 0, TABLE_Z + 0.012],
        "clear_top_z": TABLE_Z + 0.14,
        "station": {
            "center_xy": [0.12, -0.6],
            "top_z": TABLE_Z + 0.3,
            "opening": [0.25, 0.15],
            "depth": 0.27,
        },
        "main_part": "elbow",
        "part_names": list(PARTS),
        "mechanism_joints": [ROOT + f"/Joints/Tab{i}" for i in range(2)],
        "physics_dt": 1 / 240,
    }
    spec.update(
        destination_xy=(xy + [0.13, 0.02]).tolist(),
        tray_half=[0.033, 0.025],
        springs=rng.uniform(400, 600, 2).tolist(),
        position_tolerance_m=0.015,
    )
    s = spec
    s["hidden"] = ["springs"]
    s["dimensions"] = dict(pad_size=[0.01, 0.0036, 0.014], travel=0.0045, outlet_radius=0.007)
    return s


def build(stage, s):
    author_cpap(stage, s)


DECLARED_JOINTS = [ROOT + "/Joints/"]


def build_scene(A, spec, backdrop=True):
    build(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    return {"seed": spec["seed"]}
