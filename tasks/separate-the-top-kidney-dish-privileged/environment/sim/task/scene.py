TASK_ID = "separate-the-top-kidney-dish"
TITLE = "Separate the top kidney dish"
GOAL = "Move just the top dish of the nested stack to the empty stand."
LEVEL = "easy"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.86
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, 0.65, 1.43), (0.43, 0, 0.9), 29)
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


from scipy.spatial import ConvexHull

N = 32
HEIGHT = 0.03
RIM_T = 0.0015
PITCH = 0.0065
MASS = 0.075
NAMES = ("bottom", "middle", "top")
TABLE_Z = 0.86
STACK_XY = (0.43, -0.12)
RACK_XY = (0.48, 0.14)
RACK_SIZE = (0.175, 0.095, 0.012)
RACK_Z = TABLE_Z + RACK_SIZE[2]


def outline():
    angle = np.arange(N) * 2 * np.pi / N
    x = np.cos(angle)
    y = np.sin(angle) - 0.64 * np.exp(-((x / 0.4) ** 2))
    y = (y - (y.min() + y.max()) / 2) / np.ptp(y)
    return np.column_stack((0.075 * x, 0.07 * y))


def cells(wall_factor=1.0):
    """One radial sector at a time. Only the floor spans the centre."""
    xy = outline()

    def ring(pair, scale, z):
        return [[*scale * p, z] for p in pair]

    for i in range(N):
        pair = xy[[i, (i + 1) % N]]
        base = ring(pair, 0.67, 0)
        inside = ring(pair, 0.67 - 0.036 * wall_factor, 0.0008)
        shoulder = ring(pair, 0.94, HEIGHT - RIM_T)
        inner_scale = 0.94 - 0.04 * wall_factor
        inner_lip = ring(pair, inner_scale, HEIGHT - RIM_T)
        yield ("Floor", i, np.array([[0, 0, 0], *base, [0, 0, 0.0008], *inside]))
        yield ("Wall", i, np.array([*base, *inside, *shoulder, *inner_lip]))
        yield (
            "Rim",
            i,
            np.array(
                [
                    *inner_lip,
                    *ring(pair, 1, HEIGHT - RIM_T),
                    *ring(pair, inner_scale, HEIGHT),
                    *ring(pair, 1, HEIGHT),
                ]
            ),
        )


def triangles(vertices):
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    for face, normal in zip(faces, hull.equations[:, :3]):
        a, b, c = vertices[face]
        if np.dot(np.cross(b - a, c - a), normal) < 0:
            face[1], face[2] = (face[2], face[1])
    return faces


def author_dish(stage, path, position):
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    dish = UsdGeom.Xform.Define(stage, path)
    dish.AddTranslateOp().Set(Gf.Vec3d(*position))
    body = dish.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body)
    UsdPhysics.MassAPI.Apply(body).CreateMassAttr(MASS)
    for kind, index, vertices in cells():
        mesh = UsdGeom.Mesh.Define(stage, f"{path}/{kind}{index:02}")
        faces = triangles(vertices)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices.astype("float32")))
        mesh.CreateFaceVertexCountsAttr([3] * len(faces))
        mesh.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDisplayColorAttr([(0.56, 0.61, 0.65)])
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    return body


PARTS = {n: f"{ROOT}/{n.title()}Dish" for n in NAMES}
SEALABLE = dict.fromkeys(PARTS, True)
MAIN = "top"
DECLARED_JOINTS = []


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = (np.array(STACK_XY) + rng.uniform(-0.003, 0.003, 2)).tolist()
    rack = (np.array(RACK_XY) + rng.uniform(-0.003, 0.003, 2)).tolist()
    return dict(
        seed=int(seed),
        robot_base=[0, 0, TABLE_Z + 0.012],
        worktop_z=TABLE_Z,
        station=dict(center_xy=[0.12, -0.6], top_z=TABLE_Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        clear_top_z=TABLE_Z + 0.11,
        source_xy=xy,
        stack_xy=xy,
        rack_xy=rack,
        rack_top_z=RACK_Z,
        destination_xy=rack,
        tray_half=[0.0875, 0.0475],
        friction=float(rng.uniform(0.22, 0.28)),
        mass_scale=float(rng.uniform(0.9, 1.1)),
        dimensions=dict(
            rack_top_z=RACK_Z, rack_size=RACK_SIZE, dish_size=[0.15, 0.07, 0.03], rim_thickness=RIM_T
        ),
        hidden=["mass_scale", "friction"],
        part_names=list(PARTS),
    )


def build_scene(A, spec, backdrop=True):
    from pxr import PhysxSchema, UsdShade, UsdPhysics

    support = A.pmat("support", 0.5, 0.4)
    steel = A.pmat("dish_contact", spec["friction"] * 4 / 3, spec["friction"])
    for name, center, size, color in [
        ("Bench", (0.3, 0, TABLE_Z - 0.02), (1.2, 0.94, 0.04), (0.42, 0.44, 0.46)),
        ("Rack", (*spec["rack_xy"], RACK_Z - RACK_SIZE[2] / 2), RACK_SIZE, (0.14, 0.43, 0.47)),
    ]:
        A.box(f"{ROOT}/{name}", center, size, A.mat(name, color), 0.001)
        A.collider_box(f"{ROOT}/{name}Collider", center, size, support, offset=0.00015)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (8, 8, 0.05), support)
    S.add_station(A, spec, cabinet=True)
    for i, name in enumerate(NAMES):
        prim = author_dish(A.stage, PARTS[name], (*spec["stack_xy"], TABLE_Z + 0.0001 + i * PITCH))
        UsdPhysics.MassAPI(prim).GetMassAttr().Set(MASS * spec["mass_scale"])
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateSolverPositionIterationCountAttr(32)
        rb.CreateSolverVelocityIterationCountAttr(8)
        rb.CreateSleepThresholdAttr(0.0)
        for child in prim.GetChildren():
            px = PhysxSchema.PhysxCollisionAPI.Apply(child)
            px.CreateContactOffsetAttr(0.00012)
            px.CreateRestOffsetAttr(0.0)
            UsdShade.MaterialBindingAPI.Apply(child).Bind(steel, materialPurpose="physics")
    return {"seed": spec["seed"]}
