"""Grade the simulator record only. All distances use metres."""

from pathlib import Path
import math, json
import numpy as np

STAGES = ["separated", "supported", "done"]
TOL = dict(hold_s=1.0, linear_m_s=0.005, angular_rad_s=0.15)


def measure(row, home, s):
    parts = row["parts"]
    z = s["worktop_z"]
    dest = np.array(s["destination_xy"])

    def pos(n):
        return np.array(parts[n]["pos"])

    def distance(p):
        return np.linalg.norm(p[:2] - dest)

    p = pos("top")
    support = {
        n
        for pair, c in row["contacts"].items()
        if "top" in pair.split("|") and c["F"] > 0.001
        for n in pair.split("|")
        if n != "top"
    }
    lower = [pos(n) - home[n]["pos"] for n in ["middle", "bottom"]]
    nested = all(
        (
            0.0015 < home[b]["pos"][2] - home[a]["pos"][2] < 0.03
            for a, b in [("bottom", "middle"), ("middle", "top")]
        )
    )
    return (
        p[2] > pos("middle")[2] + 0.03,
        dict(
            rack=support == {"rack"},
            centred=distance(p) <= 0.012,
            height=abs(p[2] - s["rack_top_z"]) <= 0.0025,
        ),
        dict(
            initial_stack=nested,
            lower_lift=max((v[2] for v in lower)) <= 0.005,
            lower_shift=max((np.linalg.norm(v[:2]) for v in lower)) <= 0.01,
        ),
    )


def grade(rows, s, audit):
    names = set(s["part_names"])
    joints = [j for j in audit["joints_referencing_parts"] if j["enabled"]]
    physics = (
        set(audit["parts"]) == names
        and audit["pose_writes_to_parts_after_reset"] == 0
        and all(
            (
                v["rigid_body_enabled"] and (not v["kinematic"]) and (not v["gravity_disabled"])
                for v in audit["parts"].values()
            )
        )
        and all((j["declared"] and j["kind"] != "suction" for j in joints))
        and ({j["path"] for j in joints} == set(s.get("mechanism_joints", [])))
    )
    init = [r for r in rows if r["phase"] == "settle"]
    valid = (
        bool(init)
        and rows[: len(init)] == init
        and (rows[-1]["phase"] == "post_finish_hold")
        and any((r["phase"] == "program" for r in rows))
        and all((0 < b["t"] - a["t"] < 0.036 for a, b in zip(rows, rows[1:])))
    )
    if not valid:
        raise ValueError("missing settle, program, hold or continuous trace")
    origin = init[-1]["parts"]
    stage1 = stage2 = since = None
    safety = {}
    for row in rows:
        t = row["t"]
        if set(row["parts"]) != names:
            raise ValueError("workpiece missing")
        for v in row["parts"].values():
            if (
                not np.isfinite(v["pos"] + v["quat_wxyz"] + v["linvel"] + v["angvel"]).all()
                or abs(np.linalg.norm(v["quat_wxyz"]) - 1) > 0.01
            ):
                raise ValueError("invalid pose or velocity")
        if row["phase"] == "settle":
            continue
        lifted, goal, limits = measure(row, origin, s)
        for name, ok in limits.items():
            safety[name] = safety.get(name, True) and bool(ok)
        if stage1 is None and lifted:
            stage1 = t
        if stage1 is not None and stage2 is None and all(goal.values()):
            stage2 = t
        free = row["attached"] is None and (
            not any(
                (
                    any((n.startswith(("tool:", "robot:")) for n in pair.split("|")))
                    and names.intersection(pair.split("|"))
                    for pair, c in row["contacts"].items()
                    if c["F"] > 0.001
                )
            )
        )
        still = all(
            (
                np.linalg.norm(row["parts"][n]["linvel"]) < TOL["linear_m_s"]
                and np.linalg.norm(row["parts"][n]["angvel"]) < TOL["angular_rad_s"]
                for n in names
            )
        )
        if stage2 is not None and all(goal.values()) and free and still:
            if since is None:
                since = t
        else:
            since = None
    stable = 0.0 if since is None else t - since
    flags = dict(
        physics_integrity=physics,
        complete_trace=valid,
        first_stage=stage1 is not None,
        **goal,
        **safety,
        released_stable=stable >= TOL["hold_s"] - 1e-06,
    )
    preds = {name: {"ok": bool(v)} for name, v in flags.items()}
    preds["released_stable"]["seconds"] = stable
    success = all((v["ok"] for v in preds.values()))
    return dict(
        success=success,
        predicates=preds,
        tolerances=TOL,
        stages=[
            dict(name=name, ok=at is not None, t=at)
            for name, at in zip(STAGES, [stage1, stage2, t if success else None])
        ],
    )


def verify(record_dir):
    d = Path(record_dir)
    try:
        return grade(
            [json.loads(line) for line in (d / "trace.jsonl").read_text().splitlines() if line.strip()],
            json.loads((d / "scene_spec.json").read_text()),
            json.loads((d / "audit.json").read_text()),
        )
    except (OSError, ValueError, IndexError, TypeError, KeyError, ArithmeticError) as exc:
        return dict(
            success=False,
            predicates={"complete_trace": {"ok": False, "reason": str(exc)}},
            stages=[dict(name=n, ok=False, t=None) for n in STAGES],
            tolerances=TOL,
        )
