"""Load the explicit motor channel and direction mapping for a custom vehicle."""

from __future__ import annotations

import json
from pathlib import Path

from physics.thruster_mapping import vehicle_thruster_mapping


def parse_thrusters(manifest_dict: dict) -> tuple[tuple[str, ...], tuple[str, ...], tuple[str, ...], tuple[int, ...]]:
    """Return horizontal names, vertical names, PWM channel names, and PWM signs."""
    thrusters = manifest_dict.get("thrusters")
    if not isinstance(thrusters, list) or not thrusters:
        raise ValueError("vehicle manifest must contain a nonempty thrusters array")
    horizontal, vertical, names, signs = [], [], [], []
    for item in thrusters:
        if not isinstance(item, dict):
            raise ValueError("each thruster must be an object")
        name, kind = item.get("name"), item.get("kind")
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError(f"invalid or duplicate thruster name: {name!r}")
        if kind not in ("horizontal", "vertical"):
            raise ValueError(f"invalid kind for thruster {name!r}: {kind!r}")
        for field in ("pwm_sign", "forward_sign", "spin_sign"):
            value = item.get(field, 1)
            if isinstance(value, bool) or value not in (-1, 1):
                raise ValueError(f"{name}.{field} must be +1 or -1")
        names.append(name)
        (horizontal if kind == "horizontal" else vertical).append(name)
        signs.append(int(item.get("pwm_sign", 1)))
    return tuple(horizontal), tuple(vertical), tuple(names), tuple(signs)


def load_vehicle_manifest(path: str | Path) -> dict:
    """Read and validate a custom vehicle manifest."""
    with Path(path).open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    if not isinstance(manifest, dict):
        raise ValueError("vehicle manifest must be a JSON object")
    parse_thrusters(manifest)
    return manifest


def validate_vectored(scene: str | Path, manifest: dict) -> dict:
    """Validate the six physical motor wrenches against ArduSub VECTORED.

    Positions and forces are resolved in the FLU base frame. The geometry
    must support all five mixer axes with the intended individual signs.
    """
    import mujoco
    import numpy as np

    horizontal, vertical, names, signs = parse_thrusters(manifest)
    if len(names) != 6 or tuple(manifest["thrusters"][i]["kind"] for i in range(6)) != (
            "horizontal", "horizontal", "horizontal", "horizontal", "vertical", "vertical"):
        raise ValueError("VECTORED requires four horizontal channels followed by two vertical channels")
    model = mujoco.MjModel.from_xml_path(str(scene))
    body = model.body("base_link")
    if int(model.body_parentid[body.id]) != 0 or int(model.body_jntnum[body.id]) != 1:
        raise ValueError("VECTORED requires a free base_link directly below world")
    joint = model.joint("world_joint")
    if int(model.body_jntadr[body.id]) != joint.id or int(model.jnt_type[joint.id]) != int(mujoco.mjtJoint.mjJNT_FREE):
        raise ValueError("VECTORED requires the free world_joint")
    if model.nu != 6 or model.nq != 7:
        raise ValueError("VECTORED requires a single rigid vehicle with exactly six motors")
    wrench = []
    for i, name in enumerate(names):
        item = manifest["thrusters"][i]
        if any(k not in item for k in ("pwm_sign", "forward_sign", "spin_sign")):
            raise ValueError(f"{name} requires explicit motor signs")
        site, motor = model.site("thr_" + name), model.actuator(name)
        if (int(model.site_bodyid[site.id]) != body.id
                or model.actuator_trntype[motor.id] != mujoco.mjtTrn.mjTRN_SITE
                or int(model.actuator_trnid[motor.id, 0]) != site.id
                or int(model.actuator_trnid[motor.id, 1]) != -1):
            raise ValueError(f"{name} must actuate a site directly attached to base_link")
        gear = np.asarray(motor.gear)
        if not np.allclose(gear[3:], 0) or not np.isclose(np.linalg.norm(gear[:3]), 1):
            raise ValueError(f"{name} needs a unit force gear without torque")
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, site.quat)
        force = matrix.reshape(3, 3) @ gear[:3] * signs[i]
        torque = np.cross(np.asarray(site.pos) - np.asarray(body.ipos), force)
        wrench.append(np.r_[force, torque])
    w = np.asarray(wrench)
    # Each channel must produce the correct contribution for all assigned axes.
    assigned = ((0, (-1, -1, 1, 1), 0), (1, (-1, 1, -1, 1), 0),
                (5, (-1, 1, 1, -1), 0), (2, (-1, -1), 4), (3, (1, -1), 4))
    for axis, expected, start in assigned:
        values = w[start:start + len(expected), axis] * expected
        threshold = .2 if axis < 3 else .005
        if np.any(values <= threshold):
            raise ValueError(f"VECTORED motor order, directions or moments disagree on axis {axis}")
    if np.any(np.abs(w[:4, 2]) > .1) or np.any(np.abs(w[4:, :2]) > .1):
        raise ValueError("VECTORED horizontal and vertical motors must align with their assigned planes")
    if not all(model.site(name).bodyid[0] == body.id for name in ("imu_site", "bar30_site", "dvl_site")):
        raise ValueError("VECTORED requires IMU, pressure and DVL sites directly attached to base_link")
    imu, dvl = model.site("imu_site"), model.site("dvl_site")
    if not np.allclose(np.abs(imu.quat), [1, 0, 0, 0], atol=1e-6):
        raise ValueError("VECTORED SITL requires the IMU aligned to base_link")
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, dvl.quat)
    if not np.allclose(matrix.reshape(3, 3)[:, 2], [0, 0, -1], atol=1e-6):
        raise ValueError("VECTORED SITL requires the DVL site axis to face down")
    # The Viser pool draws a centered, horizontal floor and visible body meshes.
    floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pool_floor")
    floor_ok = (floor_id >= 0 and model.geom_bodyid[floor_id] == 0
                and model.geom_type[floor_id] in (int(mujoco.mjtGeom.mjGEOM_PLANE), int(mujoco.mjtGeom.mjGEOM_BOX))
                and np.allclose(model.geom_pos[floor_id, :2], 0)
                and model.geom_pos[floor_id, 2] < 0 and np.all(model.geom_size[floor_id, :2] > 0)
                and np.allclose(model.geom_quat[floor_id, 1:], 0))
    visible_mesh = any(
        model.geom_bodyid[i] == body.id and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
        and (model.mat_rgba[mat, 3] if mat >= 0 else model.geom_rgba[i, 3]) > 0
        for i, mat in enumerate(model.geom_matid)
    )
    return {"channels": list(names), "pwm_signs": list(signs), "wrench_flu": w.tolist(),
            "pool_view": bool(floor_ok and visible_mesh)}


def runtime_thruster_mapping(args):
    """Return the built-in or custom mapping and reject unknown SITL mixers."""
    vehicle = getattr(args, "vehicle", "bluerov2_standard")
    path = getattr(args, "vehicle_manifest", None)
    if vehicle == "custom":
        if not path:
            raise ValueError("--vehicle custom requires --vehicle-manifest")
        if getattr(args, "sitl", False):
            if getattr(args, "sitl_mixer", None) != "vectored":
                raise ValueError("--sitl custom vehicles require an explicitly validated VECTORED mixer")
            validate_vectored(args.scene, load_vehicle_manifest(path))
        if getattr(args, "pwm_layout", "standard") != "standard":
            raise ValueError("custom vehicles use the PWM mapping in their manifest")
        return parse_thrusters(load_vehicle_manifest(path))
    if path:
        raise ValueError("--vehicle-manifest requires --vehicle custom")
    mapping = vehicle_thruster_mapping(vehicle, pwm_layout=getattr(args, "pwm_layout", "standard"))
    if getattr(args, "sitl", False) and getattr(args, "pwm_layout", "standard") == "standard":
        # ArduSub VECTORED already reverses the first pair for surge. The
        # research MJCF's geared sites carry their own mounting directions.
        # Recorded ESC wiring remains separate from the live mixer.
        horizontal, vertical, channels, _ = mapping
        return horizontal, vertical, channels, (1,) * len(channels)
    return mapping
