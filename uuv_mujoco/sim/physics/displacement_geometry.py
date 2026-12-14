"""Copy named, body-fixed, sealed MJCF primitives into the load model once."""

import numpy as np

from physics.displacement import DisplacementHull, Solid


def displacement_geometry(model, mj, names):
    if names is None:
        return None
    if (not isinstance(names, list) or not names or not all(isinstance(s, str) and s for s in names)
            or len(names) != len(set(names))):
        raise ValueError("displacement_geoms must list unique sealed geometry names")
    kinds = {int(mj.mjtGeom.mjGEOM_BOX): ("box", 3), int(mj.mjtGeom.mjGEOM_CYLINDER): ("cylinder", 2),
             int(mj.mjtGeom.mjGEOM_SPHERE): ("sphere", 1)}
    hull = model.body("base_link").id
    parts = []
    for name in names:
        idx = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, name)
        if idx < 0 or model.geom_bodyid[idx] != hull or model.geom_type[idx] not in kinds:
            raise ValueError(f"expected a base_link box, cylinder or sphere for {name!r}")
        shape, n = kinds[model.geom_type[idx]]
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, model.geom_quat[idx])
        parts.append(Solid(shape, model.geom_pos[idx].copy(), rot.reshape(3, 3), model.geom_size[idx, :n].copy()))
    return DisplacementHull(parts)
