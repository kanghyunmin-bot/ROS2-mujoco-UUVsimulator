"""Optional single-hull CPU loads with a synchronous OpenMP join."""

import ctypes as ct
from pathlib import Path

import numpy as np


class _Sample(ct.Structure):
    """Private buffers in the order of cpu_fluid.cpp, in SI units."""

    _fields_ = [
        *((key, ct.c_double * 6) for key in ("velocity", "linear", "quadratic")),
        *((key, ct.c_double * 3) for key in ("com", "cob", "center", "centroid")),
        *((key, ct.c_double) for key in
          ("fraction", "volume", "lift", "torque_scale", "density", "gravity", "heave")),
        ("point", ct.c_double * 3), ("buoyancy", ct.c_double * 6), ("drag", ct.c_double * 6),
    ]


def _check_model(runtime):
    hyd = runtime.hydrodynamics
    if not runtime.use_custom_hydrodynamics or hyd.displacement_hull is None:
        raise ValueError("CPU fluid loads require custom CAD displacement")
    hs = runtime.hydrostatic
    if hs.active_body_components or hs.active_buoyancy_points or hs.hydrostatic_restoring_active:
        raise ValueError("CPU fluid loads require single-point CAD buoyancy")
    for name in ("distributed_hydrodynamics", "full_matrix_hydrodynamics", "state_coefficient_scaler"):
        if getattr(getattr(hyd, name), "active", False):
            raise ValueError(f"CPU fluid loads do not support {name}")
    for name in ("residual_hydro_active", "fossen_residual_active", "fossen_residual_added_mass_active",
                 "cfd_dynamic_wrench_enabled", "hydro_pitch_moment_coeff", "hydro_vertical_lift_coeff",
                 "hydro_yawrate_heave_pos_coeff", "hydro_yawrate_heave_neg_coeff",
                 "heave_extra_damping_n_per_mps", "surface_heave_damping", "yaw_damping_asymmetry"):
        if getattr(hyd, name):
            raise ValueError(f"CPU fluid loads do not support {name}")
    if np.any(hyd.added_mass_diag) or hyd.negative_velocity_damping is not None:
        raise ValueError("CPU fluid loads require zero added mass and symmetric damping")


class CpuFluid:
    """Evaluate buoyancy and six-axis damping from the same waterline and twist."""

    def __init__(self, mode, library=None):
        if mode not in ("serial", "parallel"):
            raise ValueError("UUV_FLUID_MODE must be legacy, serial or parallel")
        path = library or Path(__file__).with_name("_cpu_fluid.so")
        try:
            self._solve = ct.CDLL(str(path)).uuv_loads_v1
        except (OSError, AttributeError) as exc:
            raise RuntimeError("Build the optional CPU fluid library with make fluid-cpu") from exc
        self._solve.argtypes = [ct.POINTER(_Sample), ct.c_size_t, ct.c_int]
        self._solve.restype = ct.c_int
        self.threads = 2 if mode == "parallel" else 1
        self.sample = _Sample()
        self._pointer = ct.pointer(self.sample)
        for name, kind in _Sample._fields_:
            if issubclass(kind, ct.Array):
                setattr(self, name, np.ctypeslib.as_array(getattr(self.sample, name)))
        self.solve()  # Start and validate the actual team before stepping.

    def solve(self):
        if self._solve(self._pointer, ct.sizeof(_Sample), self.threads) != self.threads:
            raise RuntimeError("CPU fluid ABI or OpenMP team size mismatch")

    def apply(self, runtime, origin, rot, com, surface, velocity, linear_velocity):
        hyd = runtime.hydrodynamics
        geometry = hyd.displacement_hull
        fraction, centroid = geometry.submerged(origin, rot, surface)
        site = runtime.hydrostatic.cob_site_id
        self.com[:] = com
        self.cob[:] = runtime.data.site_xpos[site] if site >= 0 else com
        # CompiledDisplacement returns the whole center outside the waterline band.
        self.center[:] = (centroid if abs(surface - origin[2]) >= geometry.radius
                          else origin + rot @ geometry.center)
        self.centroid[:] = centroid
        self.velocity[:] = velocity
        self.linear[:] = hyd.linear_damping_diag
        self.quadratic[:] = hyd.quadratic_damping_diag
        s = self.sample
        s.fraction, s.volume, s.lift = fraction, hyd.neutral_volume, hyd.buoyancy_scale
        s.torque_scale, s.heave = hyd.cob_torque_scale, hyd.heave_damping_scale
        s.density, s.gravity = runtime.rho, runtime.gravity
        self.solve()

        # Preserve the reference world-frame transforms and addition order.
        out = runtime.data.xfrc_applied[runtime.base_id]
        out[:] += self.buoyancy
        out[:3] += rot @ self.drag[:3]
        out[3:] += rot @ self.drag[3:]
        runtime.last_flow_world = hyd.water_current_world - (rot @ linear_velocity)
        runtime.last_buoy_force = self.buoyancy[:3].copy()
        runtime.last_buoy_point = self.point.copy()
        runtime.last_distributed_hydrodynamics_result = None
        runtime.last_full_matrix_wrench_body.fill(0.)


def configure_fluid(mode, args, runtime):
    """Bind the optional backend only to the Standard six-motor CPU plant."""
    if (getattr(args, "device", "cpu") != "cpu" or args.engine != "newton-mujoco"
            or args.profile != "bluerov2_cad"
            or runtime.model.nu != 6 or runtime.model.opt.timestep != .0005):
        raise ValueError("UUV_FLUID_MODE requires the Standard CAD 2 kHz Newton MuJoCo CPU plant")
    _check_model(runtime)
    runtime.cpu_fluid = CpuFluid(mode)
    print(f"[fluid] {mode} threads={runtime.cpu_fluid.threads} same-step FP64", flush=True)
