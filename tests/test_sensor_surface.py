"""Mounted sensors sample the same local waterline at capture time."""

from types import SimpleNamespace

import numpy as np
import pytest

from bridge.ros2_dvl_beam_geometry import dvl_beam_geometry_from_mujoco
from bridge.ros2_publish_ping360_sample_cache import submerged_profile
from bridge.ros2_state_vertical_truth import _estimate_bar30_pressure_pa
from sim.physics.free_surface import FreeSurface
from sim.runtime.water_environment_runtime import WaterEnvironmentRuntime


def test_harmonic_surface_at_pressure_and_acoustic_mounts():
    surface = FreeSurface.from_mapping(dict(mode="harmonic", reference_height_world_m=0.,
        calibration_status="synthetic", provenance="analytic wave test",
        harmonics=[dict(amplitude_m=.2, frequency_hz=.5, wave_vector_rad_per_m=[np.pi/2, 0.],
                        phase_rad=0.)]))
    env = WaterEnvironmentRuntime(None, surface, 0.)
    ping = SimpleNamespace(site_id=0, update=lambda data, t: t, _latest=10, _next_profile_t=0.)
    owner = SimpleNamespace(_water_surface_z=0., _surface_height_sampler=env.surface_height_world_m,
                            _ping360=ping, _dvl_sensor_model=object(), _dvl_site_id=1,
                            _bar30_surface_pressure_pa=100000., _bar30_water_density=1000.,
                            _bar30_gravity=9.81)
    data = SimpleNamespace(site_xpos=np.array([[0., 0., .1], [2., 0., -.1]]), time=0.)
    # A wet ping head and dry DVL at different positions in the same wave.
    assert submerged_profile(owner, data, 0.) == 0.
    assert dvl_beam_geometry_from_mujoco(owner, data)[0] == (None,) * 4
    assert _estimate_bar30_pressure_pa(owner, data.site_xpos[0], sim_t=0.) == pytest.approx(100981.)
    assert _estimate_bar30_pressure_pa(owner, data.site_xpos[0], sim_t=1.) == pytest.approx(100000.)
    assert submerged_profile(owner, data, 1.) is None
    assert ping._latest is None and ping._next_profile_t == -1.
    assert submerged_profile(owner, data, 2.) == 2.
    owner._surface_height_sampler = lambda pos, t: float("nan")
    with pytest.raises(ValueError):
        submerged_profile(owner, data, 3.)
