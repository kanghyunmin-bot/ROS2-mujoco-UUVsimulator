"""SimulationStepRuntime wiring for the MuJoCo runner."""

from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Callable

from sim.runtime.simulation_step_runtime import SimulationStepRuntime
from sim.runtime.thruster_release_seed import seed_thruster_state_from_current_targets


@dataclass
class RunnerStepSetup:
    step_runtime: SimulationStepRuntime
    run_step: Callable
    publish_ros_once: Callable[[], None]
    publish_qgc_video_once: Callable[[], None]
    viewer_key_callback: Callable


def create_runner_step_setup(
    *,
    args,
    mujoco_module,
    initial_setup,
    control_setup,
    physics_setup,
    plant_replay_direct_rcout: bool,
) -> RunnerStepSetup:
    physics = physics_setup.physics
    engine = getattr(args, "engine", "mujoco")
    device = getattr(args, "device", "cpu")
    # The coupled mobility is computed from MuJoCo's current CPU mass matrix.
    # The legacy semi-implicit solver and resident GPU own different dynamics.
    wrench = getattr(physics, "underwater_wrench_runtime", None)
    if (getattr(wrench, "coupled_inertia", None) is not None
            and (device != "cpu" or engine not in ("mujoco", "newton-mujoco"))):
        raise ValueError("Coupled added mass requires CPU mujoco or newton-mujoco")
    model_io = physics_setup.model_io
    remote_view = None
    if os.environ.get('UUV_REMOTE_VIEW_DIR'):
        from sim.runtime.remote_view_state import RemoteViewState
        try:
            remote_view = RemoteViewState(mujoco_module, initial_setup.model,
                                          os.environ['UUV_REMOTE_VIEW_DIR'])
        except Exception as error:
            print(f'[remote-view] unavailable: {error}', flush=True)
    if _seed_release_actuators_enabled(plant_replay_direct_rcout):
        initial_setup.initial_depth_runtime.release_actuator_seed = (
            lambda: seed_thruster_state_from_current_targets(
                thruster_actuator_runtime=physics.thruster_actuator_runtime,
                base_id=initial_setup.base_id,
                vertical_names=model_io.vertical_names,
                horizontal_names=model_io.yaw_names,
                horizontal_order=model_io.horizontal_order,
                horizontal_allocator=physics.horizontal_allocator,
            )
        )

    def viewer_key_callback(keycode):
        control_setup.viewer_controls.handle_key(keycode)

    def publish_ros_once() -> None:
        if remote_view is not None:
            remote_view.publish(initial_setup.data)
        control_setup.ros_bridge_runtime.publish_once(
            data=initial_setup.data,
            initial_depth_hold=initial_setup.initial_depth_hold,
            real_start_status=control_setup.real_start_status,
        )

    def publish_qgc_video_once() -> None:
        control_setup.ros_bridge_runtime.publish_qgc_video_once(
            qgc_video=model_io.qgc_video,
            data=initial_setup.data,
        )

    integrator = mujoco_module
    from physics.engines import _use_cuda_graph
    fluid_mode = os.environ.get("UUV_FLUID_MODE", "legacy")
    if fluid_mode != "legacy":
        from physics.cpu_fluid import configure_fluid
        configure_fluid(fluid_mode, args, physics.underwater_wrench_runtime)
    mode = os.environ.get("UUV_SCHEDULE", "legacy")
    if os.environ.get("UUV_CONTROLLER", "inline") != "inline":
        if (os.environ["UUV_CONTROLLER"] != "process" or mode not in ("phased", "balanced")
                or getattr(control_setup.ros_bridge_runtime.get(), "controller", None) is None):
            raise ValueError("Expected an active controller process with phased or balanced SITL")
    worker = os.environ.get("UUV_PING_WORKER", "0")
    if worker != "0":
        from bridge.ping360_worker import worker_requested
        worker_requested(worker, mode, device)
    dvl_worker = os.environ.get("UUV_DVL_WORKER", "0")
    if dvl_worker != "0":
        from bridge.dvl_worker import DvlWorker, validate_dvl_worker
        validate_dvl_worker(dvl_worker, mode, device)
    graph = _use_cuda_graph(engine, device, getattr(args, "cuda_graph", None))
    if device == "cuda":
        if getattr(args, "ros2", False):
            raise ValueError("Use the Zenoh ROS adapter with newton-mujoco")
        from physics.newton_cuda_step import NewtonCudaStep
        bridge = control_setup.ros_bridge_runtime.get()
        integrator = NewtonCudaStep(mujoco_module, initial_setup.model, initial_setup.data,
                                    args.scene, physics, graph=graph,
                                    source=getattr(bridge, "sensor_input", None))
        if args.sitl:
            # Ping360 owns a frozen query scene. Its pending scan normally
            # runs on this same tick, just after the GPU returns.
            native = getattr(bridge, "native_sensors", None)
            integrator._during_integration = getattr(native, "_flush_ping", None)
            if integrator._during_integration is not None:
                native._overlap_ping = True
    elif engine == "newton":
        from physics.legacy.semi_implicit import NewtonStep
        integrator = NewtonStep(mujoco_module, initial_setup.model)
    elif engine == "newton-mujoco":
        if getattr(args, "ros2", False):
            raise ValueError("Use the Zenoh ROS adapter with newton-mujoco")
        from physics.newton_mujoco_step import NewtonMuJoCoStep
        integrator = NewtonMuJoCoStep(mujoco_module, initial_setup.model, args.scene)
    if (args.sitl and not plant_replay_direct_rcout and getattr(args, "engine", None) == "newton-mujoco"
            and os.environ.get("UUV_SITL_TICK_CLOCK") == "1"):
        from physics.sitl_clock import tick_time
        if initial_setup.model.opt.timestep != .0005:
            raise ValueError("UUV_SITL_TICK_CLOCK requires the 2 kHz plant")
        integrator._tick_time = tick_time
        print("[physics] SITL clock on the 2 kHz tick grid", flush=True)
    if mode != "legacy":
        from sim.scheduling import attach
        bridge = control_setup.ros_bridge_runtime.get()
        attach(mode, args, initial_setup.model, bridge,
               plant_replay_direct_rcout, float(os.environ.get("SITL_SCHED_LOOP_RATE", "400")))
        if mode == "balanced":
            physics.thruster_actuator_runtime._batch_rotors = True
        if worker == "1":
            bridge.native_sensors._start_ping_worker(bridge)
        if dvl_worker == "1":
            bridge._dvl_worker = DvlWorker()
            print("[dvl] threaded A50 beams and velocity enabled", flush=True)
    step_runtime = SimulationStepRuntime(
        mujoco=integrator,
        model=initial_setup.model,
        data=initial_setup.data,
        sitl_enabled=bool(args.sitl),
        plant_replay_direct_rcout=plant_replay_direct_rcout,
        sitl_allow_direct_cmd=control_setup.sitl_allow_direct_cmd,
        command_state=control_setup.command_state,
        sitl_servo_runtime=physics.sitl_servo_runtime,
        thr_target=physics.thr_target,
        sitl_servo_timeout_s=physics.sitl_servo_timeout_s,
        sitl_servo_pwm_values=physics.sitl_servo_pwm_values,
        initial_depth_hold=initial_setup.initial_depth_hold,
        initial_depth_hold_auto_release=initial_setup.initial_depth_hold_auto_release,
        get_ros_bridge=control_setup.ros_bridge_runtime.get,
        release_initial_depth_hold=control_setup.release_initial_depth_hold,
        process_pending_initial_depth_release=control_setup.process_pending_initial_depth_release,
        thruster_update_due=physics.thruster_update_due,
        spin_ros_once=control_setup.ros_bridge_runtime.spin_once,
        apply_direct_command_targets=physics.apply_direct_command_targets,
        update_thruster_forces=physics.update_thruster_forces,
        update_propeller_visuals=physics.update_propeller_visuals,
        apply_initial_depth_hold=initial_setup.apply_initial_depth_hold,
        apply_underwater_wrench=physics.apply_underwater_wrench,
        emit_thruster_debug=physics.emit_thruster_debug,
        enforce_descent_contract=physics.enforce_descent_contract,
        publish_ros_once=publish_ros_once,
        publish_qgc_video_once=publish_qgc_video_once,
    )
    return RunnerStepSetup(
        step_runtime=step_runtime,
        run_step=step_runtime.run_step,
        publish_ros_once=publish_ros_once,
        publish_qgc_video_once=publish_qgc_video_once,
        viewer_key_callback=viewer_key_callback,
    )


def _seed_release_actuators_enabled(plant_replay_direct_rcout: bool) -> bool:
    if not plant_replay_direct_rcout:
        return False
    value = os.environ.get("UUV_REAL_START_SEED_THRUSTER_STATE", "").strip().lower()
    return value in {"1", "true", "yes", "on"}


__all__ = ["RunnerStepSetup", "create_runner_step_setup"]
