"""One selection policy for the runner and managed BlueROV2 tools."""

from pathlib import Path

DEFAULT_ENGINE = "newton-mujoco"
ENGINES = (DEFAULT_ENGINE, "mujoco", "newton")
_POOL = Path(__file__).resolve().parents[1] / "scenes/bluerov2_research_pool_scene.xml"


def select_engine(args, *, replay=False):
    """Resolve after normalizing the fluid mode, before compiling sensor channels."""
    if args.engine is not None:
        return args.engine
    if getattr(args, "device", "cpu") == "cuda":
        return DEFAULT_ENGINE
    if (args.vehicle != "bluerov2_standard" or args.ros2 or replay
            or args.fluid_model != "legacy" or Path(args.scene).resolve() != _POOL):
        return "mujoco"
    return DEFAULT_ENGINE


def _use_cuda_graph(engine, device, requested):
    """Resolve the execution device independently from the rigid solver."""
    if device not in ("cpu", "cuda"):
        raise ValueError("Choose device cpu or cuda")
    if device == "cuda":
        if engine != "newton-mujoco":
            raise ValueError("CUDA requires --engine newton-mujoco")
        return requested is not False
    if requested:
        raise ValueError("--cuda-graph requires --device cuda")
    return False
