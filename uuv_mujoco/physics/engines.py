"""One selection policy for the runner and managed BlueROV2 tools."""

from pathlib import Path

DEFAULT_ENGINE = "newton-mujoco"
ENGINES = (DEFAULT_ENGINE, "mujoco", "newton")
_POOL = Path(__file__).resolve().parents[1] / "scenes/bluerov2_research_pool_scene.xml"


def select_engine(args, *, replay=False):
    """Resolve after normalizing the fluid mode, before compiling sensor channels."""
    if args.engine is not None:
        return args.engine
    if (args.vehicle != "bluerov2_standard" or args.ros2 or replay
            or args.fluid_model != "legacy" or Path(args.scene).resolve() != _POOL):
        return "mujoco"
    return DEFAULT_ENGINE
