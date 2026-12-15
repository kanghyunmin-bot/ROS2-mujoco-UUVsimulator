"""Export an independent BlueROV2 pool with the registered collision proxies."""
import argparse
from pathlib import Path

from uuv_mujoco.sim.physics.blue_collision import generate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New output directory outside the source scenes')
    parser.add_argument('--shrouds', action='store_true', help='Add open six-motor collision shrouds')
    args = parser.parse_args()
    print(generate(args.output, shrouds=args.shrouds))


if __name__ == '__main__':
    main()
