#!/usr/bin/env bash
# Run sequentially after the station study. No changes to installed software.
set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset PYTHONPATH
src=$(realpath "$(dirname "$0")")
dest=$(realpath -m "${2:?fresh output directory}")
p=$PWD/.venv/bin/python
case "${1:?use prepare, stonefish, gazebo, isaac or score}" in
prepare)
    "$p" "$src/feedback_prepare.py" "$dest"
    ;;
stonefish)
    prefix=${STONEFISH_PREFIX:-$HOME/robotics/u0/u0env/build/stonefish_install}
    toolchain=${SF_TOOLCHAIN:-$HOME/miniforge3/envs/ros_env}
    "$toolchain/bin/c++" -std=c++17 -O2 -DBT_USE_DOUBLE_PRECISION -DBT_EULER_DEFAULT_ZYX \
        -I"$prefix/include/Stonefish" -I"$prefix/include" -I"$toolchain/include" -I"$toolchain/include/SDL2" \
        "$src/feedback_stonefish.cpp" -L"$prefix/lib" -Wl,-rpath,"$prefix/lib" -lStonefish -o "$dest/stonefish"
    (cd "$dest" && timeout 30s ./stonefish loads.txt stonefish.txt)
    ;;
gazebo)
    docker run --rm --pull=never --network none -e UUV_FEEDBACK_TIMING --user "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "$src:/probe:ro" -v "$dest:/results" local/bluerov2-gazebo:jazzy \
        python3 /probe/feedback_gazebo.py /results/loads.txt /results/gazebo.txt
    ;;
isaac)
    py=${ISAAC_PYTHON:-$HOME/robotics/IsaacLab/env_isaaclab/bin/python}
    timeout 300s "$py" "$src/feedback_isaac.py" "$dest/loads.txt" "$dest/isaac.txt"
    test -s "$dest/isaac.txt"
    ;;
score)
    "$p" "$src/score.py" "$dest" "$dest"/{stonefish,gazebo,isaac}.txt --out "$dest/results.json"
    ;;
*) exit 2 ;;
esac
