#!/usr/bin/env bash
# Linux localhost only. Run from the simulator repository, on an unused ROS domain.
set -euo pipefail
dest=$(realpath -m "${1:?New result directory required}")
device=${2:-cpu}
export WINDOW=${3:-120}
fw=${4:-48}
[[ $device == cpu || $device == cuda ]] || exit 2
[[ $fw == 48 || $fw == 45 ]] || exit 2
[[ $WINDOW =~ ^[1-9][0-9]*$ ]] && (( WINDOW >= 45 && WINDOW <= 600 )) || exit 2
# Preserve the firmware defaults and allow the same boot-time contract on both builds.
clock_mode=${UUV_HUMBLE_CLOCK:-default}
case "$clock_mode" in
    default)
        export UUV_SITL_TICK_CLOCK=0
        if [[ $fw == 48 ]]; then export UUV_SITL_TICK_CLOCK=1; fi
        ;;
    boot) export UUV_SITL_TICK_CLOCK=1 ;;
    *) echo "UUV_HUMBLE_CLOCK must be default or boot" >&2; exit 2 ;;
esac
root=$(realpath "${ARDUPILOT_ROOT:?Set ARDUPILOT_ROOT to the matching SITL checkout}")
apps=$(realpath "${HUMBLE_WORKSPACE:?Set HUMBLE_WORKSPACE to the original built workspace}")
image=${HUMBLE_IMAGE:-uuv-sim:release}
here="$PWD/tools/blue_humble"
python="$PWD/.venv/bin/python"
zenoh=$("$python" -c 'import zenoh, pathlib; print(pathlib.Path(zenoh.__file__).parent.resolve())')
ports=':(15802|15803|15620|15621|15622|15629|16171|7448|354[0-9]{2}|355[0-9]{2}|356[0-9]{2}) '
sockets=$(ss -lntu)
if grep -E "$ports" <<<"$sockets"; then echo "Local ports or domain 112 in use" >&2; exit 2; fi
mkdir "$dest"
docker image inspect "$image" --format '{{.Id}}' > "$dest/image.txt"
expected=sha256:8a5ef3020f0ea7557f62017144d1907bb8754bbc28a996279625f6e82a150b01
if [[ $(cat "$dest/image.txt") != "$expected" ]]; then
    echo "The Humble fixture requires the documented image digest" >&2
    exit 2
fi
printf '%s %s\n' "$clock_mode" "$UUV_SITL_TICK_CLOCK" > "$dest/clock_mode.txt"
git rev-parse HEAD > "$dest/revision.txt"
git status --short > "$dest/tree.txt"
# Check the tested app and firmware digests before any simulated input.
while read -r hash source file; do
    case "$source" in
        apps) path="$apps/$file" ;;
        "$fw") path="$root/$file" ;;
        "config$fw") path="$here/$file" ;;
        *) continue ;;
    esac
    printf '%s  %s\n' "$hash" "$path"
done < "$here/inputs.sha256" > "$dest/inputs.sha256"
test "$(wc -l < "$dest/inputs.sha256")" -eq 11
sha256sum -c "$dest/inputs.sha256" > "$dest/before.log"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export UUV_STEP_SPIN_US=0 UUV_STAGE_OBSERVATIONS=0
export ROS2_UUV_DVL_DEVICE_EMULATOR_ENABLE=1 ROS2_UUV_DVL_DEVICE_EMULATOR_HOST=127.0.0.1
export ROS2_UUV_DVL_DEVICE_EMULATOR_PORT=16171 ROS_DOMAIN_ID=112
export ROS2_UUV_SITL_LOOPBACK_ONLY=1 ROS2_UUV_SITL_ALLOW_DIRECT_CMD=0
duration=$((WINDOW+26))
graph=--no-cuda-graph
if [[ $device == cuda ]]; then graph=--cuda-graph; fi
(
    cd "$dest"
    # Global altitude feeds AP_Baro_SITL. JSON depth is relative to a sea-level surface.
    exec "$root/build/sitl/bin/ardusub" -I 19 --model JSON --home=-35.363262,149.165237,0,353 --sim-address 127.0.0.1 \
        --sim-port-out 15802 --sim-port-in 15803 --serial0=udpclient:127.0.0.1:15620 \
        --serial1=udpclient:127.0.0.1:15621 --serial2=udpclient:127.0.0.1:15622 \
        --defaults "$root/Tools/autotest/default_params/sub.parm,$here/single$fw.parm"
) > "$dest/sub.log" 2>&1 &
sub=$!
cleanup() {
    if [[ -s "$dest/container.id" ]]; then
        docker stop -t 2 "$(cat "$dest/container.id")" >/dev/null 2>&1 || true
    fi
    # Only this shell's live background jobs belong to the fixture.
    jobs -pr | xargs -r kill -TERM 2>/dev/null || true
    sleep .6
    jobs -pr | xargs -r kill -KILL 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
"$python" -u "$here/params.py" "$dest" > "$dest/params.log" 2>&1 &
params=$!
UUV_STEP_TRACE="$dest/steps.bin" "$python" -u uuv_mujoco/run_uuv_mujoco.py --headless \
    --profile bluerov2_cad --engine newton-mujoco --device "$device" "$graph" --steps "$((duration*2000))" \
    --zenoh --sitl --sitl-ip 127.0.0.1 --sitl-port 15802 --sitl-send-port 15803 \
    --sitl-mavlink-endpoint udpin:127.0.0.1:15621 --ros2-sensor-hz 100 --thruster-loop-hz 100 \
    > "$dest/sim.log" 2>&1 &
sim=$!
for _ in {1..300}; do
    kill -0 "$sim" "$sub" || exit 3
    if ss -lnt | grep ':7448 ' >/dev/null; then break; fi
    sleep .1
done
ss -lnt | grep ':7448 ' >/dev/null
docker run --pull=never --rm --cidfile "$dest/container.id" --network host --cap-drop ALL \
    -e ROS_DOMAIN_ID -e WINDOW -e UUV_SITL_TICK_CLOCK -v "$apps:/workspace/rospkg:ro" -v "$here:/py:ro" \
    -v "$zenoh:/zenoh-lib/zenoh:ro" -v "$PWD:/proj:ro" -v "$dest:/out" \
    --entrypoint /bin/bash "$expected" /py/apps.sh "$((duration-3))" > "$dest/apps.log" 2>&1
wait "$params"
wait "$sim"
sha256sum -c "$dest/inputs.sha256" > "$dest/after.log"
"$python" -m tools.blue_sustained "$dest" --seconds "$WINDOW" > "$dest/audit.json"
