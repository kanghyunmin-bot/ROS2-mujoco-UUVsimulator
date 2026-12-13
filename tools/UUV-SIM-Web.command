#!/bin/zsh
# Open Viser or the read-only viewer through a loopback-only SSH forward.
set -eu
host=${UUV_SSH_HOST:-}
url=http://127.0.0.1:8765/
ready() {
  /usr/bin/curl -fsS --noproxy '*' --max-time 3 "${url}" 2>/dev/null | /usr/bin/grep -E '<title>(Viser|UUV-SIM)' >/dev/null ||
    /usr/bin/curl -fsS --noproxy '*' --max-time 2 "${url}health" 2>/dev/null | /usr/bin/grep -Eq 'uuv-sim-(zenoh|station)'
}
if ready; then
  /usr/bin/open "$url"
  exit 0
fi
if /usr/sbin/lsof -nP -iTCP:8765 -sTCP:LISTEN >/dev/null 2>&1; then
  echo 'Port 8765 is in use by another application. You can close this window.'
  exit 1
fi
if [[ -z "$host" ]]; then
  read -r 'host?Enter the Ubuntu SSH target (user@host or SSH alias) > '
fi
if [[ -z "$host" || "$host" == -* || "$host" == *[[:space:]]* ]]; then
  echo 'Check the SSH target address.'
  exit 1
fi
echo 'Connecting to the BlueROV2 viewer. Complete any SSH prompts in this terminal.'
echo 'Keep this window open to stay connected. Press Control+C to disconnect.'
(
  for i in {1..180}; do
    if ready; then
      /usr/bin/open "$url"
      exit 0
    fi
    /bin/sleep 1
  done
  echo 'The viewer did not respond. Check Zenoh and the web viewer on Ubuntu.'
) &
opener=$!
trap 'kill "$opener" 2>/dev/null || true' EXIT
/usr/bin/ssh -N -T -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=20 -o ServerAliveCountMax=3 -o ConnectTimeout=10 \
  -L 127.0.0.1:8765:127.0.0.1:8765 "$host"
