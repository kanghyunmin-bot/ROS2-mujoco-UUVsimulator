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
  echo '8765 포트를 다른 프로그램이 사용 중입니다. 이 창을 닫아도 됩니다.'
  exit 1
fi
if [[ -z "$host" ]]; then
  read -r 'host?Ubuntu SSH 사용자명@호스트 또는 SSH 별칭을 입력하세요 > '
fi
if [[ -z "$host" || "$host" == -* || "$host" == *[[:space:]]* ]]; then
  echo 'SSH 대상 주소를 확인하세요.'
  exit 1
fi
echo 'BlueROV2 웹 뷰어에 연결합니다. SSH 인증 요청이 뜨면 이 터미널에 직접 입력하세요.'
echo '창을 열어 두면 연결이 유지됩니다. 연결을 끝내려면 Control+C를 누르세요.'
(
  for i in {1..180}; do
    if ready; then
      /usr/bin/open "$url"
      exit 0
    fi
    /bin/sleep 1
  done
  echo '웹 뷰어의 응답이 없습니다. 우분투의 Zenoh와 웹 뷰어 실행 상태를 확인하세요.'
) &
opener=$!
trap 'kill "$opener" 2>/dev/null || true' EXIT
/usr/bin/ssh -N -T -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=20 -o ServerAliveCountMax=3 -o ConnectTimeout=10 \
  -L 127.0.0.1:8765:127.0.0.1:8765 "$host"
