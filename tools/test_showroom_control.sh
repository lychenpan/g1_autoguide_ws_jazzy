#!/usr/bin/env bash
# Test showroom remote APIs: next_page / PlayVideo / PauseVideo.
# Usage:
#   bash tools/test_showroom_control.sh
#   SHOWROOM_BASE_URL=http://showroomweb.cpolar.top bash tools/test_showroom_control.sh
#   VIDEO_HOLD_SEC=5 bash tools/test_showroom_control.sh   # play then wait then pause
set -euo pipefail

BASE="${SHOWROOM_BASE_URL:-http://showroomweb.cpolar.top}"
BASE="${BASE%/}"
TIMEOUT="${SHOWROOM_HTTP_TIMEOUT:-15}"
VIDEO_HOLD_SEC="${VIDEO_HOLD_SEC:-3}"
NEXT_N="${NEXT_N:-1}"

pass=0
fail=0

call() {
  local label="$1"
  local url="$2"
  echo "==== ${label} ===="
  echo "GET ${url}"
  local body code
  body="$(curl -sS -m "${TIMEOUT}" -w '\n__HTTP__%{http_code}' "${url}" 2>&1)" || true
  code="$(echo "${body}" | sed -n 's/^__HTTP__//p' | tail -1)"
  body="$(echo "${body}" | sed '/^__HTTP__/d')"
  echo "HTTP ${code:-ERR}"
  echo "${body}" | head -c 500
  echo
  if [[ "${code}" =~ ^2[0-9][0-9]$ ]] && echo "${body}" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
    echo "RESULT: PASS (${label})"
    pass=$((pass + 1))
  elif [[ "${code}" =~ ^2[0-9][0-9]$ ]]; then
    # HTTP 2xx but ok:false (e.g. next_page backend timeout)
    echo "RESULT: FAIL (${label}) — HTTP ok but payload ok=false / unexpected body"
    fail=$((fail + 1))
  else
    echo "RESULT: FAIL (${label})"
    fail=$((fail + 1))
  fi
  echo
}

echo "Showroom control API test @ $(date '+%F %T')"
echo "BASE=${BASE} TIMEOUT=${TIMEOUT}s VIDEO_HOLD_SEC=${VIDEO_HOLD_SEC} NEXT_N=${NEXT_N}"
echo

# 1) Flip page (PPT agent)
call "next_page n=${NEXT_N}" "${BASE}/api/agent/next?n=${NEXT_N}"

# 2) Play video
call "PlayVideo" "${BASE}/api/send_udp?command=PlayVideo"

echo "Waiting ${VIDEO_HOLD_SEC}s before PauseVideo..."
sleep "${VIDEO_HOLD_SEC}"

# 3) Stop/pause video (server only accepts PlayVideo or PauseVideo)
call "PauseVideo" "${BASE}/api/send_udp?command=PauseVideo"

echo "======== SUMMARY ========"
echo "PASS=${pass} FAIL=${fail}"
if (( fail > 0 )); then
  exit 1
fi
exit 0
