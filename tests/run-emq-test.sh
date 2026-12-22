#!/bin/bash
# CI's run of the emqComposite program: the image's IOC loads the composite's
# records and local stand-ins (tests/emq/config) and runs one program instance
# through a flip and an out-of-range put. Checks the output for the expected
# end state. Usage: tests/run-emq-test.sh <image tag>
set -euo pipefail
TAG=${1:?image tag}
THIS=$(realpath "$(dirname "$0")")
if docker version &> /dev/null && [[ -z ${USE_PODMAN:-} ]]; then docker=docker; else docker=podman; fi
STATE=$(mktemp -d)
trap 'rm -rf "${STATE}"' EXIT
chmod 777 "${STATE}"
out=$($docker run --rm --security-opt=label=disable -v "${THIS}/emq/config:/epics/ioc/config:ro" -v "${STATE}:/state" \
    "${TAG}" bash -c '${IOC}/start.sh' 2>&1 < /dev/null) || true
echo "${out}" | grep -E 'DBF_|emqComposite|^seq|Error|error' || true
check() { if ! echo "${out}" | grep -q -- "$1"; then echo "MISSING: $1"; exit 1; fi; }
if echo "${out}" | grep -q 'ERROR'; then echo "ERROR in the IOC's output (a record that did not load?)"; exit 1; fi
check 'emqComposite'
check '"polarity neg, -1.000 A"'
check '"refused: -10.500 A outside +-10"'
# after the flip the coil reads on (the negative state with NEG=1), and the
# refused out-of-range put leaves it on: the DBF lines after the flip's message
vals=$(echo "${out}" | grep -E '^DBF_' | awk '/polarity neg, -1.000 A/{f=1; next} f' | head -3 | tr -d ' ')
echo "after the flip: ${vals}"
case "${vals}" in
  'DBF_STRING:"on"'*) ;;
  *) echo "the coil did not read on after the flip"; exit 1 ;;
esac
# an untrusted readback at the put: refused, the state idle, nothing written (the output still on, the unit at 1 A)
refusal() {   # refusal <message> <n>: the n-th such message; the state line before it idle, the two after it the unit's
  local m=$1 n=$2 lines
  lines=$(echo "${out}" | grep -E '^DBF_' | sed -E 's/^(DBF_[A-Z]+:) */\1/; s/ *$//')     # inner spaces kept
  local at; at=$(echo "${lines}" | grep -n -F "DBF_STRING:\"$m\"" | sed -n "${n}p" | cut -d: -f1)
  [[ -n "${at}" ]] || { echo "MISSING: \"$m\" (occurrence $n)" >&2; exit 1; }
  local before; before=$(echo "${lines}" | sed -n "$((at - 1))p")
  [[ "${before}" == 'DBF_STRING:"idle"' ]] || { echo "not idle after \"$m\": ${before}" >&2; exit 1; }
  echo "${lines}" | sed -n "$((at + 1)),$((at + 2))p" | tr '\n' ' '
}
after=$(refusal "refused: output readback lost" 1)
echo "after the refusal: ${after}"
[[ "${after}" == 'DBF_STRING:"on" DBF_DOUBLE:1 ' ]] || { echo "the refused put touched the unit"; exit 1; }
refusal "refused: output readback lost" 2 > /dev/null          # the output-on request, refused, idle
after=$(refusal "refused: current readback lost" 1)
echo "after the current's refusal: ${after}"
[[ "${after}" == 'DBF_STRING:"on" DBF_DOUBLE:1 ' ]] || { echo "the refused put touched the unit"; exit 1; }
# an abort writes nothing: "I stuck" with the output on leaves it on (set and read back), and a reset clears it
check '"ABORT I stuck'
after=$(echo "${out}" | grep -E '^DBF_' | sed -E 's/^(DBF_[A-Z]+:) */\1/; s/ *$//' | awk '/ABORT I stuck/{f=1; next} f' | head -2 | tr '\n' ' ')
echo "after the I-stuck abort: ${after}"
[[ "${after}" == 'DBF_STRING:"on" DBF_STRING:"on" ' ]] || { echo "the abort touched the output"; exit 1; }
after=$(echo "${out}" | grep -E '^DBF_' | sed -E 's/^(DBF_[A-Z]+:) */\1/; s/ *$//' | awk '/ABORT I stuck/{f=1; next} f' | grep -F 'DBF_STRING:"idle"' | head -1)
[[ -n "${after}" ]] || { echo "the reset after the I-stuck abort was not taken"; exit 1; }
# the frozen readback: the flip back to +1 A aborts at the coil, and the coil stays on
check '"ABORT readback stale at coil'
last=$(echo "${out}" | grep -E '^DBF_' | awk '/readback stale at coil/{f=1; next} f' | head -1 | tr -d ' ')
echo "after the stale abort: ${last}"
[[ "${last}" == 'DBF_STRING:"on"' ]] || { echo "the coil moved on a stale readback"; exit 1; }
# every abort reason fits the message whole: "ABORT <reason>" and "<reason>; reset: output?" in 39
# characters need a reason of 22 at most
src="${THIS}/../emqComposite/emqCompositeApp/src/emqComposite.st"
long=$(grep -oE '(strcpy|sprintf)\(reason, "[^"]*"' "${src}" | sed 's/.*, "//; s/"$//' | awk 'length($0) > 22')
if [[ -n "${long}" ]]; then echo "abort reasons longer than 22: ${long}"; exit 1; fi
# The restart latch (STATE). The first start above had no state file: latched.
check '"restarted, no saved state: reset"'
# It ended on an abort (the stale read): the file says latched.
[[ "$(cat "${STATE}/emq_ch1.state")" == "dirty latched" ]] || { echo "after the run the state file reads: $(cat "${STATE}/emq_ch1.state")"; exit 1; }
# start: a start from the seeded state file (restart.yaml). Prints the DBF lines with inner spaces kept, then
# "SEQ" if the file read "dirty sequence" at any moment of the run (read every 50 ms from here).
start() {
  local log; log=$(mktemp) seen=""
  $docker run --rm --security-opt=label=disable -v "${THIS}/emq/config:/epics/ioc/config:ro" \
      -v "${THIS}/emq/restart.yaml:/epics/ioc/config/ioc.yaml:ro" -v "${STATE}:/state" \
      "${TAG}" bash -c '${IOC}/start.sh' > "${log}" 2>&1 < /dev/null &
  local pid=$!
  while kill -0 "${pid}" 2> /dev/null; do
    [[ "$(cat "${STATE}/emq_ch1.state" 2> /dev/null)" == "dirty sequence" ]] && seen=1
    sleep 0.05
  done
  wait "${pid}" || true
  grep -E '^DBF_' "${log}" | sed -E 's/^(DBF_[A-Z]+:) */\1/; s/ *$//' | tr '\n' ' ' || true
  [[ -z "${seen}" ]] || printf 'SEQ'
  rm -f "${log}"
}
case_() {   # case_ <name> <file content> <expected DBF lines and SEQ> <expected file after>
  rm -f "${STATE}/emq_ch1.state"                         # the container's (root's) file: replaced, not rewritten
  printf '%s' "$2" > "${STATE}/emq_ch1.state" || exit 1
  [[ "$(cat "${STATE}/emq_ch1.state")" == "${2%$'\n'}" ]] || { echo "restart, $1: the seed did not take"; exit 1; }
  local got; got=$(start)
  echo "restart, $1: ${got}"
  [[ "${got}" == "$3" ]] || { echo "restart, $1: expected ${3}"; exit 1; }
  [[ "$(cat "${STATE}/emq_ch1.state")" == "$4" ]] || { echo "restart, $1: the file reads $(cat "${STATE}/emq_ch1.state")"; exit 1; }
}
# A clean file whose coil still reads as saved: idle at once, and the flip runs: "dirty sequence" while it runs, then
# the file names the new coil.
case_ "clean" $'clean coil=0\n' \
  'DBF_STRING:"idle" DBF_STRING:"restarted: idle, as left" DBF_DOUBLE:-1 DBF_STRING:"idle" DBF_STRING:"polarity neg, -1.000 A, off" DBF_STRING:"on" SEQ' \
  "clean coil=1"
# A clean file naming the other coil: the relay moved while the IOC was down. Latched, nothing moves.
case_ "relay moved" $'clean coil=1\n' \
  'DBF_STRING:"aborted" DBF_STRING:"restarted, relay moved: reset" DBF_DOUBLE:-1 DBF_STRING:"aborted" DBF_STRING:"restarted, relay moved: reset" DBF_STRING:"off" ' \
  "dirty latched"
# Killed mid-sequence: latched (SEQ: the seed itself, read before the start rewrites it).
case_ "mid-sequence" $'dirty sequence\n' \
  'DBF_STRING:"aborted" DBF_STRING:"restarted mid-sequence: reset" DBF_DOUBLE:-1 DBF_STRING:"aborted" DBF_STRING:"restarted mid-sequence: reset" DBF_STRING:"off" SEQ' \
  "dirty latched"
# Latched before the restart: still latched.
case_ "latched" $'dirty latched\n' \
  'DBF_STRING:"aborted" DBF_STRING:"restarted while latched: reset" DBF_DOUBLE:-1 DBF_STRING:"aborted" DBF_STRING:"restarted while latched: reset" DBF_STRING:"off" ' \
  "dirty latched"
# Anything else in the file (an empty one, a stray line): latched.
case_ "unreadable" $'clean\n' \
  'DBF_STRING:"aborted" DBF_STRING:"restarted, state unreadable: reset" DBF_DOUBLE:-1 DBF_STRING:"aborted" DBF_STRING:"restarted, state unreadable: reset" DBF_STRING:"off" ' \
  "dirty latched"
echo "emqComposite test passed"
