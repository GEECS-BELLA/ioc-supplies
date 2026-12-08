#!/bin/bash
# CI's run of the emqComposite program: the image's IOC loads the composite's
# records and local stand-ins (tests/emq/config) and runs one program instance
# through a flip and an out-of-range put. Checks the output for the expected
# end state. Usage: tests/run-emq-test.sh <image tag>
set -euo pipefail
TAG=${1:?image tag}
THIS=$(realpath "$(dirname "$0")")
if docker version &> /dev/null && [[ -z ${USE_PODMAN:-} ]]; then docker=docker; else docker=podman; fi
out=$($docker run --rm --security-opt=label=disable -v "${THIS}/emq/config:/epics/ioc/config:ro" \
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
echo "emqComposite test passed"
