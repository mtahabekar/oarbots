#!/usr/bin/env bash
# GPU re-runs required by the 25 Nov audit response (docs/fabric-paper-audit-response-2026-11-25.md), in order.
# Waits until the Isaac re-run queue (experiments/sim_eval/rerun/queue_isaac.sh) has finished: no GPU replay beside a
# live twin. Finished steps are skipped (outputs exist), so the queue can be restarted. Do not edit while it runs.
#   experiments/hardware/analysis/queue_audit_gpu.sh            log: <WORK>/audit_gpu.log
set -o pipefail
REPO=$(realpath "$(dirname "$(realpath "$0")")/../../..")
F="$REPO/scripts/hw/fabric_run.sh"
mountpoint -q /media/taha/ExtermeLinux || { echo "/media/taha/ExtermeLinux is not mounted" >&2; exit 2; }
stamp() { echo "== $(date +%H:%M:%S) $*"; }
# The simulation session also runs Isaac and re-run steps outside queue_isaac.sh (25 Nov: R6 started 27 s after the
# queue ended and this script ran beside it): start only after 5 consecutive minutes with none of them running.
busy() { pgrep -f 'queue_isaac.sh|isaacsim|run_oarbot_fabric|experiments/sim_eval/rerun/r[0-9]_' >/dev/null; }
quiet=0
while [ "$quiet" -lt 5 ]; do if busy; then quiet=0; else quiet=$((quiet + 1)); fi; sleep 60; done
stamp "no Isaac or re-run process for 5 min; starting"
"$F" mps start
# A5: the six fit-apply warm-ups refitted from the live twin's state (sim R2: the sag start biases stretch soft)
stamp "a5 refit-twinstart"
"$F" paper a5 refit-twinstart || stamp "a5 refit-twinstart failed"
"$F" paper a5 starttest || stamp "a5 starttest failed"
# A8: oracle-input replay restricted to the deadman windows, then the two causal boundary inputs
for mode in recorded hold constant_velocity; do
  stamp "a8 prediction $mode (commanded windows)"
  "$F" paper a8 prediction --future-grips "$mode" --commanded || stamp "a8 $mode failed"
done
"$F" mps stop
stamp "AUDIT_GPU_DONE"
