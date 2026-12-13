#!/usr/bin/env bash
# Run the tasks on the REAL arms, one after the other (each asks for the typed confirmation; Ctrl+C or a failure
# stops the sequence). Setup (docs/LAB_RUNBOOK.md, step 11c):
#   - can0 up; instruments calibrated in nova2; both gripper nodes in wrist_mode FULL (every run commands them):
#       ros2 run davinci_instrument_control right_gripper_node     (and left_gripper_node; full is their default)
#   - every task starts from the home pose (--goto-start) and returns there when it finished (--home-after);
#   - arms enabled in nova2, tips >= 8 cm above the table, then nova2 CLOSED; two people, one at the e-stop.
# Usage:  bash scripts/run_all_real.sh            # T1 swap x4, T2 probe, T5 dissect, T12 supported cut
#         bash scripts/run_all_real.sh t5 t12     # only these (task names: swap probe t5 t12)
set -u
cd "$(dirname "$0")/.."
declare -A LABEL=([swap]="T1 swap x4" [probe]="T2 probe" [t5]="T5 dissect" [t12]="T12 supported cut")
declare -A LEGS=([swap]=4)
tasks=("$@")
[ ${#tasks[@]} -eq 0 ] && tasks=(swap probe t5 t12)
for t in "${tasks[@]}"; do
  echo
  echo "=================== ${LABEL[$t]:-$t} ==================="
  if [ "$t" = "t4" ]; then
    echo "T4: during the swap press Enter (both arms hold), slide the sponge 8 mm to the RIGHT (seen from the front),"
    echo "    hand out, press Enter again. AFTER T4: slide the sponge back to its place before the next task."
  fi
  .venv/bin/python scripts/run_sim.py --task "$t" --demo "${LEGS[$t]:-1}" --hardware --goto-start --home-after || {
    echo "STOPPED at ${LABEL[$t]:-$t} (see the message above); the remaining tasks were not run."; exit 1; }
done
echo
echo "All done: ${tasks[*]}"
