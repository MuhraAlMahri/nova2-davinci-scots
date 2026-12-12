#!/usr/bin/env bash
# Run every task on the REAL arms, one after the other (each asks for the typed confirmation; Ctrl+C or a failure
# stops the sequence). Setup (docs: the chat of 2026-11-19 / LAB_RUNBOOK):
#   - can0 up; instruments calibrated in nova2; both gripper nodes in wrist_mode FULL (every run commands them):
#       ros2 run davinci_instrument_control right_gripper_node     (and left_gripper_node; full is their default)
#   - every task starts from the home pose (--goto-start) and returns there when it finished (--home-after);
#   - arms enabled in nova2, tips >= 8 cm above the table, then nova2 CLOSED; two people, one at the e-stop.
# Usage:  bash scripts/run_all_real.sh            # T1 T1.2 T2 T3 T4 T5 T6 T8 T9 T10 T11
#         bash scripts/run_all_real.sh t5 t6      # only these (task names: swap t1_2 probe cut t4 t5 t6 t8 t9 t10 t11)
set -u
cd "$(dirname "$0")/.."
declare -A LABEL=([swap]="T1 swap x4" [t1_2]="T1.2 around" [probe]="T2 probe" [cut]="T3 side cut + peel" [t4]="T4 sponge moves"
                  [t5]="T5 front grip" [t6]="T6 pin and saw" [t8]="T8 side cut, grip and hold"
                  [t9]="T9 swap + side cut around a pencil" [t10]="T10 swap + side cut with an unscripted regrasp" [t11]="T11 supported cut (the knife never cuts unsupported)" [t13]="T13 deeper dissection, back to front, strip lifted" [t12]="T12 crossed supported cut, leaned blade, jaws expose the cut" [t12_side]="T12 (first version) crossing, supported vertical cut on the knife side")
declare -A LEGS=([swap]=4)
tasks=("$@")
[ ${#tasks[@]} -eq 0 ] && tasks=(swap t1_2 probe cut t4 t5 t6 t8 t9 t10 t11)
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
