#!/bin/bash
# Headless FACT demo: runs the 6-drone swarm simulation (swarmtakeoff.launch) with the chosen
# rotation solver. Every drone flies the active observation motions, exchanges bearing
# observations over the UDP swarm bridge and estimates the relative rotations of all drones.
# A drone is done when its estimate passes the solver's own convergence check ("solved") or when
# it logs its estimate to result.txt after drone_num+10 observation rounds ("finish!").
# The demo waits until all drones are done (or FACT_TIMEOUT seconds), then evaluates result.txt
# with the repository's results/process_data.py (mean absolute rotation error, solve time).
#
# Usage: run_demo.bash [LM|GaussNewton|SDP]   (SDP needs a MOSEK licence, see the Dockerfile header)
# Environment: FACT_TIMEOUT (default 480 s), FACT_RESULTS_DIR (default: new temporary directory),
#              FACT_DRONES (default 6, must match the drones declared in swarmtakeoff.launch).
set -o pipefail

SOLVER="${1:-LM}"
TIMEOUT="${FACT_TIMEOUT:-480}"
DRONES="${FACT_DRONES:-6}"
OUT="${FACT_RESULTS_DIR:-$(mktemp -d -t fact_demo.XXXXXX)}"
mkdir -p "${OUT}"
RESULT_FILE="${OUT}/result.txt"
LOG="${OUT}/sim.log"
: > "${RESULT_FILE}"

# shellcheck disable=SC1091
source /ws/devel/setup.bash
export ROS_LOG_DIR="${OUT}/roslog"

echo "[demo] solver=${SOLVER} drones=${DRONES} timeout=${TIMEOUT}s output=${OUT}"
roslaunch ego_planner swarmtakeoff.launch solver_type:="${SOLVER}" results_path:="${RESULT_FILE}" \
    > "${LOG}" 2>&1 &
LAUNCH_PID=$!

START=$(date +%s)
SOLVED=0
FINISHED=0
while true; do
    SOLVED=$(grep -c "Translation solving time" "${LOG}" || true)
    FINISHED=$(grep -c ": finish!" "${LOG}" || true)
    NOW=$(date +%s)
    if [ $((SOLVED + FINISHED)) -ge "${DRONES}" ] || [ $((NOW - START)) -ge "${TIMEOUT}" ]; then
        break
    fi
    if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
        echo "[demo] roslaunch exited early"
        break
    fi
    sleep 5
done
ELAPSED=$(( $(date +%s) - START ))

kill -INT "${LAUNCH_PID}" 2>/dev/null
for _ in $(seq 1 20); do
    kill -0 "${LAUNCH_PID}" 2>/dev/null || break
    sleep 1
done
kill -KILL "${LAUNCH_PID}" 2>/dev/null
wait "${LAUNCH_PID}" 2>/dev/null
SOLVED=$(grep -c "Translation solving time" "${LOG}" || true)
FINISHED=$(grep -c ": finish!" "${LOG}" || true)

echo "[demo] ---- solver output (last estimate per drone) ----"
grep -E "SDP is solved|mean_error|Translation solving time|finish!" "${LOG}" \
    | sed 's/\x1b\[[0-9;]*m//g' | tail -n 30
echo "[demo] ---- results/process_data.py on ${RESULT_FILE} ----"
EVAL_OK=0
if grep -q "angle_result" "${RESULT_FILE}"; then
    (cd "${OUT}" && python3 /ws/results/process_data.py) && EVAL_OK=1
else
    echo "(no per-drone entries were written to result.txt)"
fi

echo "[demo] drones solved (convergence check passed): ${SOLVED}/${DRONES};" \
     "drones that logged an estimate: ${FINISHED}/${DRONES}; elapsed ${ELAPSED}s"
if [ $((SOLVED + FINISHED)) -ge "${DRONES}" ] && { [ "${SOLVED}" -ge "${DRONES}" ] || [ "${EVAL_OK}" -eq 1 ]; }; then
    echo "[demo] RESULT: PASS"
    exit 0
fi
echo "[demo] RESULT: FAIL"
exit 1
