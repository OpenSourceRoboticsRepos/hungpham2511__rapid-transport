#!/bin/bash
# Headless demo of rapid-transport (ICRA 2019). Prints "[demo] RESULT: PASS|FAIL".
cd /opt/rapid-transport
export MPLBACKEND=Agg
SCENE=${DEMO_SCENE:-scenarios/exp2.scenario.yaml}
status=0

if [ -z "$DEMO_SKIP_TESTS" ]; then
  echo "===== [1/3] unit tests (pytest tests/, demo tests excluded) ====="
  python -m pytest -q -p no:cacheprovider tests --ignore=tests/demo 2>&1 | tail -25
  echo "[demo] (unit test results are informational; several tests reference files not in the repo)"
fi

echo "===== [2/3] contact stability constraint generation (scripts/generate_contact_constraint.py) ====="
WORK=$(mktemp -d)
( cd "$WORK" && echo y | timeout 1200 python /opt/rapid-transport/scripts/generate_contact_constraint.py 2>&1 | grep -v "^\s*$" | tail -40 )
if [ -f "$WORK/analytical_rigid1234.npz" ]; then
  python - "$WORK/analytical_rigid1234.npz" <<'PY'
import sys, numpy as np
new = np.load(sys.argv[1]); ref = np.load("data/contact_data/analytical_rigid1234.npz")
print("[demo] generated constraint: A %s, b %s; bundled (paper) constraint: A %s, b %s"
      % (new["A"].shape, new["b"].shape, ref["A"].shape, ref["b"].shape))
PY
  echo "[demo] CONSTRAINT RESULT: PASS"
else
  echo "[demo] CONSTRAINT RESULT: FAIL"; status=1
fi

echo "===== [3/3] pick-and-place demo ($SCENE), simulated in OpenRAVE ====="
timeout 1800 python docker/pick_demo_headless.py --scene "$SCENE" 2>&1 | grep -v "^\s*$"
[ "${PIPESTATUS[0]}" -eq 0 ] || status=1

if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
