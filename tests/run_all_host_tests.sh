#!/usr/bin/env bash
set -uo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR" || exit 1

FAILED=0
LOGS_DIR="$ROOT_DIR/logs"
mkdir -p "$LOGS_DIR"

echo "=== Running EchoMaze Host Test Matrix ==="

# 1. assistant-core (TypeScript / Node Test)
pnpm --filter @rc-car/assistant-core build > "$LOGS_DIR/host-assistant-core.log" 2>&1 && \
node --test packages/assistant-core/dist/*.test.js >> "$LOGS_DIR/host-assistant-core.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -c "✔" "$LOGS_DIR/host-assistant-core.log" || true)
  echo "[PASS] assistant-core (Node test): $PASS_COUNT tests passed"
else
  echo "[FAIL] assistant-core (Node test)"
  FAILED=1
fi

# 2. shared-types
pnpm --filter @rc-car/shared-types test --run > "$LOGS_DIR/host-shared-types.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -c "✔" "$LOGS_DIR/host-shared-types.log" || true)
  echo "[PASS] shared-types (Node test): $PASS_COUNT tests passed"
else
  echo "[FAIL] shared-types (Node test)"
  FAILED=1
fi

# 3. wow-core
pnpm --filter @rc-car/wow-core test --run > "$LOGS_DIR/host-wow-core.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -c "✔" "$LOGS_DIR/host-wow-core.log" || true)
  echo "[PASS] wow-core (Node test): $PASS_COUNT tests passed"
else
  echo "[FAIL] wow-core (Node test)"
  FAILED=1
fi

# 4. protocol-codec
pnpm --filter @rc-car/protocol-codec test --run > "$LOGS_DIR/host-protocol-codec.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -c "✔" "$LOGS_DIR/host-protocol-codec.log" || true)
  echo "[PASS] protocol-codec (Node test): $PASS_COUNT tests passed"
else
  echo "[FAIL] protocol-codec (Node test)"
  FAILED=1
fi

# 5. apps/web scenarios
node --test apps/web/src/webScenarios.test.mjs > "$LOGS_DIR/host-web-scenarios.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -c "✔" "$LOGS_DIR/host-web-scenarios.log" || true)
  echo "[PASS] apps/web scenarios (Node test): $PASS_COUNT tests passed"
else
  echo "[FAIL] apps/web scenarios (Node test)"
  FAILED=1
fi

# 6. apps/mobile scenarios
pnpm --filter @rc-car/mobile test -- scenarioMobile --runInBand > "$LOGS_DIR/host-mobile-scenarios.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -oE "[0-9]+ passed" "$LOGS_DIR/host-mobile-scenarios.log" | head -n 1 || echo "passed")
  echo "[PASS] apps/mobile scenarios (Jest): $PASS_COUNT"
else
  echo "[FAIL] apps/mobile scenarios (Jest)"
  FAILED=1
fi

# 7. brain scenarios (Python pytest)
PYTHONPATH=ros2_ws/src/echomaze_brain python3 -m pytest tests/scenarios/test_scenario_brain_mazes.py -q > "$LOGS_DIR/host-brain-mazes.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -oE "[0-9]+ passed" "$LOGS_DIR/host-brain-mazes.log" || echo "passed")
  echo "[PASS] brain scenarios (pytest): $PASS_COUNT"
else
  echo "[FAIL] brain scenarios (pytest)"
  FAILED=1
fi

# 8. ui_bridge endpoints (Python pytest)
PYTHONPATH=ros2_ws/src/echomaze_ui_bridge python3 -m pytest tests/scenarios/test_scenario_ui_bridge_endpoints.py -q > "$LOGS_DIR/host-ui-bridge-endpoints.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -oE "[0-9]+ passed" "$LOGS_DIR/host-ui-bridge-endpoints.log" || echo "passed")
  echo "[PASS] ui_bridge endpoints (pytest): $PASS_COUNT"
else
  echo "[FAIL] ui_bridge endpoints (pytest)"
  FAILED=1
fi

# 9. ui_bridge ros bridge scenarios (Python pytest)
PYTHONPATH=ros2_ws/src/echomaze_ui_bridge python3 -m pytest ros2_ws/src/echomaze_ui_bridge/test/test_scenario_ui_bridge_ros.py -q > "$LOGS_DIR/host-ui-bridge-ros.log" 2>&1
if [ $? -eq 0 ]; then
  PASS_COUNT=$(grep -oE "[0-9]+ passed" "$LOGS_DIR/host-ui-bridge-ros.log" || echo "passed")
  echo "[PASS] ui_bridge ROS mock bridge (pytest): $PASS_COUNT"
else
  echo "[FAIL] ui_bridge ROS mock bridge (pytest)"
  FAILED=1
fi

echo "=== Summary ==="
if [ $FAILED -eq 0 ]; then
  echo "All host suites PASSED."
  exit 0
else
  echo "Some host suites FAILED. Check $LOGS_DIR for logs."
  exit 1
fi
