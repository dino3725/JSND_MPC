#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
PYTHONPATH=controller:controller/test PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv-test0/bin/python - <<'PY'
import offline_support
import pytest
offline_support.install_marker_shims()
raise SystemExit(pytest.main(['-q','controller/test/test_test0_experiment.py',
                              'controller/test/test_c2fix_runtime_baseline.py',
                              'stack_master/test/test_race_runtime.py']))
PY
