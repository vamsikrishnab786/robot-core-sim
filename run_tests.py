"""Minimal test runner (no pytest dependency): python3 run_tests.py"""
import importlib.util
import sys
import traceback
from pathlib import Path

failures = 0
for path in sorted(Path("tests").glob("test_*.py")):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for name in dir(module):
        if name.startswith("test_"):
            try:
                getattr(module, name)()
                print(f"PASS {path.name}::{name}")
            except Exception:
                failures += 1
                print(f"FAIL {path.name}::{name}")
                traceback.print_exc()
print("ALL TESTS PASSED" if failures == 0 else f"{failures} FAILURE(S)")
sys.exit(1 if failures else 0)
