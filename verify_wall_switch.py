"""Compatibility entry point; use python -m experiments.verify_workbench."""
import runpy

if __name__ == "__main__":
    runpy.run_module("experiments.verify_workbench", run_name="__main__")
