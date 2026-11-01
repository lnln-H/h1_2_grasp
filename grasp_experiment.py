"""Compatibility entry point; use python -m experiments.newton_grasp."""
import runpy

if __name__ == "__main__":
    runpy.run_module("experiments.newton_grasp", run_name="__main__")
