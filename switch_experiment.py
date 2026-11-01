"""Compatibility entry point; use python -m experiments.newton_switch."""
import runpy

if __name__ == "__main__":
    runpy.run_module("experiments.newton_switch", run_name="__main__")
