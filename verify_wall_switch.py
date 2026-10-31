"""兼容旧入口；实现已按环境、仿真、控制器拆分。"""
import runpy
if __name__ == "__main__":
    runpy.run_module("simulation.verify", run_name="__main__")
