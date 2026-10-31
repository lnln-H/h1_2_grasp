"""兼容旧入口；实现已按环境、仿真、控制器拆分。"""
from environment.build_scene import build
if __name__ == "__main__":
    build()
