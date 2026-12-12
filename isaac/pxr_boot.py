"""pxr(USD) 를 쓸 수 있게 준비한다.

Isaac Sim 5.1 의 python.sh 는 pxr 가 확장(omni.usd.libs) 안에 있어서 앱을 먼저 시작해야 import 된다.
-> Isaac Sim 을 headless 로 띄운다 (urdf_to_usd.py, build_scene.py 공용).
"""
from __future__ import annotations

import atexit

_app = None


def ensure_pxr() -> None:
    global _app
    if _app is not None:
        return
    from isaacsim import SimulationApp  # Isaac Sim 5.1 python.sh

    _app = SimulationApp({"headless": True})
    atexit.register(_app.close)
