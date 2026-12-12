"""pxr(USD) 를 쓸 수 있게 준비한다.

Isaac Sim 6.x 또는 usd-core 가 깔린 python 에서는 `import pxr` 가 바로 된다.
Isaac Sim 5.1 의 python.sh 는 pxr 가 확장(omni.usd.libs) 안에 있어서 앱을 먼저 시작해야 import 된다.
-> import 가 안 되면 Isaac Sim 을 headless 로 띄운 뒤 다시 시도한다 (urdf_to_usd.py, build_scene.py 공용).
"""
from __future__ import annotations

import atexit

_app = None


def ensure_pxr() -> None:
    global _app
    try:
        import pxr  # noqa: F401
        return
    except ImportError:
        pass
    from isaacsim import SimulationApp  # Isaac Sim 5.1 python.sh

    _app = SimulationApp({"headless": True})
    atexit.register(_app.close)
