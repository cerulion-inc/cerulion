"""Select offscreen MuJoCo rendering before importing the simulator."""

import os
import sys


def configure_gl():
    if sys.platform == "darwin":
        os.environ["MUJOCO_GL"] = "cgl"
        os.environ.pop("PYOPENGL_PLATFORM", None)
        import mujoco.cgl
        import robosuite.utils.binding_utils as binding_utils

        class CGLContext:
            """Robosuite's context interface backed by MuJoCo's CGL context."""

            def __init__(self, max_width, max_height, device_id=0):
                self._ctx = mujoco.cgl.GLContext(max_width, max_height)

            def make_current(self):
                self._ctx.make_current()

            def free(self):
                self._ctx.free()

        binding_utils.GLContext = CGLContext
    elif sys.platform == "linux":
        gl = os.environ.get("MUJOCO_GL", "").strip() or "osmesa"
        os.environ["MUJOCO_GL"] = gl
        if not os.environ.get("PYOPENGL_PLATFORM", "").strip():
            os.environ["PYOPENGL_PLATFORM"] = gl
