"""nova2-davinci-scots: SCOTS-driven collaborative motion for two Nova 2 arms with da Vinci instruments."""

import os

# MuJoCo picks its OpenGL backend when it is imported: GLFW when a display is available (an EGL context fails
# on this lab PC's driver), else EGL (headless servers). Set MUJOCO_GL yourself to override.
if "MUJOCO_GL" not in os.environ:
    os.environ["MUJOCO_GL"] = "glfw" if os.environ.get("DISPLAY") else "egl"
