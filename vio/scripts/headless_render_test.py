"""Gating test for Phase 3B: can MuJoCo render headless (no display/GPU) inside the
ROS2 container? Run with MUJOCO_GL=osmesa. Prints the rendered image stats."""
import numpy as np
import mujoco

xml = """<mujoco>
  <worldbody>
    <light pos="0 0 3"/>
    <geom type="plane" size="5 5 .1" rgba=".8 .8 .8 1"/>
    <body pos="0 0 1"><freejoint/><geom type="box" size=".2 .2 .2" rgba=".9 .2 .2 1"/></body>
    <camera name="cam" pos="2 2 2" xyaxes="-1 1 0 -1 -1 2"/>
  </worldbody>
</mujoco>"""
m = mujoco.MjModel.from_xml_string(xml)
d = mujoco.MjData(m); mujoco.mj_forward(m, d)
r = mujoco.Renderer(m, 240, 320); r.update_scene(d, camera="cam")
img = r.render()
print("HEADLESS RENDER OK:", img.shape, img.dtype, "mean", round(float(img.mean()), 1),
      "nonblack", bool(img.mean() > 5))
