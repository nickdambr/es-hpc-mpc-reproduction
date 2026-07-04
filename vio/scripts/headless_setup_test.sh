#!/bin/bash
# Gating test for Phase 3B: install headless GL + mujoco, render via OSMesa.
set -e
apt-get update -qq
apt-get install -y -qq libosmesa6 libgl1-mesa-glx libglfw3 >/dev/null
pip install -q mujoco==3.1.6
export MUJOCO_GL=osmesa
python3 /src/vio/scripts/headless_render_test.py
