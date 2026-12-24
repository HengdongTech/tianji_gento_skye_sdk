#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
rev=ace541eaefffb393a8a5345612b4a9c8d0953ee8
mkdir -p .ik out
git -C .. archive "$rev" scripts/tcp_ik SDK/00040701/PYTHON_SDK | tar x -C .ik
git -C .. show "$rev:控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0.ini" > .ik/arm.ini
# Keep just the HDF5 reader and timing helpers from the pinned ROS client.
sed -i -n '27,28p;40,49p;67,104p;282,290p' .ik/scripts/tcp_ik/replay_collected_hdf5.py
