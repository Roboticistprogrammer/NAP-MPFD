#!/bin/bash
# Keep OpenVINS running: restart it (memory-capped) whenever it exits.
source /opt/ros/jazzy/setup.bash; source ~/workspaces/BAP/install/setup.bash
CFG=$HOME/workspaces/BAP/src/open_vins/config/d435_px4/estimator_config.yaml
while true; do
  echo "$(date +%T) starting OpenVINS" >> /tmp/ov_respawn.log
  systemd-run --user --scope -p MemoryMax=1500M -p MemorySwapMax=0 \
    ros2 launch ov_msckf subscribe.launch.py config_path:=$CFG >> /tmp/ov.log 2>&1
  echo "$(date +%T) OpenVINS exited ($?), restarting in 2 s" >> /tmp/ov_respawn.log
  sleep 2
done
