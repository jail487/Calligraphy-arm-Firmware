[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
docker exec -it doghead_ros2_dev bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/Software/ros2_ws/install/setup.bash && python3 /workspace/Software/ros2_ws/fine_adjust_test.py'
exit $LASTEXITCODE
