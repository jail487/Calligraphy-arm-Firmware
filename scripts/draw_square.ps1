# Draw a square through the current driver/session and writing geometry.
[CmdletBinding()]
param (
    [ValidateSet('paper', 'air')][string]$Mode = 'paper',
    [double]$SizeCm = 5.0,
    [double]$Speed = 5.0,
    [double]$SpacingCm = 7.0,
    [switch]$SinglePosition,
    [switch]$AutoStart,
    [switch]$DryRun
)
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$argsList = "--mode $Mode --size $($SizeCm.ToString($culture)) --speed $($Speed.ToString($culture))"
$argsList += " --spacing-cm $($SpacingCm.ToString($culture))"
if ($SinglePosition) { $argsList += ' --single-position' }
if ($AutoStart) { $argsList += ' --auto_start' }
if ($DryRun) { $argsList += ' --dry-run' }
docker exec -it doghead_ros2_dev bash -lc "source /opt/ros/humble/setup.bash && source /workspace/Software/ros2_ws/install/setup.bash && python3 /workspace/Software/ros2_ws/draw_calibration_square.py $argsList"
exit $LASTEXITCODE
