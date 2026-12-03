<#
.SYNOPSIS
    Doghead Arm - 實體紙面「永」字書法一鍵執行腳本
.DESCRIPTION
    自動在 doghead_ros2_dev Docker 容器中呼叫 50Hz 連續平滑書法揮毫程序。
    支援整顆「永」字書寫或單筆測試。
.PARAMETER SingleStroke
    若加上此參數，僅測試第一筆「點」（快速確認落筆高度與出墨）。
.PARAMETER AutoStart
    若加上此參數，不等待按 Enter 直接揮毫。
.PARAMETER Speed
    書寫速度 (cm/s，預設 5.0)。
#>

[CmdletBinding()]
param (
    [switch]$SingleStroke,
    [switch]$AutoStart,
    [switch]$DryRun,
    [double]$Speed = 5.0,
    [double]$SpacingCm = 7.0,
    [switch]$SinglePosition,
    [string]$JsonPath,
    [string]$PaperPlane,
    [double[]]$JsonAnchorMm,
    [double[]]$ArmAnchorMm,
    [double]$LiftMm = 10.0
)

if (-not $JsonPath) {
    $latest = Get-ChildItem -LiteralPath (Join-Path $env:USERPROFILE 'Downloads') -Filter 'waypoints*.json' -File | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $latest) { throw 'No waypoints JSON found in Downloads.' }
    $JsonPath = $latest.FullName
}
if (-not (Test-Path -LiteralPath $JsonPath -PathType Leaf)) { throw "JSON file not found: $JsonPath" }
Write-Host "Trajectory file: $JsonPath"
if (($JsonAnchorMm -and $JsonAnchorMm.Count -ne 3) -or ($ArmAnchorMm -and $ArmAnchorMm.Count -ne 3)) {
    throw 'Each anchor must contain three coordinates in mm.'
}
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$containerJson = '/tmp/doghead-waypoints-' + [guid]::NewGuid().ToString('N') + '.json'
$containerPlane = $null
if ($PaperPlane) {
    if (-not (Test-Path -LiteralPath $PaperPlane -PathType Leaf)) { throw "Paper calibration not found: $PaperPlane" }
    $containerPlane = '/tmp/doghead-paper-' + [guid]::NewGuid().ToString('N') + '.json'
}
$argsList = " --json $containerJson --speed $($Speed.ToString($culture)) --lift-mm $($LiftMm.ToString($culture))"
$argsList += " --spacing-cm $($SpacingCm.ToString($culture))"
if ($SinglePosition) { $argsList += ' --single-position' }
if ($JsonAnchorMm) { $argsList += ' --json-anchor-mm ' + (($JsonAnchorMm | ForEach-Object { $_.ToString($culture) }) -join ' ') }
if ($ArmAnchorMm) { $argsList += ' --arm-anchor-mm ' + (($ArmAnchorMm | ForEach-Object { $_.ToString($culture) }) -join ' ') }
if ($SingleStroke) { $argsList += " --single_stroke" }
if ($AutoStart)    { $argsList += " --auto_start" }
if ($DryRun)       { $argsList += " --dry-run" }
if ($containerPlane) { $argsList += " --paper-plane $containerPlane" }

Write-Host "=================================================" -ForegroundColor Cyan
Write-Host "  🖌️  Doghead Arm - 實體紙面「永」字書法揮毫     " -ForegroundColor Cyan
Write-Host "=================================================" -ForegroundColor Cyan

try {
    if ($containerPlane) {
        docker cp -- $PaperPlane "doghead_ros2_dev`:$containerPlane"
        if ($LASTEXITCODE -ne 0) { throw 'Failed to copy paper calibration.' }
    }
    docker cp -- $JsonPath "doghead_ros2_dev`:$containerJson"
    if ($LASTEXITCODE -ne 0) { throw 'Failed to copy JSON into the ROS container.' }
    docker exec -it doghead_ros2_dev bash -c "source /opt/ros/humble/setup.bash && source /workspace/Software/ros2_ws/install/setup.bash && python3 /workspace/Software/ros2_ws/draw_calligraphy_yong.py $argsList"
    $runExitCode = $LASTEXITCODE
}
finally {
    docker exec doghead_ros2_dev rm -f -- $containerJson
    if ($containerPlane) { docker exec doghead_ros2_dev rm -f -- $containerPlane }
}
exit $runExitCode

