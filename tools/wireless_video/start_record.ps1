[CmdletBinding()]
param()

$ErrorActionPreference = "Stop"

Write-Host "=== H26 teammate wireless video recorder ==="
Write-Host ""
Write-Host "First confirm the K230 serial log shows:"
Write-Host "PASS: Wi-Fi connected"
Write-Host "PASS: RTSP server started"
Write-Host "RTSP_URL: rtsp://192.168.137.xxx:8554/test"
Write-Host ""

$rtspUrl = (Read-Host "Paste the current RTSP_URL printed by K230").Trim()
$rtspUrl = $rtspUrl -replace '^\s*RTSP_URL:\s*', ''
$rtspUrl = $rtspUrl.Trim('"', "'", ' ')
if ([string]::IsNullOrWhiteSpace($rtspUrl)) {
    throw "RTSP_URL is empty. Use the current RTSP_URL printed by K230."
}

$durationText = (Read-Host "Duration in seconds (5-3600; Enter=60, e.g. 300 for 5 min, 1800 for 30 min)").Trim()
if ([string]::IsNullOrWhiteSpace($durationText)) {
    $durationSeconds = 60
} else {
    $parsedDuration = 0
    if (-not [int]::TryParse($durationText, [ref]$parsedDuration) -or $parsedDuration -lt 5 -or $parsedDuration -gt 3600) {
        throw "Invalid duration '$durationText'. Please enter an integer number of seconds between 5 and 3600."
    }
    $durationSeconds = $parsedDuration
}

& "$PSScriptRoot\record.ps1" `
    -RtspUrl $rtspUrl `
    -RtspTransport udp `
    -DurationSeconds $durationSeconds
