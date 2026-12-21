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

$rtspUrl = Read-Host "Paste the current RTSP_URL printed by K230"
if ([string]::IsNullOrWhiteSpace($rtspUrl)) {
    throw "RTSP_URL is empty. Use the current RTSP_URL printed by K230."
}

$durationText = Read-Host "Duration seconds: Enter=60, 5min=300, 30min=1800"
if ([string]::IsNullOrWhiteSpace($durationText)) {
    $durationSeconds = 60
} else {
    $durationSeconds = [int]$durationText
}

& "$PSScriptRoot\record.ps1" `
    -RtspUrl $rtspUrl `
    -RtspTransport udp `
    -DurationSeconds $durationSeconds
