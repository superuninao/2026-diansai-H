[CmdletBinding()]
param(
    [int]$Port = 8765
)

$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot

$nodeCommand = Get-Command node -ErrorAction Stop
Get-Command ffmpeg -ErrorAction Stop | Out-Null
Get-Command ffprobe -ErrorAction Stop | Out-Null

$env:PORT = [string]$Port
$url = "http://127.0.0.1:$Port"

Write-Host "=== H26 web recorder ==="
Write-Host "URL: $url"
Write-Host "Close this PowerShell window to stop the web recorder."
Write-Host ""

Start-Process $url
& $nodeCommand.Source "server.js"
