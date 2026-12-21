[CmdletBinding()]
param(
    [ValidateRange(1024, 65535)]
    [int]$Port = 8765
)

$ErrorActionPreference = "Stop"

$nodeCommand = Get-Command node -ErrorAction Stop
Get-Command ffmpeg -ErrorAction Stop | Out-Null
Get-Command ffprobe -ErrorAction Stop | Out-Null

$env:PORT = [string]$Port
$url = "http://127.0.0.1:$Port"
$serverScript = Join-Path $PSScriptRoot "server.js"

Write-Host "=== H26 web recorder ==="
Write-Host "URL: $url"
Write-Host "Close this PowerShell window (or press Ctrl+C) to stop the web recorder."
Write-Host ""

# Open browser only after Node actually binds the listening port.
$openBrowserJob = Start-Job -ArgumentList $Port, $url -ScriptBlock {
    param($p, $u)
    for ($i = 0; $i -lt 40; $i++) {
        $client = New-Object System.Net.Sockets.TcpClient
        try {
            $ar = $client.BeginConnect("127.0.0.1", $p, $null, $null)
            if ($ar.AsyncWaitHandle.WaitOne(150, $false) -and $client.Connected) {
                $client.EndConnect($ar)
                Start-Process $u
                return
            }
        } catch {
        } finally {
            $client.Close()
        }
        Start-Sleep -Milliseconds 150
    }
}

try {
    & $nodeCommand.Source $serverScript
} finally {
    if ($null -ne $openBrowserJob) {
        Stop-Job -Job $openBrowserJob -ErrorAction SilentlyContinue | Out-Null
        Remove-Job -Job $openBrowserJob -Force -ErrorAction SilentlyContinue | Out-Null
    }
}
