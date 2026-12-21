[CmdletBinding()]
param(
    [string]$RtspUrl = "",
    [ValidateRange(5, 3600)]
    [int]$DurationSeconds = 60,
    [ValidateSet("tcp", "udp")]
    [string]$RtspTransport = "udp",
    [ValidateRange(1024, 65535)]
    [int]$LocalDisplayPort = 23000
)

$ErrorActionPreference = "Stop"

$ffmpegCommand = Get-Command ffmpeg -ErrorAction Stop
$ffplayCommand = Get-Command ffplay -ErrorAction Stop
$ffprobeCommand = Get-Command ffprobe -ErrorAction Stop

if ([string]::IsNullOrWhiteSpace($RtspUrl)) {
    throw (
        "RtspUrl is required. Copy the RTSP_URL printed by K230, for example: " +
        'powershell -NoProfile -ExecutionPolicy Bypass -File ".\record.ps1" ' +
        '-RtspUrl "rtsp://192.168.137.xxx:8554/test" -RtspTransport udp'
    )
}

$RtspUrl = $RtspUrl.Trim()
$rtspUri = $null
if (-not [System.Uri]::TryCreate($RtspUrl, [System.UriKind]::Absolute, [ref]$rtspUri) -or $rtspUri.Scheme -ne "rtsp") {
    throw "Invalid RTSP URL (must start with rtsp://): $RtspUrl"
}
$rtspPort = if ($rtspUri.Port -gt 0) { $rtspUri.Port } else { 554 }

$resolvedAddresses = @(
    [System.Net.Dns]::GetHostAddresses($rtspUri.DnsSafeHost) |
        Where-Object { $_.AddressFamily -eq [System.Net.Sockets.AddressFamily]::InterNetwork }
)
if ($resolvedAddresses.Count -eq 0) {
    throw (
        "Could not resolve K230 host '$($rtspUri.DnsSafeHost)'. " +
        "Use -RtspUrl with the current RTSP_URL printed by K230."
    )
}
$resolvedRtspIp = $resolvedAddresses[0].IPAddressToString

$rtspProbe = New-Object System.Net.Sockets.TcpClient
try {
    $connectResult = $rtspProbe.BeginConnect(
        $resolvedRtspIp,
        $rtspPort,
        $null,
        $null
    )
    if (-not $connectResult.AsyncWaitHandle.WaitOne(3000, $false)) {
        throw "RTSP control port connection timed out"
    }
    $rtspProbe.EndConnect($connectResult)
} catch {
    throw (
        "K230 RTSP is not reachable at ${resolvedRtspIp}:${rtspPort}. " +
        "Confirm PASS: RTSP server started, or pass the current RTSP_URL " +
        "with -RtspUrl. Detail: $($_.Exception.Message)"
    )
} finally {
    $rtspProbe.Dispose()
}

$outputDirectory = Join-Path $PSScriptRoot "video"
if (-not (Test-Path -LiteralPath $outputDirectory)) {
    New-Item -ItemType Directory -Path $outputDirectory | Out-Null
}

$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
$outputName = "H26_TEST_$timestamp.mkv"
$outputFile = Join-Path $outputDirectory $outputName
$localDisplayUrl = "udp://127.0.0.1:${LocalDisplayPort}?fifo_size=1000000&overrun_nonfatal=1"
$teeOutput = "[f=matroska]$outputName|[f=mpegts:onfail=ignore]udp://127.0.0.1:${LocalDisplayPort}?pkt_size=1316"

function ConvertTo-ProcessArgument {
    param([string]$Value)
    $escaped = [regex]::Replace($Value, '(\\*)"', '$1$1\"')
    $escaped = [regex]::Replace($escaped, '(\\+)$', '$1$1')
    return '"' + $escaped + '"'
}

function Start-ChildProcess {
    param(
        [string]$FilePath,
        [string[]]$ArgumentList,
        [string]$WorkingDirectory,
        [bool]$RedirectError
    )

    $processArguments = (
        $ArgumentList |
            ForEach-Object { ConvertTo-ProcessArgument -Value $_ }
    ) -join " "

    $startInfo = New-Object System.Diagnostics.ProcessStartInfo
    $startInfo.FileName = $FilePath
    $startInfo.Arguments = $processArguments
    $startInfo.WorkingDirectory = $WorkingDirectory
    $startInfo.UseShellExecute = $false
    $startInfo.RedirectStandardInput = $true
    $startInfo.RedirectStandardError = $RedirectError
    $startInfo.CreateNoWindow = $true

    $process = New-Object System.Diagnostics.Process
    $process.StartInfo = $startInfo
    [void]$process.Start()
    return $process
}

function Request-ProcessStop {
    param(
        [System.Diagnostics.Process]$Process,
        [int]$WaitMilliseconds = 5000,
        [switch]$UseWindowClose
    )

    if ($null -eq $Process) {
        return
    }
    try {
        if ($Process.HasExited) {
            return
        }
    } catch {
        return
    }

    if ($UseWindowClose) {
        try {
            [void]$Process.CloseMainWindow()
        } catch {
        }
    } else {
        try {
            $Process.StandardInput.WriteLine("q")
            $Process.StandardInput.Flush()
        } catch {
        }
    }

    try {
        if (-not $Process.WaitForExit($WaitMilliseconds)) {
            $Process.Kill()
            [void]$Process.WaitForExit(3000)
        }
    } catch {
    }
}

$ffplayArguments = @(
    "-hide_banner",
    "-loglevel", "quiet",
    "-fflags", "nobuffer",
    "-flags", "low_delay",
    "-framedrop",
    "-autoexit",
    "-window_title", "H26 K230 live display",
    $localDisplayUrl
)

$ffmpegArguments = @(
    "-hide_banner",
    "-loglevel", "warning",
    "-nostats",
    "-rtsp_transport", $RtspTransport,
    "-timeout", "15000000",
    "-buffer_size", "1048576",
    "-analyzeduration", "10000000",
    "-probesize", "10000000",
    "-i", $RtspUrl,
    "-map", "0:v:0",
    "-c:v", "copy",
    "-an",
    "-f", "tee",
    $teeOutput
)

$ffplayProcess = $null
$ffmpegProcess = $null
$wallClock = $null

Write-Host "=== H26 competition display + recording ==="
Write-Host "RTSP URL: $RtspUrl"
Write-Host "Resolved K230 IP: $resolvedRtspIp"
Write-Host "RTSP transport: $RtspTransport"
Write-Host "Duration: $DurationSeconds seconds"
Write-Host "Output: $outputFile"
Write-Host "Architecture: one K230 RTSP client -> local display + MKV"

if ($RtspTransport -eq "tcp") {
    Write-Warning (
        "CanMV v1.4 TCP RTSP ended after about 5 seconds in the " +
        "2026-07-29 test. Use UDP for competition recording."
    )
}

try {
    Write-Host "Starting local display receiver..."
    $ffplayProcess = Start-ChildProcess `
        -FilePath $ffplayCommand.Source `
        -ArgumentList $ffplayArguments `
        -WorkingDirectory $outputDirectory `
        -RedirectError $false

    Start-Sleep -Milliseconds 500

    Write-Host "Starting RTSP receiver and recorder..."
    $ffmpegProcess = Start-ChildProcess `
        -FilePath $ffmpegCommand.Source `
        -ArgumentList $ffmpegArguments `
        -WorkingDirectory $outputDirectory `
        -RedirectError $true
    # Drain stderr asynchronously to prevent pipe-buffer deadlock on long recordings.
    $ffmpegStderrTask = $ffmpegProcess.StandardError.ReadToEndAsync()

    $wallClock = [System.Diagnostics.Stopwatch]::StartNew()
    $endedEarly = $false

    while ($wallClock.Elapsed.TotalSeconds -lt $DurationSeconds) {
        if ($ffmpegProcess.HasExited) {
            $endedEarly = $true
            break
        }
        Start-Sleep -Milliseconds 200
    }

    if ($endedEarly) {
        $elapsed = [Math]::Round($wallClock.Elapsed.TotalSeconds, 1)
        $exitCode = $ffmpegProcess.ExitCode
        $ffmpegErrorText = if ($ffmpegStderrTask.Wait(3000)) { $ffmpegStderrTask.Result } else { "" }
        if ($ffmpegErrorText) {
            Write-Host "FFmpeg diagnostic output:"
            Write-Host $ffmpegErrorText.Trim()
        }
        throw "RTSP input ended after $elapsed seconds (exit code $exitCode)"
    }

    Write-Host "Requested duration reached; stopping recorder cleanly..."
    Request-ProcessStop -Process $ffmpegProcess -WaitMilliseconds 15000
    $wallClock.Stop()

    $ffmpegExitCode = $ffmpegProcess.ExitCode
    $ffmpegErrorText = if ($ffmpegStderrTask.Wait(3000)) { $ffmpegStderrTask.Result } else { "" }
    if ($ffmpegErrorText) {
        Write-Host "FFmpeg diagnostic output:"
        Write-Host $ffmpegErrorText.Trim()
    }

    if ($ffmpegExitCode -ne 0) {
        throw "FFmpeg failed with exit code $ffmpegExitCode"
    }

    Request-ProcessStop -Process $ffplayProcess -WaitMilliseconds 2000 -UseWindowClose

    if (-not (Test-Path -LiteralPath $outputFile)) {
        throw "Recording file was not created: $outputFile"
    }

    $recording = Get-Item -LiteralPath $outputFile
    if ($recording.Length -le 0) {
        throw "Recording file is empty: $outputFile"
    }

    Write-Host "Checking the recording with ffprobe..."
    $probeLines = & $ffprobeCommand.Source `
        "-v" "error" `
        "-select_streams" "v:0" `
        "-count_frames" `
        "-show_entries" "stream=codec_name,width,height,avg_frame_rate,nb_read_frames:format=duration,size" `
        "-of" "json" `
        $outputFile

    if ($LASTEXITCODE -ne 0) {
        throw "ffprobe could not read the recording"
    }

    $probeData = ($probeLines -join [Environment]::NewLine) | ConvertFrom-Json
    $videoStream = $probeData.streams | Select-Object -First 1
    $recordedDuration = 0.0
    if (-not [double]::TryParse(
        [string]$probeData.format.duration,
        [System.Globalization.NumberStyles]::Float,
        [System.Globalization.CultureInfo]::InvariantCulture,
        [ref]$recordedDuration
    ) -or $recordedDuration -le 0) {
        throw "ffprobe reported invalid recording duration: '$($probeData.format.duration)'"
    }
    $actualFrameCount = [int]$videoStream.nb_read_frames
    $effectiveFps = $actualFrameCount / $recordedDuration
    $minimumDuration = [Math]::Max(1, $DurationSeconds - 5)
    $maximumDuration = $DurationSeconds + 5
    $minimumFrameCount = [int]($minimumDuration * 20)

    Write-Host "codec_name=$($videoStream.codec_name)"
    Write-Host "width=$($videoStream.width)"
    Write-Host "height=$($videoStream.height)"
    Write-Host "avg_frame_rate=$($videoStream.avg_frame_rate)"
    Write-Host "nb_read_frames=$actualFrameCount"
    Write-Host "effective_fps=$([Math]::Round($effectiveFps, 2))"
    Write-Host "duration=$recordedDuration"
    Write-Host "size=$($probeData.format.size)"
    Write-Host "wall_clock_seconds=$([Math]::Round($wallClock.Elapsed.TotalSeconds, 1))"

    if ($recordedDuration -lt $minimumDuration -or $recordedDuration -gt $maximumDuration) {
        throw "Recording duration is outside the expected range: $recordedDuration seconds"
    }

    if ($actualFrameCount -lt $minimumFrameCount) {
        throw "Recording has too few frames: $actualFrameCount"
    }

    if ($effectiveFps -lt 20) {
        throw "Recording frame rate is too low: $([Math]::Round($effectiveFps, 2)) FPS"
    }

    Write-Host "PASS: display + recording data checks passed"
    Write-Host "RECORDED_FILE: $outputFile"

} finally {
    Request-ProcessStop -Process $ffmpegProcess -WaitMilliseconds 3000
    Request-ProcessStop -Process $ffplayProcess -WaitMilliseconds 1500 -UseWindowClose

    if ($null -ne $ffmpegProcess) {
        $ffmpegProcess.Dispose()
    }
    if ($null -ne $ffplayProcess) {
        $ffplayProcess.Dispose()
    }
}
