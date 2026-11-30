[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('build', 'upload', 'capture', 'monitor')]
    [string]$Action,
    [string]$Port = 'COM3',
    [ValidateRange(1, 3600)][int]$Seconds = 10,
    [string]$Output = '',
    [string]$StopFile = '',
    [double]$ZeroAfterSeconds = -1,
    [string]$ArduinoCli = ''
)
$ErrorActionPreference = 'Stop'
$project = Split-Path $PSScriptRoot -Parent
$fqbn = 'esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc'

if ($Action -in @('build', 'upload')) {
    if (-not $ArduinoCli) {
        $command = Get-Command arduino-cli -ErrorAction SilentlyContinue
        if ($command) { $ArduinoCli = $command.Source }
        else { $ArduinoCli = Join-Path $env:ProgramFiles 'Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' }
    }
    if (-not (Test-Path -LiteralPath $ArduinoCli)) { throw 'Arduino CLI not found. Supply -ArduinoCli with its full path.' }
    # Windows toolchain programs require a local build path when source lives in WSL.
    $stage = Join-Path $env:LOCALAPPDATA 'Temp\hamr-ordinary-caster-encoder'
    $sketch = Join-Path $stage 'ordinary_caster_encoder'
    $build = Join-Path $stage 'build'
    New-Item -ItemType Directory -Force -Path $sketch, $build | Out-Null
    # Remove only staged source files so deleted headers cannot survive an old build.
    Get-ChildItem -LiteralPath $sketch -File | Remove-Item -Force
    Get-ChildItem -LiteralPath $project -File | Where-Object { $_.Extension -in @('.ino', '.h', '.hpp', '.cpp', '.c') } |
        Copy-Item -Destination $sketch
    Push-Location $stage
    try {
        & $ArduinoCli compile --fqbn $fqbn --warnings all --build-path $build $sketch
        if ($LASTEXITCODE -ne 0) { throw "Arduino build failed ($LASTEXITCODE)." }
        if ($Action -eq 'upload') {
            & $ArduinoCli upload --fqbn $fqbn --port $Port --input-dir $build $sketch
            if ($LASTEXITCODE -ne 0) { throw "Arduino upload failed ($LASTEXITCODE)." }
        }
    } finally { Pop-Location }
    exit 0
}

if (-not $Output -and $Action -eq 'capture') {
    $Output = Join-Path $project ('captures\encoder-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.log')
}
$writer = $null
$serial = New-Object System.IO.Ports.SerialPort $Port, 115200, None, 8, One
$serial.ReadTimeout = 200
$serial.WriteTimeout = 1000
$serial.NewLine = "`n"
$serial.DtrEnable = $true
$serial.RtsEnable = $false
$timer = [Diagnostics.Stopwatch]::new()
$zeroSent = $false
$lineCount = 0
if ($StopFile -and (Test-Path -LiteralPath $StopFile)) {
    throw 'Stop file already exists. Remove it or use a new filename for this capture.'
}
try {
    if ($Output) {
        $Output = [IO.Path]::GetFullPath($Output)
        New-Item -ItemType Directory -Force -Path (Split-Path $Output -Parent) | Out-Null
        $writer = [IO.StreamWriter]::new($Output, $false, [Text.UTF8Encoding]::new($false))
        $writer.AutoFlush = $true
    }
    $serial.Open()
    # Drain boot/previous-session backlog before measuring a new capture window.
    # The firmware deliberately buffers only a bounded amount when no host reads.
    $warmup = [Diagnostics.Stopwatch]::StartNew()
    while ($warmup.Elapsed.TotalSeconds -lt 1) {
        $null = $serial.ReadExisting()
        Start-Sleep -Milliseconds 10
    }
    $serial.DiscardInBuffer()
    $timer.Start()
    $hostStart = '# HOST_UTC=' + [DateTime]::UtcNow.ToString('o') + ',PORT=' + $Port
    if ($writer) { $writer.WriteLine($hostStart) }
    Write-Output $hostStart
    # Identity can be requested again when opening after the boot message was sent.
    $serial.Write("i`n")
    while ($timer.Elapsed.TotalSeconds -lt $Seconds) {
        if ($StopFile -and (Test-Path -LiteralPath $StopFile)) { break }
        if (-not $zeroSent -and $ZeroAfterSeconds -ge 0 -and $timer.Elapsed.TotalSeconds -ge $ZeroAfterSeconds) {
            $serial.Write("z`n")
            $zeroSent = $true
        }
        try { $line = $serial.ReadLine().TrimEnd("`r") }
        catch [TimeoutException] { continue }
        if ($writer) { $writer.WriteLine($line) }
        Write-Output $line
        $lineCount++
    }
} finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
    if ($writer) { $writer.Dispose() }
}
Write-Host "Captured $lineCount lines over $([Math]::Round($timer.Elapsed.TotalSeconds, 3)) seconds."
if ($Output) { Write-Host "Saved: $Output" }
if ($lineCount -eq 0) { throw 'No serial data received. Check port, USB connection, and firmware.' }
