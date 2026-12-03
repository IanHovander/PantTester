<#
.SYNOPSIS
  Flash the RELEASE (DEBUG_MODE 0) PantTester firmware onto many boards, one after another.

.DESCRIPTION
  1. Builds a release snapshot once: copies the sketch to a temp folder, sets
     DEBUG_MODE to 0 in that copy only, compiles, and keeps the .bin files in
     .\bin. Your sketch folder is never edited, so you can keep testing
     DEBUG_MODE 1 in the Arduino IDE at the same time.
  2. Loops: wait for a board to be plugged in -> flash it -> wait for it to be
     unplugged -> next board. No compiling per board.

  Only the bootloader, partition table, boot_app0 and app are written (the same
  four parts the Arduino IDE writes). The NVS area is left alone, so a board's
  joystick/voltage calibration survives. Use -Erase to wipe the whole chip.

.PARAMETER Rebuild
  Rebuild the release snapshot from the current sketch sources.

.PARAMETER BuildOnly
  Build (or rebuild) the snapshot and stop, without flashing anything.

.PARAMETER Erase
  Erase the whole flash first (also wipes calibration and saved settings).

.EXAMPLE
  .\Flash-Release.ps1
.EXAMPLE
  .\Flash-Release.ps1 -Rebuild
#>
param(
  [switch]$Rebuild,
  [switch]$BuildOnly,
  [switch]$Erase
)

$ErrorActionPreference = 'Stop'

# ---------------------------------------------------------------- settings ---
$SketchName = '5026_3_MotorTester_For_PCB'
# The sketch next to this folder (the repo layout). If this folder was copied
# somewhere else, fall back to the usual Arduino sketchbook location.
$SketchDir  = Join-Path (Split-Path $PSScriptRoot -Parent) $SketchName
if (-not (Test-Path (Join-Path $SketchDir 'DebugConfig.h'))) {
  $SketchDir = Join-Path ([Environment]::GetFolderPath('MyDocuments')) "Arduino\5026_3_MotorTesterForPCB\$SketchName"
}
$BinDir     = Join-Path $PSScriptRoot 'bin'
$LogFile    = Join-Path $PSScriptRoot 'flash-log.csv'
$Fqbn       = 'esp32:esp32:esp32c3:CDCOnBoot=cdc'
$ArduinoCli = 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'
$CoreDir    = Join-Path $env:LOCALAPPDATA 'Arduino15\packages\esp32'
$Baud       = 921600

# --------------------------------------------------------------- helpers -----
function Say([string]$msg, [string]$color = 'Gray') { Write-Host $msg -ForegroundColor $color }

function Step([string]$msg) {
  Write-Host ''
  Write-Host ">> $msg" -ForegroundColor Cyan
}

function Beep-Ok   { try { [Console]::Beep(1400, 120); [Console]::Beep(1900, 160) } catch {} }
function Beep-Fail { try { [Console]::Beep(400, 600) } catch {} }

function Find-Esptool {
  $exe = Get-ChildItem (Join-Path $CoreDir 'tools\esptool_py') -Recurse -Filter esptool.exe -ErrorAction SilentlyContinue |
         Sort-Object FullName -Descending | Select-Object -First 1
  if (-not $exe) { throw "esptool.exe not found under $CoreDir\tools\esptool_py. Is the ESP32 core installed in the Arduino IDE?" }
  $exe.FullName
}

# All ESP32-C3 boards plugged in right now: @{ Mac; Port; Id }
function Get-Boards {
  $list = @()
  $ents = Get-CimInstance Win32_PnPEntity -Filter "PNPDeviceID LIKE 'USB\\VID_303A&PID_1001&MI_00%'" -ErrorAction SilentlyContinue
  foreach ($e in $ents) {
    if ($e.Status -ne 'OK' -or $e.Name -notmatch '\((COM\d+)\)') { continue }
    $port = $Matches[1]
    $mac = '?'
    try {
      $parent = (Get-PnpDeviceProperty -InstanceId $e.PNPDeviceID -KeyName DEVPKEY_Device_Parent -ErrorAction Stop).Data
      if ($parent -match '\\([0-9A-F:]{17})$') { $mac = $Matches[1] }
    } catch {}
    $list += [pscustomobject]@{ Mac = $mac; Port = $port; Id = $e.PNPDeviceID }
  }
  ,$list
}

function Key-Pressed([string]$key) {
  try {
    while ([Console]::KeyAvailable) {
      $k = [Console]::ReadKey($true)
      if ($k.KeyChar.ToString().ToUpper() -eq $key) { return $true }
    }
  } catch {}
  $false
}

# --------------------------------------------------------- 1. snapshot -------
function Build-Snapshot {
  Step 'Building the release (DEBUG_MODE 0) snapshot'
  if (-not (Test-Path $ArduinoCli)) {
    $onPath = Get-Command arduino-cli -ErrorAction SilentlyContinue
    if ($onPath) { $script:ArduinoCli = $onPath.Source }
    else { throw "arduino-cli not found at $ArduinoCli or on PATH. Install the Arduino IDE 2.x (it includes arduino-cli)." }
  }
  if (-not (Test-Path $SketchDir)) { throw "Sketch folder not found: $SketchDir" }
  Say "   Sketch: $SketchDir"

  $work = Join-Path $env:TEMP 'panttester-release-build'
  $src  = Join-Path $work $SketchName
  if (Test-Path $work) { Remove-Item $work -Recurse -Force }
  New-Item -ItemType Directory -Force $src | Out-Null
  Get-ChildItem $SketchDir -File | Copy-Item -Destination $src

  # Flip the flag in the COPY only.
  $cfg = Join-Path $src 'DebugConfig.h'
  $text = Get-Content $cfg -Raw
  $pattern = '(?m)^(\s*#define\s+DEBUG_MODE\s+)1\b'
  if (([regex]::Matches($text, $pattern)).Count -ne 1) {
    throw "Couldn't find exactly one '#define DEBUG_MODE 1' line in DebugConfig.h; not building."
  }
  [IO.File]::WriteAllText($cfg, [regex]::Replace($text, $pattern, '${1}0'))
  Say '   DebugConfig.h in the build copy now says DEBUG_MODE 0 (your sketch is untouched).'

  $out = Join-Path $work 'out'
  Say '   Compiling (about a minute)...'
  $ErrorActionPreference = 'Continue'   # the compiler writes warnings to stderr
  & $ArduinoCli compile --fqbn $Fqbn --output-dir $out $src 2>&1 | ForEach-Object { "   $_" } | Write-Host
  $rc = $LASTEXITCODE
  $ErrorActionPreference = 'Stop'
  if ($rc -ne 0) { throw 'Compile failed; see the output above.' }

  $bootApp0 = Get-ChildItem (Join-Path $CoreDir 'hardware\esp32') -Recurse -Filter boot_app0.bin |
              Sort-Object FullName -Descending | Select-Object -First 1
  if (-not $bootApp0) { throw 'boot_app0.bin not found in the ESP32 core.' }

  if (Test-Path $BinDir) { Remove-Item $BinDir -Recurse -Force }
  New-Item -ItemType Directory -Force $BinDir | Out-Null
  Copy-Item (Join-Path $out "$SketchName.ino.bootloader.bin") (Join-Path $BinDir 'bootloader.bin')
  Copy-Item (Join-Path $out "$SketchName.ino.partitions.bin") (Join-Path $BinDir 'partitions.bin')
  Copy-Item (Join-Path $out "$SketchName.ino.bin")            (Join-Path $BinDir 'app.bin')
  Copy-Item $bootApp0.FullName                                 (Join-Path $BinDir 'boot_app0.bin')

  $hash = (Get-FileHash (Join-Path $BinDir 'app.bin') -Algorithm SHA256).Hash.Substring(0, 12)
  @(
    "built=$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
    "debug_mode=0"
    "fqbn=$Fqbn"
    "app_sha256=$hash"
  ) | Set-Content (Join-Path $BinDir 'build-info.txt') -Encoding ascii

  Remove-Item $work -Recurse -Force   # the copy held the sources; don't leave it lying around
  Say "   Snapshot saved to $BinDir (app $hash)." Green
}

function Check-Snapshot {
  $info = Join-Path $BinDir 'build-info.txt'
  $need = 'bootloader.bin', 'partitions.bin', 'boot_app0.bin', 'app.bin'
  $missing = $need | Where-Object { -not (Test-Path (Join-Path $BinDir $_)) }
  if ($Rebuild -or $missing -or -not (Test-Path $info)) { Build-Snapshot; return }

  $built = (Get-Item (Join-Path $BinDir 'app.bin')).LastWriteTime
  $kv = @{}; Get-Content $info | ForEach-Object { $a = $_ -split '=', 2; $kv[$a[0]] = $a[1] }
  Step 'Using the release snapshot already built'
  Say "   built $($kv.built), app $($kv.app_sha256), DEBUG_MODE $($kv.debug_mode)"

  $newer = Get-ChildItem $SketchDir -File | Where-Object { $_.LastWriteTime -gt $built }
  if ($newer) {
    Say "   Note: these sketch files changed after the snapshot was built:" Yellow
    $newer | ForEach-Object { Say "     $($_.Name)  ($($_.LastWriteTime))" Yellow }
    Say '   Those changes are NOT in the snapshot. Press R to rebuild now, or any other key to flash the snapshot as is.' Yellow
    $k = [Console]::ReadKey($true)
    if ($k.KeyChar.ToString().ToUpper() -eq 'R') { Build-Snapshot }
  }
}

# ------------------------------------------------------------ 2. flash -------
function Flash-Board($board, [string]$esptool) {
  $eargs = @('--chip', 'esp32c3', '--port', $board.Port, '--baud', $Baud,
            '--before', 'default-reset', '--after', 'hard-reset', 'write-flash')
  if ($Erase) { $eargs += '--erase-all' }
  $eargs += @('-z', '--flash-mode', 'keep', '--flash-freq', 'keep', '--flash-size', 'keep',
             '0x0',     (Join-Path $BinDir 'bootloader.bin'),
             '0x8000',  (Join-Path $BinDir 'partitions.bin'),
             '0xe000',  (Join-Path $BinDir 'boot_app0.bin'),
             '0x10000', (Join-Path $BinDir 'app.bin'))

  for ($try = 1; $try -le 2; $try++) {
    $ErrorActionPreference = 'Continue'   # esptool writes progress to stderr
    $lines = & $esptool @eargs 2>&1 | ForEach-Object { "$_" }
    $ok = ($LASTEXITCODE -eq 0)
    $ErrorActionPreference = 'Stop'
    $lines | Where-Object { $_ -match 'Wrote|verified|MAC|Hard resetting|error|Error|failed' } |
      ForEach-Object { Say "   $_" DarkGray }
    if ($ok) { return $true }
    if ($try -eq 1) {
      Say '   Failed; retrying once in 2 s (the port sometimes re-appears after a reset)...' Yellow
      Start-Sleep -Seconds 2
      $again = (Get-Boards) | Where-Object { $_.Mac -eq $board.Mac } | Select-Object -First 1
      if ($again) { $board = $again }
    } else {
      $lines | Select-Object -Last 12 | ForEach-Object { Say "   $_" Red }
    }
  }
  $false
}

function Wait-Unplug($board) {
  # The port also drops for a moment while the board reboots, so it has to be
  # gone for 1.5 s in a row to count as unplugged.
  $goneSince = $null
  while ($true) {
    if ($board.Mac -ne '?') { $here = (Get-Boards) | Where-Object { $_.Mac -eq $board.Mac } }
    else                    { $here = (Get-Boards) | Where-Object { $_.Port -eq $board.Port } }
    if ($here) { $goneSince = $null }
    elseif (-not $goneSince) { $goneSince = Get-Date }
    elseif (((Get-Date) - $goneSince).TotalMilliseconds -ge 1500) { return }
    Start-Sleep -Milliseconds 300
  }
}

function Log-Result([int]$n, $board, [string]$result) {
  if (-not (Test-Path $LogFile)) { 'time,board_no,mac,port,result,app_sha256' | Set-Content $LogFile -Encoding utf8 }
  $sha = ((Get-Content (Join-Path $BinDir 'build-info.txt')) -match '^app_sha256=') -replace '^app_sha256=', ''
  "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss'),$n,$($board.Mac),$($board.Port),$result,$sha" | Add-Content $LogFile -Encoding utf8
}

# ------------------------------------------------------------------ main -----
$Host.UI.RawUI.WindowTitle = 'PantTester release flasher'
Say '=== PantTester release flasher (DEBUG_MODE 0: no serial, no WiFi/web/OTA) ===' White
if ($Erase) { Say '!!! -Erase is on: every board gets a FULL chip erase (calibration is lost).' Red }

if ($BuildOnly) { Build-Snapshot; exit 0 }
Check-Snapshot
$esptool = Find-Esptool

# Boards already plugged in (for example the one you're debugging) are skipped
# unless you say otherwise.
$skip = @{}
$present = Get-Boards
if ($present.Count -gt 0) {
  Step 'Boards already plugged in'
  foreach ($b in $present) {
    Write-Host "   $($b.Port)  MAC $($b.Mac)  -> flash this one with release firmware? [y/N] " -NoNewline -ForegroundColor Yellow
    $k = [Console]::ReadKey($true); Write-Host $k.KeyChar
    if ($k.KeyChar.ToString().ToUpper() -ne 'Y') { $skip[$b.Mac] = $true; Say "   Skipping $($b.Port) (left alone until this window closes)." }
  }
}

$done = @{}
$count = 0
$fails = 0
while ($true) {
  Step "Plug in board #$($count + 1)   (Q = quit)"
  $board = $null
  while (-not $board) {
    if (Key-Pressed 'Q') { break }
    $board = (Get-Boards) | Where-Object { -not $skip.ContainsKey($_.Mac) } | Select-Object -First 1
    if (-not $board) { Start-Sleep -Milliseconds 400 }
  }
  if (-not $board) { break }

  if ($done.ContainsKey($board.Mac)) {
    Write-Host "   $($board.Port) MAC $($board.Mac) was already flashed in this run. Flash it again? [y/N] " -NoNewline -ForegroundColor Yellow
    $k = [Console]::ReadKey($true); Write-Host $k.KeyChar
    if ($k.KeyChar.ToString().ToUpper() -ne 'Y') {
      Say '   OK, not flashing. Unplug it.'
      Wait-Unplug $board
      continue
    }
  }

  $n = $count + 1
  Say "   Found $($board.Port), MAC $($board.Mac). Flashing... don't unplug." White
  $t0 = Get-Date
  $ok = Flash-Board $board $esptool
  $secs = [int]((Get-Date) - $t0).TotalSeconds
  if ($ok) {
    $count++; $done[$board.Mac] = $true
    Log-Result $n $board 'ok'
    Beep-Ok
    Say "   BOARD #$n DONE in $secs s.  Unplug it now (it's running the release firmware)." Green
  } else {
    $fails++
    Log-Result $n $board 'FAILED'
    Beep-Fail
    Say "   FLASH FAILED for $($board.Port). Unplug it, set it aside, and see 'If a board fails' in README.md." Red
  }
  Wait-Unplug $board
  Say '   Unplugged.'
}

Write-Host ''
Say "Finished: $count board(s) flashed OK, $fails failed. Log: $LogFile" White
