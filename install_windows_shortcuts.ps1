[CmdletBinding()]
param(
    [string]$Remote,
    [string]$RemoteDir,
    [int]$SshPort,
    [string]$SshKey,
    [int]$BridgePort,
    [string]$VenvDir,
    [switch]$SkipVenv
)

$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ConfigPath = Join-Path $Root 'remote_car.json'
$Config = @{}
if (Test-Path -LiteralPath $ConfigPath) {
    try {
        $Existing = Get-Content -LiteralPath $ConfigPath -Raw -Encoding UTF8 | ConvertFrom-Json
        if ($Existing -is [System.Collections.IDictionary]) {
            $Config = $Existing
        } elseif ($Existing) {
            foreach ($Property in $Existing.PSObject.Properties) { $Config[$Property.Name] = $Property.Value }
        }
    } catch {
        throw "Cannot read existing remote_car.json: $($_.Exception.Message)"
    }
}

if (-not $Remote) { $Remote = [string]$Config['remote'] }
if (-not $Remote) { throw 'Specify -Remote user@host or create remote_car.json first.' }
if (-not $RemoteDir) { $RemoteDir = [string]$Config['remote_dir'] }
if (-not $RemoteDir) { $RemoteDir = '~/shoot_zhou_ws_ros2' }
if (-not $SshPort) { $SshPort = if ($Config['ssh_port']) { [int]$Config['ssh_port'] } else { 22 } }
if (-not $SshKey) { $SshKey = [string]$Config['ssh_key'] }
if (-not $BridgePort) { $BridgePort = if ($Config['bridge_port']) { [int]$Config['bridge_port'] } else { 8766 } }
if ($SshPort -lt 1 -or $SshPort -gt 65535) { throw 'SshPort must be between 1 and 65535.' }
if ($BridgePort -lt 1 -or $BridgePort -gt 65535) { throw 'BridgePort must be between 1 and 65535.' }

$Config = @{
    remote = $Remote.Trim()
    remote_dir = $RemoteDir.Trim()
    ssh_port = $SshPort
    ssh_key = $SshKey.Trim()
    bridge_port = $BridgePort
}
$Json = ConvertTo-Json -InputObject $Config -Depth 4
[System.IO.File]::WriteAllText($ConfigPath, ($Json + "`n"), (New-Object System.Text.UTF8Encoding($false)))

if (-not $VenvDir) { $VenvDir = Join-Path $Root '.win_ui_venv' }
if (-not [System.IO.Path]::IsPathRooted($VenvDir)) { $VenvDir = Join-Path $Root $VenvDir }
$VenvDir = [System.IO.Path]::GetFullPath($VenvDir)
$Pythonw = Join-Path $VenvDir 'Scripts\pythonw.exe'
if (-not $SkipVenv) {
    $Python = Join-Path $VenvDir 'Scripts\python.exe'
    if (-not (Test-Path -LiteralPath $Python)) {
        if (Test-Path -LiteralPath $VenvDir) { throw "Incomplete venv exists at $VenvDir; remove or choose another -VenvDir." }
        $PyLauncher = Get-Command py.exe -ErrorAction SilentlyContinue
        if ($PyLauncher) {
            & $PyLauncher.Source -3 -m venv $VenvDir
        } else {
            $PythonCommand = Get-Command python.exe -ErrorAction Stop
            & $PythonCommand.Source -m venv $VenvDir
        }
        if ($LASTEXITCODE -ne 0) { throw 'Python venv creation failed.' }
    }
    if (-not (Test-Path -LiteralPath $Python)) { throw "python.exe not found in $VenvDir" }
    & $Python -c "import sys; raise SystemExit(0 if sys.version_info[:2] >= (3, 9) else 1)"
    if ($LASTEXITCODE -ne 0) { throw 'Python 3.9+ is required for the Windows console.' }
    & $Python -m pip install --disable-pip-version-check PyQt5 numpy --index-url https://pypi.tuna.tsinghua.edu.cn/simple
    if ($LASTEXITCODE -ne 0) {
        Write-Warning 'Tsinghua PyPI mirror failed; retrying with official PyPI.'
        & $Python -m pip install --disable-pip-version-check PyQt5 numpy --index-url https://pypi.org/simple
        if ($LASTEXITCODE -ne 0) { throw 'Installing PyQt5 and numpy failed from both indexes.' }
    }
}
if (-not (Test-Path -LiteralPath $Pythonw)) {
    $PythonwCommand = Get-Command pythonw.exe -ErrorAction SilentlyContinue
    if ($PythonwCommand) { $Pythonw = $PythonwCommand.Source } else { throw 'pythonw.exe not found; run without -SkipVenv or provide a complete venv.' }
}

$UiPath = Join-Path $Root 'real_car_desktop_ui.py'
$IconPath = Join-Path $Root 'icons\shootcar-console.ico'
if (-not (Test-Path -LiteralPath $UiPath)) { throw "UI script not found: $UiPath" }
if (-not (Test-Path -LiteralPath $IconPath)) { throw "Icon not found: $IconPath" }
$Desktop = [Environment]::GetFolderPath('DesktopDirectory')
$Shell = New-Object -ComObject WScript.Shell
$Shortcuts = @(
    @{ Name = 'ShootCar 一键跑全程.lnk'; Mode = 'race' },
    @{ Name = 'ShootCar 一键建图.lnk'; Mode = 'slam' },
    @{ Name = 'ShootCar 射击测试.lnk'; Mode = 'shoot' },
    @{ Name = 'ShootCar IMU校准.lnk'; Mode = 'imu' }
)
foreach ($Item in $Shortcuts) {
    $LinkPath = Join-Path $Desktop $Item.Name
    $Link = $Shell.CreateShortcut($LinkPath)
    $Link.TargetPath = $Pythonw
    $Link.Arguments = '"{0}" --mode {1} --remote-config "{2}"' -f $UiPath, $Item.Mode, $ConfigPath
    $Link.WorkingDirectory = $Root
    $Link.IconLocation = "$IconPath,0"
    $Link.Description = "ShootCar $($Item.Mode) remote console"
    $Link.Save()
}
Write-Host "Wrote $ConfigPath and created four ShootCar shortcuts on $Desktop"
Write-Host "Remote target: ${Remote}:$SshPort; remote directory: $RemoteDir"