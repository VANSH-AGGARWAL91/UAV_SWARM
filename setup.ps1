<#
Prepares the swarm simulation. Everything stays inside this folder and no administrator rights are needed.

    .\setup.ps1             Python packages and the ArduPilot autopilot (about 200 MB)
    .\setup.ps1 -Gazebo     also the Gazebo 3D view (several GB)
    .\setup.ps1 -Test       run the unit tests at the end

If Windows refuses to run the script:  powershell -ExecutionPolicy Bypass -File setup.ps1
#>
param([switch]$Gazebo, [switch]$Test)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'          # Windows PowerShell downloads many times slower with its progress bar
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
Set-Location -LiteralPath $PSScriptRoot

function Say($text) { Write-Host $text -ForegroundColor Cyan }

function Find-Python {                             # the command that starts Python 3.12 or newer, as a list of words
    $ErrorActionPreference = 'Continue'
    foreach ($c in 'py -3', 'python', 'python3') {
        [string[]]$words = $c -split ' '
        if (-not (Get-Command $words[0] -ErrorAction SilentlyContinue)) { continue }
        [string[]]$more = @($words | Select-Object -Skip 1) + '-c', 'import sys; print(sys.version_info >= (3, 12))'
        $answer = & $words[0] $more 2>$null
        if ("$answer".Trim() -eq 'True') { return $c }
    }
}

function Invoke-Checked([string]$what, [scriptblock]$command) {
    & $command
    if ($LASTEXITCODE -ne 0) { throw "$what failed (exit code $LASTEXITCODE)" }
}

# ---- Python packages -----------------------------------------------------------------------------
$venv = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $venv)) {
    $python = Find-Python
    if (-not $python) { throw "Python 3.12 or newer is needed. Install it with:  winget install Python.Python.3.12   and run this script again." }
    Say "Creating a Python environment with '$python' ..."
    [string[]]$words = $python -split ' '
    [string[]]$more = @($words | Select-Object -Skip 1) + '-m', 'venv', '.venv'
    Invoke-Checked 'Creating the environment' { & $words[0] $more }
}
Say 'Installing the Python packages ...'
Invoke-Checked 'pip' { & $venv -m pip install --disable-pip-version-check --quiet -r requirements.txt }

# ---- ArduPilot -----------------------------------------------------------------------------------
# The Windows build of ArduPilot's own simulator, from ArduPilot's download server. sitl\ardupilot.sha256 lists the
# files and the checksums of the build that this project was tested with.
Say 'Getting the ArduPilot autopilot ...'
$from = 'https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/'
$newer = @()
foreach ($line in Get-Content -LiteralPath 'sitl\ardupilot.sha256') {
    $sha, $name = $line -split '\s+', 2
    if (-not $name) { continue }
    $file = Join-Path $PSScriptRoot ('sitl\ardupilot\' + $name.Replace('/', '\'))
    if ((Test-Path -LiteralPath $file) -and (Get-FileHash -LiteralPath $file).Hash -eq $sha) { continue }
    New-Item -ItemType Directory -Force -Path (Split-Path $file) | Out-Null
    Invoke-WebRequest -UseBasicParsing -Uri ($from + [uri]::EscapeDataString((Split-Path $name -Leaf))) -OutFile $file
    if ((Get-FileHash -LiteralPath $file).Hash -ne $sha) { $newer += $name }
}
if ($newer) {
    Write-Warning ("ArduPilot has published a different build than the tested one (4.7.4-beta1, 87818d91): " + ($newer -join ', ') +
                   ". It will most likely work; if not, that is the first thing to look at.")
}

# ---- Gazebo (optional) ---------------------------------------------------------------------------
if ($Gazebo) {
    Say 'Installing Gazebo inside the gazebo folder. This downloads several GB and takes a while ...'
    $g = Join-Path $PSScriptRoot 'gazebo'
    $env:PIXI_CACHE_DIR = $env:RATTLER_CACHE_DIR = Join-Path $g '.cache'
    $env:PIXI_HOME = Join-Path $g '.cache\home'
    $pixi = Join-Path $g 'pixi.exe'
    if (-not (Test-Path -LiteralPath $pixi)) {
        $zip = Join-Path $g 'pixi.zip'
        Invoke-WebRequest -UseBasicParsing -OutFile $zip -Uri 'https://github.com/prefix-dev/pixi/releases/download/v0.87.0/pixi-x86_64-pc-windows-msvc.zip'
        if ((Get-FileHash -LiteralPath $zip).Hash -ne '1228849939ff63824c5747942f3b18afa6d8daca3803eab22e34f7e9a0587420') {
            Remove-Item -LiteralPath $zip
            throw 'The downloaded Pixi package manager does not have the expected checksum.'
        }
        Expand-Archive -LiteralPath $zip -DestinationPath $g -Force
        Remove-Item -LiteralPath $zip
    }
    Push-Location -LiteralPath $g
    try { Invoke-Checked 'pixi install' { & $pixi install --locked } } finally { Pop-Location }
}

if ($Test) {
    Say 'Running the unit tests ...'
    Invoke-Checked 'The unit tests' { & $venv -m pytest -q tests }
}
Say 'Ready. Start the simulation with start.bat'
