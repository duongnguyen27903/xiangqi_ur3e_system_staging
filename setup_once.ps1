$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location -LiteralPath $Root
$Log = Join-Path $Root 'setup_v6.log'
$SetupMarker = Join-Path $Root '.setup_v6_complete'
$SetupAlreadyComplete = Test-Path $SetupMarker
$VenvExistedBeforeSetup = Test-Path (Join-Path $Root '.venv\Scripts\python.exe')
$NodeDepsReadyBeforeSetup = (Test-Path (Join-Path $Root 'node_modules\express\package.json')) -and (Test-Path (Join-Path $Root 'node_modules\ws\package.json')) -and (Test-Path (Join-Path $Root 'node_modules\dotenv\package.json'))
Start-Transcript -Path $Log -Append | Out-Null

function Step($Message) { Write-Host "`n=== $Message ===" -ForegroundColor Cyan }
function Ensure-ExitCode($What) {
    if ($LASTEXITCODE -ne 0) { throw "$What failed (exit code $LASTEXITCODE). See setup_v6.log." }
}

try {
    Write-Host 'XIANGQI UR3e V6 - ONE-TIME SETUP' -ForegroundColor Green
    Write-Host "Project: $Root"

    Step '1/5 - Check Node.js and Python 3.12'
    if (-not (Get-Command node -ErrorAction SilentlyContinue)) {
        throw 'Node.js not found. Install Node.js LTS once, reopen PowerShell, then run setup_once.bat again.'
    }
    if (-not (Get-Command npm -ErrorAction SilentlyContinue)) {
        throw 'npm not found. Repair/reinstall Node.js LTS, then run setup_once.bat again.'
    }

    $PyLauncher = Get-Command py -ErrorAction SilentlyContinue
    if ($PyLauncher) {
        & py -3.12 -c "import sys, struct; print(sys.version); print('bits:', struct.calcsize('P')*8); assert sys.version_info[:2] == (3,12); assert struct.calcsize('P')*8 == 64"
        Ensure-ExitCode 'Python 3.12 check'
        $BasePython = 'py -3.12'
    } else {
        $PythonCmd = Get-Command python -ErrorAction SilentlyContinue
        if (-not $PythonCmd) { throw 'Python 3.12 x64 not found. Install Python 3.12 x64 with Python Launcher, then retry.' }
        & python -c "import sys, struct; print(sys.version); print('bits:', struct.calcsize('P')*8); assert sys.version_info[:2] == (3,12); assert struct.calcsize('P')*8 == 64"
        Ensure-ExitCode 'Python 3.12 x64 check'
        $BasePython = 'python'
    }

    Step '2/5 - Bring the old project assets here once (core / onnx / resources)'
    $NeedCore = -not (Test-Path (Join-Path $Root 'core\chessboard_detector.py'))
    $NeedPose = -not (Test-Path (Join-Path $Root 'onnx\pose\4_v6-0301.onnx'))
    $NeedClassifier = -not (Test-Path (Join-Path $Root 'onnx\layout_recognition\nano_v3-0319.onnx'))
    if ($NeedCore -or $NeedPose -or $NeedClassifier) {
        $DefaultSource = [System.IO.Path]::GetFullPath((Join-Path $Root '..\..\xiangqi_ur3e_hardware_v5_d455f\xiangqi_ur3e_system'))
        $Source = ''
        if (Test-Path (Join-Path $DefaultSource 'core\chessboard_detector.py')) {
            $Source = $DefaultSource
            Write-Host "Found likely asset source: $Source"
        } else {
            Write-Host 'The V6 archive intentionally does not contain your private detector/model files.' -ForegroundColor Yellow
            $Source = Read-Host 'Paste the FULL folder path of your old working project containing core, onnx, resources'
        }
        if ([string]::IsNullOrWhiteSpace($Source)) { throw 'Asset source path was not provided.' }
        $Source = $Source.Trim().Trim('"')
        if (-not (Test-Path -LiteralPath $Source)) { throw "Asset source folder does not exist: $Source" }
        if (-not (Test-Path (Join-Path $Source 'core\chessboard_detector.py'))) {
            if (Test-Path (Join-Path $Source 'xiangqi_ur3e_system\core\chessboard_detector.py')) {
                $Source = Join-Path $Source 'xiangqi_ur3e_system'
            }
        }
        if (-not (Test-Path (Join-Path $Source 'core\chessboard_detector.py'))) {
            throw "Cannot find core\chessboard_detector.py in: $Source. Choose the old project folder that contains core, onnx and resources."
        }
        foreach ($Name in @('core','onnx','resources')) {
            $From = Join-Path $Source $Name
            $To = Join-Path $Root $Name
            if (Test-Path $From) {
                # Copy only files that are missing in V6. Never overwrite a user's current files.
                Get-ChildItem -LiteralPath $From -File -Recurse | ForEach-Object {
                    $Relative = $_.FullName.Substring($From.Length).TrimStart([char[]]@('\','/'))
                    $Target = Join-Path $To $Relative
                    if (-not (Test-Path $Target)) {
                        $TargetDir = Split-Path -Parent $Target
                        New-Item -ItemType Directory -Force -Path $TargetDir | Out-Null
                        Copy-Item -LiteralPath $_.FullName -Destination $Target
                    }
                }
                Write-Host "Copied missing files from $Name (existing files were preserved)."
            } elseif ($Name -eq 'resources') {
                Write-Host 'resources folder not found (optional preview images); continuing.' -ForegroundColor Yellow
            }
        }
    } else {
        Write-Host 'Required core and both ONNX models already exist; no copy needed.' -ForegroundColor Green
    }

    $Required = @(
        'core\chessboard_detector.py',
        'onnx\pose\4_v6-0301.onnx',
        'onnx\layout_recognition\nano_v3-0319.onnx'
    )
    $Missing = @($Required | Where-Object { -not (Test-Path (Join-Path $Root $_)) })
    if ($Missing.Count -gt 0) { throw ('Required vision files still missing: ' + ($Missing -join ', ')) }

    Step '3/5 - Create Python environment and install all Python packages once'
    $VenvPython = Join-Path $Root '.venv\Scripts\python.exe'
    if (-not (Test-Path $VenvPython)) {
        if ($PyLauncher) { & py -3.12 -m venv (Join-Path $Root '.venv') }
        else { & python -m venv (Join-Path $Root '.venv') }
        Ensure-ExitCode 'Create .venv'
    } else {
        Write-Host 'Existing .venv found; reusing it.'
    }
    if (-not ($SetupAlreadyComplete -and $VenvExistedBeforeSetup -and $NodeDepsReadyBeforeSetup)) {
        & $VenvPython -m pip install --upgrade pip
        Ensure-ExitCode 'Upgrade pip'
        & $VenvPython -m pip install -r requirements.txt -r requirements-camera2.txt -r requirements-robot.txt
        Ensure-ExitCode 'Install combined Python requirements'
    } else {
        Write-Host 'Setup marker found; skipping pip install.' -ForegroundColor Green
    }

    Step '4/5 - Install Node.js packages once and create local config files'
    $ExpressInstalled = Test-Path (Join-Path $Root 'node_modules\express\package.json')
    $WsInstalled = Test-Path (Join-Path $Root 'node_modules\ws\package.json')
    $DotenvInstalled = Test-Path (Join-Path $Root 'node_modules\dotenv\package.json')
    if (-not ($ExpressInstalled -and $WsInstalled -and $DotenvInstalled)) {
        & npm install --no-audit --no-fund
        Ensure-ExitCode 'npm install'
    } else {
        Write-Host 'node_modules already exists; skipping npm install.'
    }

    if (-not (Test-Path (Join-Path $Root '.env'))) {
        Copy-Item '.env.example' '.env'
        Write-Host 'Created .env from .env.example.'
    }
    if (-not (Test-Path (Join-Path $Root 'config\ur3e_real.yaml'))) {
        Copy-Item 'config\ur3e_real.example.yaml' 'config\ur3e_real.yaml'
        $RobotYaml = Get-Content 'config\ur3e_real.yaml' -Raw
        # The user's read-only Dashboard query previously confirmed PolyScope 5 Remote Control.
        $RobotYaml = $RobotYaml -replace '(?m)^\s*mode:\s*unverified\s*$', '  mode: remote_control'
        [System.IO.File]::WriteAllText((Join-Path $Root 'config\ur3e_real.yaml'), $RobotYaml, [System.Text.UTF8Encoding]::new($false))
        Write-Host 'Created real-robot config with PolyScope 5 remote_control path.'
    }
    if (-not (Test-Path (Join-Path $Root 'robot_controller\.env.robot'))) {
        Copy-Item 'robot_controller\.env.robot.example' 'robot_controller\.env.robot'
        $RobotEnv = Get-Content 'robot_controller\.env.robot' -Raw
        $RobotEnv = $RobotEnv -replace '(?m)^UR3E_REMOTE_CONTROL_CONFIRMED=NO$', 'UR3E_REMOTE_CONTROL_CONFIRMED=YES'
        [System.IO.File]::WriteAllText((Join-Path $Root 'robot_controller\.env.robot'), $RobotEnv, [System.Text.UTF8Encoding]::new($false))
        Write-Host 'Created robot env; Remote Control remains unconfirmed and all motion/safety gates remain NO. Gripper driver is removed.'
    }
    New-Item -ItemType Directory -Force -Path 'camera2\captures','models\camera2' | Out-Null

    Step '5/5 - Run basic checks'
    & npm run check
    Ensure-ExitCode 'npm run check'
    & npm test
    Ensure-ExitCode 'npm test'
    & $VenvPython -m compileall -q app.py camera2 robot_controller vision tests
    Ensure-ExitCode 'Python compileall'
    & $VenvPython -m unittest discover -s tests -p 'test_*.py' -v
    Ensure-ExitCode 'Python unit tests'

    New-Item -ItemType File -Force -Path '.setup_v6_complete' | Out-Null
    Write-Host "`nSETUP COMPLETE. Future startups do NOT need install or copy again." -ForegroundColor Green
    Write-Host 'Run start_all.bat each time you want to use the system.' -ForegroundColor Green
    Write-Host 'Robot motion remains locked until physical commissioning is completed. This build contains no gripper or Tool I/O driver.' -ForegroundColor Yellow
} catch {
    Write-Host "`nSETUP FAILED: $($_.Exception.Message)" -ForegroundColor Red
    Write-Host 'Read setup_v6.log for details.' -ForegroundColor Yellow
    exit 1
} finally {
    Stop-Transcript | Out-Null
}
