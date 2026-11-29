param(
    [string]$Assets = $PSScriptRoot,
    [string]$Trace = (Join-Path ([IO.Path]::GetTempPath()) ("monza-ppo-" + (Get-Date -Format "yyyyMMdd-HHmmss") + ".jsonl"))
)

$ErrorActionPreference = 'Stop'
$Assets = (Resolve-Path -LiteralPath $Assets).Path
$trial = Join-Path $PSScriptRoot 'roarsim_research/trials/monza-ppo'
$python = Join-Path $Assets 'windows-python/python.exe'
$monza = Join-Path $Assets 'Monza'
$exe = Join-Path $monza 'CarlaUE4/Binaries/Win64/CarlaUE4.exe'
$required = @($python, $exe,
    (Join-Path $Assets 'ROAR_PY/roar_py_core'),
    (Join-Path $Assets 'ROAR_PY/roar_py_carla'),
    (Join-Path $Assets 'ROAR_Competition/competition_code/infrastructure.py'))
foreach ($path in $required) {
    if (-not (Test-Path -LiteralPath $path)) {
        throw "Missing $path. Copy Monza, windows-python, ROAR_PY and ROAR_Competition from the working Monza setup, or pass -Assets to their parent folder."
    }
}

function Test-LocalPort([int]$Port) {
    $client = [Net.Sockets.TcpClient]::new()
    try {
        $attempt = $client.ConnectAsync('127.0.0.1', $Port)
        return ($attempt.Wait(250) -and $client.Connected)
    } catch {
        return $false
    } finally {
        $client.Dispose()
    }
}

$dockerOS = docker info --format '{{.OSType}}'
if ($LASTEXITCODE -ne 0 -or $dockerOS -ne 'linux') {
    throw 'Start Docker Desktop in Linux containers mode.'
}
if (Test-LocalPort 8766) { throw 'Port 8766 is already in use. Stop the other shadow process first.' }

$server = $null
$shadow = $null
Push-Location -LiteralPath $PSScriptRoot
try {
    docker build --platform linux/amd64 -f RoarSim/Dockerfile -t roarsim-monza-trial .
    if ($LASTEXITCODE -ne 0) { throw 'RoarSim Docker build failed.' }

    if (-not (Test-LocalPort 2000)) {
        $server = Start-Process -FilePath $exe -WorkingDirectory $monza -ArgumentList '-nullrhi', '-nosound', '-windowed' -PassThru
        for ($i = 0; $i -lt 120 -and -not (Test-LocalPort 2000); $i++) {
            if ($server.HasExited) { throw 'Official Monza exited during startup.' }
            Start-Sleep -Seconds 1
        }
        if (-not (Test-LocalPort 2000)) { throw 'Official Monza did not open port 2000.' }
    }

    $shadow = docker run -d --rm --platform linux/amd64 -p 127.0.0.1:8766:8766 -e OPENBLAS_NUM_THREADS=1 --mount "type=bind,source=$trial,target=/trial,readonly" roarsim-monza-trial python3 -u /trial/shadow.py
    if ($LASTEXITCODE -ne 0) { throw 'Could not start the RoarSim shadow.' }
    for ($i = 0; $i -lt 50 -and -not (Test-LocalPort 8766); $i++) {
        Start-Sleep -Milliseconds 200
    }
    if (-not (Test-LocalPort 8766)) {
        docker logs $shadow
        throw 'RoarSim shadow did not open port 8766.'
    }
    docker logs $shadow
    $env:OPENBLAS_NUM_THREADS = '1'
    $env:OMP_NUM_THREADS = '1'
    Write-Host "Trace: $Trace"
    & $python -u (Join-Path $trial 'windows_entry.py') $Assets $Trace
    if ($LASTEXITCODE -ne 0) { throw 'The official Monza evaluation process failed.' }
} finally {
    if ($shadow) { docker stop $shadow | Out-Null }
    if ($server -and -not $server.HasExited) { Stop-Process -Id $server.Id -ErrorAction SilentlyContinue }
    Pop-Location
}
