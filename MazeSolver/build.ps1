param(
  [string]$action = "build",
  [string]$env = "megaatmega2560",
  [string]$port = ""
)

Set-StrictMode -Version Latest
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Push-Location $root

function RunPlatformio {
  param($args)
  $pioCmd = "pio"
  $exists = (Get-Command $pioCmd -ErrorAction SilentlyContinue) -ne $null
  if ($exists) {
    & $pioCmd $args
  } else {
    python -m platformio $args
  }
}

switch ($action.ToLower()) {
  'clean' { RunPlatformio "run -e $env -t clean"; exit $LASTEXITCODE }
  'build' { RunPlatformio "run -e $env"; exit $LASTEXITCODE }
  'upload' {
    if ($port -ne "") {
      RunPlatformio "run -e $env -t upload --upload-port $port"
    } else {
      RunPlatformio "run -e $env -t upload"
    }
    exit $LASTEXITCODE
  }
  default { Write-Host "Usage: .\\build.ps1 [build|clean|upload] [-env name] [-port COMx]"; exit 1 }
}

Pop-Location
