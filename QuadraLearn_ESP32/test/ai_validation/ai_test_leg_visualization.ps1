# AI VALIDATION ONLY: optional/removable FK and fake-ADC/UART checks. Never uploads.
param([string]$CppCompiler = 'C:\msys64\mingw64\bin\g++.exe', [string]$FixturePath = '')
$ErrorActionPreference = 'Stop'
$firmwareRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot = Join-Path $firmwareRoot 'lib'
$benchRoot = Join-Path $firmwareRoot 'src\bench'
$jsonRoot = Join-Path $env:USERPROFILE '.platformio\packages\framework-espidf\components\json\cJSON'
$includes = @('-I', (Join-Path $PSScriptRoot 'bench_mocks'), '-I', $jsonRoot)
Get-ChildItem -LiteralPath $libRoot -Directory | ForEach-Object {
    $src = Join-Path $_.FullName 'src'
    if (Test-Path -LiteralPath $src) { $includes += @('-I', $src) }
}
$shared = @((Join-Path $libRoot 'Kinematics\src\forward_kinematics.cpp'), (Join-Path $libRoot 'Configuration\src\robot_geometry.cpp'))
$out = Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-FK-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$savedPath = $env:PATH
try {
    $env:PATH = (Split-Path -Parent $CppCompiler) + ';' + $savedPath
    $binary = Join-Path $out 'fk.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes (Join-Path $PSScriptRoot 'ai_forward_kinematics_test.cpp') @shared '-o' $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI FK build failed; see compiler output above.' }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI FK check failed; see named assertion above.' }
    $sources = @(
        (Join-Path $PSScriptRoot 'ai_leg_visualization_test.cpp'), (Join-Path $benchRoot 'main.cpp'),
        (Join-Path $benchRoot 'leg_visualization\leg_visualization_app.cpp'),
        (Join-Path $libRoot 'Communication\src\communication.cpp'),
        (Join-Path $libRoot 'Feedback\src\servo_feedback.cpp'),
        (Join-Path $libRoot 'ServoSupport\src\servo_calibration.cpp'),
        (Join-Path $libRoot 'ServoSupport\src\joint_mapping.cpp'),
        (Join-Path $libRoot 'Configuration\src\servo_configuration.cpp'),
        (Join-Path $libRoot 'Configuration\src\hardware_settings.cpp'),
        (Join-Path $libRoot 'Configuration\src\installed_endpoints.cpp'),
        (Join-Path $jsonRoot 'cJSON.c')
    )
    $binary = Join-Path $out 'visualization.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DQUADRALEARN_LEG_VISUALIZATION' @includes @sources @shared '-o' $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI visualization build failed; see compiler output above.' }
    if ($FixturePath) { & $binary $FixturePath } else { & $binary }
    if ($LASTEXITCODE -ne 0) { throw 'AI visualization check failed; see named assertion above.' }
} finally { $env:PATH = $savedPath }
Write-Host "AI-only temporary build: $out"
