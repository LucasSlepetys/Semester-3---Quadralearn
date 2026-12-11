# AI VALIDATION ONLY: optional/removable IK and frame tests, not a robot bench.
# Builds a desktop executable in a temporary directory. Never uploads or uses PWM.
param([string]$CppCompiler = 'C:\msys64\mingw64\bin\g++.exe')
$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $CppCompiler -PathType Leaf)) { throw "Compiler not found: $CppCompiler" }
$firmwareRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot = Join-Path $firmwareRoot 'lib'
$includes = @()
foreach ($module in @('Kinematics', 'RobotTypes', 'Configuration')) {
    $includes += @('-I', (Join-Path $libRoot "$module\src"))
}
$sources = @(
    (Join-Path $PSScriptRoot 'ai_kinematics_test.cpp'),
    (Join-Path $libRoot 'Kinematics\src\coordinate_transform.cpp'),
    (Join-Path $libRoot 'Kinematics\src\inverse_kinematics.cpp'),
    (Join-Path $libRoot 'Kinematics\src\forward_kinematics.cpp'),
    (Join-Path $libRoot 'Configuration\src\robot_geometry.cpp')
)
$out = Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-IK-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$binary = Join-Path $out 'kinematics.exe'
$savedPath = $env:PATH
try {
    # Prefer the compiler's runtime DLLs over an active Conda environment.
    $env:PATH = (Split-Path -Parent $CppCompiler) + ';' + $savedPath
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI IK/transform build failed; see compiler output above.' }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI IK/transform checks failed; see named assertion above.' }
} finally { $env:PATH = $savedPath }
Write-Host "AI-only temporary build: $out"
