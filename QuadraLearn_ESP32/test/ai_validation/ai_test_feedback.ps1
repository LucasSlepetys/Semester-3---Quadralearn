# AI VALIDATION ONLY. Optional, removable; not a user calibration/bench program.
# Checks ADC scheduling, tables and unavailable mappings; mapped q has its own test.
# It does not open serial ports, upload firmware or move servos.
param([string]$CppCompiler = '')
$ErrorActionPreference = 'Stop'
$firmwareRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $CppCompiler) {
    $found = Get-Command g++.exe -ErrorAction SilentlyContinue
    $CppCompiler = if ($found) { $found.Source } else { 'C:\msys64\mingw64\bin\g++.exe' }
}
if (-not (Test-Path -LiteralPath $CppCompiler)) { throw 'Set -CppCompiler to a working g++.exe.' }
$libraryRoot = Join-Path $firmwareRoot 'lib'
$includeDirs = @(Get-ChildItem -LiteralPath $libraryRoot -Directory | ForEach-Object {
    $candidate = Join-Path $_.FullName 'src'
    if (Test-Path -LiteralPath $candidate) { $candidate }
})
$includes = @($includeDirs | ForEach-Object { '-I'; $_ })
$sources = @(
    (Join-Path $PSScriptRoot 'ai_feedback_test.cpp'),
    (Join-Path $libraryRoot 'Feedback\src\servo_feedback.cpp'),
    (Join-Path $libraryRoot 'ServoSupport\src\servo_calibration.cpp'),
    (Join-Path $libraryRoot 'Configuration\src\servo_configuration.cpp'),
    (Join-Path $libraryRoot 'Configuration\src\hardware_settings.cpp'),
    (Join-Path $libraryRoot 'Configuration\src\installed_endpoints.cpp'),
    (Join-Path $libraryRoot 'Configuration\src\robot_geometry.cpp'),
    (Join-Path $libraryRoot 'ServoSupport\src\joint_mapping.cpp')
)
$testBuild = Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-Feedback-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $testBuild | Out-Null
$savedPath = $env:PATH
try {
    # Compiler DLLs take priority over Conda's DLLs.
    $env:PATH = (Split-Path -Parent $CppCompiler) + ';' + $savedPath
    $binary = Join-Path $testBuild 'feedback.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI Feedback test compilation failed; see compiler output above.' }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw 'AI Feedback behaviour check failed; see the named assertion above.' }
} finally {
    $env:PATH = $savedPath
}
Write-Host "AI-only build files: $testBuild"
