# AI VALIDATION ONLY: optional/removable simulated IMU/UART/ADC tests. Never uploads.
param([string]$CppCompiler='C:\msys64\mingw64\bin\g++.exe', [string]$FixturePath='')
$ErrorActionPreference='Stop'
$firmwareRoot=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot=Join-Path $firmwareRoot 'lib'
$benchRoot=Join-Path $firmwareRoot 'src\bench'
$jsonRoot=Join-Path $env:USERPROFILE '.platformio\packages\framework-espidf\components\json\cJSON'
$includes=@('-I',(Join-Path $PSScriptRoot 'bench_mocks'),'-I',$jsonRoot,'-I',$benchRoot)
Get-ChildItem -LiteralPath $libRoot -Directory | ForEach-Object {
    $src=Join-Path $_.FullName 'src'
    if(Test-Path -LiteralPath $src) { $includes+=@('-I',$src) }
}
$sources=@(
    (Join-Path $PSScriptRoot 'ai_imu_test.cpp'),
    (Join-Path $libRoot 'Imu\src\imu.cpp'),
    (Join-Path $libRoot 'Imu\src\internal\bno08x_uart.cpp'),
    (Join-Path $libRoot 'Communication\src\communication.cpp'),
    (Join-Path $libRoot 'Feedback\src\servo_feedback.cpp'),
    (Join-Path $libRoot 'ServoSupport\src\servo_calibration.cpp'),
    (Join-Path $libRoot 'ServoSupport\src\joint_mapping.cpp'),
    (Join-Path $libRoot 'Configuration\src\hardware_settings.cpp'),
    (Join-Path $libRoot 'Configuration\src\servo_configuration.cpp'),
    (Join-Path $libRoot 'Configuration\src\robot_geometry.cpp'),
    (Join-Path $libRoot 'Configuration\src\installed_endpoints.cpp'),
    (Join-Path $benchRoot 'imu_test\imu_test_app.cpp'),
    (Join-Path $jsonRoot 'cJSON.c')
)
$out=Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-IMU-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$binary=Join-Path $out 'imu.exe'
$savedPath=$env:PATH
try {
    $env:PATH=(Split-Path -Parent $CppCompiler)+';'+$savedPath
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $binary
    if($LASTEXITCODE -ne 0) { throw 'AI IMU build failed; see compiler output above.' }
    if($FixturePath) { & $binary $FixturePath } else { & $binary }
    if($LASTEXITCODE -ne 0) { throw 'AI IMU check failed; see named assertion above.' }
} finally { $env:PATH=$savedPath }
Write-Host "AI-only temporary build: $out"
