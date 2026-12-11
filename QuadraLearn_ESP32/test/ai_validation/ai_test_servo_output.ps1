# AI VALIDATION ONLY: optional/removable simulated output and bench tests. Never uploads.
param([string]$CppCompiler='C:\msys64\mingw64\bin\g++.exe', [string]$FixturePath='')
$ErrorActionPreference='Stop'
$firmwareRoot=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot=Join-Path $firmwareRoot 'lib'
$benchRoot=Join-Path $firmwareRoot 'src\bench'
$jsonRoot=Join-Path $env:USERPROFILE '.platformio\packages\framework-espidf\components\json\cJSON'
$includes=@('-I',(Join-Path $PSScriptRoot 'pwm_mocks'),'-I',(Join-Path $PSScriptRoot 'bench_mocks'),'-I',$jsonRoot,'-I',$benchRoot)
Get-ChildItem -LiteralPath $libRoot -Directory | ForEach-Object {
    $src=Join-Path $_.FullName 'src'
    if(Test-Path -LiteralPath $src) { $includes+=@('-I',$src) }
}
$sources=@((Join-Path $PSScriptRoot 'ai_servo_output_test.cpp'))
foreach($name in @('ServoOutput\src\servo_output.cpp','ServoOutput\src\internal\servo_pwm.cpp',
    'Communication\src\communication.cpp','Feedback\src\servo_feedback.cpp','ServoSupport\src\servo_calibration.cpp',
    'ServoSupport\src\joint_mapping.cpp','Configuration\src\hardware_settings.cpp',
    'Configuration\src\servo_configuration.cpp','Configuration\src\robot_geometry.cpp','Configuration\src\installed_endpoints.cpp')) {
    $sources+=Join-Path $libRoot $name
}
$sources+=(Join-Path $benchRoot 'servo_test\servo_test_app.cpp'),(Join-Path $jsonRoot 'cJSON.c')
$out=Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-ServoOutput-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$binary=Join-Path $out 'servo_output.exe'
$savedPath=$env:PATH
try {
    $env:PATH=(Split-Path -Parent $CppCompiler)+';'+$savedPath
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $binary
    if($LASTEXITCODE -ne 0) { throw 'AI output build failed; see compiler output above.' }
    & $binary 'output'
    if($LASTEXITCODE -ne 0) { throw 'AI output test failed; see named assertion above.' }
    & $binary 'bench' $FixturePath
    if($LASTEXITCODE -ne 0) { throw 'AI bench test failed; see named assertion above.' }
    & $binary 'offsets'
    if($LASTEXITCODE -ne 0) { throw 'AI S14 offsets test failed; see named assertion above.' }
} finally { $env:PATH=$savedPath }
Write-Host "AI-only temporary build: $out"
