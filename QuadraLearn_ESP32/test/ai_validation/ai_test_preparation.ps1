# AI VALIDATION ONLY: optional/removable simulated preparation and protocol checks.
# No upload, serial connection or physical PWM. Uses installed calibration/geometry.
param([string]$CppCompiler='C:\msys64\mingw64\bin\g++.exe', [string]$FixturePath='', [string]$AttitudeFixturePath='', [string]$SupportFixturePath='')
$ErrorActionPreference='Stop'
$firmwareRoot=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot=Join-Path $firmwareRoot 'lib'
$jsonRoot=Join-Path $env:USERPROFILE '.platformio\packages\framework-espidf\components\json\cJSON'
$includes=@('-I',(Join-Path $PSScriptRoot 'bench_mocks'),'-I',$jsonRoot)
Get-ChildItem -LiteralPath $libRoot -Directory | ForEach-Object {
    $src=Join-Path $_.FullName 'src'
    if(Test-Path -LiteralPath $src) { $includes+=@('-I',$src) }
}
$sources=@((Join-Path $PSScriptRoot 'ai_preparation_test.cpp'))
foreach($name in @('Locomotion\src\locomotion.cpp','Locomotion\src\internal\standing_posture.cpp',
    'Locomotion\src\internal\posture_controller.cpp','Locomotion\src\internal\attitude_correction.cpp',
    'Locomotion\src\internal\crawl_plan.cpp','Locomotion\src\internal\crawl_controller.cpp',
    'Locomotion\src\internal\trot_controller.cpp',
    'Locomotion\src\internal\support_shift.cpp','Locomotion\src\internal\support_step.cpp',
    'Communication\src\communication.cpp','Communication\src\request_router.cpp',
    'Communication\src\internal\locomotion_protocol.cpp','Communication\src\internal\sensor_protocol.cpp',
    'Communication\src\protocol_reply.cpp','Kinematics\src\coordinate_transform.cpp',
    'Kinematics\src\inverse_kinematics.cpp','Kinematics\src\forward_kinematics.cpp',
    'ServoSupport\src\servo_calibration.cpp','ServoSupport\src\joint_mapping.cpp',
    'Configuration\src\servo_configuration.cpp','Configuration\src\robot_geometry.cpp',
    'Configuration\src\installed_endpoints.cpp','Configuration\src\locomotion_settings.cpp',
    'Configuration\src\communication_settings.cpp')) { $sources+=Join-Path $libRoot $name }
$sources+=Join-Path $jsonRoot 'cJSON.c'
$sources+=Join-Path $PSScriptRoot 'ai_router_stubs.cpp'
$out=Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-Preparation-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$binary=Join-Path $out 'preparation.exe'
$sensorStubs=Join-Path $PSScriptRoot 'ai_sensor_snapshot_stubs.cpp'
$savedPath=$env:PATH
try {
    $env:PATH=(Split-Path -Parent $CppCompiler)+';'+$savedPath
    $supportSources=@((Join-Path $PSScriptRoot 'ai_support_step_test.cpp'))+$sources[1..($sources.Length-1)]
    $supportSources+=Join-Path $firmwareRoot 'src\bench\support_step\support_step_app.cpp'
    $supportBinary=Join-Path $out 'support_step.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DAI_TEST_NONZERO_PD' @includes @supportSources $sensorStubs '-o' $supportBinary
    if($LASTEXITCODE -ne 0) { throw 'AI support-step build failed.' }
    foreach($case in @('geometry','sequence','recovery','reject','stale','tuning_wire','shared','wire')) {
        & $supportBinary $case $SupportFixturePath
        if($LASTEXITCODE -ne 0) { throw "AI support-step test failed: $case" }
    }
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources $sensorStubs '-o' $binary
    if($LASTEXITCODE -ne 0) { throw 'AI preparation build failed; see compiler output above.' }
    foreach($case in @('math','lifecycle','faults','protocol','invalid_config')) {
        & $binary $case $FixturePath
        if($LASTEXITCODE -ne 0) { throw "AI preparation test failed: $case" }
    }
    $groundedSources=@((Join-Path $PSScriptRoot 'ai_grounded_posture_test.cpp'))+$sources[1..($sources.Length-1)]
    $groundedBinary=Join-Path $out 'grounded_posture.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @groundedSources $sensorStubs '-o' $groundedBinary
    if($LASTEXITCODE -ne 0) { throw 'AI grounded posture build failed.' }
    foreach($case in @('geometry','recovery','faults','wire')) {
        & $groundedBinary $case
        if($LASTEXITCODE -ne 0) { throw "AI grounded posture test failed: $case" }
    }
    $attitudeSources=@((Join-Path $PSScriptRoot 'ai_attitude_test.cpp'))+$sources[1..($sources.Length-1)]
    $attitudeBinary=Join-Path $out 'attitude.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DAI_TEST_NONZERO_PD' @includes @attitudeSources $sensorStubs '-o' $attitudeBinary
    if($LASTEXITCODE -ne 0) { throw 'AI attitude build failed.' }
    foreach($case in @('math','inputs','continuous','stale','invalid','link_timing','rates_limits','corrected_limits')) {
        & $attitudeBinary $case $AttitudeFixturePath
        if($LASTEXITCODE -ne 0) { throw "AI attitude test failed: $case" }
    }
    $sensorSources=@((Join-Path $PSScriptRoot 'ai_sensor_protocol_test.cpp'))+$sources[1..($sources.Length-1)]
    $sensorBinary=Join-Path $out 'sensor_protocol.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sensorSources '-o' $sensorBinary
    if($LASTEXITCODE -ne 0) { throw 'AI sensor protocol build failed.' }
    & $sensorBinary
    if($LASTEXITCODE -ne 0) { throw 'AI sensor protocol checks failed.' }
    #Exercise the actual application and PWM service, using existing fake hardware.
    $appIncludes=$includes+@('-I',(Join-Path $PSScriptRoot 'pwm_mocks'),'-I',(Join-Path $firmwareRoot 'src\bench'))
    $appSources=@((Join-Path $PSScriptRoot 'ai_robot_application_test.cpp'))+$sources[1..($sources.Length-1)]
    foreach($name in @('ServoOutput\src\servo_output.cpp','ServoOutput\src\internal\servo_pwm.cpp',
        'Feedback\src\servo_feedback.cpp','Configuration\src\hardware_settings.cpp')) {
        $appSources+=Join-Path $libRoot $name
    }
    $appSources+=Join-Path $firmwareRoot 'src\bench\servo_test\servo_test_app.cpp'
    $appSources+=Join-Path $firmwareRoot 'src\robot\robot_runtime.cpp'
    $appSources+=Join-Path $firmwareRoot 'src\robot\team.cpp'
    $appSources+=@(Get-ChildItem (Join-Path $libRoot 'Odometry\src') -Filter '*.cpp' -Recurse | Select-Object -ExpandProperty FullName)

    $appBinary=Join-Path $out 'robot_application.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @appIncludes @appSources '-o' $appBinary
    if($LASTEXITCODE -ne 0) { throw 'AI application build failed; see compiler output above.' }
    & $appBinary
    if($LASTEXITCODE -ne 0) { throw 'AI normal application checks failed.' }
    $trotAppBinary=Join-Path $out 'trot_application.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DAI_TROT_RUNTIME' @appIncludes @appSources '-o' $trotAppBinary
    if($LASTEXITCODE -ne 0) { throw 'Trot application build failed.' }
    & $trotAppBinary
    if($LASTEXITCODE -ne 0) { throw 'Trot application test failed.' }
    $trialAppSources=$appSources+@((Join-Path $firmwareRoot 'src\bench\support_step\support_step_app.cpp'))
    $trialAppBinary=Join-Path $out 'support_application.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DQUADRALEARN_SUPPORT_STEP' @appIncludes @trialAppSources '-o' $trialAppBinary
    if($LASTEXITCODE -ne 0) { throw 'AI trial application build failed.' }
    & $trialAppBinary
    if($LASTEXITCODE -ne 0) { throw 'AI trial application checks failed.' }
    $crawlAppSources=$appSources+@((Join-Path $firmwareRoot 'src\bench\crawl_test\crawl_test_app.cpp'))
    $crawlAppBinary=Join-Path $out 'crawl_application.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-DQUADRALEARN_CRAWL_TEST' @appIncludes @crawlAppSources '-o' $crawlAppBinary
    if($LASTEXITCODE -ne 0) { throw 'AI crawl application build failed.' }
    & $crawlAppBinary
    if($LASTEXITCODE -ne 0) { throw 'AI crawl application checks failed.' }
} finally { $env:PATH=$savedPath }
Write-Host "AI-only temporary build: $out"
