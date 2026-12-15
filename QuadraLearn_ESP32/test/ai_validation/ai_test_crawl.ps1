# AI VALIDATION ONLY: repeating crawl, stop, return and test-adapter checks.
# No upload, serial connection or physical PWM. Uses installed calibration/geometry.
param([string]$CppCompiler='C:\msys64\mingw64\bin\g++.exe', [string]$FixturePath='', [string]$SpeedResultsPath='', [switch]$SkipHistoricalSpeedSweep)
$ErrorActionPreference='Stop'
$firmwareRoot=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libRoot=Join-Path $firmwareRoot 'lib'
$jsonRoot=Join-Path $env:USERPROFILE '.platformio\packages\framework-espidf\components\json\cJSON'
$includes=@('-I',(Join-Path $PSScriptRoot 'bench_mocks'),'-I',$jsonRoot)
Get-ChildItem -LiteralPath $libRoot -Directory | ForEach-Object {
    $src=Join-Path $_.FullName 'src'
    if(Test-Path -LiteralPath $src) { $includes+=@('-I',$src) }
}
$sources=@((Join-Path $PSScriptRoot 'ai_crawl_test.cpp'))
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
$sources+=Join-Path $PSScriptRoot 'ai_sensor_snapshot_stubs.cpp'
$out=Join-Path ([System.IO.Path]::GetTempPath()) ('QuadraLearn-AI-Crawl-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
$binary=Join-Path $out 'crawl.exe'
$savedPath=$env:PATH
try {
    $env:PATH=(Split-Path -Parent $CppCompiler)+';'+$savedPath
    $sources+=Join-Path $firmwareRoot 'src\bench\crawl_test\crawl_test_app.cpp'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $binary
    if($LASTEXITCODE -ne 0) { throw 'AI crawl build failed.' }
    foreach($case in @('cycles','backward','turn','combined','pause','fault','commands','margin','adapter','adapter_zero','adapter_partial','preset')) {
        & $binary $case $FixturePath
        if($LASTEXITCODE -ne 0) { throw "AI crawl failed: $case" }
    }
    foreach($phase in @(2,3,4,5,6)) {
        & $binary 'stop' $phase
        if($LASTEXITCODE -ne 0) { throw "AI crawl stop failed: $phase" }
    }
    $sources[0]=Join-Path $PSScriptRoot 'ai_trot_test.cpp'
    $trot=Join-Path $out 'trot.exe'
    & $CppCompiler '-std=c++11' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $trot
    if($LASTEXITCODE -ne 0) { throw 'Trot test build failed.' }
    foreach($case in @('profile 0.12 0','profile -0.12 0','profile 0 0.18','profile 0 -0.18',
        'turnpause','turn 0 1','turn 0 -1','turn 1 1','turn 1 -1','turn -1 1','turn -1 -1',
        'profile 0.12 0.18','profile -0.12 -0.18','profile 0.03 0','profile 0.12 0 20000',
        'crawl 0.015 0','crawl 0 0.06','pause','reverse','retime','link','gap','ack','unsafe',
        'tilt','jam','timeout','stress','fullturn','fullreverse')) {
        $caseArgs=$case.Split(' ')
        & $trot @caseArgs
        if($LASTEXITCODE -ne 0) { throw "Trot failed: $case" }
    }
    foreach($offset in 0..15) {
        & $trot 'stop' ($offset*10)
        if($LASTEXITCODE -ne 0) { throw "Trot stop failed: $offset" }
    }
    # Both directions, one STOP per 20 ms frame across the 600 ms turn cycle.
    foreach($sign in @(-1,1)) {
        foreach($offset in 0..29) {
            & $trot 'turnstop' $sign ($offset*10)
            if($LASTEXITCODE -ne 0) { throw "Trot pivot STOP failed: $sign at $offset" }
        }
    }
    Write-Host "Crawl and trot controller checks passed with the installed endpoints."
    # The historical speed experiment assumes a specific 160 mm reach envelope.
    if($SkipHistoricalSpeedSweep) { return }
    $sources[0]=Join-Path $PSScriptRoot 'ai_crawl_speed_test.cpp'
    $speedBinary=Join-Path $out 'crawl_speed.exe'
    & $CppCompiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' @includes @sources '-o' $speedBinary
    if($LASTEXITCODE -ne 0) { throw 'AI crawl speed build failed.' }
    $speedResults=@()
    foreach($height in @(150,160)) {
        foreach($factor in @(6,8,10)) {
            $row=& $speedBinary $height 25 $factor 240 20
            if($LASTEXITCODE -ne 0) { throw "AI speed case failed: $height mm, $factor times" }
            $speedResults+=$row | ConvertFrom-Json
        }
    }
    $row=& $speedBinary 160 30 8 240 20
    if($LASTEXITCODE -ne 0) { throw 'AI reported reach-fault regression failed.' }
    $speedResults+=$row | ConvertFrom-Json
    foreach($factor in @(8,10)) {
        foreach($stride in @(50,-50)) {
            $row=& $speedBinary 150 25 $factor 240 20 $stride
            if($LASTEXITCODE -ne 0) { throw 'AI longer-stride check failed.' }
            $record=$row | ConvertFrom-Json
            if($record.code -ne 'LOCO_OK' -or $record.steps -ne 12) { throw 'AI longer-stride path failed.' }
            $speedResults+=$record
        }
    }
    $speedResults | Select-Object height_mm,margin_mm,factor,code,first_cycle_s,peak_joint_deg_s | Format-Table
    if($SpeedResultsPath) { $speedResults | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $SpeedResultsPath }
} finally { $env:PATH=$savedPath }
Write-Host "AI-only temporary build: $out"
