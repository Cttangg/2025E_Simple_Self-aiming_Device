$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$taskBuild = Join-Path $taskRoot 'build\tests\task_app'
New-Item -ItemType Directory -Force -Path $taskBuild | Out-Null
$taskExe = Join-Path $taskBuild 'test_task_app.exe'
$taskFlags = @('-std=c11', '-O2', '-Wall', '-Wextra', '-Werror')
foreach ($taskDir in @('tests/line_track/stubs','Core/Lib/task_app','Core/Lib/key','Core/Lib/display','Core/Lib/imu','Core/Lib/ac_test','Core/Lib/chassis','Core/Lib/motor','Core/Lib/heading_hold','Core/Lib/indicator','Core/Lib/line_track','Core/Lib/grayscale')) {
  $taskFlags += '-I'
  $taskFlags += (Join-Path $taskRoot $taskDir)
}
& gcc @taskFlags (Join-Path $PSScriptRoot 'test_task_app.c') (Join-Path $taskRoot 'Core/Lib/task_app/task_app.c') -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Task app compilation failed' }
& $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Task app tests failed' }
$q1Exe = Join-Path $taskBuild 'test_question1.exe'
$q1Sources = @('tests/task_app/test_question1.c','Core/Lib/task_app/task_app.c','Core/Lib/task_app/questions.c','Core/Lib/heading_hold/heading_hold.c','Core/Lib/chassis/chassis.c','Core/Lib/line_track/line_track.c') | ForEach-Object { Join-Path $taskRoot $_ }
& gcc @taskFlags @q1Sources -o $q1Exe
if ($LASTEXITCODE -ne 0) { throw 'Q1 compilation failed' }
& $q1Exe
if ($LASTEXITCODE -ne 0) { throw 'Q1 tests failed' }
