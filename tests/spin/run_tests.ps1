$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\spin'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_spin.exe'
$includes = @('tests/motor/stubs','Core/Lib','Core/Lib/motor','Core/Lib/debug','Core/Lib/key','Core/Lib/grayscale','Core/Lib/imu','Core/Lib/indicator','Core/Lib/chassis','Core/Lib/line_track','Core/Lib/heading_hold','Core/Lib/ac_test','Core/Lib/display','Core/Lib/task_app')
$flags = @('-std=c11','-O2','-Wall','-Wextra','-Werror','-DMOTOR_SPIN_TEST=1')
foreach ($dir in $includes) { $flags += '-I'; $flags += (Join-Path $repoRoot $dir) }
$sources = @('tests/spin/test_spin.c','Core/Lib/motor/motor.c','Core/Lib/debug/debug_serial.c','Core/Lib/chassis/chassis.c','Core/Lib/line_track/line_track.c','Core/Lib/heading_hold/heading_hold.c','Core/Lib/ac_test/ac_test.c') | ForEach-Object { Join-Path $repoRoot $_ }
& gcc @flags @sources -o $testExe
if ($LASTEXITCODE -ne 0) { throw 'SpinTest compile failed' }
& $testExe (Join-Path $testBuild 'replay.log')
if ($LASTEXITCODE -ne 0) { throw 'SpinTest failed' }
& python (Join-Path $PSScriptRoot 'test_capture.py')
if ($LASTEXITCODE -ne 0) { throw 'Spin capture parser tests failed' }
& python (Join-Path $repoRoot 'tools/spin_capture.py') --input (Join-Path $testBuild 'replay.log') --out (Join-Path $testBuild 'replayed.csv')
if ($LASTEXITCODE -ne 0) { throw 'Spin replay extraction failed' }
