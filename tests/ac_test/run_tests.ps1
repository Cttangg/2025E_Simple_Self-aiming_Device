$ErrorActionPreference = 'Stop'
$acRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$acBuild = Join-Path $acRoot 'build\tests\ac_test'
New-Item -ItemType Directory -Force -Path $acBuild | Out-Null
$acExe = Join-Path $acBuild 'test_ac_test.exe'
$acFlags = @('-std=c11', '-O2', '-Wall', '-Wextra', '-Werror')
foreach ($acDir in @('tests/line_track/stubs','Core/Lib','Core/Lib/ac_test','Core/Lib/chassis','Core/Lib/heading_hold','Core/Lib/line_track','Core/Lib/imu','Core/Lib/motor','Core/Lib/grayscale','Core/Lib/debug','Core/Lib/display','Core/Lib/task_app','Core/Lib/key','Core/Lib/indicator')) {
  $acFlags += '-I'
  $acFlags += (Join-Path $acRoot $acDir)
}
$acSources = @('tests/ac_test/test_ac_test.c','Core/Lib/ac_test/ac_test.c','Core/Lib/chassis/chassis.c','Core/Lib/heading_hold/heading_hold.c','Core/Lib/line_track/line_track.c','Core/Lib/debug/debug_serial.c') | ForEach-Object { Join-Path $acRoot $_ }
& gcc @acFlags @acSources -o $acExe
if ($LASTEXITCODE -ne 0) { throw 'AC test compilation failed' }
& $acExe
if ($LASTEXITCODE -ne 0) { throw 'AC tests failed' }
& python (Join-Path $PSScriptRoot 'test_hstep_capture.py')
if ($LASTEXITCODE -ne 0) { throw 'Heading step capture tests failed' }
