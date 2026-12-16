$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$buildDir = Join-Path $repoRoot 'build\tests\square_track'
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null
$exe = Join-Path $buildDir 'test_square_track.exe'
$flags = @('-std=c11', '-O2', '-Wall', '-Wextra', '-Werror')
foreach ($dir in @('tests/line_track/stubs', 'Core/Lib/square_track', 'Core/Lib/line_track', 'Core/Lib/chassis', 'Core/Lib/grayscale', 'Core/Lib/motor')) {
  $flags += '-I'
  $flags += (Join-Path $repoRoot $dir)
}
$sources = @(
  'tests/square_track/test_square_track.c',
  'Core/Lib/square_track/square_track.c',
  'Core/Lib/line_track/line_track.c',
  'Core/Lib/chassis/chassis.c'
) | ForEach-Object { Join-Path $repoRoot $_ }
& gcc @flags @sources -o $exe
if ($LASTEXITCODE -ne 0) { throw 'square_track host test compile failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'square_track host test failed' }
