$ErrorActionPreference = 'Stop'
$displayRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$displayBuild = Join-Path $displayRoot 'build\tests\display'
New-Item -ItemType Directory -Path $displayBuild -Force | Out-Null
$displayExe = Join-Path $displayBuild 'test_display.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror `
  -I (Join-Path $displayRoot 'tests\line_track\stubs') `
  -I (Join-Path $displayRoot 'Core\Lib\display') `
  -I (Join-Path $displayRoot 'Core\Lib\task_app') `
  -I (Join-Path $displayRoot 'Core\Lib\oled') `
  -I (Join-Path $displayRoot 'Core\Lib\imu') `
  -I (Join-Path $displayRoot 'Core\Lib\key') `
  (Join-Path $PSScriptRoot 'test_display.c') `
  (Join-Path $displayRoot 'Core\Lib\display\display.c') `
  -o $displayExe
if ($LASTEXITCODE -ne 0) { throw 'Display compilation failed' }
& $displayExe
if ($LASTEXITCODE -ne 0) { throw 'Display tests failed' }
