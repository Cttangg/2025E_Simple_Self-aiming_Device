$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\motor'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_motor.exe'
# 原有阶跃回归明确关闭启动斜坡；下面另用默认启用路径验证起步与前馈。
& gcc -std=c11 -O2 -Wall -Wextra -Werror -DMOTOR_STARTUP_ENABLE=0 -I (Join-Path $PSScriptRoot 'stubs') -I (Join-Path $repoRoot 'Core\Lib\motor') (Join-Path $PSScriptRoot 'test_motor.c') (Join-Path $repoRoot 'Core\Lib\motor\motor.c') -o $testExe
if ($LASTEXITCODE -ne 0) { throw '电机主机测试编译失败' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw '电机主机测试失败' }
foreach ($startupEnabled in @(0, 1)) {
  $startupExe = Join-Path $testBuild "test_startup_$startupEnabled.exe"
  & gcc -std=c11 -O2 -Wall -Wextra -Werror "-DMOTOR_STARTUP_ENABLE=$startupEnabled" `
    -I (Join-Path $PSScriptRoot 'stubs') -I (Join-Path $repoRoot 'Core\Lib\motor') `
    (Join-Path $PSScriptRoot 'test_startup.c') (Join-Path $repoRoot 'Core\Lib\motor\motor.c') -o $startupExe
  if ($LASTEXITCODE -ne 0) { throw 'Startup comparison compilation failed' }
  & $startupExe (Join-Path $testBuild "startup_$startupEnabled.csv")
  if ($LASTEXITCODE -ne 0) { throw 'Startup comparison failed' }
}
