$ErrorActionPreference='Stop'
$projectRoot=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
& (Join-Path $PSScriptRoot 'Run-MotorTests.ps1')
$testRoot=Join-Path $PSScriptRoot 'motor_tests'
$gcc='C:\Program Files\GNU Octave\Octave-11.3.0\mingw64\bin\gcc.exe'
$env:PATH=(Split-Path $gcc -Parent)+';'+$env:PATH
$sources=@((Join-Path $testRoot 'test_debug.c'))
foreach($name in @('motor_speed','motor_control','motor_port','motor_protocol','motor_debug','motor_pid','dual_motor')) {
  $sources+=Join-Path $projectRoot "Core\Src\$name.c"
}
$common=@('-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-parameter','-O2',('-I'+$testRoot),('-I'+(Join-Path $projectRoot 'Core\Inc')),('-I'+(Join-Path $projectRoot 'USB_DEVICE\App')))
$exe=Join-Path $testRoot 'debug.exe'
& $gcc @common @sources '-o' $exe
if($LASTEXITCODE -ne 0) {throw 'DEBUG test compile failed'}
& $exe | Tee-Object -FilePath (Join-Path $projectRoot 'Test_DebugMode.log')
if($LASTEXITCODE -ne 0) {throw 'DEBUG tests failed'}
