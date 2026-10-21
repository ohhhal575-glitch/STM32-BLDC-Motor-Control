$ErrorActionPreference='Stop'
$projectRoot=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$testRoot=Join-Path $PSScriptRoot 'motor_tests'
$source=Get-Content -LiteralPath (Join-Path $projectRoot 'Core\Src\main.c') -Raw
$parts=foreach($region in @('PV','PFP','4')) {
  $match=[regex]::Match($source,('(?s)/\* USER CODE BEGIN '+$region+' \*/(.*?)/\* USER CODE END '+$region+' \*/'))
  if(-not $match.Success) {throw "Missing region $region"}
  $match.Groups[1].Value
}
[IO.File]::WriteAllText((Join-Path $testRoot 'main_speed_under_test.inc'),($parts -join "`n"))
$gcc='C:\Program Files\GNU Octave\Octave-11.3.0\mingw64\bin\gcc.exe'
$env:PATH=(Split-Path $gcc -Parent)+';'+$env:PATH
$sources=@((Join-Path $testRoot 'test_motor.c'))
foreach($name in @('motor_speed','motor_control','motor_port','motor_protocol','motor_debug','motor_pid','dual_motor')) {$sources+=Join-Path $projectRoot "Core\Src\$name.c"}
$common=@('-DMOTOR_DEBUG_MODE=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-parameter','-O2',('-I'+$testRoot),('-I'+(Join-Path $projectRoot 'Core\Inc')),('-I'+(Join-Path $projectRoot 'USB_DEVICE\App')))
$log=Join-Path $projectRoot 'Test_MotorControl.log'
'Real firmware host tests; HAL/USB mocked; hardware NOT tested' | Set-Content -LiteralPath $log
foreach($variant in @('locked','brake_low','brake_high','usb_hold')) {
  $defines=@()
  if($variant -ne 'locked') {$defines+=@('-DMOTOR_HW_VERIFIED=1',('-DMOTOR_BRK_ACTIVE_GPIO='+[int]($variant -eq 'brake_high')))}
  if($variant -eq 'usb_hold') {$defines+='-DMOTOR_USB_STOP_ON_LOSS=0'}
  $exe=Join-Path $testRoot "$variant.exe"
  & $gcc @common @defines @sources '-o' $exe
  if($LASTEXITCODE -ne 0) {throw "Compile failed $variant"}
  "VARIANT=$variant" | Tee-Object -FilePath $log -Append
  & $exe | Tee-Object -FilePath $log -Append
  if($LASTEXITCODE -ne 0) {throw "Tests failed $variant"}
}
$poleExe=Join-Path $testRoot 'pole_pairs_4.exe'
& $gcc @common '-DMOTOR_POLE_PAIRS=4' (Join-Path $testRoot 'test_poles.c') (Join-Path $projectRoot 'Core\Src\motor_speed.c') '-o' $poleExe
if($LASTEXITCODE -ne 0) {throw 'Pole-pair test compile failed'}
& $poleExe | Tee-Object -FilePath $log -Append
if($LASTEXITCODE -ne 0) {throw 'Pole-pair test failed'}
