$ErrorActionPreference='Stop'
$projectRoot=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$testRoot=Join-Path $PSScriptRoot 'dual_motor_tests'
$harnessRoot=Join-Path $PSScriptRoot 'motor_tests'
$source=Get-Content -LiteralPath (Join-Path $projectRoot 'Core\Src\main.c') -Raw
$parts=foreach($region in @('PV','PFP','4')) {
  $match=[regex]::Match($source,('(?s)/\* USER CODE BEGIN '+$region+' \*/(.*?)/\* USER CODE END '+$region+' \*/'))
  if(-not $match.Success) {throw "Missing region $region"}
  $match.Groups[1].Value
}
[IO.File]::WriteAllText((Join-Path $harnessRoot 'main_speed_under_test.inc'),($parts -join "`n"))
$gcc='C:\Program Files\GNU Octave\Octave-11.3.0\mingw64\bin\gcc.exe'
$env:PATH=(Split-Path $gcc -Parent)+';'+$env:PATH
$sources=@(
  (Join-Path $testRoot 'test_dual_motor.c'),
  (Join-Path $projectRoot 'Core\Src\dual_motor.c')
)
foreach($name in @('motor_speed','motor_control','motor_port','motor_protocol','motor_debug','motor_pid')) {
  $sources+=Join-Path $projectRoot "Core\Src\$name.c"
}
$common=@('-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-unused-parameter','-O2',
  ('-I'+$harnessRoot),('-I'+(Join-Path $projectRoot 'Core\Inc')),('-I'+(Join-Path $projectRoot 'USB_DEVICE\App')))
$m1=@('-DMOTOR_HW_VERIFIED=1','-DMOTOR_PID_PPR_VERIFIED=1',
  '-DMOTOR_PID_PWM_VERIFIED=1','-DMOTOR_PID_RANGE_VERIFIED=1',
  '-DMOTOR_PID_PWM_MIN=20','-DMOTOR_PID_PWM_MAX=90',
  '-DMOTOR_PID_RPM_MIN=100','-DMOTOR_PID_RPM_MAX=3000')
$m2=@('-DDUAL_MOTOR2_HW_VERIFIED=1','-DMOTOR2_PPR_VERIFIED=1',
  '-DMOTOR2_PWM_VERIFIED=1','-DMOTOR2_RANGE_VERIFIED=1',
  '-DMOTOR2_PWM_MIN=20','-DMOTOR2_PWM_MAX=90',
  '-DMOTOR2_RPM_MIN=100','-DMOTOR2_RPM_MAX=3000',
  '-DDUAL_M1_DIRECTION_VERIFIED=1','-DDUAL_M2_DIRECTION_VERIFIED=1')
$variants=@(
  @{Name='shipping_debug';Flags=@()},
  @{Name='shipping_normal';Flags=@('-DMOTOR_DEBUG_MODE=0')},
  @{Name='manual2_debug';Flags=@('-DMOTOR2_DEBUG_WIRING_VERIFIED=1')},
  @{Name='lock_ppr2';Flags=$m1+($m2 | Where-Object {$_ -notmatch 'MOTOR2_PPR_VERIFIED'})},
  @{Name='lock_range1';Flags=($m1 | Where-Object {$_ -notmatch 'MOTOR_PID_RANGE_VERIFIED'})+$m2},
  @{Name='lock_hw2';Flags=$m1+($m2 | Where-Object {$_ -notmatch 'DUAL_MOTOR2_HW_VERIFIED'})},
  @{Name='lock_direction2';Flags=$m1+($m2 | Where-Object {$_ -notmatch 'DUAL_M2_DIRECTION_VERIFIED'})},
  @{Name='sim_debug';Flags=$m1+$m2},
  @{Name='sim_normal';Flags=$m1+$m2+@('-DMOTOR_DEBUG_MODE=0')},
  @{Name='sim_rpm_diff';Flags=$m1+$m2+@('-DDUAL_RPM_DIFF_MONITOR=1')}
)
$log=Join-Path $projectRoot 'Test_DualMotor.log'
'Dual motor host tests; hardware is mocked and no motor is started' | Set-Content -LiteralPath $log
Push-Location $testRoot
try {
foreach($case in $variants) {
  $exe=Join-Path $testRoot ($case.Name+'.exe')
  & $gcc @common @($case.Flags) @sources '-lm' '-o' $exe
  if($LASTEXITCODE -ne 0){throw ('Dual motor compile failed '+$case.Name)}
  ('VARIANT='+$case.Name) | Tee-Object -FilePath $log -Append
  & $exe | Tee-Object -FilePath $log -Append
  if($LASTEXITCODE -ne 0){throw ('Dual motor tests failed '+$case.Name)}
  if(Test-Path -LiteralPath 'dual_model.csv') {
    Copy-Item -LiteralPath 'dual_model.csv' -Destination ($case.Name+'_model.csv') -Force
  }
}
} finally {Pop-Location}
