$ErrorActionPreference='Stop'
$projectRoot=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
& (Join-Path $PSScriptRoot 'Run-DebugTests.ps1')
$testRoot=Join-Path $PSScriptRoot 'motor_tests'
$gcc='C:\Program Files\GNU Octave\Octave-11.3.0\mingw64\bin\gcc.exe'
$env:PATH=(Split-Path $gcc -Parent)+';'+$env:PATH
$sources=@((Join-Path $testRoot 'test_pid.c'))
foreach($name in @('motor_speed','motor_control','motor_port','motor_protocol','motor_debug','motor_pid','dual_motor')) {$sources+=Join-Path $projectRoot "Core\Src\$name.c"}
$common=@('-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-unused-parameter','-O2',('-I'+$testRoot),('-I'+(Join-Path $projectRoot 'Core\Inc')),('-I'+(Join-Path $projectRoot 'USB_DEVICE\App')))
# These ranges and verification flags apply ONLY to mocked simulation binaries.
$profile=@('-DMOTOR_PID_PPR_VERIFIED=1','-DMOTOR_PID_PWM_VERIFIED=1','-DMOTOR_PID_RANGE_VERIFIED=1','-DMOTOR_PID_PWM_MIN=20','-DMOTOR_PID_PWM_MAX=90','-DMOTOR_PID_RPM_MIN=100','-DMOTOR_PID_RPM_MAX=3000')
$variants=@(
 @{Name='shipping_debug';Flags=@()},
 @{Name='shipping_normal';Flags=@('-DMOTOR_DEBUG_MODE=0')},
 @{Name='sim_debug_negative';Flags=$profile},
 @{Name='sim_normal_locked';Flags=$profile+@('-DMOTOR_DEBUG_MODE=0')},
 @{Name='sim_normal_negative';Flags=$profile+@('-DMOTOR_DEBUG_MODE=0','-DMOTOR_HW_VERIFIED=1')},
 @{Name='sim_ppr_unverified';Flags=@('-DMOTOR_PID_RANGE_VERIFIED=1')},
 @{Name='sim_positive';Flags=($profile|Where-Object {$_ -notmatch 'PWM_(MIN|MAX)='})+@('-DMOTOR_PID_PWM_DIRECTION=1','-DMOTOR_PID_PWM_MIN=10','-DMOTOR_PID_PWM_MAX=80')}
)
Push-Location $testRoot
try {
 foreach($case in $variants) {
  $exe=Join-Path $testRoot ($case.Name+'.exe')
  & $gcc @common @($case.Flags) @sources '-lm' '-o' $exe
  if($LASTEXITCODE -ne 0){throw ('PI compile failed '+$case.Name)}
  Write-Output ('VARIANT='+$case.Name)
  & $exe
  if($LASTEXITCODE -ne 0){throw ('PI test failed '+$case.Name)}
  if(Test-Path -LiteralPath 'PI_model.csv'){Copy-Item -LiteralPath 'PI_model.csv' -Destination ($case.Name+'_model.csv') -Force}
 }
} finally {Pop-Location}
& (Join-Path $PSScriptRoot 'Run-DualMotorTests.ps1')
