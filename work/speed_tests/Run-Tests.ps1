$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$source = Get-Content -LiteralPath (Join-Path $projectRoot 'Core\Src\main.c') -Raw
$regions = @('PV','PFP','4')
$extracted = foreach ($region in $regions) {
    $pattern = '(?s)/\* USER CODE BEGIN ' + $region + ' \*/(.*?)/\* USER CODE END ' + $region + ' \*/'
    $match = [regex]::Match($source, $pattern)
    if (-not $match.Success) { throw ('Missing main.c user region: ' + $region) }
    $match.Groups[1].Value
}
# Mechanical extraction: execute the actual firmware functions, not a rewritten model.
[IO.File]::WriteAllText((Join-Path $PSScriptRoot 'main_speed_under_test.inc'), ($extracted -join "`n"))
$gcc = 'C:\Program Files\GNU Octave\Octave-11.3.0\mingw64\bin\gcc.exe'
$env:PATH = (Split-Path $gcc -Parent) + ';' + $env:PATH
$exe = Join-Path $PSScriptRoot 'test_speed.exe'
& $gcc '-std=c99' '-Wall' '-Wextra' '-Werror' '-Wno-unused-parameter' '-O2' ('-I' + $PSScriptRoot) ('-I' + (Join-Path $projectRoot 'Core\Inc')) ('-I' + (Join-Path $projectRoot 'USB_DEVICE\App')) (Join-Path $PSScriptRoot 'test_speed.c') '-o' $exe
if ($LASTEXITCODE -ne 0) { throw 'Host test compilation failed' }
& $exe | Tee-Object -FilePath (Join-Path $projectRoot 'Test_SPEED.log')
if ($LASTEXITCODE -ne 0) { throw 'Host tests failed' }
