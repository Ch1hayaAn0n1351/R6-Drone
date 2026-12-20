[CmdletBinding()]
param([string]$CompilerRoot=$env:R6_TI_COMPILER)
$ErrorActionPreference='Stop'
if (!$CompilerRoot) {
    $candidate='D:\Ti_tools\ccs_12.8.1\ccs\tools\compiler\ti-cgt-arm_20.2.7.LTS'
    if (Test-Path -LiteralPath $candidate) { $CompilerRoot=$candidate }
    else { throw 'Set R6_TI_COMPILER to your TI ARM 20.2.7.LTS directory.' }
}
$cc=Join-Path $CompilerRoot 'bin\armcl.exe'
if (!(Test-Path -LiteralPath $cc)) { throw "Compiler missing: $cc" }
$projectRoot=$PSScriptRoot
$build=Join-Path $projectRoot 'build'
[void][IO.Directory]::CreateDirectory($build)
$sources=@(Get-Item -LiteralPath (Join-Path $projectRoot 'main.c'),(Join-Path $projectRoot 'tm4c123gh6pm_startup_ccs.c'))
$sources+=@(Get-ChildItem -LiteralPath (Join-Path $projectRoot 'src') -Filter '*.c' -Recurse)
$sources+=@(Get-ChildItem -LiteralPath (Join-Path $projectRoot 'driverlib') -Filter '*.c')
$objects=@()
Push-Location $projectRoot
try {
    foreach($source in $sources) {
        $relative=$source.FullName.Substring($projectRoot.Length+1)
        $obj=Join-Path 'build' (($relative -replace '[\\/]','_') -replace '\.c$','.obj')
        $objects+=$obj
        & $cc '-mv7M4' '--code_state=16' '--float_support=FPv4SPD16' '--abi=eabi' '--little_endian' '--gcc' '--c99' '-O2' '-g' '--define=PART_TM4C123GH6PM' '--define=ccs' '--include_path=.' '--include_path=src' "--include_path=$CompilerRoot\include" '--display_error_number' '--diag_wrap=off' "--output_file=$obj" '--compile_only' $relative
        if($LASTEXITCODE -ne 0) { throw "Compile failed: $relative" }
    }
    & $cc '-mv7M4' '--code_state=16' '--float_support=FPv4SPD16' '--abi=eabi' '--little_endian' '--run_linker' '--output_file=build/R6_Phase3.out' '--map_file=build/R6_Phase3.map' '--stack_size=2048' '--heap_size=0' "--search_path=$CompilerRoot\lib" @objects 'tm4c123gh6pm.cmd' '--library=libc.a' '--warn_sections' '--rom_model'
    if($LASTEXITCODE -ne 0) { throw 'Link failed' }
    & (Join-Path $CompilerRoot 'bin\armhex.exe') '--intel' '--memwidth=8' '--romwidth=8' '--outfile=build/R6_Phase3.hex' 'build/R6_Phase3.out'
    if($LASTEXITCODE -ne 0) { throw 'Hex conversion failed' }
    Write-Output "BUILD PASS: $build\R6_Phase3.out"
} finally { Pop-Location }
