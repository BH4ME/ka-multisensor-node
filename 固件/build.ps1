# Run from any directory. All build products stay outside this source tree.
[CmdletBinding()]
param(
    [ValidateSet('all', 'pc', 'arm')]
    [string]$Target = 'all',
    [string]$BuildDir = (Join-Path $env:TEMP ('KA_v2.8_' + [guid]::NewGuid().ToString('N').Substring(0, 8)))
)
$ErrorActionPreference = 'Stop'
$BuildDir = [IO.Path]::GetFullPath($BuildDir)
$savedPath = $env:Path
$mapped = $false

function Invoke-KaTool {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$Program exited with code $LASTEXITCODE"
    }
}

try {
    # A temporary drive avoids non-ASCII source paths in older GNU tools.
    $drive = @('W:', 'Z:', 'Y:', 'X:', 'V:', 'U:', 'T:') |
        Where-Object { -not (Test-Path ($_ + '\')) } |
        Select-Object -First 1
    if (-not $drive) { throw 'Choose a free drive letter for subst.exe.' }
    Invoke-KaTool 'subst.exe' @($drive, $PSScriptRoot)
    $mapped = $true
    $src = "$drive/"
    $board = $src + 'board/stm32u073'
    $cube = "$board/cubemx"
    $cmake = (Get-Command 'cmake.exe').Source
    $ctest = (Get-Command 'ctest.exe').Source
    Write-Output "Build directory $BuildDir"
    Invoke-KaTool 'python.exe' @('-B', "$board/check_lptim1_stop_contract.py",
                                "$cube/STM32U073CBT6_sensor_node.ioc")

    if ($Target -ne 'arm') {
        if (-not (Get-Command 'gcc.exe' -ErrorAction SilentlyContinue) -and
            (Test-Path 'C:\msys64\ucrt64\bin\gcc.exe')) {
            $env:Path = 'C:\msys64\ucrt64\bin;' + $savedPath
        }
        $gcc = (Get-Command 'gcc.exe').Source.Replace('\', '/')
        $pc = Join-Path $BuildDir 'pc'
        Invoke-KaTool $cmake @('-S', $src, '-B', $pc, '-G', 'Ninja',
            "-DCMAKE_C_COMPILER=$gcc", '-DCMAKE_BUILD_TYPE=Debug', '-DNODE_BUILD_TESTS=ON')
        Invoke-KaTool $cmake @('--build', $pc, '--parallel', '4')
        Invoke-KaTool $ctest @('--test-dir', $pc, '--output-on-failure')
        $env:Path = $savedPath
    }
    if ($Target -ne 'pc') {
        $armGcc = (Get-Command 'arm-none-eabi-gcc.exe').Source.Replace('\', '/')
        $arm = Join-Path $BuildDir 'arm'
        Invoke-KaTool $cmake @('-S', $cube, '-B', $arm, '-G', 'Ninja',
            '-DCMAKE_BUILD_TYPE=MinSizeRel', "-DARM_NONE_EABI_GCC=$armGcc",
            "-DCMAKE_TOOLCHAIN_FILE=$board/arm/toolchain-arm-none-eabi.cmake")
        Invoke-KaTool $cmake @('--build', $arm, '--parallel', '4')
    }
    Write-Output "Completed $BuildDir"
}
finally {
    $env:Path = $savedPath
    if ($mapped) { Invoke-KaTool 'subst.exe' @($drive, '/D') }
}
