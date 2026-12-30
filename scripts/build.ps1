# Builds ILPointCloudLib.dll (x86 and x64) in pure C11 and runs the unit test suite.
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
if (-not (Test-Path $vswhere)) {
    throw "vswhere.exe not found; install Visual Studio C++ Build Tools"
}
$vsPath = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vsPath) {
    throw "No Visual Studio installation with C++ tools found"
}

function Build-Arch($arch, $vcvarsName) {
    $outDir = Join-Path $Root "build\$arch"
    New-Item -ItemType Directory -Force -Path $outDir | Out-Null
    $vcvars = Join-Path $vsPath "VC\Auxiliary\Build\$vcvarsName"

    $src  = Join-Path $Root "src\il_point_cloud.c"
    $inc  = Join-Path $Root "include"
    $test = Join-Path $Root "tests\test_il_point_cloud.c"

    Write-Host "=== Building ILPointCloudLib ($arch) ==="
    $cmd = "`"$vcvars`" >nul && cl /nologo /std:c11 /O2 /MT /W4 /D_CRT_SECURE_NO_WARNINGS /DIL_PC_BUILD_DLL /I`"$inc`" /LD `"$src`" /Fe:`"$outDir\ILPointCloudLib.dll`" /Fo:`"$outDir\il_point_cloud.obj`" /link /IMPLIB:`"$outDir\ILPointCloudLib.lib`" && cl /nologo /std:c11 /O2 /MT /W4 /D_CRT_SECURE_NO_WARNINGS /I`"$inc`" `"$test`" `"$src`" /Fe:`"$outDir\test_il_point_cloud.exe`" /Fo:`"$outDir\\`" && `"$outDir\test_il_point_cloud.exe`""
    cmd /c $cmd
    if ($LASTEXITCODE -ne 0) {
        throw "Build or test failed for $arch"
    }
    Write-Host "Built: $outDir\ILPointCloudLib.dll"
}

Build-Arch "x86" "vcvars32.bat"
Build-Arch "x64" "vcvars64.bat"
