param(
    [Parameter(Mandatory)][string]$QtRoot,
    [Parameter(Mandatory)][string]$VisualStudio,
    [string]$SdkRoot = "$PSScriptRoot\..\SDK",
    [Parameter(Mandatory)][string]$Iscc,
    [switch]$OspRedistributionAuthorized
)
# 执行前确认 SDK 分发授权。脚本不安装开发工具、不修改网卡/防火墙/系统 PATH。
# 构建参数及版本要求见仓库 README。
$ErrorActionPreference='Stop'
if (!$OspRedistributionAuthorized) { throw '请先确认 OSP DLL 再分发授权，再传入 -OspRedistributionAuthorized。' }
$root=[IO.Path]::GetFullPath("$PSScriptRoot\..")
$cmake=Join-Path $VisualStudio 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
$deploy=Join-Path $QtRoot 'bin\windeployqt.exe'
foreach($p in @($cmake,$deploy,$Iscc,"$SdkRoot\dll\osp_lidar_net.dll","$SdkRoot\lib\osp_lidar_net.lib")){
    if(!(Test-Path -LiteralPath $p)){throw "工具/依赖不存在：$p"}
}
$dumpbin = Get-ChildItem -LiteralPath (Join-Path $VisualStudio 'VC\Tools\MSVC') -Directory |
    Sort-Object { [version]$_.Name } -Descending |
    ForEach-Object { Join-Path $_.FullName 'bin\Hostx64\x64\dumpbin.exe' } |
    Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (!$dumpbin) { throw '未找到 x64 dumpbin.exe，请安装 Visual Studio C++ 桌面开发组件。' }
$dist=Join-Path $root 'dist'
$payload=Join-Path $dist 'LaserVibrometer'
New-Item -ItemType Directory -Force "$dist\logs" | Out-Null
function Run([string]$exe,[string[]]$arguments,[string]$log){
    & $exe @arguments 2>&1 | Tee-Object -LiteralPath $log
    if($LASTEXITCODE -ne 0){throw "$exe failed: $LASTEXITCODE"}
}
Run $cmake @('-S',"$root\gui",'-B',"$root\gui\build-qt611",'-G','Visual Studio 18 2026','-A','x64',"-DCMAKE_PREFIX_PATH=$QtRoot","-DLIDAR_SDK_DIR=$SdkRoot") "$dist\logs\configure.txt"
Run $cmake @('--build',"$root\gui\build-qt611",'--config','Release','--','/m:1','/nr:false') "$dist\logs\build-release.txt"
if(Test-Path -LiteralPath $payload){
    # 仅移动经过确认的 dist/LaserVibrometer；保留旧发布文件，不递归删除。
    if([IO.Path]::GetFullPath($payload) -ne "$dist\LaserVibrometer"){throw 'Unexpected payload path'}
    Move-Item -LiteralPath $payload -Destination "$dist\LaserVibrometer-backup-$(Get-Date -Format yyyyMMdd-HHmmss)"
}
New-Item -ItemType Directory -Path $payload | Out-Null
Copy-Item -LiteralPath "$root\gui\build-qt611\Release\LidarQt.exe" -Destination $payload
Copy-Item -LiteralPath "$SdkRoot\dll\osp_lidar_net.dll" -Destination $payload
$oldVC=$env:VCINSTALLDIR
try {
    $env:VCINSTALLDIR="$VisualStudio\VC\"
    Run $deploy @('--release','--compiler-runtime','--no-opengl-sw','--no-system-dxc-compiler','--translations','zh_CN','--dir',$payload,"$payload\LidarQt.exe") "$dist\logs\windeployqt.txt"
} finally { $env:VCINSTALLDIR=$oldVC }
$signature=Get-AuthenticodeSignature -LiteralPath "$payload\vc_redist.x64.exe"
if($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Subject -notmatch 'Microsoft Corporation'){
    throw 'VC++ installer must have a valid Microsoft signature'
}
$version=(Get-Item "$payload\vc_redist.x64.exe").VersionInfo.FileVersion
if($version -ne '14.51.36247.0'){throw "VC runtime changed to $version. Review version detection in LaserVibrometer.iss."}
$src=[IO.Path]::GetFullPath("$QtRoot\..\Src")
foreach($module in @('qtbase','qtsvg','qtimageformats','qttranslations')){
    $target="$payload\licenses\$module"
    New-Item -ItemType Directory -Force $target | Out-Null
    Copy-Item -Path "$src\$module\LICENSES\*" -Destination $target
    Copy-Item -Path "$QtRoot\sbom\$module-6.11.2*" -Destination $target
}
Copy-Item -LiteralPath "$PSScriptRoot\THIRD_PARTY_NOTICES.txt" -Destination $payload
Copy-Item -LiteralPath "$PSScriptRoot\TARGET_PC_CHECKLIST.md" -Destination $payload
$sourceArchive="$payload\licenses\Qt-6.11.2-corresponding-source.zip"
$topFiles=@(Get-ChildItem -LiteralPath $src -File | ForEach-Object Name)
& "$env:WINDIR\System32\tar.exe" -a -cf $sourceArchive -C $src qtbase qtsvg qtimageformats qttranslations cmake LICENSES @topFiles
if($LASTEXITCODE -ne 0){throw 'Failed to archive matching Qt sources'}
& "$PSScriptRoot\Verify-Dependencies.ps1" -Directory $payload -Dumpbin $dumpbin
Run $Iscc @("$PSScriptRoot\LaserVibrometer.iss") "$dist\logs\inno-compile.txt"
Get-FileHash -LiteralPath "$dist\installer\LaserVibrometer_Setup_v1.0.exe" |
    Format-List | Out-File "$dist\installer\SHA256.txt" -Encoding utf8
