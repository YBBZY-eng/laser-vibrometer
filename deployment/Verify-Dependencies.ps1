param(
    [string]$Directory = "$PSScriptRoot\..\dist\LaserVibrometer",
    [string]$Dumpbin = 'dumpbin.exe'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $Directory).Path
$rows = @()
$failures = @()
foreach ($file in Get-ChildItem -LiteralPath $root -Recurse -File | Where-Object { $_.Extension -in '.exe','.dll' -and $_.Name -ne 'vc_redist.x64.exe' }) {
    $headers = (& $Dumpbin /headers $file.FullName | Out-String)
    if ($LASTEXITCODE -ne 0 -or $headers -notmatch '8664 machine') { $failures += "Not x64: $($file.FullName)" }
    $imports = (& $Dumpbin /dependents $file.FullName | Out-String)
    if ($LASTEXITCODE -ne 0) { throw "dumpbin failed: $($file.FullName)" }
    foreach ($match in [regex]::Matches($imports,'(?im)^\s+([a-z0-9_.+-]+\.dll)\s*$')) {
        $dll = $match.Groups[1].Value
        $where = ''
        if (Test-Path -LiteralPath (Join-Path $root $dll)) { $where = 'Packaged' }
        elseif ($dll -match '^(api-ms-|ext-ms-)') { $where = 'Windows API set (Windows 10/11)' }
        elseif ($dll -match '^(msvcp140|vcruntime140|concrt140).*\.dll$') { $where = 'Bundled official VC++ x64 installer' }
        elseif (Test-Path -LiteralPath (Join-Path "$env:WINDIR\System32" $dll)) { $where = 'Windows System32 (this host)' }
        else { $where = 'MISSING'; $failures += "$($file.Name) -> $dll" }
        if ($dll -match '(?i)^(Qt6.*d|msvcp\d+d|vcruntime\d+(?:_\d+)?d|ucrtbased)\.dll$') {
            $failures += "Debug runtime: $($file.Name) -> $dll"
        }
        $rows += [pscustomobject]@{File=$file.FullName.Substring($root.Length+1);Dependency=$dll;Resolution=$where}
    }
}
foreach ($name in 'LidarQt.exe','osp_lidar_net.dll','Qt6Core.dll','Qt6Gui.dll','Qt6Widgets.dll','platforms\qwindows.dll','vc_redist.x64.exe') {
    if (!(Test-Path -LiteralPath (Join-Path $root $name))) { $failures += "Required file missing: $name" }
}
New-Item -ItemType Directory -Force "$PSScriptRoot\..\dist\logs" | Out-Null
$rows | Export-Csv -LiteralPath "$PSScriptRoot\..\dist\logs\dependencies.csv" -Encoding utf8 -NoTypeInformation
Get-ChildItem -LiteralPath $root -Recurse -File | ForEach-Object {
    [pscustomobject]@{Path=$_.FullName.Substring($root.Length+1);Bytes=$_.Length;SHA256=(Get-FileHash -LiteralPath $_.FullName).Hash}
} | Export-Csv -LiteralPath "$PSScriptRoot\..\dist\FILE_MANIFEST.csv" -Encoding utf8 -NoTypeInformation
if ($failures.Count) { throw ($failures -join "`n") }
"PASS: $($rows.Count) import entries checked; all app/Qt/SDK binaries x64; no Debug imports or unresolved static dependencies."
"Note: API sets, dynamically loaded modules, and Windows DLL availability still require clean target-machine testing."
