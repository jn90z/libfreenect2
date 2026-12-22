# Build-time audit only. Requires Visual Studio C++ tools (already used in CI).
# The portable program itself does not require Visual Studio or PowerShell.
[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [string]$PackageRoot,
    [Parameter(Mandatory)]
    [string]$ReportPath
)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$root = (Get-Item -LiteralPath $PackageRoot).FullName
if (!(Test-Path -LiteralPath $root -PathType Container)) { throw 'Package root must be a directory.' }

# Locate the x64 MSVC tool belonging to the installed VS build tools,
# independent of PATH. Use the compiler tool's English output.
$vswhere = Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft Visual Studio/Installer/vswhere.exe'
if (!(Test-Path -LiteralPath $vswhere -PathType Leaf)) { throw 'Cannot locate vswhere.exe.' }
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if ($LASTEXITCODE -ne 0 -or !$vs) { throw 'Cannot locate installed Visual Studio C++ tools.' }
$version = (Get-Content -LiteralPath "$vs/VC/Auxiliary/Build/Microsoft.VCToolsVersion.default.txt" -Raw).Trim()
$dumpbin = Join-Path $vs "VC/Tools/MSVC/$version/bin/Hostx64/x64/dumpbin.exe"
if (!(Test-Path -LiteralPath $dumpbin -PathType Leaf)) { throw 'Cannot locate x64 dumpbin.exe.' }
$env:VSLANG = '1033'

# Only explicit inbox Windows components and API-set contracts may be
# resolved outside the package. Do not authorize a dependency merely
# because the build runner happens to have it installed in System32.
$system = @(
    'advapi32.dll', 'bcrypt.dll', 'bcryptprimitives.dll', 'cfgmgr32.dll',
    'comctl32.dll', 'comdlg32.dll', 'crypt32.dll', 'dbghelp.dll',
    'dinput8.dll', 'd3d11.dll', 'dwmapi.dll', 'dxgi.dll', 'gdi32.dll',
    'gdi32full.dll', 'glu32.dll', 'hid.dll', 'imm32.dll', 'kernel32.dll',
    'kernelbase.dll', 'msimg32.dll', 'msvcrt.dll', 'mswsock.dll',
    'normaliz.dll', 'ntdll.dll', 'ole32.dll', 'oleaut32.dll', 'opengl32.dll',
    'powrprof.dll', 'psapi.dll', 'rpcrt4.dll', 'secur32.dll', 'setupapi.dll',
    'shcore.dll', 'shell32.dll', 'shlwapi.dll', 'ucrtbase.dll', 'user32.dll',
    'userenv.dll', 'uxtheme.dll', 'version.dll', 'winmm.dll', 'wintrust.dll',
    'winusb.dll', 'windowscodecs.dll', 'ws2_32.dll'
)
$binaries = @(Get-ChildItem -LiteralPath $root -File -Recurse |
    Where-Object { $_.Extension -in @('.exe', '.dll') } | Sort-Object Name)
$local = @{}
foreach ($binary in $binaries) {
    if ($binary.Directory.FullName -ine $root) { throw "Binary not at package root: $($binary.Name)" }
    if ($local.ContainsKey($binary.Name)) { throw "Duplicate binary name: $($binary.Name)" }
    $local.Add($binary.Name, $true)
    # Check the actual PE machine and optional-header type, not the filename.
    $data = [IO.File]::ReadAllBytes($binary.FullName)
    if ($data.Length -lt 64 -or [BitConverter]::ToUInt16($data, 0) -ne 0x5a4d) {
        throw "Not a PE image: $($binary.Name)"
    }
    $pe = [BitConverter]::ToInt32($data, 60)
    if ($pe -lt 64 -or $pe -gt $data.Length - 26 -or
        [BitConverter]::ToUInt32($data, $pe) -ne 0x4550 -or
        [BitConverter]::ToUInt16($data, $pe + 4) -ne 0x8664 -or
        [BitConverter]::ToUInt16($data, $pe + 24) -ne 0x20b) {
        throw "Not an x64 PE32+ image: $($binary.Name)"
    }
}

$report = [System.Collections.Generic.List[string]]::new()
$report.Add('Windows x64 PE import audit (normal and delay-load imports)')
$report.Add('APP-LOCAL = packaged binary; WINDOWS = allowed OS component/API set')
$report.Add('Explicit runtime LoadLibrary calls, drivers and OS/GPU compatibility require separate testing.')
$report.Add('')
$importsByBinary = @{}
foreach ($binary in $binaries) {
    $output = & $dumpbin /nologo /dependents $binary.FullName
    if ($LASTEXITCODE -ne 0) { throw "dumpbin failed: $($binary.Name)" }
    $imports = @($output | ForEach-Object {
        if ($_ -match '^\s+([a-zA-Z0-9_.-]+\.dll)\s*$') { $Matches[1].ToLowerInvariant() }
    } | Sort-Object -Unique)
    $importsByBinary.Add($binary.Name, $imports)
    $report.Add($binary.Name)
    foreach ($name in $imports) {
        if ($local.ContainsKey($name)) {
            $report.Add("  APP-LOCAL $name")
        } elseif ($name -match '^(api|ext)-ms-win-[a-z0-9_-]+\.dll$' -or
            ($name -in $system -and (Test-Path -LiteralPath "$env:SystemRoot/System32/$name" -PathType Leaf))) {
            $report.Add("  WINDOWS   $name")
        } else {
            throw "Unresolved non-system import: $($binary.Name) -> $name"
        }
    }
    if (!$imports.Count) { $report.Add('  (no DLL imports reported)') }
}
# Guard against a tool/output change causing an empty or bogus audit.
foreach ($exe in @('KinectV2Viewer.exe', 'Protonect.exe')) {
    if (!$importsByBinary.ContainsKey($exe) -or 'freenect2.dll' -notin $importsByBinary[$exe]) {
        throw "Expected freenect2.dll import not found in $exe"
    }
}
if (!$importsByBinary.ContainsKey('freenect2.dll') -or
    'libusb-1.0.dll' -notin $importsByBinary['freenect2.dll']) {
    throw 'Expected libusb-1.0.dll import not found in freenect2.dll.'
}
$report | Set-Content -LiteralPath $ReportPath -Encoding utf8
Write-Host "Audited $($binaries.Count) x64 binaries; all reported imports resolved app-locally or allowed as Windows components."
