# Verify a freshly extracted Kinect v2 portable package; no sensor is needed.
# The manifest checks consistency, not authenticity or digital signatures.
[CmdletBinding()]
param(
    [Parameter()]
    [string]$PackageRoot = $PSScriptRoot
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$root = (Get-Item -LiteralPath $PackageRoot).FullName
if (!(Test-Path -LiteralPath $root -PathType Container)) {
    throw 'Package root must be a directory.'
}
$manifestPath = Join-Path $root 'PACKAGE-MANIFEST.json'
if (!(Test-Path -LiteralPath $manifestPath -PathType Leaf)) {
    throw 'Missing PACKAGE-MANIFEST.json.'
}

# Enumerate actual files first, so manifest paths are never used to access
# arbitrary locations. Reject junctions/symlinks rather than following them.
$rootPrefix = $root.TrimEnd([char[]]@('\','/')) + [IO.Path]::DirectorySeparatorChar
$actual = @{}
$pending = New-Object 'System.Collections.Generic.Stack[string]'
$pending.Push($root)
while ($pending.Count -gt 0) {
    foreach ($item in Get-ChildItem -LiteralPath ($pending.Pop()) -Force) {
        if ($item.Attributes -band [IO.FileAttributes]::ReparsePoint) {
            throw "Unexpected reparse point: $($item.FullName)"
        }
        if ($item.PSIsContainer) {
            $pending.Push($item.FullName)
        } else {
            $relative = $item.FullName.Substring($rootPrefix.Length).Replace('\','/')
            if ($relative -ieq 'PACKAGE-MANIFEST.json') { continue }
            if ($actual.ContainsKey($relative)) { throw "Duplicate file: $relative" }
            $actual.Add($relative, $item)
        }
    }
}

$manifest = Get-Content -LiteralPath $manifestPath -Raw | ConvertFrom-Json
if ($manifest.schema -ne 1 -or $manifest.architecture -cne 'x64' -or
    $manifest.configuration -cne 'Release' -or $manifest.commit -notmatch '^[0-9a-f]{40}$') {
    throw 'Unsupported or invalid package manifest.'
}
if ($manifest.files -isnot [array] -or $manifest.files.Count -eq 0) {
    throw 'Invalid or empty file inventory.'
}
$seen = @{}
[long]$totalBytes = 0
foreach ($entry in $manifest.files) {
    $relative = $entry.path
    if ($relative -isnot [string] -or [string]::IsNullOrWhiteSpace($relative) -or
        $relative -match '[\\:]|(^|/)\.{1,2}(/|$)|(^/|/$|//)' -or
        $relative -ieq 'PACKAGE-MANIFEST.json') {
        throw "Invalid inventory path: $relative"
    }
    if ($seen.ContainsKey($relative)) { throw "Duplicate inventory path: $relative" }
    $seen.Add($relative, $true)
    if (!$actual.ContainsKey($relative)) { throw "Missing file: $relative" }
    $file = $actual[$relative]
    if (($entry.bytes -isnot [int] -and $entry.bytes -isnot [long]) -or
        $entry.bytes -lt 0 -or $file.Length -ne $entry.bytes) {
        throw "File size mismatch: $relative"
    }
    if ($entry.sha256 -isnot [string] -or $entry.sha256 -notmatch '^[0-9a-f]{64}$' -or
        (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash -ine $entry.sha256) {
        throw "SHA-256 mismatch: $relative"
    }
    $totalBytes += $file.Length
}
foreach ($relative in $actual.Keys) {
    if (!$seen.ContainsKey($relative)) { throw "Unexpected file: $relative" }
}
foreach ($required in @(
    'KinectV2Viewer.exe', 'ComponentFinder.exe', 'ComponentFinderScan.exe', 'Protonect.exe', 'freenect2.dll',
    'libusb-1.0.dll', 'turbojpeg.dll', 'glfw3.dll', 'sqlite3.dll',
    'msvcp140.dll', 'vcruntime140.dll', 'vcruntime140_1.dll',
    'README.md', 'COMPONENT-FINDER.md', 'ENGINEERING-ROADMAP.md', 'Verify-Portable.ps1', 'Index-ComponentModels.ps1', 'Start-ComponentFinder.ps1', 'dependency-versions.txt', 'dependency-imports.txt',
    'licenses/APACHE20', 'licenses/GPL2', 'licenses/CONTRIB', 'licenses/CREDITS.md',
    'licenses/vcpkg/libusb.txt', 'licenses/vcpkg/libjpeg-turbo.txt',
    'licenses/vcpkg/glfw3.txt', 'licenses/vcpkg/zstd.txt', 'licenses/vcpkg/sqlite3.txt'
)) {
    if (!$seen.ContainsKey($required)) { throw "Missing required package file: $required" }
}
if (!($seen.Keys -match '^[^/]*zstd[^/]*\.dll$')) {
    throw 'Missing Zstandard runtime DLL.'
}
Write-Host "Verified $($seen.Count) files ($totalBytes bytes), commit $($manifest.commit)."
