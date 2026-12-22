# Launch the portable engineering tool; optionally open the existing Kinect acquisition viewer.
[CmdletBinding()]
param([switch]$Capture,[string]$ScanManifest,[string]$ScanOutput,[ValidateRange(1,1000000)][int]$MaxVoxels=1000000,[switch]$Hardware,[switch]$Prefetch)
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
# A repeatable offline scan runs without launching the GUI or Kinect.
if ($Hardware) {
    if ($Capture -or $ScanManifest -or $ScanOutput -or $Prefetch) { throw 'Use -Hardware separately.' }
    $scan=Join-Path $PSScriptRoot 'ComponentFinderScan.exe'
    if (!(Test-Path -LiteralPath $scan -PathType Leaf)) { throw 'ComponentFinderScan.exe is missing.' }
    & $scan --hardware
    if ($LASTEXITCODE -ne 0) { throw 'Hardware inventory failed.' }
    return
}
if ($ScanManifest -or $ScanOutput) {
    if ($Capture -or !$ScanManifest -or !$ScanOutput) { throw 'Use -ScanManifest and -ScanOutput together, without -Capture.' }
    $scan=Join-Path $PSScriptRoot 'ComponentFinderScan.exe'
    if (!(Test-Path -LiteralPath $scan -PathType Leaf)) { throw 'ComponentFinderScan.exe is missing.' }
    $scanArgs=@($ScanManifest,$ScanOutput,'--max-voxels',"$MaxVoxels")
    if ($Prefetch) { $scanArgs += '--prefetch' }
    & $scan @scanArgs
    if ($LASTEXITCODE -ne 0) { throw "ComponentFinderScan failed with exit code $LASTEXITCODE." }
    return
}
if ($Prefetch) { throw 'Use -Prefetch only with an offline scan manifest.' }
$exe=Join-Path $PSScriptRoot 'ComponentFinder.exe'
if (!(Test-Path -LiteralPath $exe -PathType Leaf)){throw 'Extract the portable build and run this script beside ComponentFinder.exe.'}
if ($Capture) {
    $viewer=Join-Path $PSScriptRoot 'KinectV2Viewer.exe'
    if (!(Test-Path -LiteralPath $viewer -PathType Leaf)){throw 'KinectV2Viewer.exe is missing.'}
    Start-Process -FilePath $viewer -WorkingDirectory $PSScriptRoot
    Write-Host 'Select the Kinect and Start in the viewer. Save RGB snapshots and import them into ComponentFinder; live fusion is not connected yet.'
}
Start-Process -FilePath $exe -WorkingDirectory $PSScriptRoot
