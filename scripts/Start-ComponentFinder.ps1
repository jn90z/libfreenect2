# Launch the portable engineering tool; optionally open the existing Kinect acquisition viewer.
[CmdletBinding()]
param([switch]$Capture)
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
$exe=Join-Path $PSScriptRoot 'ComponentFinder.exe'
if (!(Test-Path -LiteralPath $exe -PathType Leaf)){throw 'Extract the portable build and run this script beside ComponentFinder.exe.'}
if ($Capture) {
    $viewer=Join-Path $PSScriptRoot 'KinectV2Viewer.exe'
    if (!(Test-Path -LiteralPath $viewer -PathType Leaf)){throw 'KinectV2Viewer.exe is missing.'}
    Start-Process -FilePath $viewer -WorkingDirectory $PSScriptRoot
    Write-Host 'Select the Kinect and Start in the viewer. Save RGB snapshots and import them into ComponentFinder; live fusion is not connected yet.'
}
Start-Process -FilePath $exe -WorkingDirectory $PSScriptRoot
