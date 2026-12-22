# Synthetic fixture; no real customer or third-party model data.
[CmdletBinding()]param()
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
$root=Join-Path ([IO.Path]::GetTempPath()) ("cf-model-test-"+[Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $root | Out-Null
try {
    $stl=Join-Path $root 'sample.stl'
    $writer=[IO.BinaryWriter]::new([IO.File]::Create($stl))
    try {
        $writer.Write([byte[]]::new(80));$writer.Write([uint32]1)
        foreach($value in @(0,0,0,0,0,0,20,0,0,0,8,5)){$writer.Write([single]$value)}
        $writer.Write([uint16]0)
    } finally {$writer.Dispose()}
    [IO.File]::WriteAllText((Join-Path $root 'fixture.step'),'synthetic inventory only')
    [IO.File]::WriteAllText((Join-Path $root 'ignore.txt'),'ignored')
    $tsv=Join-Path $root 'inventory.tsv'
    & "$PSScriptRoot/Index-ComponentModels.ps1" -Root $root -OutputTsv $tsv -Source 'Fixture' -MeasureBinaryStlMillimeters
    $data=@(Import-Csv -LiteralPath $tsv -Delimiter ([char]9))
    if($data.Count -ne 2){throw 'Unexpected inventory size'}
    $measured=$data | Where-Object label -eq 'sample'
    if($measured.length_mm -ne '20' -or $measured.width_mm -ne '8' -or $measured.height_mm -ne '5'){throw 'Incorrect binary STL bounds'}
    $step=$data | Where-Object label -eq 'fixture'
    if($step.length_mm -or $step.manufacturer -or $step.mpn){throw 'Unmeasured STEP must not invent values'}
    $rejected=$false
    try{& "$PSScriptRoot/Index-ComponentModels.ps1" -Root $root -OutputTsv $tsv}catch{$rejected=$true}
    if(!$rejected){throw 'Existing inventory was not protected'}
    Write-Host 'Local CAD inventory tests passed.'
} finally {Remove-Item -LiteralPath $root -Recurse -Force}
