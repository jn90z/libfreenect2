# Index files already available to the operator. No web requests, uploads or file copying.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string[]]$Root,
    [Parameter(Mandatory)][string]$OutputTsv,
    [string]$Source = 'Local CAD library',
    # STL is unitless. Only opt in when files are known to be millimeters and Z is up.
    [switch]$MeasureBinaryStlMillimeters
)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Source) -or $Source -match '[\r\n\t]') { throw 'Invalid source label.' }
if (Test-Path -LiteralPath $OutputTsv) { throw 'Output already exists. Pick a new inventory path.' }
$extensions = @('.step','.stp','.stl','.dxf','.wrl','.vrml','.iges','.igs','.obj','.ply','.3mf','.3ds')
$invariant = [System.Globalization.CultureInfo]::InvariantCulture
function Get-BinaryStlBounds([System.IO.FileInfo]$File) {
    # Keep import bounded; ordinary CAD files should be far smaller than this limit.
    if ($File.Length -lt 84 -or $File.Length -gt 50000084) { return $null }
    $stream = $null; $reader = $null
    try {
        $stream = [IO.File]::OpenRead($File.FullName)
        $reader = [IO.BinaryReader]::new($stream)
        $stream.Position = 80
        [uint32]$count = $reader.ReadUInt32()
        if ($count -eq 0 -or ($stream.Length -ne (84L + 50L * $count))) { return $null }
        $min = @([double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity)
        $max = @([double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity)
        for ($t=0; $t -lt $count; $t++) {
            $stream.Position += 12
            for ($v=0; $v -lt 3; $v++) {
                for ($axis=0; $axis -lt 3; $axis++) {
                    [double]$x = $reader.ReadSingle()
                    if ([double]::IsNaN($x) -or [double]::IsInfinity($x)) { return $null }
                    $min[$axis] = [Math]::Min($min[$axis],$x)
                    $max[$axis] = [Math]::Max($max[$axis],$x)
                }
            }
            $null = $reader.ReadUInt16()
        }
        $dx=$max[0]-$min[0]; $dy=$max[1]-$min[1]; $dz=$max[2]-$min[2]
        if ($dx -le 0 -or $dy -le 0 -or $dz -lt 0 -or [Math]::Max([Math]::Max($dx,$dy),$dz) -gt 1000) { return $null }
        return @([Math]::Max($dx,$dy),[Math]::Min($dx,$dy),$dz)
    } catch {
        Write-Warning "Could not measure STL: $($File.FullName)"
        return $null
    } finally {
        if ($null -ne $reader) { $reader.Dispose() } elseif ($null -ne $stream) { $stream.Dispose() }
    }
}
$paths = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
$rows = [System.Collections.Generic.List[string]]::new()
$rows.Add(('label','kind','manufacturer','mpn','path','source','package','length_mm','width_mm','height_mm','pitch_mm','pins' -join [char]9))
$measured=0
foreach ($folder in $Root) {
    $dir=Get-Item -LiteralPath $folder
    if (!$dir.PSIsContainer -or $dir.PSProvider.Name -ne 'FileSystem') { throw "Not a file-system directory: $folder" }
    foreach ($file in Get-ChildItem -LiteralPath $dir.FullName -Recurse -File) {
        if ($extensions -notcontains $file.Extension -or ($file.Attributes -band [IO.FileAttributes]::ReparsePoint)) { continue }
        if (!$paths.Add($file.FullName)) { continue }
        if ($file.BaseName -match '[\t\r\n]' -or $file.FullName -match '[\t\r\n]' -or $file.FullName.Length -gt 4096) { Write-Warning 'Skipping unrepresentable path.'; continue }
        if ($rows.Count -gt 100000) { throw 'Too many model records; split by library directory.' }
        $l='';$w='';$h=''
        if ($MeasureBinaryStlMillimeters -and $file.Extension -ieq '.stl') {
            $bounds=Get-BinaryStlBounds $file
            if ($null -ne $bounds) {
                $l=$bounds[0].ToString('G17',$invariant);$w=$bounds[1].ToString('G17',$invariant);$h=$bounds[2].ToString('G17',$invariant)
                $measured++
            }
        }
        # Names and extensions are inventory only; never infer manufacturer or MPN from filenames.
        $rows.Add(($file.BaseName,'','','',$file.FullName,$Source,'',$l,$w,$h,'','' -join [char]9))
    }
}
$utf8=[System.Text.UTF8Encoding]::new($false)
$bytes=$utf8.GetByteCount(($rows -join "`n"))
if ($bytes + $rows.Count -gt 16777216) { throw 'Inventory exceeds import limit; split by directory.' }
$destination=$ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputTsv)
# CreateNew prevents a race from overwriting any existing file.
$out=[IO.File]::Open($destination,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write)
try {
    $writer=[IO.StreamWriter]::new($out,$utf8)
    try { foreach($row in $rows){$writer.WriteLine($row)} } finally {$writer.Dispose()}
} finally {$out.Dispose()}
Write-Host "Indexed $($rows.Count-1) local files ($measured binary STL bounds). Import this TSV into ComponentFinder."
