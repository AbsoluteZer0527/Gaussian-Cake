<#
.SYNOPSIS
Prepare the cactus/island/reef sources, cook endpoint forms, and refine selected transports.
.DESCRIPTION
Uses the supplied SyntaxSplat sources and a local three.js 0.160.0 module. No
downloads are performed. -ReuseSources skips source generation; -Plan prints
the intended stages without writing files or invoking the cooker.
#>
[CmdletBinding()]
param(
    [string]$Reference = (Join-Path $env:USERPROFILE 'Downloads/SyntaxSplat-main/SyntaxSplat-main'),
    [string]$Cactus = (Join-Path $PSScriptRoot '../meshes/cactus_splat3_30kSteps_142k_splats.ply'),
    [string]$Output = (Join-Path $PSScriptRoot '../out/complex-forms'),
    [string]$Cli = (Join-Path $PSScriptRoot '../build/Release/gc_cli.exe'),
    [string]$Three = (Join-Path $PSScriptRoot '../out/syntax-complex-work/three.js'),
    [string]$ThreeLicense = '',
    [string]$Sources = (Join-Path $PSScriptRoot '../out/complex-sources'),
    [string]$Work = (Join-Path $PSScriptRoot '../out/syntax-complex-work'),
    [string]$AuthoringDirectory = '',
    [ValidateRange(1, 500000)][int]$Count = 48000,
    [ValidateRange(1, 1000000)][int]$Samples = 2400,
    [ValidateRange(1, 128)][int]$Mixtures = 16,
    [ValidateRange(0.0, 100.0)][double]$ColorWeight = 0.35,
    [ValidateRange(0.01, 600.0)][double]$Duration = 4.0,
    [ValidateRange(1, 8)][int]$Workers = 6,
    [ValidateRange(0, 32)][int]$Passes = 8,
    [ValidateRange(1, 128)][int]$Neighbors = 24,
    [string]$Pairs = 'cactus:island,island:reef,reef:cactus',
    [switch]$ReuseSources,
    [switch]$Plan
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$repoRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
foreach ($name in @('Reference', 'Cactus', 'Output', 'Cli', 'Three', 'Sources', 'Work')) {
    Set-Variable -Name $name -Value ([IO.Path]::GetFullPath((Get-Variable -Name $name -ValueOnly)))
}
if ($AuthoringDirectory) { $AuthoringDirectory = [IO.Path]::GetFullPath($AuthoringDirectory) }
if ($Output -eq $Sources -or $Output -eq $Work) {
    throw 'Keep cooked Output separate from Sources and Work.'
}
if ($AuthoringDirectory -and ($AuthoringDirectory -eq $Sources -or $AuthoringDirectory -eq $Output)) {
    throw 'AuthoringDirectory must be separate from Sources and Output.'
}
if ($Pairs -notmatch '^(cactus|island|reef):(cactus|island|reef)(,(cactus|island|reef):(cactus|island|reef))*$') {
    throw 'Pairs must be comma-separated source:destination names from cactus, island and reef.'
}
foreach ($pair in $Pairs.Split(',')) {
    $ends = $pair.Split(':')
    if ($ends[0] -eq $ends[1]) { throw "A transport pair must have two distinct forms: $pair" }
}

$projectPath = Join-Path $Sources 'complex.gcformproject'
$manifestPath = Join-Path $Output 'library.json'
$weightText = $ColorWeight.ToString([Globalization.CultureInfo]::InvariantCulture)
$planDescription = [ordered]@{
    generate_sources = -not $ReuseSources
    reference = $Reference
    cactus = $Cactus
    sources = $Sources
    output = $Output
    authoring = $AuthoringDirectory
    count = $Count
    samples = $Samples
    mixtures = $Mixtures
    color_weight = $ColorWeight
    duration = $Duration
    pairs = $Pairs
    cook = @($Cli, 'forms', $projectPath, '--output', $Output)
    refine = @($Cli, 'refine-forms', $manifestPath, '--pairs', $Pairs,
        '--color-weight', $weightText, '--passes', "$Passes", '--neighbors', "$Neighbors")
}
if ($Plan) { $planDescription | ConvertTo-Json -Depth 6; return }

function Require-File([string]$Path) {
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) { throw "Required file not found: $Path" }
}
function Invoke-Stage([string]$Executable, [string[]]$Arguments) {
    & $Executable @Arguments
    if ($LASTEXITCODE -ne 0) { throw "Stage failed with exit code ${LASTEXITCODE}: $Executable $($Arguments -join ' ')" }
}
function Copy-IfDifferent([string]$From, [string]$To) {
    if ([IO.Path]::GetFullPath($From) -ne [IO.Path]::GetFullPath($To)) {
        Copy-Item -LiteralPath $From -Destination $To -Force
    }
}

Require-File $Cli
$helpText = & $Cli --help
if ($LASTEXITCODE -ne 0 -or ($helpText -join "`n") -notmatch 'refine-forms') {
    throw 'Build the current gc_cli target first; this executable must support refine-forms.'
}

if (-not $ReuseSources) {
    Require-File $Cactus
    Require-File $Three
    foreach ($file in @('engine.js', 'export.js', 'LICENSE', 'scenes/island.js', 'scenes/reef.js')) {
        Require-File (Join-Path $Reference $file)
    }
    if (-not $ThreeLicense) {
        $dependencyDirectory = Split-Path -Parent $Three
        foreach ($candidate in @((Join-Path $dependencyDirectory 'THREE-LICENSE'),
            (Join-Path $dependencyDirectory 'LICENSE'),
            (Join-Path (Split-Path -Parent $dependencyDirectory) 'LICENSE'))) {
            if (Test-Path -LiteralPath $candidate -PathType Leaf) { $ThreeLicense = $candidate; break }
        }
    }
    if (-not $ThreeLicense) { throw 'Supply -ThreeLicense with the MIT license accompanying three.js.' }
    Require-File $ThreeLicense
    $nodePath = (Get-Command node -ErrorAction Stop).Source
    $pythonPath = (Get-Command python -ErrorAction Stop).Source
    New-Item -ItemType Directory -Path $Work -Force | Out-Null
    New-Item -ItemType Directory -Path $Sources -Force | Out-Null
    Copy-IfDifferent $ThreeLicense (Join-Path $Work 'THREE-LICENSE')
    Write-Host '[1/3] Generating the complete procedural scenes and preparing the upright cactus.'
    foreach ($scene in @('island', 'reef')) {
        $generationArgs = @((Join-Path $repoRoot 'tools/generate_complex_splats.mjs'),
            '--reference', $Reference, '--work', $Work, '--output', $Sources,
            '--scene', $scene, '--workers', "$Workers", '--size', '1.8')
        if ($Three -ne (Join-Path $Work 'three.js')) { $generationArgs += @('--three', $Three) }
        Invoke-Stage $nodePath $generationArgs
    }
    Invoke-Stage $pythonPath @((Join-Path $repoRoot 'tools/prepare_cactus.py'),
        '--source', $Cactus, '--output', (Join-Path $Sources 'cactus.ply'))
} else {
    Write-Host '[1/3] Reusing existing prepared source PLYs.'
}
foreach ($name in @('cactus', 'island', 'reef')) {
    Require-File (Join-Path $Sources "$name.ply")
    Require-File (Join-Path $Sources "$name.json")
}
foreach ($license in @('SYNTAXSPLAT-LICENSE', 'THREE-LICENSE')) {
    Require-File (Join-Path $Sources $license)
}

$project = [ordered]@{
    format = 'GaussianCakeFormProject'
    version = 1
    default_duration = $Duration
    splats = [ordered]@{
        reference = 'cactus'
        count = $Count
        samples = $Samples
        mixtures = $Mixtures
        color_match = $ColorWeight
        size = 1.0
        up = 0
        crop = 100.0
        dc_only = $true
        forms = @(
            @{ name = 'cactus'; source = 'cactus.ply' },
            @{ name = 'island'; source = 'island.ply' },
            @{ name = 'reef'; source = 'reef.ply' }
        )
    }
}
[IO.File]::WriteAllText($projectPath, ($project | ConvertTo-Json -Depth 8) + "`n", [Text.UTF8Encoding]::new($false))
Copy-IfDifferent (Join-Path $repoRoot 'tools/COMPLEX_SPLAT_SOURCES.md') (Join-Path $Sources 'SOURCES.md')
Write-Host "[2/3] Cooking three endpoint forms with $Count splats each."
Invoke-Stage $Cli @('forms', $projectPath, '--output', $Output)
Write-Host '[3/3] Refining selected pair maps; endpoint records remain unchanged.'
Invoke-Stage $Cli @('refine-forms', $manifestPath, '--pairs', $Pairs,
    '--color-weight', $weightText, '--passes', "$Passes", '--neighbors', "$Neighbors")
Invoke-Stage $Cli @('inspect-forms', (Join-Path $Output 'forms.gcforms'))

# Keep attribution beside the portable runtime bundle. Authoring data is optional.
foreach ($file in @('SOURCES.md', 'SYNTAXSPLAT-LICENSE', 'THREE-LICENSE')) {
    Copy-IfDifferent (Join-Path $Sources $file) (Join-Path $Output $file)
}
if ($AuthoringDirectory) {
    New-Item -ItemType Directory -Path $AuthoringDirectory -Force | Out-Null
    foreach ($file in @('complex.gcformproject', 'SOURCES.md', 'SYNTAXSPLAT-LICENSE', 'THREE-LICENSE',
        'cactus.ply', 'cactus.json', 'island.ply', 'island.json', 'reef.ply', 'reef.json')) {
        Copy-IfDifferent (Join-Path $Sources $file) (Join-Path $AuthoringDirectory $file)
    }
    foreach ($name in @('island', 'reef')) {
        $partFile = Join-Path $Sources "$name.parts.u32"
        if (Test-Path -LiteralPath $partFile -PathType Leaf) {
            Copy-IfDifferent $partFile (Join-Path $AuthoringDirectory "$name.parts.u32")
        }
    }
}
Write-Host "Ready: $manifestPath"
Write-Host 'Keep library.json, forms.gcforms and every referenced .gcmap together.'
