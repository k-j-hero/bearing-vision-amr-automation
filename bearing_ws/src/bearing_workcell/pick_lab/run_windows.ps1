[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$IsaacSim,
    [Parameter(Mandatory)][string]$IsaacLab,
    [string]$PythonDependencies,
    [string[]]$TrainArgs = @()
)

$ErrorActionPreference = 'Stop'
$simRoot = (Resolve-Path -LiteralPath $IsaacSim).Path
$labRoot = (Resolve-Path -LiteralPath $IsaacLab).Path
$simPython = Join-Path $simRoot 'python.bat'
$labSource = Join-Path $labRoot 'source'
$baseKit = Join-Path $labRoot 'apps/isaaclab.python.headless.kit'
if (!(Test-Path -LiteralPath $simPython) -or !(Test-Path -LiteralPath $baseKit)) {
    throw 'Provide an Isaac Sim binary directory and an Isaac Lab 3 source checkout.'
}

$packagePaths = @((Split-Path -Parent $PSScriptRoot))
if ($PythonDependencies) { $packagePaths += (Resolve-Path -LiteralPath $PythonDependencies).Path }
$packagePaths += @(Get-ChildItem -LiteralPath $labSource -Directory | ForEach-Object FullName)
$packagePaths += @(
    (Join-Path $simRoot 'extsDeprecated/omni.isaac.ml_archive/pip_prebundle'),
    (Join-Path $simRoot 'exts/omni.pip.compute/pip_prebundle'),
    (Join-Path $simRoot 'exts/omni.isaac.core_archive/pip_prebundle')
)
$exts = Join-Path $simRoot 'extscache'
$archive = Get-ChildItem -LiteralPath $exts -Directory -Filter 'omni.kit.pip_archive-*' | Select-Object -First 1
$warp = Get-ChildItem -LiteralPath $exts -Directory -Filter 'omni.warp.core-*' | Select-Object -First 1
if ($archive) { $packagePaths += Join-Path $archive.FullName 'pip_prebundle' }
if ($warp) { $packagePaths += $warp.FullName }

# PhysX is the only physics backend used here. Resolve the Lab extensions relative to this checkout.
$kitText = Get-Content -LiteralPath $baseKit -Raw -Encoding UTF8
$kitText = $kitText -replace '(?m)^"isaaclab_(newton|assets|tasks|mimic|rl)"\s*=.*\r?\n',''
$kitText = $kitText.Replace('${app}/../source', $labSource.Replace('\','/'))
$kitText = $kitText.Replace('${app}', (Join-Path $labRoot 'apps').Replace('\','/'))
$kitDir = Join-Path ([IO.Path]::GetTempPath()) ('bearing.pick.' + [guid]::NewGuid().ToString('N'))
New-Item -Path $kitDir -ItemType Directory | Out-Null
$experience = Join-Path $kitDir 'bearing.pick.kit'
[IO.File]::WriteAllText($experience, $kitText, [Text.UTF8Encoding]::new($false))
$oldPythonPath = $env:PYTHONPATH
$oldEncoding = $env:PYTHONIOENCODING
try {
    $env:PYTHONPATH = (@($packagePaths) + @($oldPythonPath) | Where-Object { $_ }) -join [IO.Path]::PathSeparator
    $env:PYTHONIOENCODING = 'utf-8'
    & $simPython -m pick_lab.train --device cuda:0 --experience $experience @TrainArgs
    if ($LASTEXITCODE) { throw "Isaac Lab exited with code $LASTEXITCODE." }
} finally {
    $env:PYTHONPATH = $oldPythonPath
    $env:PYTHONIOENCODING = $oldEncoding
    Remove-Item -LiteralPath $experience
    [IO.Directory]::Delete($kitDir, $false)
}
