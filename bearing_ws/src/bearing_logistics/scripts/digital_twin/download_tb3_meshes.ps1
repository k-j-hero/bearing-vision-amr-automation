$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..\..\..\..\..")).Path
$out = Join-Path $root "logs\dev\digital_twin\tb3_meshes"
New-Item -ItemType Directory -Force -Path $out | Out-Null
$base = "https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3/humble/turtlebot3_description/meshes"
$files = @{
  "waffle_pi_base.stl" = "$base/bases/waffle_pi_base.stl"
  "left_tire.stl"      = "$base/wheels/left_tire.stl"
  "right_tire.stl"     = "$base/wheels/right_tire.stl"
  "lds.stl"            = "$base/sensors/lds.stl"
}
foreach ($k in $files.Keys) {
  Invoke-WebRequest -Uri $files[$k] -OutFile (Join-Path $out $k) -UseBasicParsing -TimeoutSec 20
  Write-Host "OK: $k"
}
Write-Host "Downloaded official ROBOTIS Waffle Pi STLs to $out"
