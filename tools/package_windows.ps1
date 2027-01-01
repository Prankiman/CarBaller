# Assembles a distributable Windows zip for carballer.
#
#   powershell -ExecutionPolicy Bypass -File tools\package_windows.ps1 -Version 0.3.0
#
# Requires a Release build (tools\build_windows.ps1) and vcpkg with SDL2 + GLEW.
# Produces dist/carballer-<version>-windows-x86_64.zip and its .sha256.

[CmdletBinding()]
param(
    [string]$Version = $env:CARBALLER_VERSION,

    [string]$BuildDir = '',

    [string]$DistDir = '',

    [string]$VcpkgRoot = ''
)

$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $PSScriptRoot

if (-not $Version) {
    throw 'Version is required: pass -Version 0.3.0 or set CARBALLER_VERSION.'
}
if ($Version -notmatch '^[0-9]+\.[0-9]+\.[0-9]+$') {
    throw "Invalid version '$Version' (expected form X.Y.Z)."
}

if (-not $BuildDir) {
    $BuildDir = Join-Path $Root 'build'
}
$BuildDir = [System.IO.Path]::GetFullPath($BuildDir)

if (-not $DistDir) {
    $DistDir = Join-Path $Root 'dist'
}
$DistDir = [System.IO.Path]::GetFullPath($DistDir)

function Write-Step([string]$Message) {
    Write-Host "==> $Message" -ForegroundColor Cyan
}

function Find-Command([string]$Name) {
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return $null
}

function Resolve-VcpkgRoot {
    if ($VcpkgRoot) { return $VcpkgRoot }
    if ($env:VCPKG_ROOT) { return $env:VCPKG_ROOT }
    if ($env:VCPKG_INSTALLATION_ROOT) { return $env:VCPKG_INSTALLATION_ROOT }

    $exe = Find-Command 'vcpkg'
    if ($exe) { return Split-Path -Parent $exe }
    return $null
}

# Locate the release build of the game executable.
$exe = Join-Path $BuildDir 'Release/carballer.exe'
if (-not (Test-Path $exe)) {
    $exe = Join-Path $BuildDir 'carballer.exe'
}
if (-not (Test-Path $exe)) {
    $found = Get-ChildItem -Path $BuildDir -Recurse -Filter 'carballer.exe' -File -ErrorAction SilentlyContinue |
             Select-Object -First 1
    if ($found) { $exe = $found.FullName }
}
if (-not (Test-Path $exe)) {
    throw "No carballer.exe found under $BuildDir - build the Release configuration first."
}

# Arena collision meshes are gitignored and must be present in the package.
$missing = @()
for ($i = 0; $i -le 15; $i++) {
    $mesh = Join-Path $Root "assets/collision_meshes/soccar/mesh_$i.cmf"
    if (-not (Test-Path $mesh) -or (Get-Item $mesh).Length -le 8) {
        $missing += $i
    }
}
if ($missing.Count -gt 0) {
    throw "$($missing.Count)/16 arena collision meshes missing - run tools/fetch_assets.sh first."
}

$vcpkg = Resolve-VcpkgRoot
if (-not $vcpkg) {
    throw 'vcpkg was not found; pass -VcpkgRoot or set VCPKG_ROOT / VCPKG_INSTALLATION_ROOT.'
}

$installed = Join-Path $vcpkg 'installed/x64-windows'
function Find-RuntimeDll([string]$Name) {
    $direct = Join-Path $installed "bin/$Name"
    if (Test-Path $direct) { return $direct }
    $found = Get-ChildItem -Path $installed -Recurse -Filter $Name -File -ErrorAction SilentlyContinue |
             Select-Object -First 1
    if ($found) { return $found.FullName }
    throw "Runtime DLL $Name not found under $installed - run tools/build_windows.ps1 first."
}

$dlls = @(
    (Find-RuntimeDll 'SDL2.dll'),
    (Find-RuntimeDll 'glew32.dll')
)

$Name = "carballer-$Version-windows-x86_64"
$Stage = Join-Path $DistDir $Name
$Zip = Join-Path $DistDir "$Name.zip"
$Sha = "$Zip.sha256"

Write-Step "staging $Name"
if (Test-Path $Stage) { Remove-Item -Recurse -Force $Stage }
New-Item -ItemType Directory -Force -Path $Stage | Out-Null
New-Item -ItemType Directory -Force -Path $DistDir | Out-Null

Copy-Item -Force $exe (Join-Path $Stage 'carballer.exe')
foreach ($dll in $dlls) {
    Copy-Item -Force $dll (Join-Path $Stage (Split-Path -Leaf $dll))
}

Write-Step 'copying assets and docs'
Copy-Item -Recurse -Force (Join-Path $Root 'assets') (Join-Path $Stage 'assets')
if (Test-Path (Join-Path $Root 'docs/screenshots')) {
    New-Item -ItemType Directory -Force -Path (Join-Path $Stage 'docs') | Out-Null
    Copy-Item -Recurse -Force (Join-Path $Root 'docs/screenshots') (Join-Path $Stage 'docs/screenshots')
}
if (Test-Path (Join-Path $Root 'docs/RELEASE_WINDOWS.md')) {
    Copy-Item -Force (Join-Path $Root 'docs/RELEASE_WINDOWS.md') (Join-Path $Stage 'README-WINDOWS.md')
}
Copy-Item -Force (Join-Path $Root 'README.md'), (Join-Path $Root 'LICENSE') $Stage

$launcher = "@echo off`r`ncd /d `"%~dp0`"`r`nstart `"`" `"%~dp0carballer.exe`" %*`r`n"
[System.IO.File]::WriteAllText((Join-Path $Stage 'carballer.bat'), $launcher, [System.Text.Encoding]::ASCII)

Write-Step 'packaging'
if (Test-Path $Zip) { Remove-Item -Force $Zip }
Compress-Archive -Path $Stage -DestinationPath $Zip -CompressionLevel Optimal

$hash = (Get-FileHash -Algorithm SHA256 -Path $Zip).Hash.ToLowerInvariant()
[System.IO.File]::WriteAllText($Sha, "$hash  $(Split-Path -Leaf $Zip)`n", [System.Text.Encoding]::ASCII)

Write-Host "OK: $Zip" -ForegroundColor Green
Get-Item $Zip | Select-Object Name, Length
Get-Content $Sha
