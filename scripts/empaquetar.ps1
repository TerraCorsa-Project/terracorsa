# SPDX-License-Identifier: AGPL-3.0-or-later
#
# Builds the Windows package: terracorsa-<version>-windows-x64.zip (+ .sha256).
#
# Same contents as the Linux package (the list comes from
# scripts/paquete-contenido.txt, which scripts/empaquetar.sh reads too): the two
# executables, LICENSE, README.md, README.en.md, CONTRIBUTING.md, docs/, a short
# LEEME.txt, the third-party license notice and SHA256SUMS.
#
# Usage: scripts\empaquetar.ps1 [-Version X.Y.Z] [-BuildProfile release|debug]
#                               [-OutDir DIR] [-NoBuild] [-Check] [-Offline]
#
# Exit codes: 0 done, 1 packaging error, 3 the build failed.
#
# The parameters are the PowerShell spelling of the flags of
# scripts/empaquetar.sh, which translates them and calls this file when it runs
# under Git Bash.

[CmdletBinding()]
param(
    [string] $Version = '',
    [string] $BuildProfile = 'release',
    [string] $OutDir = 'dist',
    [switch] $NoBuild,
    [switch] $Check,
    [switch] $Offline,
    [switch] $Help
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root = Split-Path -Parent $Here
Set-Location $Root

function Write-Say([string] $Message) { Write-Host $Message }
function Write-Warn([string] $Message) { [Console]::Error.WriteLine($Message) }
# Get-FileHash without its module, which Windows PowerShell does not find when it
# is started from PowerShell 7.
function Get-Sha256([string] $Path) {
    $sha = [Security.Cryptography.SHA256]::Create()
    $stream = [IO.File]::OpenRead((Resolve-Path -LiteralPath $Path).Path)
    try { -join ($sha.ComputeHash($stream) | ForEach-Object { $_.ToString('x2') }) }
    finally { $stream.Dispose(); $sha.Dispose() }
}
function Stop-Packaging([string] $Message, [int] $Code = 1) {
    Write-Warn "empaquetar: $Message"
    exit $Code
}

if ($Help) {
    @'
Empaqueta TerraCorsa para Windows: terracorsa-<version>-windows-x64.zip (+ .sha256).

Uso: scripts\empaquetar.ps1 [-Version X.Y.Z] [-BuildProfile release|debug]
                            [-OutDir DIR] [-NoBuild] [-Check] [-Offline]

  -Version X.Y.Z        version del paquete (por defecto, la de Cargo.toml;
                        si no coincide con Cargo.toml, se para)
  -BuildProfile         perfil de compilacion (por defecto, release)
  -OutDir DIR           carpeta de salida (por defecto, dist\)
  -NoBuild              no compila; usa lo que ya haya en target\
  -Check                descomprime el paquete y arranca el terracorsa de dentro
  -Offline              cargo sin red
  -Help                 esto
'@ | Write-Host
    exit 0
}

if ($BuildProfile -ne 'release' -and $BuildProfile -ne 'debug') {
    Stop-Packaging "-BuildProfile solo admite release o debug, no '$BuildProfile'" 2
}

if (-not [Environment]::Is64BitOperatingSystem) {
    Stop-Packaging 'este paquete es solo para sistemas de 64 bits' 2
}

# --- Version ---------------------------------------------------------------
$ManifestVersion = $null
$inside = $false
foreach ($line in Get-Content 'Cargo.toml') {
    if ($line -match '^\[workspace\.package\]') { $inside = $true; continue }
    if ($line -match '^\[') { $inside = $false }
    if ($inside -and $line -match '^\s*version\s*=\s*"([^"]*)"') {
        $ManifestVersion = $Matches[1]
        break
    }
}
if (-not $ManifestVersion) {
    Stop-Packaging 'no encuentro la version en [workspace.package] de Cargo.toml'
}
if ($Version -and $Version -ne $ManifestVersion) {
    Stop-Packaging ("me pides la version {0} y Cargo.toml dice {1}: sube la version en Cargo.toml primero" -f $Version, $ManifestVersion)
}
if (-not $Version) { $Version = $ManifestVersion }

$platform = 'windows-x64'
$Name = "terracorsa-$Version-$platform"
$Archive = "$Name.zip"
$Stage = Join-Path $OutDir $Name
$Cargo = if ($env:CARGO) { $env:CARGO } else { 'cargo' }

if (-not (Test-Path (Join-Path $Here 'paquete-contenido.txt'))) {
    Stop-Packaging 'falta scripts/paquete-contenido.txt'
}

if ($BuildProfile -ne 'release') {
    Write-Warn "empaquetar: aviso, perfil $BuildProfile`: no es lo que se publica y se llama igual que el paquete de release; usa -OutDir otro-sitio si no quieres pisarlo"
}

Write-Say "empaquetar: TerraCorsa $Version para $platform (perfil $BuildProfile)"

# --- 1. Build --------------------------------------------------------------
# Only `build`: it already downloads what it needs, and a bare `fetch` does not
# take the -j that the shared wrappers put in the middle of the command line.
if (-not $NoBuild) {
    Write-Say "empaquetar: compilando $Version en perfil $BuildProfile con $Cargo"
    $commonArgs = @()
    if ($Offline) { $commonArgs += '--offline' }
    # The panic messages carry the path of every source file: without this, the
    # home folder (and the user name in it) of whoever builds is in the package.
    $flags = @()
    if ($env:RUSTFLAGS) { $flags += $env:RUSTFLAGS -split '\s+' | Where-Object { $_ } }
    $homes = @(@($HOME, 'home'), @($env:RUSTUP_HOME, 'rustup'), @($env:CARGO_HOME, 'cargo'), @("$Root", 'terracorsa'))
    foreach ($pair in $homes) {
        if ($pair[0]) { $flags += "--remap-path-prefix=$($pair[0])=$($pair[1])" }
    }
    $env:CARGO_ENCODED_RUSTFLAGS = $flags -join [char] 0x1f
    & $Cargo build --locked --profile $BuildProfile -p terracorsa-cli -p terracorsa-app @commonArgs
    if ($LASTEXITCODE -ne 0) { Stop-Packaging "cargo build fallo ($LASTEXITCODE)" 3 }
} else {
    Write-Say 'empaquetar: sin compilar (-NoBuild)'
}

$TargetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { 'target' }
$BinDir = Join-Path $TargetDir $BuildProfile
foreach ($binary in @('terracorsa.exe', 'terracorsa-app.exe')) {
    if (-not (Test-Path (Join-Path $BinDir $binary))) {
        Stop-Packaging "no esta $BinDir\$binary; compila antes (sin -NoBuild)"
    }
    $bytes = [IO.File]::ReadAllBytes((Resolve-Path (Join-Path $BinDir $binary)).Path)
    if ([Text.Encoding]::GetEncoding(28591).GetString($bytes).IndexOf("$HOME\", [StringComparison]::OrdinalIgnoreCase) -ge 0) {
        Stop-Packaging "$binary lleva dentro la ruta de tu carpeta personal; compila con este script (sin -NoBuild)"
    }
}

# --- 2. Staging ------------------------------------------------------------
Write-Say "empaquetar: preparando $Stage"
if (Test-Path $Stage) { Remove-Item -Recurse -Force $Stage }
New-Item -ItemType Directory -Path $Stage -Force | Out-Null
foreach ($entry in Get-Content (Join-Path $Here 'paquete-contenido.txt')) {
    $entry = $entry.TrimEnd("`r")
    if (-not $entry -or $entry.StartsWith('#')) { continue }
    if (-not (Test-Path $entry)) {
        Stop-Packaging "paquete-contenido.txt pide '$entry', que no existe"
    }
    Copy-Item -Recurse -Force -Path $entry -Destination $Stage
}
foreach ($binary in @('terracorsa.exe', 'terracorsa-app.exe')) {
    Copy-Item -Force (Join-Path $BinDir $binary) (Join-Path $Stage $binary)
}

# --- 3. LEEME.txt ----------------------------------------------------------
$Leeme = @"
TerraCorsa ${Version}: paquete para $platform
==============================================================

Que hay aqui
  terracorsa.exe              linea de ordenes
  terracorsa-app.exe          aplicacion de escritorio
  docs\                       como funciona, arquitectura y problemas
  LICENSE                     AGPL-3.0-or-later, el texto completo
  LICENCIAS-TERCEROS.txt      licencias de las bibliotecas que van dentro
  SHA256SUMS                  sumas SHA-256 de los dos ejecutables

Como arrancar
  Aplicacion:        terracorsa-app.exe
  Linea de ordenes:  terracorsa.exe --help

Requisitos
  - curl en el PATH: es lo que descarga los datos y las texturas (Windows 10 y 11
    lo traen de serie).
  - WebView2: viene con Windows 11 y con Windows 10 actualizado; si la ventana no
    abre, instala el Runtime de WebView2 de Microsoft.
  - Assetto Corsa (2014) para conducir las pistas; Custom Shaders Patch, opcional.
  - No hace falta conexion para generar desde una region ya descargada.

Modos de carga (--profile): tranquilo, equilibrado o a-tope. La pista es la
misma; solo cambian la carga del PC y el tiempo.

Tu primer tramo
  terracorsa.exe estimate --bbox sur,oeste,norte,este
  terracorsa.exe build --name tramo --mode rally --profile equilibrado --bbox sur,oeste,norte,este --waypoints "lat,lon;lat,lon" --out .\out\tramo --online
  Copia .\out\tramo a assettocorsa\content\tracks\tramo y aparecera en el juego.

Comprobar lo que has descargado
  Desde la carpeta donde este el .zip, en PowerShell:
    Get-FileHash $Archive -Algorithm SHA256
  y comparalo con el contenido de $Archive.sha256.
  Dentro del paquete, las sumas de los ejecutables estan en SHA256SUMS.

Mas documentacion: README.md, README.en.md y docs\.
Licencia: AGPL-3.0-or-later (LICENSE). Avisos de terceros: LICENCIAS-TERCEROS.txt.
"@
[IO.File]::WriteAllText((Join-Path $Stage 'LEEME.txt'), ($Leeme -replace "`r`n", "`n"), (New-Object Text.UTF8Encoding($false)))

# --- 4. Third-party licenses ----------------------------------------------
$Python = $null
foreach ($candidate in @('python3', 'python', 'py')) {
    if (Get-Command $candidate -ErrorAction SilentlyContinue) { $Python = $candidate; break }
}
if (-not $Python) {
    Stop-Packaging 'hace falta Python 3 para el aviso de licencias (scripts/licencias.py)'
}
$LicenseArgs = @((Join-Path $Here 'licencias.py'), '--out', (Join-Path $Stage 'LICENCIAS-TERCEROS.txt'), '--version', $Version)
if ($Offline) { $LicenseArgs += '--offline' }
& $Python @LicenseArgs
if ($LASTEXITCODE -ne 0) {
    Stop-Packaging 'las licencias de las dependencias no valen para AGPL-3.0-or-later'
}

# --- 5. SHA256SUMS inside the package -------------------------------------
$sums = foreach ($binary in @('terracorsa.exe', 'terracorsa-app.exe')) {
    $hash = Get-Sha256 (Join-Path $Stage $binary)
    "$hash  $binary"
}
[IO.File]::WriteAllText((Join-Path $Stage 'SHA256SUMS'), (($sums -join "`n") + "`n"), (New-Object Text.UTF8Encoding($false)))

# --- 6. Archive, reproducible ---------------------------------------------
$Epoch = 0
if ($env:SOURCE_DATE_EPOCH) {
    $Epoch = [int64] $env:SOURCE_DATE_EPOCH
} elseif (Get-Command git -ErrorAction SilentlyContinue) {
    $commitTime = & git log -1 --format=%ct 2>$null
    if ($LASTEXITCODE -eq 0 -and $commitTime) { $Epoch = [int64] $commitTime }
}
$when = [DateTimeOffset]::FromUnixTimeSeconds($Epoch).UtcDateTime
Get-ChildItem -Recurse -Force -LiteralPath $Stage | ForEach-Object { $_.LastWriteTimeUtc = $when }
(Get-Item -LiteralPath $Stage).LastWriteTimeUtc = $when

if (-not (Test-Path $OutDir)) { New-Item -ItemType Directory -Path $OutDir -Force | Out-Null }
$ArchivePath = (Join-Path (Resolve-Path $OutDir).Path $Archive)
if (Test-Path $ArchivePath) { Remove-Item -Force $ArchivePath }
Add-Type -AssemblyName System.IO.Compression.FileSystem
[IO.Compression.ZipFile]::CreateFromDirectory(
    (Resolve-Path $Stage).Path,
    $ArchivePath,
    [IO.Compression.CompressionLevel]::Optimal,
    $true)

$ArchiveHash = Get-Sha256 $ArchivePath
[IO.File]::WriteAllText("$ArchivePath.sha256", "$ArchiveHash  $Archive`n", (New-Object Text.UTF8Encoding($false)))

# --- 7. Optional smoke check ----------------------------------------------
if ($Check) {
    $Temp = Join-Path ([IO.Path]::GetTempPath()) ("terracorsa-check-" + [Guid]::NewGuid().ToString('N'))
    try {
        New-Item -ItemType Directory -Path $Temp -Force | Out-Null
        [IO.Compression.ZipFile]::ExtractToDirectory($ArchivePath, $Temp)
        $output = & (Join-Path $Temp "$Name\terracorsa.exe") --help
        if ($LASTEXITCODE -ne 0) { Stop-Packaging 'el terracorsa.exe del paquete no arranca' }
        if (($output -join "`n") -notmatch 'TerraCorsa CLI') {
            Stop-Packaging 'el terracorsa.exe del paquete no da su ayuda'
        }
        Write-Say 'empaquetar: comprobado que el terracorsa.exe del paquete arranca (--help)'
    } finally {
        if (Test-Path $Temp) { Remove-Item -Recurse -Force $Temp }
    }
}

$size = (Get-Item $ArchivePath).Length
Write-Say ("empaquetar: hecho {0} ({1} bytes, {2} MiB)" -f $ArchivePath, $size, [int]($size / 1048576))
Write-Say "empaquetar: sumas en $ArchivePath.sha256"
Write-Say "$ArchiveHash  $Archive"
exit 0
