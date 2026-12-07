<#
.SYNOPSIS
  Builds the Windows standalone player (rover baked in) and zips it for a GitHub release.

.DESCRIPTION
  1. Import the rover once:   powershell -ExecutionPolicy Bypass -File unity\run_feasibility.ps1
  2. Build:                   powershell -ExecutionPolicy Bypass -File unity\build_standalone.ps1 [-Variant tuned]
  Unity runs in batch mode and must be closed. Output (git-ignored):
    unity/dist/MRC-Rover-win64-<short commit>.zip   <- upload this to a GitHub release
  The zip holds MRC-Rover.exe, its data folder and a README.txt (controls, ROS note, asset notice).
  The build contains the OSU Robotics Club rover meshes: publish it only as a private or unlisted release
  until the club has given written permission (docs/risks.md).
#>
param(
    [string]$Variant = "tuned",
    [string]$UnityPath
)
$ErrorActionPreference = "Stop"
$project = Join-Path $PSScriptRoot "MRC-Rover"
if (-not $UnityPath) {
    $version = (Select-String -Path (Join-Path $project "ProjectSettings\ProjectVersion.txt") -Pattern "m_EditorVersion: (.+)").Matches[0].Groups[1].Value.Trim()
    $UnityPath = "C:\Program Files\Unity\Hub\Editor\$version\Editor\Unity.exe"
}
if (-not (Test-Path $UnityPath)) { throw "Unity not found at $UnityPath (pass -UnityPath)." }
if (-not (Test-Path (Join-Path $project "Assets\Robots\$Variant"))) {
    throw "Rover '$Variant' is not imported. Run unity\run_feasibility.ps1 first."
}

$commit = (git -C $PSScriptRoot rev-parse --short HEAD).Trim()
$changes = git -C $PSScriptRoot status --porcelain -- . ":!MRC-Rover/Assets/_Recovery*" ":!MRC-Rover/Assets/_Recovery.meta"
$dirty = [bool]$changes
if ($dirty) { Write-Host "Warning: uncommitted changes under unity/. The build will not match commit $commit exactly." -ForegroundColor Yellow }

$name = "MRC-Rover-win64-$commit"
$dist = Join-Path $PSScriptRoot "dist"
$stage = Join-Path $dist $name
$exe = Join-Path $stage "MRC-Rover.exe"
$log = Join-Path $dist "build.log"
Remove-Item $stage -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $stage | Out-Null

Write-Host "Building $name (Unity batch mode, a few minutes)..."
$unityArgs = @("-batchmode", "-nographics", "-quit", "-projectPath", "`"$project`"", "-executeMethod", "BuildStandalone.BuildFromCommandLine",
               "-variant", $Variant, "-output", "`"$exe`"", "-logFile", "`"$log`"")
$p = Start-Process -FilePath $UnityPath -ArgumentList $unityArgs -Wait -NoNewWindow -PassThru
if ($p.ExitCode -ne 0 -or -not (Test-Path $exe)) { Write-Host "Build failed (exit $($p.ExitCode)) - see $log" -ForegroundColor Red; exit 1 }

@"
MRC Rover simulation - Windows build ($commit)
Unity simulation of the OSU rover on a test course and a Utah-desert terrain. Double-click MRC-Rover.exe.

Keys: W/S + A/D (or arrows) drive, Shift faster, Space stop | 1-9, Q/E move an arm joint, Z arm home, X stow
      T next test lane, G desert, R reset | right mouse, scroll orbit/zoom, C camera, H hide help

ROS 2 is optional: the build runs without it. To drive the rover from ROS 2, start the endpoint described in
ros2/README.md of the repository (https://github.com/manoji360/MRC-Simulation) and run MRC-Rover.exe -ros (add -ros-osu for the OSU drive-controller topics)

This build contains rover models owned by the OSU Robotics Club. Do not redistribute it.
Tested on Windows 11 (project lead) and Windows 10 (a roommate's PC). Needs 64-bit Windows and a DirectX 11 or 12 GPU.
"@ | Set-Content (Join-Path $stage "README.txt") -Encoding utf8

$zip = Join-Path $dist "$name.zip"
Remove-Item $zip -ErrorAction SilentlyContinue
Compress-Archive -Path (Join-Path $stage "*") -DestinationPath $zip
$hash = (Get-FileHash $zip -Algorithm SHA256).Hash
Write-Host ""
Write-Host "Built: $zip  ($([math]::Round((Get-Item $zip).Length / 1MB, 1)) MB)" -ForegroundColor Cyan
Write-Host "SHA256: $hash"
Write-Host "Next: create a GitHub release for commit $commit, attach the zip, and ask someone outside the team to install it."
