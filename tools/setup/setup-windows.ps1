<#
.SYNOPSIS
  From a bare Windows PC to the humanoid's CAD, inside WSL (Ubuntu). Safe to run again: each step checks first.

.DESCRIPTION
  1. Turns on WSL (Windows Subsystem for Linux). The first time this needs administrator rights and ONE restart:
     the script says so and stops; restart, then run the same command again.
  2. Installs Ubuntu. It asks you to pick a Linux user name and password (any you like; the password is for 'sudo').
     If it leaves you at a Linux prompt, type: exit
  3. Installs git, curl and the CAD engine's system libraries in Ubuntu.
  4. Clones the repo into ~/humanoid (or updates it) and runs tools/setup/setup-wsl.sh: the CAD environment, the motor
     model, a test part, and Claude Code (unless -NoClaude).
  Nothing is installed on Windows itself except WSL and the Ubuntu app. To remove it all: wsl --unregister Ubuntu-24.04

.EXAMPLE
  # In PowerShell opened with "Run as administrator":
  powershell -ExecutionPolicy Bypass -File setup-windows.ps1 -RepoUrl https://github.com/<owner>/humanoid.git
#>
param(
  [Parameter(Mandatory = $true)][string]$RepoUrl,
  [string]$Branch = "main",
  [string]$Distro = "Ubuntu-24.04",
  [string]$Folder = "humanoid",
  [switch]$NoClaude
)

$ErrorActionPreference = "Continue"  # native commands are checked by exit code below (PS 5.1 turns their stderr into errors)
$env:WSL_UTF8 = "1"  # without it wsl.exe prints UTF-16, which breaks reading its output

function Step([string]$msg) { Write-Host "`n==> $msg" -ForegroundColor Cyan }
function Fail([string]$msg) { Write-Host "`n$msg" -ForegroundColor Red; exit 1 }
function Is-Admin {
  $id = [Security.Principal.WindowsIdentity]::GetCurrent()
  return ([Security.Principal.WindowsPrincipal]$id).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}
# Run a bash command line inside the distro. --exec skips the Linux login shell's re-parsing; keep double quotes out
# of $cmd (Windows PowerShell 5.1 does not escape them when it starts wsl.exe) and use single quotes instead.
function In-Linux([string]$cmd, [string]$user = "") {
  # Out-Host: show the output without it becoming this function's return value.
  if ($user) { & wsl.exe -d $Distro -u $user --exec bash -lc $cmd | Out-Host } else { & wsl.exe -d $Distro --exec bash -lc $cmd | Out-Host }
  return $LASTEXITCODE
}
function Distro-Installed {
  $list = & wsl.exe --list --quiet 2>$null
  if ($LASTEXITCODE -ne 0) { return $false }
  return (($list -split "`r?`n" | ForEach-Object { $_.Trim() }) -contains $Distro)
}
foreach ($v in @($RepoUrl, $Branch, $Folder)) {
  if ($v -match "['`"\s]") { Fail "Quotes and spaces are not allowed in -RepoUrl, -Branch or -Folder: $v" }
}

# --- 1. WSL ---------------------------------------------------------------------------------------------------------
Step "Checking WSL"
$wslReady = $false
if (Get-Command wsl.exe -ErrorAction SilentlyContinue) {
  & wsl.exe --status *> $null
  $wslReady = ($LASTEXITCODE -eq 0)
}
if (-not $wslReady) {
  if (-not (Is-Admin)) { Fail "WSL is not installed yet. Open PowerShell with 'Run as administrator' and run this again." }
  Step "Installing WSL (Windows Subsystem for Linux)"
  & wsl.exe --install --no-distribution
  if ($LASTEXITCODE -ne 0) {
    Fail ("WSL did not install (exit $LASTEXITCODE). Check that virtualization is on in the BIOS/UEFI (Intel VT-x or " +
          "AMD-V/SVM) and that Windows is up to date, then run this again.")
  }
  Write-Host "`nWSL is installed. RESTART the PC, then run this same command again to carry on." -ForegroundColor Yellow
  exit 0
}
if (Is-Admin) { & wsl.exe --update *> $null }  # a current WSL; harmless if it already is

# --- 2. Ubuntu ------------------------------------------------------------------------------------------------------
if (-not (Distro-Installed)) {
  Step "Installing $Distro. Pick a Linux user name and password when it asks. If you end up at a Linux prompt, type: exit"
  & wsl.exe --install -d $Distro
  if (-not (Distro-Installed)) {
    Fail ("$Distro did not install. If an Ubuntu window opened, finish its user setup there, close it, and run this " +
          "again. If it failed with a virtualization error, turn on VT-x / AMD-V in the BIOS/UEFI.")
  }
}
$linuxUser = (& wsl.exe -d $Distro --exec whoami).Trim()
if ($linuxUser -eq "root") {
  # The first-run user setup was skipped: make a normal user (sudo) and make it the default.
  $name = Read-Host "Pick a Linux user name (lower case, no spaces)"
  if ($name -notmatch "^[a-z_][a-z0-9_-]*$") { Fail "Not a valid Linux user name: $name" }
  if ((In-Linux "id -u $name >/dev/null 2>&1 || useradd -m -s /bin/bash -G sudo $name" "root") -ne 0) { Fail "Could not create $name" }
  Write-Host "Set a password for $name (it is for 'sudo'):"
  & wsl.exe -d $Distro -u root --exec passwd $name
  if ((In-Linux "printf '[user]\ndefault=$name\n' >> /etc/wsl.conf" "root") -ne 0) { Fail "Could not set the default user" }
  & wsl.exe --terminate $Distro | Out-Null
  $linuxUser = (& wsl.exe -d $Distro --exec whoami).Trim()
}
Step "$Distro is ready (Linux user: $linuxUser)"

# --- 3. System packages (as root, so no password prompt) -----------------------------------------------------------
Step "Installing git, curl and the CAD engine's libraries in $Distro"
$apt = "export DEBIAN_FRONTEND=noninteractive; apt-get update -q && apt-get install -y -q git curl ca-certificates libgl1 libxrender1 libx11-6"
if ((In-Linux $apt "root") -ne 0) { Fail "apt-get failed: check the internet connection and run this again." }

# --- 4. The repo + the Linux half of the setup ---------------------------------------------------------------------
Step "Getting the repo ($RepoUrl, branch $Branch) into ~/$Folder"
$clone = "set -e; cd ~; if [ -d $Folder/.git ]; then cd $Folder; git fetch origin; git checkout $Branch; git pull --ff-only; " +
         "else git clone --branch $Branch $RepoUrl $Folder; fi"
if ((In-Linux $clone) -ne 0) {
  Fail "git failed. If ~/$Folder has local changes, commit or stash them in Ubuntu, then run this again."
}

Step "Running the Linux setup (tools/setup/setup-wsl.sh)"
$flags = ""
if ($NoClaude) { $flags = "--no-claude" }
if ((In-Linux "bash ~/$Folder/tools/setup/setup-wsl.sh $flags") -ne 0) { Fail "The Linux setup stopped with an error (see above)." }

Write-Host ""
Write-Host "All set. To work in it: open the Ubuntu app (or run: wsl -d $Distro), then: cd ~/$Folder" -ForegroundColor Green
Write-Host "The parts, in File Explorer: \\wsl.localhost\$Distro\home\$linuxUser\$Folder\prints" -ForegroundColor Green
