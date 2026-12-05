<#
.SYNOPSIS
    Complete VSCode Uninstaller & Cleanup Script (v1.3.0)
.DESCRIPTION
    Force-closes VSCode, uninstalls it via winget, and nukes all AppData, Extensions, and Registry keys.
    Fully compatible with Windows 10 and Windows 11.
.USAGE
    .\Nuke-VSCode.ps1 -ConfirmNuke $true
#>

param (
    [switch]$ConfirmNuke
)

if (-not $ConfirmNuke) {
    Write-Host "Safety lock active. Please run with -ConfirmNuke `$true to execute the wipe." -ForegroundColor Yellow
    exit
}

Write-Host "Targeting VSCode for termination..." -ForegroundColor Cyan

# 1. Kill running processes
Stop-Process -Name "Code" -Force -ErrorAction SilentlyContinue

# 2. Uninstall via winget
Write-Host "Uninstalling application..."
winget uninstall --id Microsoft.VisualStudioCode --silent --accept-source-agreements

# 3. Nuke User Data and Extensions
Write-Host "Nuking %APPDATA% and %USERPROFILE%\.vscode..."
$pathsToNuke = @(
    "$env:APPDATA\Code",
    "$env:LOCALAPPDATA\Programs\Microsoft VS Code",
    "$env:USERPROFILE\.vscode"
)

foreach ($path in $pathsToNuke) {
    if (Test-Path $path) {
        Remove-Item -Path $path -Recurse -Force -ErrorAction SilentlyContinue
        Write-Host "Obliterated: $path" -ForegroundColor Green
    }
}

# 4. Registry Nuke
Write-Host "Scrubbing Registry..."
$regPath = "HKCU:\SOFTWARE\Microsoft\VSCode"
if (Test-Path $regPath) {
    Remove-Item -Path $regPath -Recurse -Force -ErrorAction SilentlyContinue
    Write-Host "Registry key wiped." -ForegroundColor Green
}

Write-Host "Done. VSCode is completely gone." -ForegroundColor Green