[CmdletBinding()]
param(
    [Parameter(ValueFromRemainingArguments = $true)]
    $AllArgs
)

# 1. Extract File Paths
# SVN sends many args; the files to compare are always the last two.
$OldFile = $AllArgs[-2]
$NewFile = $AllArgs[-1]

# 2. Check if Git is available
if (Get-Command "git" -ErrorAction SilentlyContinue) {
    # --- GIT MODE (Preferred) ---
    # --no-index allows diffing two arbitrary files
    # --color=never ensures we get raw text to process ourselves
    $diffOutput = git diff --no-index --color=never "$OldFile" "$NewFile" 2>&1
    
    foreach ($line in $diffOutput) {
        if ($line -match '^(diff|index|old mode|new mode|new file|deleted file|@@|\+\+\+|---)') {
            Write-Host -ForegroundColor Cyan $line
        }
        elseif ($line -match '^[<|-]') {
            Write-Host -ForegroundColor Red $line
        }
        elseif ($line -match '^[>|+]') {
            Write-Host -ForegroundColor Green $line
        }
        else {
            Write-Host $line
        }
    }
}
else {
    # --- NATIVE POWERSHELL MODE (Fallback) ---
    Write-Host -ForegroundColor Yellow "Note: 'git' not found. Using native PowerShell diff."
    
    # Read file content safely
    if (Test-Path $OldFile) { $ContentOld = Get-Content $OldFile } else { $ContentOld = @() }
    if (Test-Path $NewFile) { $ContentNew = Get-Content $NewFile } else { $ContentNew = @() }

    $diffObject = Compare-Object -ReferenceObject $ContentOld -DifferenceObject $ContentNew

    foreach ($item in $diffObject) {
        if ($item.SideIndicator -eq '<=') {
            # Removed (Left side)
            Write-Host -ForegroundColor Red "- $($item.InputObject)"
        }
        elseif ($item.SideIndicator -eq '=>') {
            # Added (Right side)
            Write-Host -ForegroundColor Green "+ $($item.InputObject)"
        }
    }
}