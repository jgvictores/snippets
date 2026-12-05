fnm env --use-on-cd | Out-String | Invoke-Expression

# Suggested PowerShell Profile Additions
function cbpatch {
    $PatchContent = Get-Clipboard -Raw
    if ([string]::IsNullOrWhiteSpace($PatchContent)) {
        Write-Error "[cbpatch] Clipboard is empty."
        return
    }

    # 1. Normalize line endings to LF so regex behaves predictably
    $PatchContent = $PatchContent -replace "`r`n", "`n"
    $PatchContent = $PatchContent -replace "`r", "`n"

    # 2. AI-Output Proofing: Replace Non-Breaking Spaces (NBSP) with regular spaces
    $PatchContent = $PatchContent.Replace([char]160, ' ')

    # 3. AI-Output Proofing: Add the mandatory leading space to truly empty context lines
    $PatchContent = $PatchContent -replace '(?m)^$', ' '

    # 4. GNU patch strictly requires a trailing newline
    if (-not $PatchContent.EndsWith("`n")) {
        $PatchContent += "`n"
    }

    $TempFile = [System.IO.Path]::GetTempFileName()

    # Force strict UTF-8 without BOM encoding
    $utf8NoBom = New-Object System.Text.UTF8Encoding $false
    [System.IO.File]::WriteAllText($TempFile, $PatchContent, $utf8NoBom)

    try {
        # Execute patch (-l tells it to ignore whitespace/indentation inconsistencies)
        patch.exe -i $TempFile -l --no-backup-if-mismatch $args
        if ($LASTEXITCODE -eq 0) {
            Write-Host "[cbpatch] Applied clipboard patch $args" -ForegroundColor Green
        } else {
            Write-Host "[cbpatch] Failed to apply clipboard patch $args" -ForegroundColor Red
        }
    } finally {
        Remove-Item -Path $TempFile -Force -ErrorAction SilentlyContinue
    }
}

function cbout ($File) {
    if (-not $File) { Write-Error "Usage: cbout filename.ext"; return }

    $CleanContent = Get-Clipboard -Raw
    if ([string]::IsNullOrWhiteSpace($CleanContent)) {
        Write-Error "[cbout] Clipboard is empty. Aborting to prevent wiping $File."
        return
    }

    $FullPath = Join-Path (Get-Location) $File

    # Workflow Protection: Abort if you accidentally still have the filename in your clipboard
    $TrimmedClipboard = $CleanContent.Trim()
    if ($TrimmedClipboard -eq $File.Trim() -or $TrimmedClipboard -eq $FullPath.Trim()) {
        Write-Error "[cbout] Clipboard contains the filename instead of code. Aborting to prevent wiping $File."
        return
    }

    $CleanContent = $CleanContent.Replace([char]160, ' ')

    $utf8NoBom = New-Object System.Text.UTF8Encoding $false
    [System.IO.File]::WriteAllText($FullPath, $CleanContent, $utf8NoBom)

    Write-Host "[cbout] Wrote clipboard contents to $File" -ForegroundColor Green
}