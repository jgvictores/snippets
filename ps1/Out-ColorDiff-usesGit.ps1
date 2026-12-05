[CmdletBinding()]
param(
    # Capture all arguments passed by the wrapper/SVN
    [Parameter(ValueFromRemainingArguments = $true)]
    $AllArgs
)

# SVN passes many arguments (flags, labels, etc.).
# We only care about the last two, which are the temporary file paths to compare.
$OldFile = $AllArgs[-2]
$NewFile = $AllArgs[-1]

# Run the diff. 
# We use 'git diff --no-index' because it produces the standard format 
# and handles large files efficiently.
# 2>&1 redirects errors (like "file not found") so we can see them.
$diffOutput = git diff --no-index --color=never "$OldFile" "$NewFile" 2>&1

foreach ($line in $diffOutput) {
    if ($line -match '^(diff|index|old mode|new mode|new file|deleted file|@@|\+\+\+|---)') {
        # Metadata, headers, and file info in Cyan
        Write-Host -ForegroundColor Cyan $line
    }
    elseif ($line -match '^[<|-]') {
        # Removed lines in Red
        Write-Host -ForegroundColor Red $line
    }
    elseif ($line -match '^[>|+]') {
        # Added lines in Green
        Write-Host -ForegroundColor Green $line
    }
    else {
        # Unchanged code context in default color
        Write-Host $line
    }
}