#!/bin/bash
# SYNOPSIS
#     Complete VSCode Uninstaller & Cleanup Script (v1.0.0)
# DESCRIPTION
#     Force-closes VSCode, uninstalls it via snap (bypassing snapshots), 
#     and nukes all config, extensions, and leftover snap data.
#     Compatible with Ubuntu 24.04.
# USAGE
#     ./code-os_prune.sh --confirm-nuke

VERSION="1.0.0"

if [ "$1" != "--confirm-nuke" ]; then
    echo -e "\e[33mSafety lock active. Please run with --confirm-nuke to execute the wipe.\e[0m"
    exit 1
fi

echo -e "\e[36mTargeting VSCode for termination on Ubuntu...\e[0m"

# 1. Kill running processes
# Using pkill to forcefully terminate any processes matching 'code'
pkill -f "code" > /dev/null 2>&1

# 2. Uninstall via snap and prevent snapshots
echo "Uninstalling application via snap..."
if command -v snap &> /dev/null; then
    # The --purge flag tells snap NOT to save a snapshot of the data
    sudo snap remove code --purge > /dev/null 2>&1
fi

# If a snapshot was already created previously, we can drop it by clearing the snap user directory
# 3. Nuke User Data, Snap Data, and Extensions
echo "Nuking ~/.config/Code, ~/.vscode, and ~/snap/code..."

PATHS_TO_NUKE=(
    "$HOME/.config/Code"
    "$HOME/.vscode"
    "$HOME/snap/code"
)

for TARGET_PATH in "${PATHS_TO_NUKE[@]}"; do
    if [ -d "$TARGET_PATH" ]; then
        rm -rf "$TARGET_PATH"
        echo -e "\e[32mObliterated: $TARGET_PATH\e[0m"
    fi
done

echo -e "\e[32mDone. VSCode is completely gone.\e[0m"
