@echo off
REM Pass all arguments (%*) from SVN to the PowerShell script
powershell.exe -ExecutionPolicy Bypass -File "C:\Windows\System32\Out-ColorDiff.ps1" %*