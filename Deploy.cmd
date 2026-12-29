@echo off
setlocal
rem Load Windows PowerShell's own modules when launched from PowerShell 7.
set "PSModulePath="
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\deploy.ps1" %*
set "result=%errorlevel%"
pause
exit /b %result%
