@echo off
call "%~dp0Deploy.cmd" -Full %*
exit /b %errorlevel%
