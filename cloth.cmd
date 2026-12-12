@echo off
setlocal
pushd "%~dp0" || exit /b 1
xmake build cloth
if errorlevel 1 exit /b 1
xmake run cloth %*
set "cloth_result=%errorlevel%"
popd
exit /b %cloth_result%
