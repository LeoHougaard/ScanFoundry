@echo off
setlocal
pushd "%~dp0"
if not defined VCToolsInstallDir call "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
cl /nologo /O1 /EHsc /std:c++17 /Feinspire-mf.exe /Fo"%TEMP%\inspire-mf.obj" sensor.cpp /link mfplat.lib mfreadwrite.lib mf.lib mfuuid.lib ole32.lib shlwapi.lib
popd
