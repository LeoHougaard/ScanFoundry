@echo off
setlocal
pushd "%~dp0"
if not defined VCToolsInstallDir call "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if not defined INSPIRE_DEPS if exist "%LOCALAPPDATA%\Inspire Fusion\build-deps\build\OrcaSlicer_dep\usr\local\staticlib\opencv_world460.lib" set "INSPIRE_DEPS=%LOCALAPPDATA%\Inspire Fusion\build-deps\build\OrcaSlicer_dep\usr\local"
if not defined INSPIRE_DEPS (
  echo Set INSPIRE_DEPS to the dependency prefix. See BUILDING.md. 1>&2
  popd
  exit /b 1
)
set "D=%INSPIRE_DEPS%"
if not defined INSPIRE_OPENCL_INCLUDE set "INSPIRE_OPENCL_INCLUDE=%D%\..\..\..\dep_OpenCV-prefix\src\dep_OpenCV\3rdparty\include\opencl\1.2"
rc /nologo /fo "%TEMP%\inspire-studio.res" studio.rc
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /utf-8 /O2 /arch:AVX2 /DNOMINMAX /D_CRT_SECURE_NO_WARNINGS /MD /EHsc /I"%D%\include" /I"%INSPIRE_OPENCL_INCLUDE%" /Fe"InspireFusion.exe" /Fo"%TEMP%\inspire-desktop.obj" desktop.cpp "%TEMP%\inspire-studio.res" /link /SUBSYSTEM:WINDOWS /OPT:REF /OPT:ICF /LIBPATH:"%D%\staticlib" /LIBPATH:"%D%\lib" opencv_world460.lib ippiw.lib ippicvmt.lib turbojpeg-static.lib zlib.lib /NODEFAULTLIB:LIBCMT user32.lib gdi32.lib comdlg32.lib shell32.lib comctl32.lib dwmapi.lib mfplat.lib mfreadwrite.lib mf.lib mfuuid.lib ole32.lib shlwapi.lib
set "rc=%errorlevel%"
popd
exit /b %rc%
