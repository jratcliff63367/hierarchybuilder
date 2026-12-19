@echo off
setlocal
pushd "%~dp0" || exit /b 1

if /i "%VSCMD_ARG_TGT_ARCH%"=="x64" goto build
set "finder=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%finder%" goto missing
set "vsdir="
for /f "usebackq tokens=*" %%i in (`"%finder%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "vsdir=%%i"
if not defined vsdir goto missing
call "%vsdir%\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 goto failed

:build
if not exist build mkdir build
pushd build || goto failed
cl /nologo /EHsc /O2 /MT /LD ..\HierarchyBuilder.cpp ..\HierarchyBuilderDLL.cpp /link /MACHINE:X64 /OUT:..\python\HierarchyBuilder.dll /IMPLIB:HierarchyBuilder.lib
if errorlevel 1 (
    popd
    goto failed
)
popd
echo Built python\HierarchyBuilder.dll
popd
exit /b 0

:missing
echo Cannot find the Visual Studio x64 C++ tools. Try the x64 Native Tools Command Prompt.
:failed
popd
exit /b 1
