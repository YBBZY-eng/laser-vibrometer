@echo off
setlocal
cd /d "%~dp0.."
where cl >nul 2>&1 || (echo Open a Visual Studio x64 Developer Command Prompt. & exit /b 1)
if not exist "tests\out" mkdir "tests\out"
if not defined LidarSdkDir set "LidarSdkDir=%CD%\SDK"
cl /nologo /EHsc /std:c++20 /utf-8 tests\sdk_diagnostics.cpp /I"%LidarSdkDir%\include" /Fetests\out\sdk_diagnostics.exe /Fotests\out\sdk_diagnostics.obj /link /LIBPATH:"%LidarSdkDir%\lib" osp_lidar_net.lib
if errorlevel 1 exit /b 1
copy /Y "%LidarSdkDir%\dll\osp_lidar_net.dll" tests\out\osp_lidar_net.dll
if errorlevel 1 exit /b 1
tests\out\sdk_diagnostics.exe
exit /b %errorlevel%
