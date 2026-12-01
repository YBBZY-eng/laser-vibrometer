@echo off
setlocal
cd /d "%~dp0.."
where cl >nul 2>&1 || (echo Open a Visual Studio x64 Developer Command Prompt. & exit /b 1)
if not exist "tests\out" mkdir "tests\out"
if not defined LidarSdkDir set "LidarSdkDir=%CD%\SDK"
cl /nologo /EHsc /std:c++20 /utf-8 /W4 /I Lidar /I "%LidarSdkDir%\include" tests\meter_tests.cpp gui\tests\FakeSdk.cpp /Fetests\out\meter_tests.exe /Fotests\out\
if errorlevel 1 exit /b 1
tests\out\meter_tests.exe
exit /b %errorlevel%
