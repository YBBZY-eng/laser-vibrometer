@echo off
setlocal
cd /d "%~dp0.."
where cl >nul 2>&1 || (echo Open a Visual Studio x64 Developer Command Prompt. & exit /b 1)
if not exist "tests\out" mkdir "tests\out"
cl /nologo /EHsc /std:c++20 /utf-8 /W4 /O2 tests\vibration_tests.cpp /Fetests\out\vibration_tests.exe /Fotests\out\vibration_tests.obj
if errorlevel 1 exit /b 1
tests\out\vibration_tests.exe
exit /b %errorlevel%
