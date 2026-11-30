@echo off
setlocal

rem Build the isolated ZeroCounter diagnostic sketch.
rem Place this CMD file next to DIAG.ino and run it.

for %%I in ("%~dp0.") do set "SKETCH_DIR=%%~fI"
set "SKETCH_FILE=%SKETCH_DIR%\DIAG.ino"
set "UF2_FILE=%SKETCH_DIR%\DIAG.ino.waveshare_rp2040_zero.uf2"
set "BUILD_DIR=%TEMP%\ZeroCounter_DIAG_arduino_build"
set "ARDUINO_CLI="

set "FQBN=rp2040:rp2040:waveshare_rp2040_zero:flash=2097152_0,freq=125,opt=Small,os=none,profile=Disabled,rtti=Disabled,stackprotect=Disabled,exceptions=Disabled,dbgport=Disabled,dbglvl=None,usbstack=picosdk,ipbtstack=ipv4only,uploadmethod=default"

if not exist "%SKETCH_FILE%" (
    echo ERROR: DIAG.ino was not found next to this script.
    goto :failed
)

where arduino-cli.exe >nul 2>nul
if not errorlevel 1 set "ARDUINO_CLI=arduino-cli.exe"
if not defined ARDUINO_CLI if exist "C:\ArduinoCLI\arduino-cli.exe" set "ARDUINO_CLI=C:\ArduinoCLI\arduino-cli.exe"

if not defined ARDUINO_CLI (
    echo ERROR: arduino-cli.exe was not found.
    echo Add it to PATH or place it at C:\ArduinoCLI\arduino-cli.exe.
    goto :failed
)

if not exist "%BUILD_DIR%" mkdir "%BUILD_DIR%"

echo.
echo ============================================================
echo   ZeroCounter DIAG - build UF2
echo ============================================================
echo Arduino CLI: %ARDUINO_CLI%
echo Sketch:      %SKETCH_FILE%
echo Core:        rp2040:rp2040 6.3.2 (as used by Arduino IDE)
echo Board:       %FQBN%
echo Build dir:   %BUILD_DIR%
echo.

if exist "%UF2_FILE%" del /f /q "%UF2_FILE%"

pushd "%SKETCH_DIR%" || goto :failed
"%ARDUINO_CLI%" compile --fqbn "%FQBN%" --warnings more --build-path "%BUILD_DIR%" --clean .
set "BUILD_RESULT=%ERRORLEVEL%"
popd

if not "%BUILD_RESULT%"=="0" goto :failed

set "FOUND_UF2="
for /r "%BUILD_DIR%" %%F in (*.uf2) do if not defined FOUND_UF2 set "FOUND_UF2=%%~fF"

if not defined FOUND_UF2 (
    echo ERROR: Compilation succeeded, but no UF2 was found in:
    echo %BUILD_DIR%
    dir /s /b "%BUILD_DIR%"
    goto :failed
)

copy /y "%FOUND_UF2%" "%UF2_FILE%" >nul
if errorlevel 1 (
    echo ERROR: Could not copy the UF2 next to DIAG.ino.
    goto :failed
)

echo.
echo SUCCESS: UF2 created:
echo %UF2_FILE%
echo.
pause
exit /b 0

:failed
echo.
echo BUILD FAILED. See the messages above.
echo.
pause
exit /b 1
