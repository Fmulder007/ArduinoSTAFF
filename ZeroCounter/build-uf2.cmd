@echo off
setlocal

rem Build ZeroCounter UF2 without opening Arduino IDE.
rem Place this CMD file next to ZeroCounter.ino and run it.

for %%I in ("%~dp0.") do set "SKETCH_DIR=%%~fI"
set "SKETCH_FILE=%SKETCH_DIR%\ZeroCounter.ino"
set "UF2_FILE=%SKETCH_DIR%\ZeroCounter.ino.waveshare_rp2040_zero.uf2"
set "ARDUINO_CLI="

rem Exact board configuration copied from the successful Arduino IDE build.
set "FQBN=rp2040:rp2040:waveshare_rp2040_zero:flash=2097152_0,freq=125,opt=Small,os=none,profile=Disabled,rtti=Disabled,stackprotect=Disabled,exceptions=Disabled,dbgport=Disabled,dbglvl=None,usbstack=picosdk,ipbtstack=ipv4only,uploadmethod=default"

if not exist "%SKETCH_FILE%" (
    echo ERROR: ZeroCounter.ino was not found next to this script.
    echo Put build-uf2.cmd into the folder containing ZeroCounter.ino.
    goto :failed
)

rem Prefer Arduino CLI from PATH; otherwise use the known local path.
where arduino-cli.exe >nul 2>nul
if not errorlevel 1 set "ARDUINO_CLI=arduino-cli.exe"
if not defined ARDUINO_CLI if exist "C:\ArduinoCLI\arduino-cli.exe" set "ARDUINO_CLI=C:\ArduinoCLI\arduino-cli.exe"

if not defined ARDUINO_CLI (
    echo ERROR: arduino-cli.exe was not found.
    echo Add it to PATH or place it at C:\ArduinoCLI\arduino-cli.exe.
    goto :failed
)

echo.
echo ============================================================
echo   ZeroCounter - build UF2
echo ============================================================
echo Arduino CLI: %ARDUINO_CLI%
echo Sketch:      %SKETCH_FILE%
echo Core:        rp2040:rp2040 6.3.2 (as used by Arduino IDE)
echo Board:       %FQBN%
echo.

rem Remove the previous output so an old UF2 cannot be mistaken for this build.
if exist "%UF2_FILE%" del /f /q "%UF2_FILE%"

rem Use the sketch directory as the working directory. Passing '.' avoids
rem the path-quoting issue seen with the earlier CLI command.
pushd "%SKETCH_DIR%" || goto :failed
"%ARDUINO_CLI%" compile --fqbn "%FQBN%" --warnings more --export-binaries --clean .
set "BUILD_RESULT=%ERRORLEVEL%"
popd

if not "%BUILD_RESULT%"=="0" goto :failed

if not exist "%UF2_FILE%" (
    echo.
    echo ERROR: Compilation succeeded, but the expected UF2 was not found:
    echo %UF2_FILE%
    echo.
    echo UF2 files currently present in the sketch folder:
    dir /b "%SKETCH_DIR%\*.uf2" 2>nul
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
