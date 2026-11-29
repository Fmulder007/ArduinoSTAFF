@echo off
setlocal

rem Build the ZeroCounter sketch into UF2 without opening Arduino IDE.
rem Place this CMD file next to ZeroCounter.ino and run it.

rem Resolve the script folder without a trailing backslash.
for %%I in ("%~dp0.") do set "SKETCH_DIR=%%~fI"
set "SKETCH_FILE=%SKETCH_DIR%\ZeroCounter.ino"
set "UF2_FILE=%SKETCH_DIR%\ZeroCounter.ino.waveshare_rp2040_zero.uf2"
set "ARDUINO_CLI="

if not exist "%SKETCH_FILE%" (
    echo ERROR: ZeroCounter.ino was not found next to this script.
    echo Put build-uf2.cmd into the folder containing ZeroCounter.ino.
    goto :failed
)

rem First use Arduino CLI from PATH.
where arduino-cli.exe >nul 2>nul
if not errorlevel 1 set "ARDUINO_CLI=arduino-cli.exe"

rem Fallback to the user's usual custom Arduino CLI location.
if not defined ARDUINO_CLI if exist "C:\ArduinoCLI\arduino-cli.exe" set "ARDUINO_CLI=C:\ArduinoCLI\arduino-cli.exe"

if not defined ARDUINO_CLI (
    echo ERROR: arduino-cli.exe was not found.
    echo Add it to PATH or place it at C:\ArduinoCLI\arduino-cli.exe.
    goto :failed
)

echo.
echo ================================================
echo   ZeroCounter - build UF2
echo ================================================
echo Arduino CLI: %ARDUINO_CLI%
echo Sketch:      %SKETCH_FILE%
echo Board:       rp2040:rp2040:waveshare_rp2040_zero
echo.

rem Run from inside the sketch folder and pass dot instead of a quoted path.
rem This avoids a path-quoting issue with this Arduino CLI installation.
pushd "%SKETCH_DIR%" || goto :failed
"%ARDUINO_CLI%" compile --fqbn rp2040:rp2040:waveshare_rp2040_zero --export-binaries --clean .
set "BUILD_RESULT=%ERRORLEVEL%"
popd

if not "%BUILD_RESULT%"=="0" goto :failed

if not exist "%UF2_FILE%" (
    echo.
    echo ERROR: Compilation finished, but the expected UF2 file was not found:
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
