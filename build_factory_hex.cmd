@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "result=1"
pushd "%~dp0" || goto :finish

set "softdevice=components\softdevice\s140\hex\s140_nrf52_7.2.0_softdevice.hex"
set "bootloader=examples\dfu\secure_bootloader\pca10056_s140_ble\arm5_no_packs\_build\nrf52840_xxaa_s140.hex"
set "application=examples\ble_peripheral\ble_app_buttonless_dfu\pca10056\s140\arm5_no_packs\_build\nrf52840_xxaa.hex"
set "output=thumac_factory.hex"

set "app_version=1"
set "bootloader_version=1"
set "settings_version=2"

for %%T in (nrfutil.exe mergehex.exe) do (
    where /q %%T
    if errorlevel 1 (
        echo ERROR: %%T was not found on PATH.
        goto :done
    )
)
for %%F in ("%softdevice%" "%bootloader%" "%application%") do (
    if not exist "%%~F" (
        echo ERROR: Missing input "%%~F".
        goto :done
    )
)

set "stage=.factory_hex_%RANDOM%_%RANDOM%"
mkdir "%stage%" || goto :done

rem Read the same application image for settings generation and merging.
copy /b "%application%" "%stage%\application.hex" >nul || goto :cleanup
echo Generating DFU settings...
nrfutil.exe settings generate --family NRF52840 --application "%stage%\application.hex" --application-version %app_version% --bootloader-version %bootloader_version% --bl-settings-version %settings_version% "%stage%\settings_new.hex" || goto :cleanup

echo Merging S140, Secure Bootloader, application and DFU settings...
rem Keep each merge within the three-input limit of older mergehex versions.
mergehex.exe -m "%softdevice%" "%bootloader%" "%stage%\application.hex" -o "%stage%\firmware.hex" || goto :cleanup
mergehex.exe -m "%stage%\firmware.hex" "%stage%\settings_new.hex" -o "%stage%\%output%" || goto :cleanup

move /y "%stage%\%output%" "%output%" >nul || goto :cleanup
echo Created "%CD%\%output%"
set "result=0"

:cleanup
for %%F in (application.hex settings_new.hex firmware.hex "%output%") do (
    if exist "%stage%\%%~F" del /q "%stage%\%%~F"
)
rmdir "%stage%"
:done
popd
:finish
if not "%result%"=="0" echo ERROR: No new factory HEX was published. An earlier file may still exist.
if /i not "%~1"=="--no-pause" pause
exit /b %result%
