@echo off
setlocal
if not defined THUMAC_DFU_KEY (
    echo Set THUMAC_DFU_KEY to the path of your DFU signing key.
    exit /b 1
)
if not exist "%THUMAC_DFU_KEY%" (
    echo DFU signing key file not found.
    exit /b 1
)
set "app=%~dp0..\..\examples\ble_peripheral\ble_app_buttonless_dfu\pca10056\s140\arm5_no_packs\_build\nrf52840_xxaa.hex"
nrfutil pkg generate --hw-version 52 --application-version 1 --application "%app%" --sd-req 0x0100 --key-file "%THUMAC_DFU_KEY%" "%~dp0thumac.zip"
exit /b %errorlevel%
