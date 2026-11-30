copy ..\..\examples\ble_peripheral\ble_app_buttonless_dfu\pca10056\s140\arm5_no_packs\_build\nrf52840_xxaa.hex .\nrf52840_xxaa.hex
nrfutil pkg generate --hw-version 52 --application-version 1 --application .\nrf52840_xxaa.hex --sd-req 0x0100 --key-file private.pem thumac.zip
pause