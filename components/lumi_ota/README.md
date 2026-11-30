# About
This Component provides an OTA(Over-The-Air) functionality for the ESP32. It will periodically ask a given server for the new firmware image and will download and install it, when it is a newer version then the one currently running.

# Quick Start
To use the OTA component you need to initialize the component in the start of your program. NVS and WiFi connection must be initialized before calling this function. After initialization, the OTA process runs in the background and periodically checks whether a newer firmware version is available on the server than the one currently running.

# Settings
This component provides a dedicated Kconfig, allowing the OTA to be configured via menuconfig without modifying the C code. Each option includes a description and a default value.

To restore the default configuration, delete the sdkconfig file in the project root directory. Otherwise, the previous settings will be retained.

# OTA Process
After initialization, the component runs a background task that periodically checks for new firmware updates.

1. A connection to the update server is established.
2. The firmware image description is requested.
3. The current firmware version is compared with the server version.
4. If a newer version is available, the OTA update is started. If not, the OTA task waits for the defined polling interval and starts at 1 again.
5. The firmware is downloaded and written to flash.
6. After successful completion, the device restarts.
7. If an error occurs, the update is aborted. The OTA task waits for the defined polling interval and starts at 1 again.

# Future Features
This section lists functionalities that are not yet implemented but may be useful in the future.  
Where possible, each item includes a link to the official ESP-IDF documentation.

## [Rollback Feature](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/ota.html#app-rollback)

The rollback feature allows the device to boot a previous firmware version if the current one fails due to a critical error.  

To enable this feature, the bootloader must be configured to verify the state of each image before booting.  
Additionally, the application must explicitly confirm a successful boot by marking the new firmware as valid.

## [HTTPS Connection Server](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/protocols/esp_http_client.html#https-request)

This is a general improvement and not specific to the OTA component, although it also affects it.

## [Secure Boot](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/security/secure-boot-v1.html#secure-boot)

Secure Boot ensures that the firmware is trusted before the bootloader chooses that partition.

Espressif has developed two versions V1 and V2, but our ESP only supports V1. More on that in the ESP-IDF documentation.

## [Anti Rollback](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/ota.html#anti-rollback)

This feature allows permanently setting the minimum allowed security version on the device. As a result, older firmware versions with known security vulnerabilities can no longer be executed.

## [Python API](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/ota.html#python-api)

The Python API for OTA in ESP-IDF is mainly used for testing and hosting firmware, for example by running a simple HTTP/HTTPS server that provides update images to the device.

It does not run on the ESP itself but acts as a helper tool to simulate or manage OTA updates from the server side.

## [Flash Encryption](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/security/flash-encryption.html#flash-encryption)

Flash encryption in ESP-IDF encrypts the contents of the ESP32’s external flash memory, so that reading the flash directly does not reveal the firmware or data.

Together with Secure Boot it creates am even more secure enviroment.

We need to check in which way that will impact the OTA process.

# TODO: define point at which current image is valid and bootable
# TODO: configure mqtt message to not retain so the esp isnt stuck in an update loop