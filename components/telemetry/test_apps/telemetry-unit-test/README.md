Telemetry queue test application for the ESP32-S3.

Run these commands from this directory in an ESP-IDF PowerShell or ESP-IDF Command Prompt:

```powershell
idf.py set-target esp32s3
idf.py -B build reconfigure
idf.py -B build build
idf.py -B build -p COMX flash monitor
```

Replace `COMX` with the serial port of the ESP32-S3.

The test application starts `unity_run_menu()` and shows the registered tests in the serial monitor. Select a test from the menu or run all tests from the Unity menu.

Do not flash this build when you want to run the normal firmware. It is a separate test application and replaces the application currently stored on the device.

To return to the normal firmware, run the usual commands from the repository root:

```powershell
idf.py -B build build
idf.py -B build -p COM7 flash monitor
```
