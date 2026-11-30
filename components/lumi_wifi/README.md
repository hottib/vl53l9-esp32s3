# Lumi Wifi component

This component manages the wifi connection of the ESP. It uses the Wifi APi made by Espressif and initializes it. Any direct Wifi operations should be handled in this component and not the `app_main()` to keep the project modular.

The lumi_wifi component supports station mode, where the ESP establishes a connection to an AP (access point).  
# TODO: finish