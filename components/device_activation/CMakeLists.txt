idf_component_register(SRCS "device_activation.c"
                       INCLUDE_DIRS "include"
                       REQUIRES nvs_flash efuse esp_hw_support vfs web_ota
                       PRIV_REQUIRES esp_driver_usb_serial_jtag)
