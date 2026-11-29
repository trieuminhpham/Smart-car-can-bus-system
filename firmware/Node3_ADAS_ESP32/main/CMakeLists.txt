idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_timer i2cdev esp_idf_lib_helpers vl53l0x vl53l5cx_uld can_network)

