idf_component_register(SRCS "vl53l0x.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_timer i2cdev esp_idf_lib_helpers)


