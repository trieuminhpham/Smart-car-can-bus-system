# Quét tất cả các file .c trong thư mục src
file(GLOB srcs "src/*.c")

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "inc"
                       REQUIRES driver i2cdev esp_idf_lib_helpers)
