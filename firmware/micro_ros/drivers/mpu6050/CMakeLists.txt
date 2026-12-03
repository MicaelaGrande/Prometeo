# Libreria mpu6050 (IMU): configura el chip por I2C y lee acelerometro y giroscopio.
# No depende del resto del firmware: sus opciones estan en Kconfig.projbuild (aca al lado).
idf_component_register(SRCS "mpu6050.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_i2c)
