idf_component_register(
    SRCS "servo_camara.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_driver_ledc
)
