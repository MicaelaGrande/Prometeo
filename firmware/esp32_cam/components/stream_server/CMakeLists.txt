idf_component_register(
    SRCS "stream_server.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_server camera_manager servo_camara
    PRIV_REQUIRES esp_wifi esp_timer esp_system
)
