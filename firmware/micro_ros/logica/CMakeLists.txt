# Logica del robot: sensores (filtrado), freno de emergencia, centrado en el pasillo,
# camara/brazo, velocidad de las ruedas y angulo con la IMU.
# Usa las librerias de drivers/ y no sabe nada de micro-ROS: main/ la une con ROS.
idf_component_register(SRCS "sensores.c"
                            "seguridad.c"
                            "centrado.c"
                            "brazo.c"
                            "ruedas.c"
                            "traccion.c"
                            "imu.c"
                            "rumbo.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES encoders motores hcsr04 mg90s mpu6050 esp_timer)
