cmake_minimum_required(VERSION 3.8)
project(my_robot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config web
  DESTINATION share/${PROJECT_NAME}
)

# Nodos de Python: simulacion del HC-SR04 y test de motores. Van a lib/, que es donde
# buscan los launch
install(
  PROGRAMS scripts/hcsr04_sim.py scripts/modelo_hcsr04.py scripts/motor_test.py scripts/motor_test_relay.py
    scripts/camara_panel.py scripts/buscar_camara.py scripts/traccion_tuner.py
    scripts/monitor_topicos.py scripts/estado_camara.py scripts/relanzador_autonomia.py
    scripts/imu_sim.py scripts/ruedas_sim.py scripts/servidor_web.py
    # PROVISORIO (11/12/2026): grabar desde el panel. Borrar con su linea en panel.launch.py
    scripts/grabador_panel.py
    # PROVISORIOS (04/12/2026): medir factor de encoders y giro real. Borrar cuando se midio.
    scripts/medir_avance.py scripts/medir_giro.py
    # PROVISORIO (09/12/2026): contar lecturas fantasma de los ultrasonidos. Borrar cuando se sepa.
    scripts/medir_fantasmas.py
  DESTINATION lib/${PROJECT_NAME}
)

# Comando para arrancar un recorrido autonomo grabado (ros2 run my_robot_bringup correr_autonomo.sh)
install(
  PROGRAMS scripts/correr_autonomo.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
