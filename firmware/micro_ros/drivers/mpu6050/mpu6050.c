#include "mpu6050.h"

#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "mpu6050";

// ===== Registros del chip (hoja de datos "MPU-6000/MPU-6050 Register Map") =====
#define REG_SMPLRT_DIV    0x19   // divisor de la frecuencia de muestreo
#define REG_CONFIG        0x1A   // filtro pasabajos
#define REG_GYRO_CONFIG   0x1B   // rango del giroscopio
#define REG_ACCEL_CONFIG  0x1C   // rango del acelerometro
#define REG_ACCEL_XOUT_H  0x3B   // primer byte de los datos (siguen 14 seguidos)
#define REG_PWR_MGMT_1    0x6B   // encendido y reloj
#define REG_WHO_AM_I      0x75   // "quien sos"

// ===== Valores fijos del chip (no se ajustan: los define la hoja de datos) =====
#define WHO_AM_I_MPU6050  0x68   // lo que contesta un MPU6050
#define PWR_RESET         0x80   // reiniciar el chip
#define PWR_RELOJ_GIRO_X  0x01   // despierto, con el reloj del giroscopio X (mas estable que el interno)
#define MUESTREO_1KHZ     0x00   // sin divisor: un dato nuevo cada 1 ms, asi siempre hay uno fresco
#define ESPERA_RESET_MS   100    // lo que tarda en reiniciarse
#define BYTES_DATOS       14     // acel x,y,z (6) + temperatura (2) + giro x,y,z (6)
#define BYTE_GIRO         8      // el giroscopio empieza en el byte 8 (saltea la temperatura)
#define DESPLAZAR_RANGO   3      // el codigo del rango va en los bits 3 y 4 del registro

// ===== Lo elegido en menuconfig: el codigo del registro y cuanto vale cada unidad =====
#if CONFIG_PROMETEO_IMU_GIRO_250
    #define GIRO_CODIGO 0
    #define GIRO_LSB_POR_DPS 131.0f
#elif CONFIG_PROMETEO_IMU_GIRO_500
    #define GIRO_CODIGO 1
    #define GIRO_LSB_POR_DPS 65.5f
#elif CONFIG_PROMETEO_IMU_GIRO_1000
    #define GIRO_CODIGO 2
    #define GIRO_LSB_POR_DPS 32.8f
#else   // 2000
    #define GIRO_CODIGO 3
    #define GIRO_LSB_POR_DPS 16.4f
#endif

#if CONFIG_PROMETEO_IMU_ACEL_2G
    #define ACEL_CODIGO 0
    #define ACEL_LSB_POR_G 16384.0f
#elif CONFIG_PROMETEO_IMU_ACEL_4G
    #define ACEL_CODIGO 1
    #define ACEL_LSB_POR_G 8192.0f
#elif CONFIG_PROMETEO_IMU_ACEL_8G
    #define ACEL_CODIGO 2
    #define ACEL_LSB_POR_G 4096.0f
#else   // 16 g
    #define ACEL_CODIGO 3
    #define ACEL_LSB_POR_G 2048.0f
#endif

#if CONFIG_PROMETEO_IMU_FILTRO_188HZ
    #define FILTRO_CODIGO 1
#elif CONFIG_PROMETEO_IMU_FILTRO_98HZ
    #define FILTRO_CODIGO 2
#elif CONFIG_PROMETEO_IMU_FILTRO_42HZ
    #define FILTRO_CODIGO 3
#elif CONFIG_PROMETEO_IMU_FILTRO_20HZ
    #define FILTRO_CODIGO 4
#elif CONFIG_PROMETEO_IMU_FILTRO_10HZ
    #define FILTRO_CODIGO 5
#else   // 5 Hz
    #define FILTRO_CODIGO 6
#endif

// El bus I2C y el chip. NULL = todavia no se llamo a mpu6050_init()
static i2c_master_bus_handle_t bus = NULL;
static i2c_master_dev_handle_t chip = NULL;

// Escribe un valor en un registro del chip
static esp_err_t escribir_registro(uint8_t registro, uint8_t valor)
{
    uint8_t mensaje[2] = { registro, valor };
    return i2c_master_transmit(chip, mensaje, sizeof(mensaje), CONFIG_PROMETEO_IMU_I2C_TIMEOUT_MS);
}

// Lee 'cantidad' bytes seguidos, empezando en 'registro'
static esp_err_t leer_registros(uint8_t registro, uint8_t *datos, size_t cantidad)
{
    return i2c_master_transmit_receive(chip, &registro, 1, datos, cantidad,
                                       CONFIG_PROMETEO_IMU_I2C_TIMEOUT_MS);
}

// El chip manda cada dato en 2 bytes: primero el alto, despues el bajo
static int16_t juntar_bytes(const uint8_t *dos_bytes)
{
    return (int16_t)((dos_bytes[0] << 8) | dos_bytes[1]);
}

// true si el dato llego al tope del rango (el giro o la aceleracion real era mayor)
static bool en_el_tope(int16_t dato)
{
    return dato == INT16_MAX || dato == INT16_MIN;
}

esp_err_t mpu6050_init(void)
{
    i2c_master_bus_config_t config_bus = {
        .i2c_port = -1,                        // que ESP-IDF elija un puerto I2C libre
        .sda_io_num = CONFIG_PROMETEO_IMU_SDA_PIN,
        .scl_io_num = CONFIG_PROMETEO_IMU_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,                // ignora ruido de menos de 7 ciclos (lo que recomienda ESP-IDF)
        .flags.enable_internal_pullup = true,  // se suma a las resistencias de la placa GY-521
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&config_bus, &bus), TAG, "no se pudo crear el bus I2C");

    i2c_device_config_t config_chip = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_PROMETEO_IMU_DIRECCION,
        .scl_speed_hz = CONFIG_PROMETEO_IMU_I2C_FRECUENCIA_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &config_chip, &chip), TAG, "no se pudo agregar el chip");

    // ¿Esta el chip? Si no contesta: cable suelto, pines cambiados u otra direccion
    uint8_t quien = 0;
    ESP_RETURN_ON_ERROR(leer_registros(REG_WHO_AM_I, &quien, 1), TAG,
                        "no contesta en 0x%02X (SDA=%d, SCL=%d): revisar cables",
                        CONFIG_PROMETEO_IMU_DIRECCION, CONFIG_PROMETEO_IMU_SDA_PIN, CONFIG_PROMETEO_IMU_SCL_PIN);
    if (quien != WHO_AM_I_MPU6050) {
        ESP_LOGE(TAG, "WHO_AM_I = 0x%02X, esperaba 0x%02X: no es un MPU6050", quien, WHO_AM_I_MPU6050);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (OK)", quien);

    // Reiniciar, despertar y configurar
    ESP_RETURN_ON_ERROR(escribir_registro(REG_PWR_MGMT_1, PWR_RESET), TAG, "reiniciar");
    vTaskDelay(pdMS_TO_TICKS(ESPERA_RESET_MS));
    ESP_RETURN_ON_ERROR(escribir_registro(REG_PWR_MGMT_1, PWR_RELOJ_GIRO_X), TAG, "despertar");
    ESP_RETURN_ON_ERROR(escribir_registro(REG_SMPLRT_DIV, MUESTREO_1KHZ), TAG, "muestreo");
    ESP_RETURN_ON_ERROR(escribir_registro(REG_CONFIG, FILTRO_CODIGO), TAG, "filtro");
    ESP_RETURN_ON_ERROR(escribir_registro(REG_GYRO_CONFIG, GIRO_CODIGO << DESPLAZAR_RANGO), TAG, "rango giro");
    ESP_RETURN_ON_ERROR(escribir_registro(REG_ACCEL_CONFIG, ACEL_CODIGO << DESPLAZAR_RANGO), TAG, "rango acel");
    return ESP_OK;
}

esp_err_t mpu6050_leer(mpu6050_lectura_t *lectura)
{
    ESP_RETURN_ON_FALSE(chip != NULL, ESP_ERR_INVALID_STATE, TAG, "falta llamar a mpu6050_init()");

    uint8_t datos[BYTES_DATOS];
    ESP_RETURN_ON_ERROR(leer_registros(REG_ACCEL_XOUT_H, datos, sizeof(datos)), TAG, "no se pudo leer");

    lectura->saturado = false;
    for (int eje = 0; eje < 3; eje++) {
        int16_t acel = juntar_bytes(&datos[2 * eje]);
        int16_t giro = juntar_bytes(&datos[BYTE_GIRO + 2 * eje]);
        lectura->acel_g[eje] = acel / ACEL_LSB_POR_G;
        lectura->giro_dps[eje] = giro / GIRO_LSB_POR_DPS;
        if (en_el_tope(acel) || en_el_tope(giro)) {
            lectura->saturado = true;
        }
    }
    return ESP_OK;
}
