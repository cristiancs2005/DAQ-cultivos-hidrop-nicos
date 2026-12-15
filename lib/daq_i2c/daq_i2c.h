/**
 * =============================================================================
 * @file    daq_i2c.h
 * @brief   Bus I²C compartido del DAQ: creación del bus y arbitraje de
 *          "ventanas de silencio" entre los dispositivos conectados.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF v5.3 o posterior (controlador "i2c_master"); también
 *          Arduino-ESP32 v3.2 o posterior.
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Por qué existe este módulo
 * --------------------------
 * En la PCB, el ADC ADS1115 (0x48) y el sensor SHT21 (0x40) comparten las
 * mismas dos líneas I²C. Cada controlador registra su dispositivo en un bus
 * común, y este módulo es el "dueño" de ese bus:
 *
 *     +-----------+   SDA = IO0 / SCL = IO1   +---------+   +---------+
 *     | ESP32-C3  |---------------------------| ADS1115 |   |  SHT21  |
 *     | (maestro) |      pull-ups 4.7 kΩ      |  0x48   |   |  0x40   |
 *     +-----------+                           +---------+   +---------+
 *
 * Además resuelve, SIN esperas activas, una restricción temporal entre
 * dispositivos: tras la orden de medición del SHT21 no puede haber flancos
 * de SCL entre 15 µs y 18.5 µs después del ACK (datasheet SHT21 §5.8). En un
 * programa no bloqueante no se puede "esperar 20 µs" dentro de una función,
 * así que el SHT21 abre una VENTANA DE SILENCIO con daq_i2c_hold_quiet() y
 * todos los controladores consultan daq_i2c_is_free() antes de iniciar una
 * transacción: si la ventana sigue abierta, devuelven BUSY y lo reintentan en
 * la siguiente llamada del planificador.
 *
 * Conexión [esquemático ESQ-DAQ-100 y ESQ-DAQ-400]
 * ------------------------------------------------
 *     SDA -> IO0 (pin 18 del módulo)      SCL -> IO1 (pin 17 del módulo)
 *     Pull-ups R300 / R301 = 4.7 kΩ a +3.3V_I2C.
 *   IO0 e IO1 no son pines de arranque (strapping) del ESP32-C3.
 *
 * Modelo de uso
 * -------------
 *   static daq_i2c_bus_t i2c;
 *   daq_i2c_config_t cfg = DAQ_I2C_CONFIG_DEFAULT();
 *   ESP_ERROR_CHECK(daq_i2c_init(&i2c, &cfg));
 *   // ... sht21_init(&sht, &i2c, ...);  ads1115_init(&adc, &i2c, ...);
 *
 * La velocidad de SCL NO se fija aquí: el controlador i2c_master permite que
 * cada dispositivo tenga la suya y la reprograma en cada transacción.
 *
 * Concurrencia
 * ------------
 * Pensado para que todos los dispositivos del bus se atiendan desde la MISMA
 * tarea (el planificador del DAQ). El controlador de ESP-IDF serializa las
 * transacciones, pero la ventana de silencio no está protegida contra
 * accesos simultáneos desde varias tareas.
 * =============================================================================
 */

#ifndef DAQ_I2C_H
#define DAQ_I2C_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONFIGURACIÓN POR DEFECTO (pines de la PCB)
 * ===========================================================================*/

/** @brief Controlador I²C del ESP32-C3 (sólo tiene uno: I2C_NUM_0). */
#define DAQ_I2C_PORT_DEFAULT      (I2C_NUM_0)

/** @brief Línea de datos SDA: IO0. */
#define DAQ_I2C_SDA_GPIO_DEFAULT  (GPIO_NUM_0)

/** @brief Línea de reloj SCL: IO1. */
#define DAQ_I2C_SCL_GPIO_DEFAULT  (GPIO_NUM_1)

/**
 * @brief Filtro de glitches de entrada, en ciclos del reloj del periférico.
 *
 * Ignora pulsos espurios más cortos que este número de ciclos en SDA/SCL
 * (7 es el valor recomendado por ESP-IDF). Útil con cables hacia sensores.
 */
#define DAQ_I2C_GLITCH_IGNORE_CNT (7U)

/* =============================================================================
 *  2. TIPOS DE DATOS
 * ===========================================================================*/

/** @brief Parámetros de creación del bus. */
typedef struct
{
    i2c_port_num_t port;                   /**< Controlador I²C (I2C_NUM_0).       */
    gpio_num_t     sda_gpio;               /**< GPIO de SDA.                       */
    gpio_num_t     scl_gpio;               /**< GPIO de SCL.                       */
    bool           enable_internal_pullup; /**< Pull-ups internos (~45 kΩ). La PCB
                                                ya tiene externos de 4.7 kΩ, así
                                                que por defecto se desactivan.     */
} daq_i2c_config_t;

/** @brief Configuración de la PCB: I2C_NUM_0, SDA = IO0, SCL = IO1. */
#define DAQ_I2C_CONFIG_DEFAULT()                         \
    {                                                    \
        .port                   = DAQ_I2C_PORT_DEFAULT,     \
        .sda_gpio               = DAQ_I2C_SDA_GPIO_DEFAULT, \
        .scl_gpio               = DAQ_I2C_SCL_GPIO_DEFAULT, \
        .enable_internal_pullup = false,                 \
    }

/**
 * @brief Descriptor del bus compartido. Campos PRIVADOS: sólo los modifica
 *        este módulo. Debe estar a cero antes de daq_i2c_init().
 */
typedef struct
{
    i2c_master_bus_handle_t handle;         /**< Bus de ESP-IDF.                         */
    int64_t                 quiet_until_us; /**< No iniciar transacciones antes de este
                                                 instante (µs de esp_timer).             */
    bool                    owns_handle;    /**< true si el bus lo creó este módulo.     */
    bool                    initialized;    /**< true entre init/attach y deinit.        */
} daq_i2c_bus_t;

/* =============================================================================
 *  3. API
 * ===========================================================================*/

/**
 * @brief Crea el bus I²C en los pines indicados. Sólo configura el
 *        periférico: no genera tráfico en el bus ni espera nada.
 *
 * @param[out] bus     Descriptor (a cero).
 * @param[in]  config  Configuración; NULL equivale a DAQ_I2C_CONFIG_DEFAULT().
 *
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_INVALID_STATE (ya iniciado) o
 *         el error de i2c_new_master_bus() (p. ej. ESP_ERR_NOT_FOUND si el
 *         puerto ya está en uso).
 */
esp_err_t daq_i2c_init(daq_i2c_bus_t *bus, const daq_i2c_config_t *config);

/**
 * @brief Usa un bus creado por otro componente (p. ej. el de Wire en
 *        Arduino, obtenido con i2c_master_get_bus_handle()). El bus no se
 *        eliminará en daq_i2c_deinit().
 */
esp_err_t daq_i2c_attach(daq_i2c_bus_t *bus, i2c_master_bus_handle_t handle);

/**
 * @brief Libera el bus. Si lo creó este módulo, lo elimina; ESP-IDF lo
 *        rechaza (ESP_ERR_INVALID_STATE) mientras queden dispositivos
 *        registrados, por lo que antes deben llamarse los *_deinit() de cada
 *        controlador.
 */
esp_err_t daq_i2c_deinit(daq_i2c_bus_t *bus);

/** @brief Manejador de ESP-IDF del bus (NULL si no está iniciado). */
i2c_master_bus_handle_t daq_i2c_get_handle(const daq_i2c_bus_t *bus);

/**
 * @brief Indica si se puede iniciar una transacción en este momento.
 *
 * @return true si el bus está iniciado y no hay ninguna ventana de silencio
 *         vigente; false en caso contrario (el llamador debe devolver BUSY y
 *         reintentar en la siguiente vuelta del planificador).
 */
bool daq_i2c_is_free(const daq_i2c_bus_t *bus);

/**
 * @brief Abre una ventana de silencio: durante los próximos @p duration_us
 *        microsegundos, daq_i2c_is_free() devolverá false.
 *
 * Si ya había una ventana más larga, se conserva la más larga. No bloquea.
 */
void daq_i2c_hold_quiet(daq_i2c_bus_t *bus, uint32_t duration_us);

#ifdef __cplusplus
}
#endif

#endif /* DAQ_I2C_H */
