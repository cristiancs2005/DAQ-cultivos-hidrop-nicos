/**
 * =============================================================================
 * @file    sht21.h
 * @brief   Controlador NO BLOQUEANTE del sensor de temperatura y humedad
 *          relativa Sensirion SHT21 (bus I²C).
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF v5.3 o posterior (controlador "i2c_master"); también
 *          Arduino-ESP32 v3.2 o posterior.
 * @version 2.0.0 (2026-11-29) - reescrito como máquina de estados.
 * =============================================================================
 *
 * Documentación de referencia
 * ---------------------------
 *   [DS]  Sensirion, "Datasheet SHT21", versión 5, octubre de 2022. Se cita
 *         por sección o tabla, p. ej. [DS §5.8] o [DS Tabla 7].
 *   [SCH] Esquemático del DAQ, hojas ESQ-DAQ-100 y ESQ-DAQ-400 (TEMP_HUM).
 *
 * Datos clave del sensor [DS págs. 1-2, §3, §5]
 * ---------------------------------------------
 *   Alimentación  : 2.1 a 3.6 V (en la PCB, 3.3 V). Dirección I²C fija 0x40.
 *   Reloj SCL     : hasta 400 kHz.
 *   Humedad       : 0-100 %HR, ±2 %HR típico (20-80 %HR), 0.04 %HR a 12 bit.
 *   Temperatura   : -40 a 125 °C, ±0.3 °C típico, 0.01 °C a 14 bit.
 *   Respuesta HR  : τ63 % = 8 s (a 25 °C y 1 m/s de aire).
 *   Por encima de 80 %HR durante mucho tiempo (habitual en invernadero) puede
 *   aparecer un desplazamiento reversible de hasta +3 %HR [DS pág. 2, nota 4].
 *
 * Conexión en la PCB [SCH]
 * ------------------------
 *     Conector TEMP_HUM (300): pin 1 SDA -> IO0, pin 2 SCL -> IO1,
 *                              pin 3 GND, pin 4 +3.3 V.
 *   Comparte el bus con el ADS1115 (0x48) a través del módulo daq_i2c.
 *   Requiere 100 nF entre VDD y GND junto al sensor [DS §3.1].
 *
 * Funcionamiento NO bloqueante
 * ----------------------------
 * Ninguna función espera tiempos del sensor. Toda la secuencia avanza en
 * pasos cortos dentro de sht21_tick(), que el planificador llama en cada
 * vuelta; cada llamada hace como mucho una pequeña transacción I²C
 * (< 1 ms) y retorna de inmediato con el estado:
 *
 *   sht21_init()                         sht21_start_measurement()
 *        |                                         |
 *        v                                         v
 *   POWER_UP --15 ms--> RESET --> RESET_WAIT --15 ms--> CONFIG --> IDLE
 *                                                                    |
 *        +-----------------------------------------------------------+
 *        v
 *   TRIGGER_T --> WAIT_T --(hasta 85 ms)--> TRIGGER_RH --> WAIT_RH --(29 ms)--> DONE
 *                                                                               |
 *                                    sht21_get_result() <-----------------------+
 *   Cualquier falla lleva a ERROR; sht21_get_result() la entrega y vuelve a
 *   IDLE. Si la falla fue de comunicación (sensor desconectado), la próxima
 *   sht21_start_measurement() repite reset + configuración antes de medir,
 *   de modo que el sensor se recupera solo al reconectarlo.
 *
 * Uso típico desde el planificador
 * --------------------------------
 *   // Una vez, al arrancar (el bus 'i2c' ya fue creado con daq_i2c_init()):
 *   static sht21_dev_t sht;
 *   sht21_config_t cfg = SHT21_CONFIG_DEFAULT();
 *   sht21_init(&sht, &i2c, &cfg);
 *
 *   // Cada periodo de muestreo:
 *   sht21_start_measurement(&sht);
 *
 *   // En CADA vuelta del bucle principal:
 *   if (sht21_tick(&sht) != SHT21_BUSY) {          // terminó (bien o mal)
 *       sht21_reading_t r;
 *       sht21_status_t st = sht21_get_result(&sht, &r);
 *       if (st == SHT21_OK) { usar r.temperature_c y r.humidity_rh; }
 *   }
 *   (En reposo, sht21_tick() devuelve SHT21_OK y get_result() devuelve
 *    SHT21_ERR_INVALID_STATE, que simplemente se ignora.)
 *
 * Decisiones de diseño
 * --------------------
 *   1. Modo "No Hold Master" [DS §5.4]: el sensor no retiene SCL mientras
 *      mide, así que el ADS1115 puede usar el bus durante los hasta 85 ms de
 *      conversión.
 *   2. Espera por TIEMPO: se lee cuando ya pasó el tiempo máximo de
 *      [DS Tabla 7]; no se sondea al sensor con lecturas que responderían NACK.
 *   3. Defecto de [DS §5.8]: tras la orden de medición no puede haber
 *      flancos de SCL entre 15 y 18.5 µs después del ACK. El STOP llega antes
 *      de 15 µs (SCL >= 100 kHz) y luego se abre una ventana de silencio de
 *      20 µs en el bus compartido (daq_i2c_hold_quiet()): ningún controlador
 *      inicia transacciones hasta que se cierre. Sin esperas activas.
 *   4. Sin memoria dinámica propia; un descriptor por sensor, que no debe
 *      usarse desde dos tareas a la vez. Ninguna función es apta para ISR.
 * =============================================================================
 */

#ifndef SHT21_H
#define SHT21_H

/* =============================================================================
 *  1. DEPENDENCIAS
 * ===========================================================================*/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "daq_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  2. CONFIGURACIÓN Y CONSTANTES PÚBLICAS
 * =============================================================================
 * Las macros con #ifndef se pueden ajustar desde platformio.ini, p. ej.:
 *     build_flags = -DSHT21_I2C_XFER_TIMEOUT_MS=10
 * ===========================================================================*/

/** @brief Dirección I²C de 7 bits, fija de fábrica: 0x40 [DS §5.3]. */
#define SHT21_I2C_ADDRESS        (0x40U)

/** @brief Frecuencia máxima de SCL del sensor: 400 kHz [DS Tabla 5]. */
#define SHT21_I2C_SCL_HZ_MAX     (400000U)

/**
 * @brief Frecuencia mínima de SCL aceptada: 100 kHz.
 *
 * El flanco de SCL del STOP llega medio periodo después del ACK de la orden
 * de medición (~5 µs a 100 kHz). A frecuencias muy bajas caería dentro de la
 * ventana prohibida de 15-18.5 µs de [DS §5.8].
 */
#define SHT21_I2C_SCL_HZ_MIN     (100000U)

/** @brief Frecuencia de SCL por defecto: 100 kHz, igual que el ADS1115. */
#define SHT21_I2C_SCL_HZ_DEFAULT (100000U)

/**
 * @brief Tiempo máximo (ms) de UNA transacción I²C antes de declararla
 *        fallida. Las tramas del SHT21 duran < 0.5 ms a 100 kHz; un valor
 *        corto limita lo que puede tardar un tick si el bus se bloquea.
 */
#ifndef SHT21_I2C_XFER_TIMEOUT_MS
#define SHT21_I2C_XFER_TIMEOUT_MS (5)
#endif

/** @brief Margen (ms) añadido a los tiempos máximos de conversión. */
#ifndef SHT21_MEAS_TIME_MARGIN_MS
#define SHT21_MEAS_TIME_MARGIN_MS (2U)
#endif

/**
 * @brief Reintentos si, cumplido el tiempo de conversión, el sensor aún
 *        responde NACK. Nunca ocurre en funcionamiento normal.
 */
#ifndef SHT21_FETCH_MAX_RETRIES
#define SHT21_FETCH_MAX_RETRIES (3U)
#endif

/** @brief Separación (ms) entre esos reintentos. */
#ifndef SHT21_FETCH_RETRY_DELAY_MS
#define SHT21_FETCH_RETRY_DELAY_MS (5U)
#endif

/**
 * @brief Límites físicos del sensor [DS pág. 2]. Una temperatura fuera de
 *        rango con CRC correcto es un dato no plausible; la humedad se
 *        recorta a [0, 100] %HR.
 */
#define SHT21_TEMP_MIN_C (-40.0f)
#define SHT21_TEMP_MAX_C (125.0f)
#define SHT21_RH_MIN_PCT (0.0f)
#define SHT21_RH_MAX_PCT (100.0f)

/* =============================================================================
 *  3. TIPOS DE DATOS PÚBLICOS
 * ===========================================================================*/

/**
 * @brief Estado devuelto por todas las funciones (retorno inmediato).
 *
 *   SHT21_OK   : orden aceptada, o tick() en reposo (nada pendiente).
 *   SHT21_BUSY : hay trabajo en curso; volver a llamar a sht21_tick().
 *   SHT21_DONE : la medición terminó; el resultado espera en get_result().
 *   SHT21_ERR_*: la operación terminó con la falla indicada.
 */
typedef enum
{
    SHT21_OK = 0,             /**< Orden aceptada / sin trabajo pendiente.              */
    SHT21_BUSY,               /**< Operación en curso.                                  */
    SHT21_DONE,               /**< Medición completa, lista para get_result().          */
    SHT21_ERR_INVALID_ARG,    /**< Puntero NULL o parámetro fuera de rango.             */
    SHT21_ERR_INVALID_STATE,  /**< La función no es válida en el estado actual.         */
    SHT21_ERR_NOT_FOUND,      /**< El sensor no respondió al reset (no está o no tiene
                                   alimentación).                                       */
    SHT21_ERR_NACK,           /**< El sensor dejó de confirmar órdenes o lecturas.      */
    SHT21_ERR_TIMEOUT,        /**< La transacción I²C no terminó a tiempo (bus
                                   bloqueado o sin pull-ups).                           */
    SHT21_ERR_BUS,            /**< Otra falla del controlador I²C.                      */
    SHT21_ERR_NO_MEM,         /**< ESP-IDF no pudo registrar el dispositivo.            */
    SHT21_ERR_CRC,            /**< CRC-8 incorrecto: trama corrupta.                    */
    SHT21_ERR_DATA            /**< CRC válido pero dato incoherente (tipo de medida,
                                   rango físico o registro que no aceptó la escritura). */
} sht21_status_t;

/** @brief Estados de la máquina interna (ver diagrama del encabezado). */
typedef enum
{
    SHT21_STATE_UNINIT = 0,   /**< Sin inicializar.                                    */
    SHT21_STATE_POWER_UP,     /**< Esperando el arranque del sensor (15 ms).           */
    SHT21_STATE_RESET,        /**< Pendiente de enviar el reset por software.          */
    SHT21_STATE_RESET_WAIT,   /**< Esperando que termine el reset (15 ms).             */
    SHT21_STATE_CONFIG,       /**< Pendiente de escribir resolución y calentador.      */
    SHT21_STATE_IDLE,         /**< Listo; sin medición en curso.                       */
    SHT21_STATE_TRIGGER_T,    /**< Pendiente de enviar la orden de temperatura.        */
    SHT21_STATE_WAIT_T,       /**< Conversión de temperatura en curso.                 */
    SHT21_STATE_TRIGGER_RH,   /**< Pendiente de enviar la orden de humedad.            */
    SHT21_STATE_WAIT_RH,      /**< Conversión de humedad en curso.                     */
    SHT21_STATE_DONE,         /**< Resultado disponible.                               */
    SHT21_STATE_ERROR         /**< La última operación falló (ver get_result()).       */
} sht21_state_t;

/**
 * @brief Resoluciones [DS Tabla 8]. Cada valor es el patrón de los bits 7 y
 *        0 del registro de usuario:
 *
 *   Valor                HR      T       Conversión máx. HR / T
 *   SHT21_RES_RH12_T14   12 bit  14 bit  29 ms / 85 ms  (por defecto)
 *   SHT21_RES_RH8_T12     8 bit  12 bit   4 ms / 22 ms
 *   SHT21_RES_RH10_T13   10 bit  13 bit   9 ms / 43 ms
 *   SHT21_RES_RH11_T11   11 bit  11 bit  15 ms / 11 ms
 */
typedef enum
{
    SHT21_RES_RH12_T14 = 0x00,
    SHT21_RES_RH8_T12  = 0x01,
    SHT21_RES_RH10_T13 = 0x80,
    SHT21_RES_RH11_T11 = 0x81
} sht21_resolution_t;

/** @brief Magnitud de una conversión (para sht21_max_measurement_time_ms()). */
typedef enum
{
    SHT21_MEAS_TEMPERATURE = 0, /**< Temperatura.        */
    SHT21_MEAS_HUMIDITY         /**< Humedad relativa.   */
} sht21_meas_t;

/** @brief Parámetros de inicialización. Partir de SHT21_CONFIG_DEFAULT(). */
typedef struct
{
    uint32_t           scl_speed_hz; /**< SCL para este dispositivo (100-400 kHz). */
    sht21_resolution_t resolution;   /**< Resolución de medida.                    */
} sht21_config_t;

/** @brief 100 kHz y resolución máxima (12 bit HR / 14 bit T). Válido en C y C++20. */
#define SHT21_CONFIG_DEFAULT()                    \
    {                                             \
        .scl_speed_hz = SHT21_I2C_SCL_HZ_DEFAULT, \
        .resolution   = SHT21_RES_RH12_T14,       \
    }

/** @brief Resultado de una medición completa. */
typedef struct
{
    float    temperature_c;   /**< Temperatura del aire, °C.                          */
    float    humidity_rh;     /**< Humedad relativa sobre agua líquida, %HR [0, 100]. */
    uint16_t raw_temperature; /**< Palabra S_T sin bits de estado.                    */
    uint16_t raw_humidity;    /**< Palabra S_RH sin bits de estado.                   */
    int64_t  timestamp_us;    /**< Fin de la medición, µs desde el arranque.          */
} sht21_reading_t;

/**
 * @brief Descriptor de un SHT21. Campos PRIVADOS; debe estar a cero antes de
 *        sht21_init() (variable estática, o local declarada con = {0}).
 */
typedef struct
{
    daq_i2c_bus_t          *bus;              /**< Bus compartido.                        */
    i2c_master_dev_handle_t i2c_dev;          /**< Dispositivo registrado en el bus.      */
    sht21_state_t           state;            /**< Estado de la máquina.                  */
    sht21_status_t          error;            /**< Causa de la falla (estado ERROR).      */
    sht21_resolution_t      resolution;       /**< Resolución deseada / vigente.          */
    bool                    heater_on;        /**< Calentador deseado / vigente.          */
    bool                    configured;       /**< El sensor tiene la configuración.      */
    bool                    measure_pending;  /**< Medir al terminar la (re)configuración. */
    uint8_t                 retries;          /**< Reintentos consumidos en la lectura.   */
    int64_t                 deadline_us;      /**< No avanzar antes de este instante.     */
    sht21_reading_t         result;           /**< Resultado en construcción / listo.     */
    esp_err_t               last_bus_err;     /**< Último resultado del controlador I²C.  */
} sht21_dev_t;

/* =============================================================================
 *  4. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * ===========================================================================*/

/**
 * @brief Registra el SHT21 en el bus y arranca su secuencia de inicio.
 *
 * NO toca el bus ni espera: deja la máquina en POWER_UP. La secuencia
 * (arranque 15 ms -> reset -> 15 ms -> configuración) avanza con
 * sht21_tick() y termina en IDLE (~35 ms) o en ERROR.
 *
 * @param[out] dev     Descriptor a cero.
 * @param[in]  bus     Bus compartido ya iniciado (daq_i2c_init()).
 * @param[in]  config  Configuración; NULL equivale a SHT21_CONFIG_DEFAULT().
 *
 * @return SHT21_OK, SHT21_ERR_INVALID_ARG (punteros, SCL o resolución),
 *         SHT21_ERR_INVALID_STATE (ya iniciado o bus no iniciado),
 *         SHT21_ERR_NO_MEM o SHT21_ERR_BUS (ESP-IDF rechazó el dispositivo).
 */
sht21_status_t sht21_init(sht21_dev_t *dev, daq_i2c_bus_t *bus, const sht21_config_t *config);

/**
 * @brief Retira el dispositivo del bus (sin tráfico I²C) y pone el
 *        descriptor a cero. Si el calentador estaba encendido, conviene
 *        apagarlo antes con sht21_set_heater(false).
 */
sht21_status_t sht21_deinit(sht21_dev_t *dev);

/**
 * @brief Avanza la máquina de estados un paso. Llamar en CADA vuelta del
 *        planificador; retorna de inmediato.
 *
 * @return SHT21_OK    en reposo (IDLE), sin nada que hacer.
 * @return SHT21_BUSY  iniciando, configurando o midiendo.
 * @return SHT21_DONE  resultado listo (se repite hasta llamar a get_result()).
 * @return SHT21_ERR_* la operación falló (se repite hasta llamar a get_result()).
 */
sht21_status_t sht21_tick(sht21_dev_t *dev);

/**
 * @brief Solicita una medición completa: temperatura y después humedad.
 *
 * - En IDLE o DONE: empieza ya (un resultado no recogido se descarta).
 * - Durante la secuencia de inicio, o si el sensor necesita reconfigurarse
 *   tras una falla de comunicación: la medición queda pendiente y se hace
 *   automáticamente al terminar la (re)configuración.
 *
 * @return SHT21_OK (aceptada), SHT21_BUSY (ya hay una medición en curso),
 *         SHT21_ERR_INVALID_ARG o SHT21_ERR_INVALID_STATE (sin inicializar).
 */
sht21_status_t sht21_start_measurement(sht21_dev_t *dev);

/** @brief true si hay un resultado listo (estado DONE). */
bool sht21_is_ready(const sht21_dev_t *dev);

/**
 * @brief Entrega el resultado de la última operación y deja el sensor en
 *        IDLE, listo para otra medición.
 *
 * @param[in,out] dev      Descriptor.
 * @param[out]    reading  Resultado; sólo se escribe si se devuelve SHT21_OK.
 *
 * @return SHT21_OK         medición válida copiada en *reading.
 * @return SHT21_BUSY       la medición aún no termina.
 * @return SHT21_ERR_*      la medición falló por esta causa (el error se
 *                          considera atendido y el estado pasa a IDLE).
 * @return SHT21_ERR_INVALID_STATE  no había ninguna medición que recoger.
 */
sht21_status_t sht21_get_result(sht21_dev_t *dev, sht21_reading_t *reading);

/** @brief Estado actual de la máquina (diagnóstico). */
sht21_state_t sht21_get_state(const sht21_dev_t *dev);

/* =============================================================================
 *  5. API - CONFIGURACIÓN Y MANTENIMIENTO
 * =============================================================================
 * Sólo se aceptan con el sensor en reposo (IDLE, DONE o ERROR); si hay una
 * medición en curso devuelven SHT21_BUSY. Ninguna espera: programan el
 * trabajo y sht21_tick() lo ejecuta.
 * ===========================================================================*/

/**
 * @brief Programa un reset por software (orden 0xFE) [DS §5.5].
 *
 * Recarga la calibración desde la memoria OTP; es la forma de recuperar el
 * sensor ante lecturas anómalas. Tras el reset se restituyen la resolución y
 * el calentador configurados. Ruta: RESET -> RESET_WAIT -> CONFIG -> IDLE.
 */
sht21_status_t sht21_soft_reset(sht21_dev_t *dev);

/** @brief Programa un cambio de resolución (se aplica en el estado CONFIG). */
sht21_status_t sht21_set_resolution(sht21_dev_t *dev, sht21_resolution_t resolution);

/**
 * @brief Programa el encendido/apagado del calentador interno [DS §5.6].
 *
 * Consume ~5.5 mW y eleva la temperatura del sensor 0.5-1.5 °C. Es una
 * prueba de diagnóstico: con el calentador encendido la humedad debe BAJAR.
 * Mientras esté encendido las lecturas no representan el ambiente.
 */
sht21_status_t sht21_set_heater(sht21_dev_t *dev, bool enable);

/**
 * @brief Lee el aviso "end of battery" (VDD < 2.25 V en la última medición)
 *        [DS Tabla 8]. Es UNA transacción corta, hecha en el momento.
 *
 * @return SHT21_OK, SHT21_BUSY (medición en curso o ventana de silencio del
 *         bus: reintentar), SHT21_ERR_INVALID_ARG/STATE o errores de bus.
 */
sht21_status_t sht21_read_battery_status(sht21_dev_t *dev, bool *end_of_battery);

/* =============================================================================
 *  6. API - CRC-8, CONVERSIÓN Y UTILIDADES (funciones puras)
 * ===========================================================================*/

/**
 * @brief CRC-8 del SHT21 [DS §5.7]: polinomio x^8 + x^5 + x^4 + 1 (0x31),
 *        inicio 0x00, sin reflexión. Vector [DS Fig. 15]: {0x63, 0x52} -> 0x64.
 *
 * @return CRC; 0x00 si data es NULL.
 */
uint8_t sht21_crc8(const uint8_t *data, size_t len);

/** @brief T = -46.85 + 175.72 · S_T / 2^16 [°C] [DS §6.2]. Ignora los bits de estado. */
float sht21_raw_to_celsius(uint16_t raw);

/** @brief HR = -6 + 125 · S_RH / 2^16 [%HR] [DS §6.1], recortada a [0, 100]. */
float sht21_raw_to_rh(uint16_t raw);

/** @brief Tiempo máximo de conversión [DS Tabla 7], en ms; 0 si los argumentos no son válidos. */
uint32_t sht21_max_measurement_time_ms(sht21_resolution_t resolution, sht21_meas_t what);

/** @brief Texto legible de un estado (nunca NULL). */
const char *sht21_status_to_str(sht21_status_t status);

/** @brief Código esp_err_t de la última transacción (para esp_err_to_name()). */
esp_err_t sht21_get_last_bus_error(const sht21_dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* SHT21_H */
