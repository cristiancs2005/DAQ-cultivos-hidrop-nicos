/**
 * =============================================================================
 * @file    ds18b20.h
 * @brief   Controlador NO BLOQUEANTE de la sonda de temperatura DS18B20 que
 *          mide la solución nutritiva (bus 1-Wire sobre UART, IO3).
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF v5.3 o posterior; también Arduino-ESP32 v3.2 o posterior.
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Documentación de referencia
 * ---------------------------
 *   [DS]  Maxim/Analog Devices, hoja de datos DS18B20
 *         (Datasheet/Temperatura_ds18b20.pdf del proyecto).
 *   [SCH] Esquemático, hoja ESQ-DAQ-100, bloque "1-WIRE COMM".
 *
 * Datos clave de la sonda [DS]
 * ----------------------------
 *   Rango            : -55 a +125 °C; ±0.5 °C entre -10 y +85 °C.
 *   Resolución       : 9 a 12 bit (0.5 / 0.25 / 0.125 / 0.0625 °C).
 *   Conversión máx.  : 93.75 / 187.5 / 375 / 750 ms (9 / 10 / 11 / 12 bit).
 *   Alimentación     : externa por VDD (en la PCB, +3.3V_ESP en J102 pin 3),
 *                      NO parásita: por eso puede informar "conversión
 *                      terminada" respondiendo a ranuras de lectura.
 *   Identificación   : ROM de 64 bit = familia (0x28) + serie (48 bit) + CRC.
 *
 * Conexión en la PCB [SCH]
 * ------------------------
 *     J102: 1 GND, 2 DATA -> IO3 (pull-up R105 = 4.7 kΩ), 3 +3.3V_ESP.
 *   El bus 1-Wire lo maneja el módulo onewire_uart (UART1 en IO3).
 *
 * Funcionamiento NO bloqueante
 * ----------------------------
 * Cada estado es UNA transacción 1-Wire (o una espera por tiempo); el tick
 * inicia la transacción, la deja avanzar en el hardware y recoge su
 * resultado en llamadas posteriores, retornando siempre de inmediato.
 *
 *   ds18b20_init()
 *     INIT_READ_ROM ---(reset + Read ROM 0x33: CRC y familia 0x28)--->
 *     INIT_READ_SCRATCHPAD ---(¿resolución correcta?)---> IDLE
 *            |  no                                ^
 *            v                                    | (relectura de verificación)
 *     INIT_WRITE_CONFIG ---(reset + Skip ROM + Write Scratchpad 0x4E)
 *
 *   ds18b20_start_conversion()
 *     CONVERT ---(reset + Skip ROM 0xCC + Convert T 0x44)--->
 *     CONVERT_WAIT ---(tiempo máximo de conversión, sólo reloj)--->
 *     CONVERT_CHECK ---(ranuras de lectura: '1' = terminó; si no, otra
 *                       consulta en 10 ms hasta el plazo máximo)--->
 *     READ_SCRATCHPAD ---(reset + Skip ROM + Read Scratchpad 0xBE, 9 bytes,
 *                         CRC y validaciones)---> DONE --get_result()--> IDLE
 *
 * Duración de un ciclo a 12 bit: ~750 ms de conversión (la CPU queda libre)
 * más ~12 ms de tráfico 1-Wire repartido en varias llamadas.
 *
 * Recuperación automática: si la sonda se desconecta (sin presencia,
 * cortocircuito o bus que no responde), la siguiente
 * ds18b20_start_conversion() repite la identificación y la configuración
 * antes de medir, por lo que basta con reconectarla.
 *
 * Se usa Skip ROM (0xCC) porque en J102 hay una sola sonda; la ROM leída al
 * iniciar sirve para identificarla (ds18b20_get_rom()).
 *
 * Uso típico
 * ----------
 *   static onewire_bus_t ow;   static ds18b20_dev_t probe;
 *   onewire_config_t ow_cfg = ONEWIRE_CONFIG_DEFAULT();     // UART1, IO3
 *   onewire_init(&ow, &ow_cfg);
 *   ds18b20_config_t cfg = DS18B20_CONFIG_DEFAULT();        // 12 bit
 *   ds18b20_init(&probe, &ow, &cfg);
 *   ds18b20_start_conversion(&probe);                       // cada periodo
 *   ...                                                     // en cada vuelta:
 *   if (ds18b20_tick(&probe) == DS18B20_DONE) {
 *       ds18b20_reading_t t;  ds18b20_get_result(&probe, &t);
 *   }
 * =============================================================================
 */

#ifndef DS18B20_H
#define DS18B20_H

#include <stdbool.h>
#include <stdint.h>

#include "onewire_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONSTANTES PÚBLICAS
 * ===========================================================================*/

/** @brief Código de familia del DS18B20 (primer byte de la ROM). */
#define DS18B20_FAMILY_CODE       (0x28U)

/** @brief Resolución por defecto: 12 bit (0.0625 °C). */
#define DS18B20_RESOLUTION_DEFAULT (12U)

/** @brief Límites de medida de la sonda [DS]. */
#define DS18B20_TEMP_MIN_C        (-55.0f)
#define DS18B20_TEMP_MAX_C        (125.0f)

/**
 * @brief Palabra cruda de reinicio: +85 °C [DS]. El registro de temperatura
 *        arranca con este valor; leerlo tras una conversión indica que la
 *        sonda se reinició (caída de alimentación) y no llegó a convertir.
 */
#define DS18B20_POWER_ON_RAW      (0x0550)

/** @brief Margen (ms) añadido al tiempo máximo de conversión. */
#ifndef DS18B20_CONV_MARGIN_MS
#define DS18B20_CONV_MARGIN_MS    (10U)
#endif

/** @brief Intervalo (ms) entre consultas de fin de conversión. */
#ifndef DS18B20_POLL_INTERVAL_MS
#define DS18B20_POLL_INTERVAL_MS  (10U)
#endif

/**
 * @brief Plazo máximo total, en % del tiempo de conversión, antes de
 *        declarar DS18B20_ERR_CONV_TIMEOUT (150 % = 1125 ms a 12 bit).
 */
#ifndef DS18B20_CONV_TIMEOUT_PCT
#define DS18B20_CONV_TIMEOUT_PCT  (150U)
#endif

/* =============================================================================
 *  2. TIPOS DE DATOS PÚBLICOS
 * ===========================================================================*/

/** @brief Estado devuelto por las funciones (retorno inmediato). */
typedef enum
{
    DS18B20_OK = 0,              /**< Orden aceptada / nada pendiente.                    */
    DS18B20_BUSY,                /**< Operación en curso.                                 */
    DS18B20_DONE,                /**< Temperatura lista para get_result().                */
    DS18B20_ERR_INVALID_ARG,     /**< Puntero NULL o parámetro fuera de rango.            */
    DS18B20_ERR_INVALID_STATE,   /**< Función no válida en el estado actual.              */
    DS18B20_ERR_NOT_FOUND,       /**< Ninguna sonda respondió al reset (sin presencia).   */
    DS18B20_ERR_SHORT,           /**< Línea de datos en corto a GND.                      */
    DS18B20_ERR_BUS,             /**< Falla del bus 1-Wire o de la UART (ver
                                      ds18b20_get_last_bus_status()).                     */
    DS18B20_ERR_CRC,             /**< CRC de la ROM o del scratchpad incorrecto.          */
    DS18B20_ERR_WRONG_DEVICE,    /**< El dispositivo no es un DS18B20 (familia ≠ 0x28).   */
    DS18B20_ERR_CONV_TIMEOUT,    /**< La conversión no terminó en el plazo máximo.        */
    DS18B20_ERR_POWER_ON,        /**< Se leyó el valor de reinicio (+85 °C): la sonda se
                                      reinició y no convirtió.                            */
    DS18B20_ERR_DATA             /**< Dato con CRC válido pero incoherente: patrón del
                                      registro de configuración, resolución que no se
                                      aplicó o temperatura fuera de [-55, 125] °C.        */
} ds18b20_status_t;

/** @brief Estados de la máquina interna (ver diagrama del encabezado). */
typedef enum
{
    DS18B20_STATE_UNINIT = 0,
    DS18B20_STATE_INIT_READ_ROM,
    DS18B20_STATE_INIT_READ_SCRATCHPAD,
    DS18B20_STATE_INIT_WRITE_CONFIG,
    DS18B20_STATE_IDLE,
    DS18B20_STATE_CONVERT,
    DS18B20_STATE_CONVERT_WAIT,
    DS18B20_STATE_CONVERT_CHECK,
    DS18B20_STATE_READ_SCRATCHPAD,
    DS18B20_STATE_DONE,
    DS18B20_STATE_ERROR
} ds18b20_state_t;

/** @brief Parámetros de inicialización. */
typedef struct
{
    uint8_t resolution_bits; /**< 9, 10, 11 o 12 bit. */
} ds18b20_config_t;

/** @brief Resolución de 12 bit (0.0625 °C, 750 ms por conversión). */
#define DS18B20_CONFIG_DEFAULT()                          \
    {                                                     \
        .resolution_bits = DS18B20_RESOLUTION_DEFAULT,    \
    }

/** @brief Resultado de una conversión. */
typedef struct
{
    float   temperature_c;   /**< Temperatura de la solución, °C.                       */
    int16_t raw;             /**< Registro de temperatura (complemento a dos, 1/16 °C).  */
    uint8_t resolution_bits; /**< Resolución con la que se midió.                       */
    int64_t timestamp_us;    /**< Instante de la lectura, µs desde el arranque.         */
} ds18b20_reading_t;

/** @brief Descriptor de la sonda. Campos PRIVADOS; a cero antes de init. */
typedef struct
{
    onewire_bus_t    *bus;             /**< Bus 1-Wire.                                  */
    ds18b20_state_t   state;           /**< Estado de la máquina.                        */
    ds18b20_status_t  error;           /**< Causa de la falla (estado ERROR).            */
    uint8_t           resolution_bits; /**< Resolución deseada / vigente.                */
    bool              configured;      /**< Identificada y configurada.                  */
    bool              measure_pending; /**< Medir al terminar la (re)configuración.      */
    bool              verify_config;   /**< La lectura del scratchpad es de verificación.*/
    bool              xfer_active;     /**< Hay una transacción 1-Wire en curso.         */
    uint8_t           rom[8];          /**< ROM leída al iniciar.                        */
    uint8_t           scratchpad[9];   /**< Último scratchpad leído.                     */
    int64_t           deadline_us;     /**< Próxima acción por tiempo.                   */
    int64_t           timeout_at_us;   /**< Plazo máximo de la conversión.               */
    ds18b20_reading_t result;          /**< Último resultado.                            */
    onewire_status_t  last_bus_status; /**< Último resultado del bus 1-Wire.             */
} ds18b20_dev_t;

/* =============================================================================
 *  3. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * ===========================================================================*/

/**
 * @brief Asocia la sonda al bus 1-Wire y arranca su identificación y
 *        configuración. No toca el bus: lo hace ds18b20_tick().
 *
 * @param[out] dev     Descriptor a cero.
 * @param[in]  bus     Bus 1-Wire ya iniciado (onewire_init()).
 * @param[in]  config  Configuración; NULL equivale a DS18B20_CONFIG_DEFAULT().
 *
 * @return DS18B20_OK, DS18B20_ERR_INVALID_ARG (punteros o resolución) o
 *         DS18B20_ERR_INVALID_STATE (ya iniciado o bus no iniciado).
 */
ds18b20_status_t ds18b20_init(ds18b20_dev_t *dev, onewire_bus_t *bus, const ds18b20_config_t *config);

/** @brief Desasocia la sonda (sin tráfico) y pone el descriptor a cero. */
ds18b20_status_t ds18b20_deinit(ds18b20_dev_t *dev);

/**
 * @brief Avanza la máquina un paso; retorna de inmediato. También hace
 *        avanzar el bus 1-Wire, así que no hace falta llamar a onewire_tick().
 *
 * @return DS18B20_OK (reposo), DS18B20_BUSY, DS18B20_DONE (se repite hasta
 *         get_result()) o DS18B20_ERR_* (se repite hasta get_result()).
 */
ds18b20_status_t ds18b20_tick(ds18b20_dev_t *dev);

/**
 * @brief Solicita una medición: conversión + espera no bloqueante + lectura.
 *
 * En IDLE, DONE o ERROR empieza ya (lo no recogido se descarta). Durante la
 * identificación inicial, o si la sonda necesita reidentificarse tras una
 * falla de comunicación, la medición se hace al terminar ese proceso.
 *
 * @return DS18B20_OK, DS18B20_BUSY (ya hay una medición en curso),
 *         DS18B20_ERR_INVALID_ARG o DS18B20_ERR_INVALID_STATE.
 */
ds18b20_status_t ds18b20_start_conversion(ds18b20_dev_t *dev);

/** @brief true si hay una temperatura lista (estado DONE). */
bool ds18b20_is_ready(const ds18b20_dev_t *dev);

/**
 * @brief Entrega el resultado y deja la sonda en IDLE.
 *
 * @return DS18B20_OK, DS18B20_BUSY, DS18B20_ERR_* (la medición falló; el
 *         error queda atendido) o DS18B20_ERR_INVALID_STATE (nada que recoger).
 */
ds18b20_status_t ds18b20_get_result(ds18b20_dev_t *dev, ds18b20_reading_t *reading);

/** @brief Estado actual de la máquina (diagnóstico). */
ds18b20_state_t ds18b20_get_state(const ds18b20_dev_t *dev);

/**
 * @brief Copia la ROM de 64 bit leída al iniciar (familia, serie, CRC).
 * @return DS18B20_OK o DS18B20_ERR_INVALID_STATE si aún no se identificó.
 */
ds18b20_status_t ds18b20_get_rom(const ds18b20_dev_t *dev, uint8_t rom[8]);

/* =============================================================================
 *  4. API - UTILIDADES (funciones puras)
 * ===========================================================================*/

/**
 * @brief Convierte el registro de temperatura a °C: T = raw / 16 [DS].
 *
 * El registro está en complemento a dos con 4 bits fraccionarios (1/16 °C).
 * Con menos de 12 bit, los bits menos significativos no están definidos y
 * se ponen a cero: 9 bit -> bits 2..0, 10 bit -> 1..0, 11 bit -> bit 0.
 * Ejemplos [DS]: 0x07D0 = +125 °C, 0x0191 = +25.0625 °C, 0xFC90 = -55 °C.
 */
float ds18b20_raw_to_celsius(int16_t raw, uint8_t resolution_bits);

/** @brief Tiempo máximo de conversión en ms (94/188/375/750); 0 si no es válida. */
uint32_t ds18b20_conversion_time_ms(uint8_t resolution_bits);

/** @brief Texto legible de un estado (nunca NULL). */
const char *ds18b20_status_to_str(ds18b20_status_t status);

/** @brief Último resultado del bus 1-Wire (para onewire_status_to_str()). */
onewire_status_t ds18b20_get_last_bus_status(const ds18b20_dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* DS18B20_H */
