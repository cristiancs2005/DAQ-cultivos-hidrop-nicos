/**
 * =============================================================================
 * @file    ads1115.h
 * @brief   Controlador NO BLOQUEANTE del convertidor analógico-digital externo
 *          ADS1115 (16 bit, I²C), en modo asimétrico y disparo único.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF v5.3 o posterior (controlador "i2c_master"); también
 *          Arduino-ESP32 v3.2 o posterior.
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Documentación de referencia
 * ---------------------------
 *   [TI]  Texas Instruments, hoja de datos ADS111x (ADS1113/4/5)
 *         (Datasheet/ADC_ADS1113.pdf del proyecto).
 *   [ADC] "Caracterizacion_ESP32C3_ADS1115.pdf", apartados 4.2 a 4.10
 *         (rango, tasa de datos, tiempos y palabras de configuración).
 *   [SCH] Esquemático, hoja ESQ-DAQ-400 (ADC & Sensors).
 *
 * Por qué un ADC externo
 * ----------------------
 * El DAQ NO usa el ADC interno del ESP32-C3: todas las señales analógicas
 * (pH, TDS e irradiancia) se digitalizan con el ADS1115, que ofrece 16 bit,
 * ganancia programable y referencia interna estable.
 *
 * Qué es el ADS1115
 * -----------------
 *   - Multiplexor (MUX) de 4 entradas AIN0..AIN3; aquí siempre contra GND
 *     (modo asimétrico o "single-ended").
 *   - Amplificador de ganancia programable (PGA) que fija el rango de escala
 *     completa (FSR): de ±0.256 V a ±6.144 V.
 *   - Convertidor delta-sigma de 8 a 860 muestras por segundo.
 *   - En disparo único, el chip duerme (~0.5 µA), despierta al recibir la
 *     orden, convierte UNA vez y vuelve a dormir.
 *
 * Conexión en la PCB [SCH]
 * ------------------------
 *     VDD = +3.3V_I2C (C300 de desacoplo)   GND
 *     SCL -> IO1, SDA -> IO0 (pull-ups R300/R301 de 4.7 kΩ)
 *     ADDR -> GND  => dirección 0x48        ALERT/RDY sin conectar
 *     AIN0 = pH, AIN1 = TDS, AIN2 = piranómetro, AIN3 libre.
 *   La tensión en cualquier entrada nunca debe superar VDD + 0.3 V, aunque
 *   el PGA esté en un rango mayor (el rango es sólo la escala de conversión).
 *
 * Funcionamiento NO bloqueante
 * ----------------------------
 *   ads1115_init() ----> PROBE --(lee Config: ¿responde?)--> IDLE
 *
 *   ads1115_start_conversion(canal, pga)
 *        |
 *        v
 *   TRIGGER --(escribe Config con OS=1)--> CONVERTING
 *        CONVERTING: hasta cumplir el tiempo de conversión sólo se compara el
 *        reloj; cumplido, se lee el bit OS (1 = terminó). Si aún no terminó se
 *        vuelve a consultar ADS1115_POLL_INTERVAL_US después; si se supera el
 *        plazo máximo -> ERROR (ADS1115_ERR_CONV_TIMEOUT).
 *        --(OS=1: lee registro de conversión)--> DONE --get_result()--> IDLE
 *
 * Cada llamada a ads1115_tick() hace como mucho 2 transacciones I²C cortas
 * (< 1 ms en total a 100 kHz) y retorna de inmediato. El pin ALERT/RDY no
 * está conectado, por eso el fin de conversión se consulta por tiempo + bit OS.
 *
 * Uso típico
 * ----------
 *   static ads1115_dev_t adc;
 *   ads1115_config_t cfg = ADS1115_CONFIG_DEFAULT();     // 0x48, 100 kHz, 128 SPS
 *   ads1115_init(&adc, &i2c, &cfg);
 *   ...
 *   ads1115_start_conversion(&adc, ADS1115_AIN0, ADS1115_PGA_4V096);
 *   ...                                                  // en cada vuelta:
 *   if (ads1115_tick(&adc) == ADS1115_DONE) {
 *       ads1115_result_t r;
 *       ads1115_get_result(&adc, &r);                    // r.voltage_v en voltios
 *   }
 * =============================================================================
 */

#ifndef ADS1115_H
#define ADS1115_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "daq_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONFIGURACIÓN Y CONSTANTES PÚBLICAS
 * ===========================================================================*/

/**
 * @brief Direcciones I²C de 7 bit según la conexión del pin ADDR [TI]:
 *        GND -> 0x48, VDD -> 0x49, SDA -> 0x4A, SCL -> 0x4B.
 *        En la PCB, ADDR va a GND.
 */
#define ADS1115_I2C_ADDR_GND  (0x48U)
#define ADS1115_I2C_ADDR_VDD  (0x49U)
#define ADS1115_I2C_ADDR_SDA  (0x4AU)
#define ADS1115_I2C_ADDR_SCL  (0x4BU)

/**
 * @brief Reloj SCL por defecto: 100 kHz (modo estándar).
 *
 * Con pull-ups de 4.7 kΩ, 400 kHz sólo es válido si la capacitancia del bus
 * es menor de ~75 pF; a 100 kHz se admiten ~250 pF, lo que da margen al
 * cableado hacia los sensores ([ADC] 4.10, ec. 25).
 */
#define ADS1115_I2C_SCL_HZ_DEFAULT (100000U)

/** @brief Máximo admitido por este controlador: modo rápido, 400 kHz. */
#define ADS1115_I2C_SCL_HZ_MAX     (400000U)

/** @brief Tiempo máximo (ms) de UNA transacción I²C (tramas de 1-3 bytes). */
#ifndef ADS1115_I2C_XFER_TIMEOUT_MS
#define ADS1115_I2C_XFER_TIMEOUT_MS (5)
#endif

/**
 * @brief Intervalo (µs) entre consultas del bit OS si, cumplido el tiempo
 *        teórico, la conversión aún no terminó.
 */
#ifndef ADS1115_POLL_INTERVAL_US
#define ADS1115_POLL_INTERVAL_US (500U)
#endif

/** @brief Códigos extremos del registro de conversión (complemento a dos). */
#define ADS1115_CODE_MAX (32767)
#define ADS1115_CODE_MIN (-32768)

/* =============================================================================
 *  2. TIPOS DE DATOS PÚBLICOS
 * ===========================================================================*/

/**
 * @brief Estado devuelto por las funciones (retorno inmediato).
 *   ADS1115_OK   : orden aceptada, o tick() en reposo.
 *   ADS1115_BUSY : trabajo en curso.
 *   ADS1115_DONE : conversión lista para ads1115_get_result().
 */
typedef enum
{
    ADS1115_OK = 0,              /**< Orden aceptada / nada pendiente.                    */
    ADS1115_BUSY,                /**< Operación en curso.                                 */
    ADS1115_DONE,                /**< Conversión terminada, resultado disponible.         */
    ADS1115_ERR_INVALID_ARG,     /**< Puntero NULL o parámetro fuera de rango.            */
    ADS1115_ERR_INVALID_STATE,   /**< Función no válida en el estado actual.              */
    ADS1115_ERR_NOT_FOUND,       /**< Nadie respondió en la dirección configurada.        */
    ADS1115_ERR_NACK,            /**< El ADC dejó de confirmar una transacción.           */
    ADS1115_ERR_BUS_TIMEOUT,     /**< La transacción I²C no terminó a tiempo (bus
                                      bloqueado o sin pull-ups).                          */
    ADS1115_ERR_BUS,             /**< Otra falla del controlador I²C.                     */
    ADS1115_ERR_NO_MEM,          /**< ESP-IDF no pudo registrar el dispositivo.           */
    ADS1115_ERR_CONV_TIMEOUT,    /**< El bit OS no indicó fin de conversión en el plazo.  */
    ADS1115_ERR_DATA             /**< El registro Config leído no coincide con la orden
                                      enviada (el ADC se reinició o fue reconfigurado).   */
} ads1115_status_t;

/** @brief Estados de la máquina interna. */
typedef enum
{
    ADS1115_STATE_UNINIT = 0,    /**< Sin inicializar.                                    */
    ADS1115_STATE_PROBE,         /**< Pendiente de comprobar que el ADC responde.         */
    ADS1115_STATE_IDLE,          /**< En reposo, listo para convertir.                    */
    ADS1115_STATE_TRIGGER,       /**< Pendiente de escribir la orden de conversión.       */
    ADS1115_STATE_CONVERTING,    /**< Conversión en curso.                                */
    ADS1115_STATE_DONE,          /**< Resultado disponible.                               */
    ADS1115_STATE_ERROR          /**< La última operación falló.                          */
} ads1115_state_t;

/** @brief Entradas en modo asimétrico (AINx contra GND). */
typedef enum
{
    ADS1115_AIN0 = 0,
    ADS1115_AIN1 = 1,
    ADS1115_AIN2 = 2,
    ADS1115_AIN3 = 3
} ads1115_channel_t;

/**
 * @brief Rango de escala completa del PGA. El valor es el código del campo
 *        PGA[11:9] del registro Config [TI]:
 *
 *   Valor               FSR        LSB = FSR / 2^15
 *   ADS1115_PGA_6V144   ±6.144 V   187.5   µV
 *   ADS1115_PGA_4V096   ±4.096 V   125     µV   (usado por el DAQ)
 *   ADS1115_PGA_2V048   ±2.048 V    62.5   µV   (valor de reinicio del chip)
 *   ADS1115_PGA_1V024   ±1.024 V    31.25  µV
 *   ADS1115_PGA_0V512   ±0.512 V    15.625 µV
 *   ADS1115_PGA_0V256   ±0.256 V     7.8125 µV
 */
typedef enum
{
    ADS1115_PGA_6V144 = 0,
    ADS1115_PGA_4V096 = 1,
    ADS1115_PGA_2V048 = 2,
    ADS1115_PGA_1V024 = 3,
    ADS1115_PGA_0V512 = 4,
    ADS1115_PGA_0V256 = 5
} ads1115_pga_t;

/**
 * @brief Tasa de datos. El valor es el código del campo DR[7:5] [TI].
 *        Tiempo de conversión = 1/DR (con ±10 % de tolerancia del oscilador).
 */
typedef enum
{
    ADS1115_DR_8SPS   = 0,   /**< 125 ms por conversión.                    */
    ADS1115_DR_16SPS  = 1,   /**<  62.5 ms                                  */
    ADS1115_DR_32SPS  = 2,   /**<  31.25 ms                                 */
    ADS1115_DR_64SPS  = 3,   /**<  15.6 ms                                  */
    ADS1115_DR_128SPS = 4,   /**<   7.81 ms (usado por el DAQ, [ADC] 4.9)   */
    ADS1115_DR_250SPS = 5,   /**<   4 ms                                    */
    ADS1115_DR_475SPS = 6,   /**<   2.1 ms                                  */
    ADS1115_DR_860SPS = 7    /**<   1.16 ms                                 */
} ads1115_data_rate_t;

/** @brief Parámetros de inicialización. Partir de ADS1115_CONFIG_DEFAULT(). */
typedef struct
{
    uint16_t            address;      /**< Dirección I²C (0x48 a 0x4B).               */
    uint32_t            scl_speed_hz; /**< SCL para este dispositivo (≤ 400 kHz).     */
    ads1115_data_rate_t data_rate;    /**< Tasa de datos de todas las conversiones.   */
} ads1115_config_t;

/** @brief Configuración de la PCB: 0x48, 100 kHz, 128 SPS ([ADC] 4.9). */
#define ADS1115_CONFIG_DEFAULT()                       \
    {                                                  \
        .address      = ADS1115_I2C_ADDR_GND,          \
        .scl_speed_hz = ADS1115_I2C_SCL_HZ_DEFAULT,    \
        .data_rate    = ADS1115_DR_128SPS,             \
    }

/** @brief Resultado de una conversión. */
typedef struct
{
    ads1115_channel_t channel;      /**< Entrada convertida.                            */
    ads1115_pga_t     pga;          /**< Rango usado.                                   */
    int16_t           code;         /**< Código crudo N (complemento a dos).            */
    float             voltage_v;    /**< Tensión AINx - GND = N · LSB, en voltios.      */
    bool              saturated;    /**< true si N está en un extremo de la escala: la
                                         entrada supera el rango y el dato no es fiable. */
    int64_t           timestamp_us; /**< Instante de la lectura, µs desde el arranque.  */
} ads1115_result_t;

/** @brief Descriptor del ADC. Campos PRIVADOS; debe estar a cero antes de init. */
typedef struct
{
    daq_i2c_bus_t          *bus;           /**< Bus compartido.                          */
    i2c_master_dev_handle_t i2c_dev;       /**< Dispositivo registrado.                  */
    ads1115_state_t         state;         /**< Estado de la máquina.                    */
    ads1115_status_t        error;         /**< Causa de la falla (estado ERROR).        */
    ads1115_data_rate_t     data_rate;     /**< Tasa configurada.                        */
    ads1115_channel_t       channel;       /**< Canal de la conversión en curso.         */
    ads1115_pga_t           pga;           /**< Rango de la conversión en curso.         */
    uint16_t                config_word;   /**< Palabra Config de la conversión en curso.*/
    int64_t                 deadline_us;   /**< Próxima consulta del bit OS.             */
    int64_t                 timeout_at_us; /**< Plazo máximo de la conversión.           */
    ads1115_result_t        result;        /**< Último resultado.                        */
    esp_err_t               last_bus_err;  /**< Último resultado del controlador I²C.    */
} ads1115_dev_t;

/* =============================================================================
 *  3. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * ===========================================================================*/

/**
 * @brief Registra el ADC en el bus compartido (sin tráfico I²C) y deja
 *        pendiente la comprobación de presencia, que hará ads1115_tick().
 *
 * @return ADS1115_OK, ADS1115_ERR_INVALID_ARG (punteros, dirección, SCL o
 *         tasa), ADS1115_ERR_INVALID_STATE (ya iniciado o bus no iniciado),
 *         ADS1115_ERR_NO_MEM o ADS1115_ERR_BUS.
 */
ads1115_status_t ads1115_init(ads1115_dev_t *dev, daq_i2c_bus_t *bus, const ads1115_config_t *config);

/** @brief Retira el ADC del bus (sin tráfico I²C) y pone el descriptor a cero. */
ads1115_status_t ads1115_deinit(ads1115_dev_t *dev);

/**
 * @brief Avanza la máquina de estados un paso. Llamar en cada vuelta del
 *        planificador; retorna de inmediato.
 *
 * @return ADS1115_OK (reposo), ADS1115_BUSY, ADS1115_DONE (se repite hasta
 *         get_result()) o ADS1115_ERR_* (se repite hasta get_result()).
 */
ads1115_status_t ads1115_tick(ads1115_dev_t *dev);

/**
 * @brief Programa una conversión de @p channel con el rango @p pga. No toca
 *        el bus: la orden se escribe en el siguiente ads1115_tick().
 *
 * Se acepta en IDLE, DONE (el resultado no recogido se descarta) o ERROR
 * (la nueva orden sirve además como reintento de detección).
 *
 * @return ADS1115_OK, ADS1115_BUSY (conversión o detección en curso),
 *         ADS1115_ERR_INVALID_ARG o ADS1115_ERR_INVALID_STATE.
 */
ads1115_status_t ads1115_start_conversion(ads1115_dev_t *dev, ads1115_channel_t channel,
                                          ads1115_pga_t pga);

/** @brief true si hay un resultado listo (estado DONE). */
bool ads1115_is_ready(const ads1115_dev_t *dev);

/**
 * @brief Entrega el resultado y deja el ADC en IDLE.
 *
 * @return ADS1115_OK (resultado copiado), ADS1115_BUSY, ADS1115_ERR_* (la
 *         conversión falló; el error queda atendido) o
 *         ADS1115_ERR_INVALID_STATE (no había nada que recoger).
 */
ads1115_status_t ads1115_get_result(ads1115_dev_t *dev, ads1115_result_t *result);

/** @brief Estado actual de la máquina (diagnóstico). */
ads1115_state_t ads1115_get_state(const ads1115_dev_t *dev);

/* =============================================================================
 *  4. API - UTILIDADES (funciones puras)
 * ===========================================================================*/

/**
 * @brief Arma la palabra del registro Config para una conversión única:
 *        OS=1 | MUX=AINx-GND | PGA | MODE=disparo único | DR | comparador off.
 *        Ejemplo [ADC] Tabla 14: AIN0, ±4.096 V, 128 SPS -> 0xC383.
 */
uint16_t ads1115_build_config(ads1115_channel_t channel, ads1115_pga_t pga,
                              ads1115_data_rate_t data_rate);

/** @brief Semiescala positiva del rango, en V (p. ej. 4.096); 0 si no es válido. */
float ads1115_fsr_volts(ads1115_pga_t pga);

/** @brief Tamaño del LSB = FSR / 2^15, en V; 0 si no es válido. */
float ads1115_lsb_volts(ads1115_pga_t pga);

/** @brief Tensión de un código: V = N · LSB ([ADC] ec. 10). */
float ads1115_code_to_volts(int16_t code, ads1115_pga_t pga);

/**
 * @brief Tiempo máximo de una conversión, en µs: 1/DR con +10 % de
 *        tolerancia del oscilador, más 25 µs para despertar ([ADC] 4.9).
 *        A 128 SPS: 8 619 µs. 0 si la tasa no es válida.
 */
uint32_t ads1115_conversion_time_us(ads1115_data_rate_t data_rate);

/** @brief Texto legible de un estado (nunca NULL). */
const char *ads1115_status_to_str(ads1115_status_t status);

/** @brief Código esp_err_t de la última transacción (para esp_err_to_name()). */
esp_err_t ads1115_get_last_bus_error(const ads1115_dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* ADS1115_H */
