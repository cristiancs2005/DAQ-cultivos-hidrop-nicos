/**
 * =============================================================================
 * @file    analog_sensors.h
 * @brief   Adquisición NO BLOQUEANTE de los tres sensores analógicos del DAQ
 *          (pH, TDS e irradiancia) a través del ADC externo ADS1115.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Qué hace este módulo
 * --------------------
 * Un "ciclo analógico" recorre las tres entradas del ADS1115, toma
 * ANALOG_SAMPLES_PER_CHANNEL conversiones de cada una, las promedia, espera
 * la temperatura de la solución (DS18B20) y calcula pH, conductividad/TDS e
 * irradiancia con las funciones de analog_scaling.h. El ADC interno del
 * ESP32-C3 NO se usa.
 *
 *   Canal lógico          Entrada   Sensor                           Rango
 *   ANALOG_CH_PH          AIN0      SEN0161-V2 + LMP7721             ±4.096 V
 *   ANALOG_CH_TDS         AIN1      SEN0244                          ±4.096 V
 *   ANALOG_CH_PYRANOMETER AIN2      RK200-04, shunt 150 Ω (4-20 mA)  ±4.096 V
 *
 * El rango de ±4.096 V se debe a que las tres señales superan 2.048 V (pH
 * hasta 2.298 V, TDS hasta 2.3 V, piranómetro hasta 3.00 V) ([ADC] 4.3).
 *
 * Por qué se promedian 16 muestras
 * --------------------------------
 * El ruido del ADS1115 es aleatorio (~125 µV RMS a este rango); promediar M
 * muestras lo reduce en √M: con M = 16 baja a ~31 µV ([ADC] 4.5.2). A
 * 128 SPS, el ciclo completo dura como máximo 3 × 16 × ~9 ms ≈ 0.45 s, sin
 * bloquear en ningún momento.
 *
 * Máquina de estados
 * ------------------
 *   analog_sensors_start()
 *        |
 *        v
 *   SAMPLING --(canal 0..2 × M muestras; cada muestra = una conversión
 *              no bloqueante del ADS1115)-->
 *   WAIT_TEMPERATURE --(llega la temperatura del ciclo, o se agota el plazo)-->
 *   DONE --analog_sensors_get_result()--> IDLE
 *   Una falla del ADS1115 lleva a ERROR (resultado con adc_ok = false).
 *
 * Compensación por temperatura sin acoplar módulos
 * ------------------------------------------------
 * pH y TDS dependen de la temperatura de la solución. Este módulo NO lee el
 * DS18B20: el planificador le entrega el dato con
 * analog_sensors_set_solution_temperature() en cuanto el DS18B20 lo tenga.
 * Si en ANALOG_TEMP_WAIT_TIMEOUT_MS (contados desde el inicio del ciclo) no
 * llega, se usa la última temperatura conocida o, si nunca hubo una, 25 °C
 * (la referencia de las fórmulas, es decir, sin compensación). El resultado
 * indica qué temperatura se usó (temp_source).
 *
 * Propiedad del ADC
 * -----------------
 * Durante un ciclo este módulo es el único usuario del ADS1115: llama él
 * mismo a ads1115_tick() y recoge sus resultados. La aplicación sólo llama a
 * analog_sensors_tick().
 *
 * Uso típico
 * ----------
 *   static analog_sensors_t as;
 *   analog_sensors_config_t cfg = ANALOG_SENSORS_CONFIG_DEFAULT();
 *   analog_sensors_init(&as, &adc, &cfg);        // adc ya iniciado con ads1115_init()
 *
 *   analog_sensors_start(&as);                   // cada periodo de muestreo
 *   ...                                          // en cada vuelta:
 *   if (ds18b20_tick(&probe) == DS18B20_DONE) {
 *       ds18b20_reading_t t;
 *       if (ds18b20_get_result(&probe, &t) == DS18B20_OK) {
 *           analog_sensors_set_solution_temperature(&as, t.temperature_c);
 *       }
 *   }
 *   if (analog_sensors_tick(&as) != ANALOG_BUSY) {
 *       analog_reading_t r;
 *       if (analog_sensors_get_result(&as, &r) == ANALOG_OK) { ... r.ph, r.tds_ppm ... }
 *   }
 * =============================================================================
 */

#ifndef ANALOG_SENSORS_H
#define ANALOG_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "ads1115.h"
#include "analog_scaling.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONFIGURACIÓN Y CONSTANTES PÚBLICAS
 * ===========================================================================*/

/** @brief Muestras promediadas por canal ([ADC] 4.5.2). */
#define ANALOG_SAMPLES_PER_CHANNEL_DEFAULT (16U)

/** @brief Máximo de muestras por canal (el acumulador de 32 bit admite muchas más). */
#define ANALOG_SAMPLES_PER_CHANNEL_MAX     (64U)

/**
 * @brief Plazo para recibir la temperatura del ciclo, en ms desde su inicio.
 *        El DS18B20 tarda ~750 ms; el ADC ~0.45 s; 2 s da margen.
 */
#define ANALOG_TEMP_WAIT_TIMEOUT_MS_DEFAULT (2000U)

/** @brief Temperatura de referencia de las fórmulas (sin compensación), °C. */
#define ANALOG_REFERENCE_TEMP_C (25.0f)

/**
 * @brief Rango plausible de la temperatura de una solución nutritiva
 *        líquida, °C. Un valor fuera de él se rechaza para no distorsionar
 *        la compensación de pH y TDS.
 */
#define ANALOG_SOLUTION_TEMP_MIN_C (0.0f)
#define ANALOG_SOLUTION_TEMP_MAX_C (60.0f)

/* =============================================================================
 *  2. TIPOS DE DATOS PÚBLICOS
 * ===========================================================================*/

/** @brief Canales lógicos (índices de los arreglos del resultado). */
typedef enum
{
    ANALOG_CH_PH = 0,        /**< pH (AIN0).                 */
    ANALOG_CH_TDS,           /**< TDS / conductividad (AIN1). */
    ANALOG_CH_PYRANOMETER,   /**< Irradiancia (AIN2).         */
    ANALOG_CH_COUNT          /**< Número de canales en uso.   */
} analog_channel_t;

/** @brief Estado devuelto por las funciones (retorno inmediato). */
typedef enum
{
    ANALOG_OK = 0,              /**< Orden aceptada / nada pendiente.                     */
    ANALOG_BUSY,                /**< Ciclo en curso.                                      */
    ANALOG_DONE,                /**< Ciclo completo, resultado listo.                     */
    ANALOG_ERR_INVALID_ARG,     /**< Puntero NULL o parámetro fuera de rango.             */
    ANALOG_ERR_INVALID_STATE,   /**< Función no válida en el estado actual.               */
    ANALOG_ERR_ADC              /**< El ADS1115 falló (la causa exacta queda en el
                                     campo adc_status del resultado).                     */
} analog_status_t;

/** @brief Estados de la máquina interna. */
typedef enum
{
    ANALOG_STATE_UNINIT = 0,       /**< Sin inicializar.                                */
    ANALOG_STATE_IDLE,             /**< En reposo.                                      */
    ANALOG_STATE_SAMPLING,         /**< Convirtiendo y promediando canales.             */
    ANALOG_STATE_WAIT_TEMPERATURE, /**< Tensiones listas; esperando la temperatura.     */
    ANALOG_STATE_DONE,             /**< Resultado disponible.                           */
    ANALOG_STATE_ERROR             /**< El ciclo falló.                                 */
} analog_state_t;

/** @brief Origen de la temperatura usada en la compensación. */
typedef enum
{
    ANALOG_TEMP_FROM_CYCLE = 0,    /**< DS18B20 de este mismo ciclo (caso normal).      */
    ANALOG_TEMP_LAST_KNOWN,        /**< Última conocida (de un ciclo anterior).         */
    ANALOG_TEMP_REFERENCE          /**< 25 °C: nunca hubo dato (sin compensación).      */
} analog_temp_source_t;

/** @brief Configuración del módulo. Partir de ANALOG_SENSORS_CONFIG_DEFAULT(). */
typedef struct
{
    ads1115_channel_t         input[ANALOG_CH_COUNT]; /**< Entrada del ADS1115 de cada canal.  */
    ads1115_pga_t             pga;                    /**< Rango común (±4.096 V).             */
    uint8_t                   samples_per_channel;    /**< Muestras promediadas (1..64).       */
    uint32_t                  temp_wait_timeout_ms;   /**< Plazo para la temperatura, ms.      */
    ph_calibration_t          ph;                     /**< Calibración de pH.                  */
    tds_calibration_t         tds;                    /**< Calibración de TDS.                 */
    pyranometer_calibration_t pyranometer;            /**< Parámetros del piranómetro.         */
} analog_sensors_config_t;

/** @brief Asignación y calibración nominal de la PCB. Válido en C y C++20. */
#define ANALOG_SENSORS_CONFIG_DEFAULT()                                        \
    {                                                                          \
        .input                = { ADS1115_AIN0, ADS1115_AIN1, ADS1115_AIN2 },  \
        .pga                  = ADS1115_PGA_4V096,                             \
        .samples_per_channel  = ANALOG_SAMPLES_PER_CHANNEL_DEFAULT,            \
        .temp_wait_timeout_ms = ANALOG_TEMP_WAIT_TIMEOUT_MS_DEFAULT,           \
        .ph                   = PH_CALIBRATION_DEFAULT(),                      \
        .tds                  = TDS_CALIBRATION_DEFAULT(),                     \
        .pyranometer          = PYRANOMETER_CALIBRATION_DEFAULT(),             \
    }

/**
 * @brief Resultado de un ciclo analógico. Las magnitudes de un canal inválido
 *        se conservan (útil para diagnóstico), pero su bandera *_valid es false.
 */
typedef struct
{
    int64_t              timestamp_us;                /**< Inicio del ciclo, µs desde el arranque. */
    bool                 adc_ok;                      /**< false si el ADS1115 falló.              */
    ads1115_status_t     adc_status;                  /**< Causa de la falla del ADC (si la hubo). */

    float                voltage_v[ANALOG_CH_COUNT];  /**< Tensión promedio de cada canal, V.      */
    bool                 saturated[ANALOG_CH_COUNT];  /**< Alguna muestra llegó al fondo de escala.*/

    float                solution_temp_c;             /**< Temperatura usada en la compensación.   */
    analog_temp_source_t temp_source;                 /**< De dónde salió esa temperatura.         */

    float                ph;                          /**< pH compensado.                          */
    bool                 ph_valid;                    /**< Sin saturación y dentro de 0-14.        */

    float                ec_us_cm;                    /**< Conductividad a 25 °C, µS/cm.           */
    float                tds_ppm;                     /**< Sólidos disueltos totales, ppm.         */
    bool                 tds_valid;                   /**< Sin saturación y V ≤ 2.3 V.             */

    float                loop_current_ma;             /**< Corriente del lazo del piranómetro, mA. */
    float                irradiance_wm2;              /**< Irradiancia solar, W/m².                */
    pyranometer_loop_t   loop_status;                 /**< Diagnóstico del lazo 4-20 mA.           */
    bool                 irradiance_valid;            /**< Sin saturación y lazo correcto.         */
} analog_reading_t;

/** @brief Descriptor del módulo. Campos PRIVADOS; a cero antes de init. */
typedef struct
{
    ads1115_dev_t          *adc;             /**< ADC usado (no se posee: lo inicia la app). */
    analog_sensors_config_t cfg;             /**< Copia de la configuración.                 */
    analog_state_t          state;           /**< Estado de la máquina.                      */
    analog_status_t         error;           /**< Causa de la falla (estado ERROR).          */
    uint8_t                 channel;         /**< Canal lógico en curso.                     */
    uint8_t                 sample;          /**< Muestra en curso dentro del canal.         */
    int32_t                 accumulator;     /**< Suma de códigos del canal.                 */
    bool                    conv_requested;  /**< Hay una conversión pedida al ADC.          */
    int64_t                 cycle_start_us;  /**< Inicio del ciclo.                          */
    bool                    cycle_temp_valid;/**< Llegó la temperatura de este ciclo.        */
    float                   cycle_temp_c;    /**< Temperatura de este ciclo, °C.             */
    bool                    last_temp_valid; /**< Hubo alguna temperatura alguna vez.        */
    float                   last_temp_c;     /**< Última temperatura conocida, °C.           */
    analog_reading_t        result;          /**< Resultado en construcción / listo.         */
} analog_sensors_t;

/* =============================================================================
 *  3. API
 * ===========================================================================*/

/**
 * @brief Asocia el módulo al ADS1115 (ya iniciado con ads1115_init()) y
 *        copia la configuración. No toca el bus.
 *
 * @return ANALOG_OK, ANALOG_ERR_INVALID_ARG (punteros, entradas, rango,
 *         muestras o calibraciones no válidas) o ANALOG_ERR_INVALID_STATE.
 */
analog_status_t analog_sensors_init(analog_sensors_t *as, ads1115_dev_t *adc,
                                    const analog_sensors_config_t *config);

/** @brief Pone el descriptor a cero (el ADC no se toca). */
analog_status_t analog_sensors_deinit(analog_sensors_t *as);

/**
 * @brief Inicia un ciclo de adquisición; retorna de inmediato.
 *
 * Se acepta en IDLE, DONE o ERROR (lo no recogido se descarta). Borra la
 * temperatura "de ciclo" del ciclo anterior.
 *
 * @return ANALOG_OK, ANALOG_BUSY (ya hay un ciclo en curso) o errores de argumento/estado.
 */
analog_status_t analog_sensors_start(analog_sensors_t *as);

/**
 * @brief Entrega la temperatura de la solución medida por el DS18B20, °C.
 *
 * Si hay un ciclo en curso, se usará como temperatura de ESE ciclo; en
 * cualquier caso pasa a ser la "última conocida". Retorna de inmediato.
 *
 * @return ANALOG_OK, ANALOG_ERR_INVALID_ARG (fuera de 0-60 °C o NAN) o
 *         ANALOG_ERR_INVALID_STATE.
 */
analog_status_t analog_sensors_set_solution_temperature(analog_sensors_t *as, float temp_c);

/**
 * @brief Avanza el ciclo un paso (incluido el ADS1115); retorna de inmediato.
 *
 * @return ANALOG_OK (reposo), ANALOG_BUSY, ANALOG_DONE (se repite hasta
 *         get_result()) o ANALOG_ERR_ADC (se repite hasta get_result()).
 */
analog_status_t analog_sensors_tick(analog_sensors_t *as);

/** @brief true si hay un resultado listo (estado DONE). */
bool analog_sensors_is_ready(const analog_sensors_t *as);

/**
 * @brief Entrega el resultado del ciclo y deja el módulo en IDLE.
 *
 * @param[out] reading  Se escribe con ANALOG_OK y también con ANALOG_ERR_ADC
 *                      (en ese caso adc_ok = false y las magnitudes son NAN).
 * @return ANALOG_OK, ANALOG_ERR_ADC, ANALOG_BUSY o ANALOG_ERR_INVALID_STATE
 *         (no había ciclo que recoger).
 */
analog_status_t analog_sensors_get_result(analog_sensors_t *as, analog_reading_t *reading);

/** @brief Estado actual de la máquina (diagnóstico). */
analog_state_t analog_sensors_get_state(const analog_sensors_t *as);

/** @brief Texto legible de un estado (nunca NULL). */
const char *analog_sensors_status_to_str(analog_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* ANALOG_SENSORS_H */
