/**
 * =============================================================================
 * @file    analog_scaling.h
 * @brief   Escalado físico de los sensores analógicos del DAQ: tensión medida
 *          por el ADS1115 -> pH, conductividad/TDS e irradiancia solar, con
 *          sus calibraciones y compensaciones por temperatura.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Documentación de referencia
 * ---------------------------
 *   [SEN] "Caracterizacion_de_Sensores.pdf" (Doc_Proyect), apartados 2.2 a
 *         2.8 (pH), 3.2 (piranómetro) y 6.2 (TDS). Las ecuaciones se citan con
 *         su número, p. ej. [SEN ec. 31]; su deducción está en ese documento.
 *   [ADC] "Caracterizacion_ESP32C3_ADS1115.pdf", apartado 4.7 (calibración TDS).
 *
 * Qué contiene (y qué no)
 * -----------------------
 * Sólo FUNCIONES PURAS: reciben tensiones (V) y temperaturas (°C) y devuelven
 * magnitudes físicas. No acceden a ningún periférico ni guardan estado, así
 * que pueden verificarse por separado o aplicarse a datos guardados. La
 * adquisición (qué canal, cuántas muestras, cuándo) está en analog_sensors.h.
 *
 * Asignación de entradas del ADS1115 [SCH ESQ-DAQ-400]
 * ----------------------------------------------------
 *   AIN0 <- acondicionador de pH (salida del LMP7721, referida a 1.8 V)
 *   AIN1 <- salida analógica del módulo TDS SEN0244
 *   AIN2 <- shunt R302 = 150 Ω del lazo 4-20 mA del piranómetro RK200-04
 *
 * Calibración
 * -----------
 * Las estructuras *_calibration_t llevan los valores NOMINALES (sin
 * calibrar), disponibles con sus macros *_CALIBRATION_DEFAULT(). Tras
 * calibrar con soluciones patrón, se reemplazan por los valores medidos
 * (ver ph_calibrate_two_point() y el factor k_factor del TDS).
 * =============================================================================
 */

#ifndef ANALOG_SCALING_H
#define ANALOG_SCALING_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. pH  (sonda SEN0161-V2 + acondicionador LMP7721, AIN0)   [SEN] 2.2-2.8
 * =============================================================================
 * El electrodo genera un potencial bipolar E (mV) que depende del pH según la
 * ley de Nernst: unos 59 mV por unidad de pH a 25 °C, positivo en medio ácido
 * y negativo en medio básico. El acondicionador lo monta sobre una tensión de
 * referencia de 1.8 V (REF3018 + OPA333) para que el ADS1115 lo mida como una
 * tensión siempre positiva: V_AIN0 = 1.8 V + E.
 * ===========================================================================*/

/** @brief Kelvin = °C + 273.15. */
#define ANALOG_KELVIN_OFFSET (273.15f)

/**
 * @brief Coeficiente de la pendiente de Nernst [SEN ec. 7]:
 *        S(T) = 0.19842 · (T + 273.15) mV/pH  ->  59.16 mV/pH a 25 °C.
 */
#define PH_NERNST_COEF_MV_PER_K (0.19842f)

/** @brief Escala física de pH válida. */
#define PH_MIN (0.0f)
#define PH_MAX (14.0f)

/** @brief Parámetros de calibración del canal de pH. */
typedef struct
{
    float vref_v;      /**< Tensión de referencia del acondicionador, V (1.8 V) [SEN ec. 13]. */
    float ph_zero;     /**< pH del punto cero del electrodo (idealmente 7) [SEN 2.2].          */
    float slope_mv;    /**< Pendiente calibrada S_cal, mV/pH, medida a cal_temp_c.            */
    float cal_temp_c;  /**< Temperatura de la calibración, °C.                                 */
    float offset_mv;   /**< Desplazamiento del cero E_off, mV [SEN ec. 29].                    */
} ph_calibration_t;

/** @brief Valores nominales: 1.8 V, pH0 = 7, 59.16 mV/pH a 25 °C, sin desplazamiento. */
#define PH_CALIBRATION_DEFAULT()  \
    {                             \
        .vref_v     = 1.8f,       \
        .ph_zero    = 7.0f,       \
        .slope_mv   = 59.16f,     \
        .cal_temp_c = 25.0f,      \
        .offset_mv  = 0.0f,       \
    }

/** @brief Pendiente teórica de Nernst a @p temp_c, en mV/pH [SEN ec. 7]. */
float ph_nernst_slope_mv(float temp_c);

/**
 * @brief pH con compensación de temperatura [SEN ec. 31]:
 *
 *                          (V_AIN0 - V_REF)·1000 - E_off
 *        pH = pH0 -  ------------------------------------------
 *                     S_cal · (Ts + 273.15) / (T_cal + 273.15)
 *
 * @param v_ain0           Tensión en AIN0, V.
 * @param solution_temp_c  Temperatura de la solución Ts (DS18B20), °C.
 * @param cal              Calibración (no NULL).
 * @return pH (sin recortar; validar con ph_is_valid()). NAN si cal es NULL.
 */
float ph_from_voltage(float v_ain0, float solution_temp_c, const ph_calibration_t *cal);

/** @brief true si @p ph está en la escala física [0, 14] (y no es NAN). */
bool ph_is_valid(float ph);

/**
 * @brief Calibración de dos puntos con soluciones patrón (p. ej. pH 4 y 7).
 *
 * Despeja de [SEN ec. 31] la pendiente y el desplazamiento que hacen pasar la
 * recta por ambos puntos, medidos a la misma temperatura:
 *     E_i   = (V_i - V_REF) · 1000                         [mV]
 *     S_cal = (E_1 - E_2) / (pH_2 - pH_1)                  [mV/pH]
 *     E_off = E_1 - S_cal · (pH0 - pH_1)                   [mV]
 *
 * Se rechaza un electrodo cuya pendiente quede fuera del 70-110 % de la de
 * Nernst a esa temperatura (electrodo agotado o soluciones confundidas).
 *
 * @param[in,out] cal     Entra con vref_v y ph_zero; sale con slope_mv,
 *                        offset_mv y cal_temp_c actualizados (sólo si OK).
 * @return true si la calibración es aceptable y se aplicó.
 */
bool ph_calibrate_two_point(ph_calibration_t *cal, float v1, float ph1, float v2, float ph2,
                            float temp_c);

/* =============================================================================
 *  2. CONDUCTIVIDAD Y TDS  (módulo SEN0244, AIN1)   [SEN] 6.2
 * =============================================================================
 * El SEN0244 entrega una tensión (0-2.3 V) que crece con la conductividad
 * eléctrica (EC) de la solución. La conductividad sube ~2 % por cada °C, por
 * eso primero se lleva la tensión a la que se mediría a 25 °C y luego se
 * aplica la curva del fabricante. En hidroponía se suele trabajar con EC
 * (mS/cm); el TDS (ppm) se obtiene como EC · 0.5.
 * ===========================================================================*/

/** @brief Parámetros del canal de TDS. */
typedef struct
{
    float temp_coef;   /**< Coeficiente de temperatura de la conductividad, 1/°C
                            (0.02 = 2 %/°C) [SEN ec. 56].                          */
    float k_factor;    /**< Factor de calibración con solución patrón:
                            k = EC_patrón / EC_medida ([ADC] 4.7). 1.0 = nominal.  */
    float tds_factor;  /**< Conversión EC -> TDS: TDS[ppm] = EC[µS/cm] · 0.5.      */
    float vout_max_v;  /**< Tensión máxima de salida del módulo, V (2.3 V).        */
} tds_calibration_t;

/** @brief Valores nominales del SEN0244. */
#define TDS_CALIBRATION_DEFAULT() \
    {                             \
        .temp_coef  = 0.02f,      \
        .k_factor   = 1.0f,       \
        .tds_factor = 0.5f,       \
        .vout_max_v = 2.3f,       \
    }

/**
 * @brief Compensación a 25 °C [SEN ec. 56]: V25 = V / (1 + α · (Ts - 25)).
 * @return V25 en V; NAN si cal es NULL o el denominador no es positivo.
 */
float tds_voltage_at_25c(float v_ain1, float solution_temp_c, const tds_calibration_t *cal);

/**
 * @brief Conductividad referida a 25 °C, en µS/cm [SEN ec. 57]:
 *        EC25 = k · (133.42·V25³ - 255.86·V25² + 857.39·V25), recortada a >= 0.
 */
float tds_ec_us_cm(float v25, const tds_calibration_t *cal);

/** @brief TDS en ppm (mg/L): EC25 · tds_factor [SEN ec. 57]. */
float tds_ppm_from_ec(float ec_us_cm, const tds_calibration_t *cal);

/** @brief true si la tensión está dentro de la salida posible del módulo (0-2.3 V). */
bool tds_voltage_is_valid(float v_ain1, const tds_calibration_t *cal);

/* =============================================================================
 *  3. IRRADIANCIA  (piranómetro RK200-04, lazo 4-20 mA, AIN2)   [SEN] 3.2
 * =============================================================================
 * El piranómetro regula una corriente de 4 mA (0 W/m²) a 20 mA (1500 W/m²)
 * que atraviesa el shunt R302 = 150 Ω; el ADS1115 mide la caída de tensión
 * (0.6 V a 3.0 V). Un lazo 4-20 mA nunca baja de 4 mA en operación normal,
 * lo que permite detectar cables cortados.
 * ===========================================================================*/

/** @brief Diagnóstico del lazo de corriente. */
typedef enum
{
    PYRANOMETER_LOOP_OK = 0,      /**< Corriente dentro de 3.8-20 mA.                       */
    PYRANOMETER_LOOP_OPEN,        /**< < 3.8 mA: lazo abierto o negativos sin unir.         */
    PYRANOMETER_LOOP_OVER_RANGE   /**< > 3.0 V en el shunt (> 20 mA): falla del lazo.       */
} pyranometer_loop_t;

/** @brief Parámetros del piranómetro y su lazo. */
typedef struct
{
    float shunt_ohm;       /**< Resistencia de medida R302, Ω (150).                    */
    float loop_min_ma;     /**< Corriente a 0 W/m², mA (4).                             */
    float loop_span_ma;    /**< Excursión de corriente, mA (16 = 20 - 4).               */
    float full_scale_wm2;  /**< Irradiancia a 20 mA, W/m² (1500).                       */
    float fault_high_v;    /**< Tensión máxima válida en el shunt, V (3.00 = 20 mA).    */
    float fault_low_ma;    /**< Umbral de lazo abierto, mA (3.8; margen de 0.2 mA bajo
                                4 mA adoptado en este firmware) [SEN 3.2].             */
} pyranometer_calibration_t;

/** @brief Valores del RK200-04 con el shunt de la PCB. */
#define PYRANOMETER_CALIBRATION_DEFAULT() \
    {                                     \
        .shunt_ohm      = 150.0f,         \
        .loop_min_ma    = 4.0f,           \
        .loop_span_ma   = 16.0f,          \
        .full_scale_wm2 = 1500.0f,        \
        .fault_high_v   = 3.00f,          \
        .fault_low_ma   = 3.8f,           \
    }

/** @brief Corriente del lazo por la ley de Ohm: I = V_AIN2 / R302, en mA [SEN ec. 45]. */
float pyranometer_loop_current_ma(float v_ain2, const pyranometer_calibration_t *cal);

/**
 * @brief Irradiancia [SEN ec. 46-48]: G = (1500 / 16) · (I - 4) W/m², con I en
 *        mA. Sensibilidad: 1.6 mV por W/m² en el shunt. Recortada a >= 0
 *        (un lazo apenas bajo 4 mA por ruido equivale a 0 W/m²).
 */
float pyranometer_irradiance_wm2(float loop_current_ma, const pyranometer_calibration_t *cal);

/** @brief Clasifica el estado del lazo a partir de la tensión y la corriente. */
pyranometer_loop_t pyranometer_check_loop(float v_ain2, float loop_current_ma,
                                          const pyranometer_calibration_t *cal);

#ifdef __cplusplus
}
#endif

#endif /* ANALOG_SCALING_H */
