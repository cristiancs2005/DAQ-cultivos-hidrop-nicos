/**
 * =============================================================================
 * @file    analog_scaling.c
 * @brief   Fórmulas de escalado y compensación de pH, TDS e irradiancia.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Todas las funciones validan sus punteros y devuelven NAN (o "no válido")
 * ante una calibración ausente, de modo que un error de programación se
 * propaga como dato inválido en vez de como un número plausible pero falso.
 * =============================================================================
 */

#include "analog_scaling.h"

#include <math.h>
#include <stddef.h>

/* =============================================================================
 *  1. pH
 * =============================================================================*/

float ph_nernst_slope_mv(float temp_c)
{
    return PH_NERNST_COEF_MV_PER_K * (temp_c + ANALOG_KELVIN_OFFSET);
}

/*
 * Paso a paso de [SEN ec. 31]:
 *   1. E = (V_AIN0 - V_REF) · 1000: se quita la referencia de 1.8 V y se
 *      recupera el potencial bipolar del electrodo en mV [SEN ec. 26].
 *   2. Se resta el desplazamiento del cero E_off de la calibración.
 *   3. COMPENSACIÓN DE TEMPERATURA: la pendiente de Nernst es proporcional a
 *      la temperatura ABSOLUTA, así que la pendiente calibrada a T_cal se
 *      escala a la temperatura actual de la solución [SEN ec. 30]:
 *          S(Ts) = S_cal · (Ts + 273.15) / (T_cal + 273.15)
 *      Ejemplo: 59.16 mV/pH a 25 °C pasan a 57.18 mV/pH a 15 °C (-3.4 %).
 *   4. pH = pH0 - E / S.
 */
float ph_from_voltage(float v_ain0, float solution_temp_c, const ph_calibration_t *cal)
{
    if (cal == NULL)
    {
        return NAN;
    }

    const float e_mv     = ((v_ain0 - cal->vref_v) * 1000.0f) - cal->offset_mv;
    const float slope_mv = cal->slope_mv * (solution_temp_c + ANALOG_KELVIN_OFFSET) /
                           (cal->cal_temp_c + ANALOG_KELVIN_OFFSET);
    if (!(slope_mv > 0.0f))
    {
        return NAN;   /* calibración inválida (o temperatura absurda) */
    }
    return cal->ph_zero - (e_mv / slope_mv);
}

bool ph_is_valid(float ph)
{
    /* La comparación con NAN siempre es falsa, así que NAN queda excluido. */
    return (ph >= PH_MIN) && (ph <= PH_MAX);
}

bool ph_calibrate_two_point(ph_calibration_t *cal, float v1, float ph1, float v2, float ph2,
                            float temp_c)
{
    if ((cal == NULL) || (fabsf(ph2 - ph1) < 0.5f))
    {
        return false;   /* patrones demasiado próximos para fijar una pendiente */
    }

    const float e1_mv    = (v1 - cal->vref_v) * 1000.0f;
    const float e2_mv    = (v2 - cal->vref_v) * 1000.0f;
    const float slope_mv = (e1_mv - e2_mv) / (ph2 - ph1);

    /* Un electrodo sano tiene entre ~90 y 102 % de la pendiente teórica. */
    const float nernst_mv = ph_nernst_slope_mv(temp_c);
    if ((slope_mv < (0.70f * nernst_mv)) || (slope_mv > (1.10f * nernst_mv)))
    {
        return false;
    }

    cal->slope_mv   = slope_mv;
    cal->offset_mv  = e1_mv - (slope_mv * (cal->ph_zero - ph1));
    cal->cal_temp_c = temp_c;
    return true;
}

/* =============================================================================
 *  2. CONDUCTIVIDAD Y TDS
 * =============================================================================*/

float tds_voltage_at_25c(float v_ain1, float solution_temp_c, const tds_calibration_t *cal)
{
    if (cal == NULL)
    {
        return NAN;
    }
    const float factor = 1.0f + (cal->temp_coef * (solution_temp_c - 25.0f));
    return (factor > 0.0f) ? (v_ain1 / factor) : NAN;
}

/*
 * Curva cúbica del fabricante evaluada por el método de Horner:
 *     ((133.42·V - 255.86)·V + 857.39)·V
 * que es el mismo polinomio con 3 multiplicaciones en vez de 6 (y menos
 * error de redondeo).
 */
float tds_ec_us_cm(float v25, const tds_calibration_t *cal)
{
    if ((cal == NULL) || isnan(v25))
    {
        return NAN;
    }
    const float ec = (((133.42f * v25) - 255.86f) * v25 + 857.39f) * v25 * cal->k_factor;
    return (ec < 0.0f) ? 0.0f : ec;
}

float tds_ppm_from_ec(float ec_us_cm, const tds_calibration_t *cal)
{
    return (cal == NULL) ? NAN : (ec_us_cm * cal->tds_factor);
}

bool tds_voltage_is_valid(float v_ain1, const tds_calibration_t *cal)
{
    return (cal != NULL) && (v_ain1 >= 0.0f) && (v_ain1 <= cal->vout_max_v);
}

/* =============================================================================
 *  3. IRRADIANCIA
 * =============================================================================*/

float pyranometer_loop_current_ma(float v_ain2, const pyranometer_calibration_t *cal)
{
    if ((cal == NULL) || !(cal->shunt_ohm > 0.0f))
    {
        return NAN;
    }
    return (v_ain2 / cal->shunt_ohm) * 1000.0f;
}

float pyranometer_irradiance_wm2(float loop_current_ma, const pyranometer_calibration_t *cal)
{
    if ((cal == NULL) || !(cal->loop_span_ma > 0.0f) || isnan(loop_current_ma))
    {
        return NAN;
    }
    const float g = (cal->full_scale_wm2 / cal->loop_span_ma) * (loop_current_ma - cal->loop_min_ma);
    return (g < 0.0f) ? 0.0f : g;
}

pyranometer_loop_t pyranometer_check_loop(float v_ain2, float loop_current_ma,
                                          const pyranometer_calibration_t *cal)
{
    if ((cal == NULL) || isnan(loop_current_ma))
    {
        return PYRANOMETER_LOOP_OPEN;
    }
    if (v_ain2 > cal->fault_high_v)
    {
        return PYRANOMETER_LOOP_OVER_RANGE;
    }
    if (loop_current_ma < cal->fault_low_ma)
    {
        return PYRANOMETER_LOOP_OPEN;
    }
    return PYRANOMETER_LOOP_OK;
}
