/**
 * =============================================================================
 * @file    analog_sensors.c
 * @brief   Secuenciador no bloqueante de los canales analógicos (ADS1115) y
 *          cálculo de pH, conductividad/TDS e irradiancia.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Recorrido de un ciclo
 * ---------------------
 *   canal 0 (pH):  muestra 0, 1, ..., M-1  -> promedio -> V_AIN0
 *   canal 1 (TDS): muestra 0, 1, ..., M-1  -> promedio -> V_AIN1
 *   canal 2 (pyr): muestra 0, 1, ..., M-1  -> promedio -> V_AIN2
 *   -> esperar temperatura -> calcular -> DONE
 *
 * Cada muestra es una conversión completa del ADS1115 (pedir, esperar por
 * tiempo, leer), que el propio ADS1115 resuelve en varios ticks. En cada
 * llamada a analog_sensors_tick() se hace, como mucho, un pedido de
 * conversión y un paso del ADS1115; nunca se espera.
 *
 * Promedio en códigos enteros
 * ---------------------------
 * Se suman los códigos crudos (enteros) y sólo al final se convierte a
 * tensión: V = (Σ N / M) · LSB  ([ADC] ec. 10). Así no se acumula error de
 * redondeo de coma flotante y la suma cabe holgada en 32 bit
 * (64 × 32767 ≈ 2.1 millones).
 * =============================================================================
 */

#include "analog_sensors.h"

#include <math.h>
#include <string.h>

#include "esp_timer.h"

/* =============================================================================
 *  1. AUXILIARES PRIVADAS
 * =============================================================================*/

/* Rechaza configuraciones que producirían divisiones por cero o datos sin sentido. */
static bool s_config_is_valid(const analog_sensors_config_t *cfg)
{
    for (uint32_t i = 0U; i < (uint32_t)ANALOG_CH_COUNT; i++)
    {
        if ((unsigned)cfg->input[i] > (unsigned)ADS1115_AIN3)
        {
            return false;
        }
    }

    return ((unsigned)cfg->pga <= (unsigned)ADS1115_PGA_0V256) &&
           (cfg->samples_per_channel >= 1U) &&
           (cfg->samples_per_channel <= ANALOG_SAMPLES_PER_CHANNEL_MAX) &&
           (cfg->ph.slope_mv > 0.0f) &&
           (cfg->tds.temp_coef >= 0.0f) && (cfg->tds.k_factor > 0.0f) &&
           (cfg->tds.tds_factor > 0.0f) && (cfg->tds.vout_max_v > 0.0f) &&
           (cfg->pyranometer.shunt_ohm > 0.0f) && (cfg->pyranometer.loop_span_ma > 0.0f) &&
           (cfg->pyranometer.full_scale_wm2 > 0.0f);
}

/* Prepara un ciclo nuevo: contadores a cero y resultado vacío. */
static void s_begin_cycle(analog_sensors_t *as)
{
    memset(&as->result, 0, sizeof(as->result));
    as->result.timestamp_us = esp_timer_get_time();
    as->cycle_start_us      = as->result.timestamp_us;
    as->channel             = 0U;
    as->sample              = 0U;
    as->accumulator         = 0;
    as->conv_requested      = false;
    as->cycle_temp_valid    = false;
    as->error               = ANALOG_OK;
    as->state               = ANALOG_STATE_SAMPLING;
}

/*
 * Falla del ADS1115 (sin respuesta, bus bloqueado, conversión que no
 * termina...). El ciclo se cierra con todas las magnitudes en NAN para que
 * nunca se confundan con lecturas reales; la causa queda en adc_status.
 */
static analog_status_t s_adc_failed(analog_sensors_t *as, ads1115_status_t adc_status)
{
    analog_reading_t *r = &as->result;

    r->adc_ok          = false;
    r->adc_status      = adc_status;
    r->solution_temp_c = NAN;
    r->ph              = NAN;
    r->ec_us_cm        = NAN;
    r->tds_ppm         = NAN;
    r->loop_current_ma = NAN;
    r->irradiance_wm2  = NAN;
    r->ph_valid        = false;
    r->tds_valid       = false;
    r->irradiance_valid = false;
    for (uint32_t i = 0U; i < (uint32_t)ANALOG_CH_COUNT; i++)
    {
        r->voltage_v[i] = NAN;
    }

    as->conv_requested = false;
    as->error          = ANALOG_ERR_ADC;
    as->state          = ANALOG_STATE_ERROR;
    return ANALOG_ERR_ADC;
}

/*
 * Incorpora una muestra al canal en curso y, al completar M, cierra el canal
 * y pasa al siguiente (o a esperar la temperatura tras el último).
 */
static void s_accumulate(analog_sensors_t *as, const ads1115_result_t *sample)
{
    /*
     * En modo asimétrico la entrada nunca es negativa; un código levemente
     * negativo es ruido alrededor de 0 V y se toma como 0 para no sesgar el
     * promedio hacia abajo.
     */
    as->accumulator += (sample->code < 0) ? 0 : (int32_t)sample->code;
    if (sample->saturated)
    {
        as->result.saturated[as->channel] = true;
    }
    as->sample++;

    if (as->sample < as->cfg.samples_per_channel)
    {
        return;
    }

    const float mean_code = (float)as->accumulator / (float)as->cfg.samples_per_channel;
    as->result.voltage_v[as->channel] = mean_code * ads1115_lsb_volts(as->cfg.pga);

    as->channel++;
    as->sample      = 0U;
    as->accumulator = 0;
    if (as->channel >= (uint8_t)ANALOG_CH_COUNT)
    {
        as->state = ANALOG_STATE_WAIT_TEMPERATURE;
    }
}

/*
 * Cálculo final con la temperatura elegida. Cada magnitud se acompaña de su
 * validez:
 *   pH          : sin saturación y dentro de 0-14 pH.
 *   TDS         : sin saturación y tensión dentro de la salida del módulo
 *                 (≤ 2.3 V); por encima, la curva del fabricante no aplica.
 *   Irradiancia : sin saturación y lazo 4-20 mA en buen estado.
 */
static analog_status_t s_compute(analog_sensors_t *as, float temp_c, analog_temp_source_t source)
{
    analog_reading_t              *r   = &as->result;
    const analog_sensors_config_t *cfg = &as->cfg;

    r->adc_ok          = true;
    r->adc_status      = ADS1115_OK;
    r->solution_temp_c = temp_c;
    r->temp_source     = source;

    const float v_ph  = r->voltage_v[ANALOG_CH_PH];
    const float v_tds = r->voltage_v[ANALOG_CH_TDS];
    const float v_pyr = r->voltage_v[ANALOG_CH_PYRANOMETER];

    r->ph       = ph_from_voltage(v_ph, temp_c, &cfg->ph);
    r->ph_valid = !r->saturated[ANALOG_CH_PH] && ph_is_valid(r->ph);

    const float v25 = tds_voltage_at_25c(v_tds, temp_c, &cfg->tds);
    r->ec_us_cm  = tds_ec_us_cm(v25, &cfg->tds);
    r->tds_ppm   = tds_ppm_from_ec(r->ec_us_cm, &cfg->tds);
    r->tds_valid = !r->saturated[ANALOG_CH_TDS] && tds_voltage_is_valid(v_tds, &cfg->tds) &&
                   !isnan(r->ec_us_cm);

    r->loop_current_ma  = pyranometer_loop_current_ma(v_pyr, &cfg->pyranometer);
    r->irradiance_wm2   = pyranometer_irradiance_wm2(r->loop_current_ma, &cfg->pyranometer);
    r->loop_status      = pyranometer_check_loop(v_pyr, r->loop_current_ma, &cfg->pyranometer);
    r->irradiance_valid = !r->saturated[ANALOG_CH_PYRANOMETER] &&
                          (r->loop_status == PYRANOMETER_LOOP_OK);

    as->state = ANALOG_STATE_DONE;
    return ANALOG_DONE;
}

/* =============================================================================
 *  2. PASOS DE LA MÁQUINA DE ESTADOS
 * =============================================================================*/

/*
 * SAMPLING. Secuencia por muestra, repartida en varios ticks:
 *   a) si no hay conversión pedida, pedirla (si el ADS1115 aún está en su
 *      comprobación inicial responde BUSY y se reintenta en otro tick);
 *   b) hacer avanzar el ADS1115 un paso;
 *   c) cuando entrega DONE (o un error), recoger el resultado.
 */
static analog_status_t s_step_sampling(analog_sensors_t *as)
{
    if (!as->conv_requested)
    {
        const ads1115_status_t st = ads1115_start_conversion(as->adc, as->cfg.input[as->channel],
                                                             as->cfg.pga);
        if (st == ADS1115_OK)
        {
            as->conv_requested = true;
        }
        else if (st != ADS1115_BUSY)
        {
            return s_adc_failed(as, st);
        }
    }

    const ads1115_status_t tick = ads1115_tick(as->adc);
    if ((tick == ADS1115_BUSY) || (tick == ADS1115_OK))
    {
        return ANALOG_BUSY;   /* convirtiendo, o recién terminada la detección inicial */
    }

    /* DONE o error: en ambos casos se recoge, lo que además libera el ADC. */
    ads1115_result_t sample;
    const ads1115_status_t got = ads1115_get_result(as->adc, &sample);
    if (got != ADS1115_OK)
    {
        return s_adc_failed(as, got);
    }
    if (as->conv_requested)
    {
        as->conv_requested = false;
        s_accumulate(as, &sample);
    }
    return ANALOG_BUSY;
}

/*
 * WAIT_TEMPERATURE. Prioridad de la temperatura de compensación:
 *   1. la del DS18B20 de este ciclo (llegó por set_solution_temperature);
 *   2. agotado el plazo, la última conocida;
 *   3. si nunca hubo una, 25 °C (referencia: equivale a no compensar).
 * El plazo se cuenta desde el inicio del ciclo porque ambos sensores se
 * disparan juntos: el DS18B20 tarda ~750 ms y el ADC ~0.45 s.
 */
static analog_status_t s_step_wait_temperature(analog_sensors_t *as)
{
    if (as->cycle_temp_valid)
    {
        return s_compute(as, as->cycle_temp_c, ANALOG_TEMP_FROM_CYCLE);
    }

    const int64_t elapsed_us = esp_timer_get_time() - as->cycle_start_us;
    if (elapsed_us < ((int64_t)as->cfg.temp_wait_timeout_ms * 1000))
    {
        return ANALOG_BUSY;
    }

    if (as->last_temp_valid)
    {
        return s_compute(as, as->last_temp_c, ANALOG_TEMP_LAST_KNOWN);
    }
    return s_compute(as, ANALOG_REFERENCE_TEMP_C, ANALOG_TEMP_REFERENCE);
}

/* =============================================================================
 *  3. API
 * =============================================================================*/

analog_status_t analog_sensors_init(analog_sensors_t *as, ads1115_dev_t *adc,
                                    const analog_sensors_config_t *config)
{
    if ((as == NULL) || (adc == NULL))
    {
        return ANALOG_ERR_INVALID_ARG;
    }
    if ((as->state != ANALOG_STATE_UNINIT) || (ads1115_get_state(adc) == ADS1115_STATE_UNINIT))
    {
        return ANALOG_ERR_INVALID_STATE;
    }

    analog_sensors_config_t cfg = ANALOG_SENSORS_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }
    if (!s_config_is_valid(&cfg))
    {
        return ANALOG_ERR_INVALID_ARG;
    }

    memset(as, 0, sizeof(*as));
    as->adc   = adc;
    as->cfg   = cfg;
    as->state = ANALOG_STATE_IDLE;
    return ANALOG_OK;
}

analog_status_t analog_sensors_deinit(analog_sensors_t *as)
{
    if (as == NULL)
    {
        return ANALOG_ERR_INVALID_ARG;
    }
    if (as->state == ANALOG_STATE_UNINIT)
    {
        return ANALOG_ERR_INVALID_STATE;
    }
    memset(as, 0, sizeof(*as));
    return ANALOG_OK;
}

analog_status_t analog_sensors_start(analog_sensors_t *as)
{
    if (as == NULL)
    {
        return ANALOG_ERR_INVALID_ARG;
    }

    switch (as->state)
    {
        case ANALOG_STATE_UNINIT:
            return ANALOG_ERR_INVALID_STATE;

        case ANALOG_STATE_SAMPLING:
        case ANALOG_STATE_WAIT_TEMPERATURE:
            return ANALOG_BUSY;

        default:   /* IDLE, DONE o ERROR */
            s_begin_cycle(as);
            return ANALOG_OK;
    }
}

analog_status_t analog_sensors_set_solution_temperature(analog_sensors_t *as, float temp_c)
{
    if ((as == NULL) || isnan(temp_c) || (temp_c < ANALOG_SOLUTION_TEMP_MIN_C) ||
        (temp_c > ANALOG_SOLUTION_TEMP_MAX_C))
    {
        return ANALOG_ERR_INVALID_ARG;
    }
    if (as->state == ANALOG_STATE_UNINIT)
    {
        return ANALOG_ERR_INVALID_STATE;
    }

    as->last_temp_c     = temp_c;
    as->last_temp_valid = true;
    if ((as->state == ANALOG_STATE_SAMPLING) || (as->state == ANALOG_STATE_WAIT_TEMPERATURE))
    {
        as->cycle_temp_c     = temp_c;
        as->cycle_temp_valid = true;
    }
    return ANALOG_OK;
}

analog_status_t analog_sensors_tick(analog_sensors_t *as)
{
    if (as == NULL)
    {
        return ANALOG_ERR_INVALID_ARG;
    }

    switch (as->state)
    {
        case ANALOG_STATE_UNINIT:           return ANALOG_ERR_INVALID_STATE;
        case ANALOG_STATE_IDLE:             return ANALOG_OK;
        case ANALOG_STATE_DONE:             return ANALOG_DONE;
        case ANALOG_STATE_ERROR:            return as->error;
        case ANALOG_STATE_SAMPLING:         return s_step_sampling(as);
        case ANALOG_STATE_WAIT_TEMPERATURE: return s_step_wait_temperature(as);
        default:
            as->error = ANALOG_ERR_INVALID_STATE;
            as->state = ANALOG_STATE_ERROR;
            return as->error;
    }
}

bool analog_sensors_is_ready(const analog_sensors_t *as)
{
    return (as != NULL) && (as->state == ANALOG_STATE_DONE);
}

analog_status_t analog_sensors_get_result(analog_sensors_t *as, analog_reading_t *reading)
{
    if ((as == NULL) || (reading == NULL))
    {
        return ANALOG_ERR_INVALID_ARG;
    }

    switch (as->state)
    {
        case ANALOG_STATE_DONE:
            *reading  = as->result;
            as->state = ANALOG_STATE_IDLE;
            return ANALOG_OK;

        case ANALOG_STATE_ERROR:
        {
            /* También se entrega el resultado: lleva adc_ok = false y la causa. */
            const analog_status_t st = as->error;
            *reading  = as->result;
            as->error = ANALOG_OK;
            as->state = ANALOG_STATE_IDLE;
            return st;
        }

        case ANALOG_STATE_IDLE:
        case ANALOG_STATE_UNINIT:
            return ANALOG_ERR_INVALID_STATE;

        default:
            return ANALOG_BUSY;
    }
}

analog_state_t analog_sensors_get_state(const analog_sensors_t *as)
{
    return (as != NULL) ? as->state : ANALOG_STATE_UNINIT;
}

const char *analog_sensors_status_to_str(analog_status_t status)
{
    switch (status)
    {
        case ANALOG_OK:                return "ANALOG_OK";
        case ANALOG_BUSY:              return "ANALOG_BUSY (ciclo en curso)";
        case ANALOG_DONE:              return "ANALOG_DONE (ciclo completo)";
        case ANALOG_ERR_INVALID_ARG:   return "ANALOG_ERR_INVALID_ARG (argumento no valido)";
        case ANALOG_ERR_INVALID_STATE: return "ANALOG_ERR_INVALID_STATE (estado no valido)";
        case ANALOG_ERR_ADC:           return "ANALOG_ERR_ADC (falla del ADS1115)";
        default:                       return "ANALOG_ERR_??? (codigo desconocido)";
    }
}
