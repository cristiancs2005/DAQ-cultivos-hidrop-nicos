/**
 * =============================================================================
 * @file    telemetry.c
 * @brief   Codificación del registro del DAQ a la línea USB (JSON) y a CSV.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 2.0.0 (2026-12-15)
 * =============================================================================
 *
 * Escritura segura en búfer
 * -------------------------
 * Todo el texto se construye con snprintf() sobre un búfer del llamador,
 * llevando la cuenta de lo escrito. Si en algún momento el texto no cabe, se
 * marca "desbordado" y la función devuelve 0: nunca se envía un JSON
 * cortado (sería inválido para el dashboard) ni se escribe fuera del búfer.
 * No se usa memoria dinámica.
 * =============================================================================
 */

#include "telemetry.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* El formato binario es el de los registros ya guardados en flash: si cambia
 * su tamaño, los anteriores dejan de ser legibles por data_logger. */
_Static_assert(sizeof(telemetry_record_t) == 40U, "telemetry_record_t debe medir 40 bytes");

/* =============================================================================
 *  1. ESCRITOR DE TEXTO CON CONTROL DE DESBORDE
 * =============================================================================*/

typedef struct
{
    char  *buf;
    size_t size;
    size_t len;
    bool   overflow;
} s_writer_t;

static void s_put(s_writer_t *w, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void s_put(s_writer_t *w, const char *fmt, ...)
{
    if (w->overflow)
    {
        return;
    }

    va_list args;
    va_start(args, fmt);
    const int n = vsnprintf(w->buf + w->len, w->size - w->len, fmt, args);
    va_end(args);

    /* vsnprintf devuelve lo que HABRÍA escrito: si no cupo (incluido el '\0'), desborde. */
    if ((n < 0) || ((size_t)n >= (w->size - w->len)))
    {
        w->overflow = true;
        return;
    }
    w->len += (size_t)n;
}

/* Un valor no válido o no finito (NAN, infinito) se escribe como null en JSON. */
static void s_put_json_value(s_writer_t *w, const char *key, float value, bool valid, int decimals)
{
    if (valid && isfinite(value))
    {
        s_put(w, "\"%s\":%.*f,", key, decimals, (double)value);
    }
    else
    {
        s_put(w, "\"%s\":null,", key);
    }
}

/* En CSV, un valor no válido es una celda vacía. */
static void s_put_csv_value(s_writer_t *w, float value, bool valid, int decimals)
{
    if (valid && isfinite(value))
    {
        s_put(w, "%.*f,", decimals, (double)value);
    }
    else
    {
        s_put(w, ",");
    }
}

/*
 * El identificador del equipo viaja dentro del JSON, por eso sólo se admiten
 * letras, dígitos, '-' y '_': una comilla rompería el JSON y un '*' se
 * confundiría con el inicio de la suma de verificación.
 */
static bool s_device_id_is_valid(const char *id)
{
    if (id == NULL)
    {
        return false;
    }
    const size_t len = strlen(id);
    if ((len == 0U) || (len > TELEMETRY_DEVICE_ID_MAX))
    {
        return false;
    }
    for (size_t i = 0U; i < len; i++)
    {
        const char c = id[i];
        const bool ok = ((c >= 'a') && (c <= 'z')) || ((c >= 'A') && (c <= 'Z')) ||
                        ((c >= '0') && (c <= '9')) || (c == '-') || (c == '_');
        if (!ok)
        {
            return false;
        }
    }
    return true;
}

static bool s_flag(const telemetry_record_t *rec, uint32_t mask)
{
    return ((uint32_t)rec->flags & mask) != 0U;
}

/* =============================================================================
 *  2. API
 * =============================================================================*/

/*
 * Tres casos:
 *   1. El registro ya trae hora (se tomó con el reloj sincronizado).
 *   2. No la trae, pero es del MISMO arranque en que después se sincronizó
 *      el reloj: la hora se reconstruye restando el tiempo transcurrido.
 *   3. Es de un arranque anterior sin hora (p. ej. corte de energía sin
 *      Wi-Fi): el tiempo de encendido de otro arranque no sirve de referencia.
 */
telemetry_time_quality_t telemetry_resolve_time(const telemetry_record_t *rec,
                                                const telemetry_clock_t *clock,
                                                uint32_t *epoch_s)
{
    uint32_t                 t = 0U;
    telemetry_time_quality_t q = TELEMETRY_TIME_UNKNOWN;

    if (rec != NULL)
    {
        if (rec->epoch_s != 0U)
        {
            t = rec->epoch_s;
            q = TELEMETRY_TIME_SYNCED;
        }
        else if ((clock != NULL) && clock->synced && (rec->boot_id == clock->boot_id))
        {
            const int64_t est = (int64_t)clock->sync_epoch_s -
                                ((int64_t)clock->sync_uptime_s - (int64_t)rec->uptime_s);
            if ((est > 0) && (est <= (int64_t)UINT32_MAX))
            {
                t = (uint32_t)est;
                q = TELEMETRY_TIME_RECONSTRUCTED;
            }
        }
    }

    if (epoch_s != NULL)
    {
        *epoch_s = t;
    }
    return q;
}

size_t telemetry_usb_line(char *buf, size_t buf_size, const char *device_id, uint32_t number,
                          uint32_t period_s, const telemetry_record_t *rec)
{
    if ((buf == NULL) || (buf_size == 0U) || !s_device_id_is_valid(device_id) || (rec == NULL))
    {
        return 0U;
    }

    s_writer_t w = { buf, buf_size, 0U, false };

    s_put(&w, TELEMETRY_USB_PREFIX);
    const size_t body = w.len;   /* la suma de verificación empieza después del prefijo */

    s_put(&w, "{\"v\":%u,\"dev\":\"%s\",\"n\":%" PRIu32 ",\"up\":%" PRIu32 ",\"per\":%" PRIu32 ",",
          (unsigned)TELEMETRY_FORMAT_VERSION, device_id, number, rec->uptime_s, period_s);

    /*
     * Decimales según la resolución real de cada medida: el SHT21 da
     * 0.01 °C y 0.04 %HR, el DS18B20 0.0625 °C, el pH se reporta en
     * centésimas y la EC en unidades enteras.
     */
    s_put_json_value(&w, "t_aire", rec->t_aire_c, s_flag(rec, TELEMETRY_FLAG_T_AIRE_OK), 2);
    s_put_json_value(&w, "hr",     rec->hr_pct,   s_flag(rec, TELEMETRY_FLAG_HR_OK),     1);
    s_put_json_value(&w, "t_sol",  rec->t_sol_c,  s_flag(rec, TELEMETRY_FLAG_T_SOL_OK),  2);
    s_put_json_value(&w, "ph",     rec->ph,       s_flag(rec, TELEMETRY_FLAG_PH_OK),     2);
    s_put_json_value(&w, "ec",     rec->ec_us_cm, s_flag(rec, TELEMETRY_FLAG_EC_OK),     0);
    s_put_json_value(&w, "irr",    rec->irr_wm2,  s_flag(rec, TELEMETRY_FLAG_IRR_OK),    1);
    s_put(&w, "\"fl\":%u}", (unsigned)rec->flags);

    uint8_t sum = 0U;
    for (size_t i = body; i < w.len; i++)
    {
        sum ^= (uint8_t)buf[i];
    }
    s_put(&w, "*%02X\n", (unsigned)sum);

    if (w.overflow)
    {
        buf[0] = '\0';
        return 0U;
    }
    return w.len;
}

size_t telemetry_csv_line(char *buf, size_t buf_size, uint32_t seq,
                          const telemetry_record_t *rec, const telemetry_clock_t *clock)
{
    if ((buf == NULL) || (buf_size == 0U) || (rec == NULL))
    {
        return 0U;
    }

    s_writer_t w = { buf, buf_size, 0U, false };
    uint32_t ts = 0U;
    const telemetry_time_quality_t q = telemetry_resolve_time(rec, clock, &ts);

    s_put(&w, "%" PRIu32 ",", seq);

    /* Fecha en ISO 8601 UTC ("2026-11-29T15:05:00Z"); celda vacía si no se conoce. */
    if (q != TELEMETRY_TIME_UNKNOWN)
    {
        const time_t t = (time_t)ts;
        struct tm    utc;
        if (gmtime_r(&t, &utc) != NULL)
        {
            s_put(&w, "%04d-%02d-%02dT%02d:%02d:%02dZ,", utc.tm_year + 1900, utc.tm_mon + 1,
                  utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec);
        }
        else
        {
            s_put(&w, ",");
        }
    }
    else
    {
        s_put(&w, ",");
    }
    s_put(&w, "%u,", (unsigned)q);

    s_put_csv_value(&w, rec->t_aire_c, s_flag(rec, TELEMETRY_FLAG_T_AIRE_OK), 2);
    s_put_csv_value(&w, rec->hr_pct,   s_flag(rec, TELEMETRY_FLAG_HR_OK),     1);
    s_put_csv_value(&w, rec->t_sol_c,  s_flag(rec, TELEMETRY_FLAG_T_SOL_OK),  2);
    s_put_csv_value(&w, rec->ph,       s_flag(rec, TELEMETRY_FLAG_PH_OK),     2);
    s_put_csv_value(&w, rec->ec_us_cm, s_flag(rec, TELEMETRY_FLAG_EC_OK),     0);
    s_put_csv_value(&w, rec->tds_ppm,  s_flag(rec, TELEMETRY_FLAG_EC_OK),     0);
    s_put_csv_value(&w, rec->irr_wm2,  s_flag(rec, TELEMETRY_FLAG_IRR_OK),    1);
    s_put(&w, "%u\r\n", (unsigned)rec->flags);

    if (w.overflow)
    {
        buf[0] = '\0';
        return 0U;
    }
    return w.len;
}
