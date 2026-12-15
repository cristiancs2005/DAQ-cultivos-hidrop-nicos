/**
 * =============================================================================
 * @file    main.c
 * @brief   Punto de entrada del firmware del DAQ: planificador NO BLOQUEANTE
 *          que mide todos los sensores cada 5 segundos, envía cada medición
 *          por USB al dashboard del computador y guarda una cada 5 minutos en
 *          la memoria flash interna.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF (PlatformIO, framework = espidf)
 * @version 3.0.0 (2026-12-15) - envío de datos por USB en lugar de MQTT.
 * =============================================================================
 *
 * Qué hace este archivo (y qué no)
 * --------------------------------
 * main.c no sabe CÓMO se lee cada sensor; eso vive en las librerías de lib/.
 * Sus responsabilidades son:
 *   1. Iniciar cada módulo una vez.
 *   2. Hacer de PLANIFICADOR: decidir CUÁNDO toca medir (cada 5 s), dar
 *      servicio continuo a todas las máquinas de estado y reunir los
 *      resultados de un mismo ciclo.
 *   3. Armar el registro del ciclo (telemetry_record_t), enviarlo por USB y,
 *      cada 5 min, guardarlo también en flash (data_logger) como respaldo.
 *
 * Módulos que coordina
 * --------------------
 *   daq_i2c        bus I²C compartido (IO0/IO1)
 *   sht21          temperatura y humedad del aire
 *   ads1115        ADC externo de 16 bit (lo maneja analog_sensors)
 *   analog_sensors pH, conductividad/TDS e irradiancia
 *   onewire_uart   bus 1-Wire por UART1 (IO3)
 *   ds18b20        temperatura de la solución nutritiva
 *   telemetry      formato del registro y de la línea USB (contrato con el dashboard)
 *   data_logger    registro circular en la partición "datalog"
 *
 * Un ciclo de muestreo
 * --------------------
 *     cada 5 s                        en cada vuelta (1 ms)              al completar
 *   +-----------+       +--------------------------------------+       +-------------+
 *   | disparar  |  -->  | sht21_tick / ds18b20_tick /          |  -->  | armar el    |
 *   | sensores  |       | analog_sensors_tick y recoger los    |       | registro:   |
 *   +-----------+       | resultados (temperatura de la        |       | USB, y flash|
 *                       | solución -> compensación de pH y TDS)|       | cada 5 min  |
 *                       +--------------------------------------+       +-------------+
 * Duración típica de un ciclo: ~0.8 s (dominada por los 750 ms de
 * conversión del DS18B20), durante la cual la CPU queda libre casi siempre.
 *
 * El "latido" del planificador
 * ----------------------------
 * El ESP32-C3 tiene UN solo núcleo, compartido con las tareas del sistema
 * (USB, consola). Un bucle que nunca cede la CPU dejaría sin ejecutarse a la
 * tarea IDLE y el watchdog reiniciaría el equipo. Por eso el bucle principal avanza una vez por tick de FreeRTOS (1 ms, ver
 * sdkconfig.defaults) con xTaskDelayUntil(). Esto NO es una espera de
 * conversión: ningún módulo espera nada; es el ritmo al que el planificador
 * revisa las máquinas de estado, y en ese intervalo la CPU atiende al resto
 * del sistema.
 *
 * Salida de datos por USB
 * -----------------------
 * La PCB se conecta por USB-C al USB-Serial-JTAG interno, el mismo puerto de la
 * consola. Cada medición es UNA línea "DAQ>{...}*XX" (ver telemetry.h); el
 * programa dashboard/servidor.py del computador la lee y la muestra en
 * pantalla. Si no hay un computador escuchando, ESP-IDF descarta el texto sin
 * detener el programa: el DAQ sigue midiendo y guardando en flash.
 * =============================================================================
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "daq_i2c.h"
#include "sht21.h"
#include "ads1115.h"
#include "analog_sensors.h"
#include "onewire_uart.h"
#include "ds18b20.h"
#include "telemetry.h"
#include "data_logger.h"

/* =============================================================================
 *  1. CONFIGURACIÓN GENERAL DEL DAQ
 * ===========================================================================*/

/** Identificador del equipo: viaja en cada línea enviada por USB. */
#define DAQ_DEVICE_ID              "daq01"

/**
 * Periodo de medición y envío por USB: 5 s. Un ciclo dura ~0.8 s, así que
 * queda margen de sobra; es lo bastante rápido para ver cambios en pantalla y
 * lo bastante lento para que el SHT21 no se caliente con su propio consumo.
 */
#ifndef DAQ_USB_PERIOD_S
#define DAQ_USB_PERIOD_S           (5U)
#endif

/**
 * Periodo de guardado en flash: 5 min = 300 s (288 registros por día). Se
 * mantiene separado del envío por USB para no desgastar la memoria ni llenar
 * el registro circular en pocas horas. Se puede acortar desde platformio.ini
 * (entorno "prueba_tiempos") sin tocar este archivo.
 */
#ifndef DAQ_SAMPLE_PERIOD_S
#define DAQ_SAMPLE_PERIOD_S        (300U)
#endif

/*
 * Modo de prueba de tiempos (DAQ_TEST_TIMING, sólo en el entorno
 * "prueba_tiempos"): anota en qué instante del ciclo termina cada sensor, la
 * duración del paso más largo del planificador y lo que tarda la escritura en
 * flash, y lo imprime AL CERRAR el ciclo (nunca durante la adquisición, para
 * no alterar lo que se mide). En la compilación normal no existe.
 */

/**
 * Retardo de la primera muestra tras el arranque: 3 s. Da tiempo a que los
 * sensores completen su propia secuencia de inicio (el SHT21 ~35 ms, el
 * DS18B20 ~15 ms de identificación) y evita esperar 5 minutos para ver el
 * primer dato.
 */
#define DAQ_FIRST_SAMPLE_DELAY_MS  (3000U)

/**
 * Plazo máximo de un ciclo. Con todo funcionando dura ~0.8 s; el peor caso
 * normal es la espera de temperatura de analog_sensors (2 s). Si algún
 * sensor no termina en 5 s, el ciclo se cierra con ese dato como no válido.
 */
#define DAQ_CYCLE_TIMEOUT_MS       (5000U)

_Static_assert(DAQ_USB_PERIOD_S >= 2U, "un ciclo dura ~0.8 s: DAQ_USB_PERIOD_S debe ser >= 2");
_Static_assert(DAQ_SAMPLE_PERIOD_S >= DAQ_USB_PERIOD_S,
               "solo se puede guardar en flash una medicion que se haya tomado");

/** Periodo del latido del planificador (ver encabezado). */
#define DAQ_LOOP_PERIOD_MS         (1U)

/**
 * Hora Unix mínima que se considera "reloj sincronizado" (14-nov-2023). Sin
 * Wi-Fi el reloj del ESP32-C3 arranca en 1970; cualquier hora anterior a
 * esta indica que no hay hora real (la pone el computador).
 */
#define DAQ_MIN_VALID_EPOCH        (1700000000)

#if CONFIG_FREERTOS_HZ < 1000
#warning "CONFIG_FREERTOS_HZ < 1000: el latido del planificador será de un tick (> 1 ms)"
#endif

/** Ticks del latido: al menos 1 (con 1000 Hz, 1 tick = 1 ms). */
#define DAQ_LOOP_TICKS \
    ((pdMS_TO_TICKS(DAQ_LOOP_PERIOD_MS) > 0) ? pdMS_TO_TICKS(DAQ_LOOP_PERIOD_MS) : (TickType_t)1)

static const char *TAG = "daq";

/* =============================================================================
 *  2. INSTANCIAS DE LOS MÓDULOS
 * =============================================================================
 * Son estáticas: existen durante toda la vida del programa y empiezan a cero,
 * como exigen las funciones *_init() de cada librería.
 * ===========================================================================*/

static daq_i2c_bus_t    s_i2c;
static sht21_dev_t      s_sht;
static ads1115_dev_t    s_adc;
static analog_sensors_t s_analog;
static onewire_bus_t    s_ow;
static ds18b20_dev_t    s_probe;
static datalog_t        s_log;
static bool             s_log_ready;
static uint16_t         s_boot_id;

/* =============================================================================
 *  3. ESTADO DEL PLANIFICADOR
 * ===========================================================================*/

/** Resultados reunidos durante un ciclo de muestreo. */
typedef struct
{
    bool              active;          /* hay un ciclo en curso                      */
    bool              store;           /* este ciclo se guarda también en flash      */
    uint32_t          number;          /* número de ciclo desde el arranque          */
    int64_t           start_us;        /* inicio del ciclo (esp_timer)               */
    uint32_t          start_uptime_s;  /* inicio en segundos desde el arranque       */
    uint32_t          start_epoch_s;   /* hora UTC al inicio (0 si no hay reloj)     */

    bool              sht_done;
    sht21_status_t    sht_status;
    sht21_reading_t   sht;

    bool              ds_done;
    ds18b20_status_t  ds_status;
    ds18b20_reading_t ds;

    bool              an_done;
    analog_status_t   an_status;
    analog_reading_t  an;

#ifdef DAQ_TEST_TIMING
    int64_t           t_sht_us;        /* instante (desde el inicio) en que terminó cada sensor */
    int64_t           t_ds_us;
    int64_t           t_an_us;
    int64_t           max_step_us;     /* paso más largo del planificador durante el ciclo      */
    uint32_t          steps;           /* vueltas del planificador durante el ciclo             */
#endif
} daq_cycle_t;

#ifdef DAQ_TEST_TIMING
/* Marca el instante, relativo al inicio del ciclo, en que terminó un sensor. */
#define DAQ_MARK(field) (s_cycle.field = esp_timer_get_time() - s_cycle.start_us)
#else
#define DAQ_MARK(field) ((void)0)
#endif

static daq_cycle_t s_cycle;
static int64_t     s_next_sample_us;   /* próximo instante de medición (esp_timer)         */
static int64_t     s_next_store_us;    /* próximo instante de guardado en flash (esp_timer) */
static uint32_t    s_cycle_count;

/* =============================================================================
 *  4. ARRANQUE: CONTADOR DE ARRANQUES E INICIO DE MÓDULOS
 * ===========================================================================*/

/*
 * Contador de arranques en NVS (memoria clave-valor de la flash). Cada
 * registro guarda el número de arranque en que se tomó: así, cuando el reloj
 * se sincronice más tarde, se podrá fechar cualquier muestra del MISMO
 * arranque (ver telemetry_resolve_time()). Se escribe una sola vez por arranque.
 */
static void s_init_boot_id(void)
{
    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND))
    {
        /* Partición NVS llena o de otra versión de ESP-IDF: se reinicia. */
        (void)nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS no disponible (%s): boot_id = 0", esp_err_to_name(err));
        s_boot_id = 0U;
        return;
    }

    nvs_handle_t nvs;
    if (nvs_open("daq", NVS_READWRITE, &nvs) != ESP_OK)
    {
        s_boot_id = 0U;
        return;
    }
    uint16_t boot = 0U;
    (void)nvs_get_u16(nvs, "boot_id", &boot);   /* si no existe, queda en 0 */
    boot = (uint16_t)(boot + 1U);
    if (boot == 0U)
    {
        boot = 1U;   /* al dar la vuelta se salta el 0 */
    }
    if ((nvs_set_u16(nvs, "boot_id", boot) != ESP_OK) || (nvs_commit(nvs) != ESP_OK))
    {
        ESP_LOGW(TAG, "no se pudo guardar boot_id en NVS");
    }
    nvs_close(nvs);
    s_boot_id = boot;
}

/*
 * Inicio de todos los módulos. Ninguna función espera al hardware: sólo
 * configuran periféricos y dejan su máquina de estados lista; la detección y
 * configuración de cada sensor avanza después, en los ticks. Si un módulo
 * falla aquí, el resto sigue funcionando y el fallo se informa.
 */
static void s_init_modules(void)
{
    const daq_i2c_config_t        i2c_cfg = DAQ_I2C_CONFIG_DEFAULT();
    const sht21_config_t          sht_cfg = SHT21_CONFIG_DEFAULT();
    const ads1115_config_t        adc_cfg = ADS1115_CONFIG_DEFAULT();
    const analog_sensors_config_t an_cfg  = ANALOG_SENSORS_CONFIG_DEFAULT();
    const onewire_config_t        ow_cfg  = ONEWIRE_CONFIG_DEFAULT();
    const ds18b20_config_t        ds_cfg  = DS18B20_CONFIG_DEFAULT();
    const datalog_config_t        log_cfg = DATALOG_CONFIG_DEFAULT(sizeof(telemetry_record_t));

    const esp_err_t i2c_err = daq_i2c_init(&s_i2c, &i2c_cfg);
    ESP_LOGI(TAG, "Bus I2C (SDA=IO0, SCL=IO1): %s", esp_err_to_name(i2c_err));

    ESP_LOGI(TAG, "SHT21 (0x40): %s", sht21_status_to_str(sht21_init(&s_sht, &s_i2c, &sht_cfg)));
    ESP_LOGI(TAG, "ADS1115 (0x48): %s", ads1115_status_to_str(ads1115_init(&s_adc, &s_i2c, &adc_cfg)));
    ESP_LOGI(TAG, "Sensores analogicos: %s",
             analog_sensors_status_to_str(analog_sensors_init(&s_analog, &s_adc, &an_cfg)));
    ESP_LOGI(TAG, "Bus 1-Wire (UART1, IO3): %s", onewire_status_to_str(onewire_init(&s_ow, &ow_cfg)));
    ESP_LOGI(TAG, "DS18B20: %s", ds18b20_status_to_str(ds18b20_init(&s_probe, &s_ow, &ds_cfg)));

    const datalog_status_t log_st = datalog_init(&s_log, &log_cfg);
    s_log_ready = (log_st == DATALOG_OK);
    ESP_LOGI(TAG, "Registro en flash (\"%s\"): %s", DATALOG_PARTITION_DEFAULT,
             datalog_status_to_str(log_st));

    if (s_log_ready)
    {
        datalog_stats_t st;
        (void)datalog_get_stats(&s_log, &st);
        ESP_LOGI(TAG, "  log_id %08" PRIx32 " | guardados %" PRIu32 "..%" PRIu32
                      " | pendientes %" PRIu32 " | perdidos %" PRIu32 " | capacidad %" PRIu32,
                 st.log_id, st.oldest_seq, st.newest_seq, st.pending, st.lost_count,
                 st.capacity_records);
    }
}

/* =============================================================================
 *  5. CICLO DE MUESTREO
 * ===========================================================================*/

/* Hora UTC actual en segundos, o 0 si el reloj aún no se sincronizó. */
static uint32_t s_epoch_now(void)
{
    const time_t now = time(NULL);
    return (now >= (time_t)DAQ_MIN_VALID_EPOCH) ? (uint32_t)now : 0U;
}

/*
 * Dispara los tres sensores en el mismo instante. Cada start_*() retorna de
 * inmediato. Si un sensor rechaza la orden con un error, se anota como
 * terminado con ese error; si responde BUSY (aún terminaba algo anterior),
 * su próximo resultado se usará para este ciclo.
 */
static void s_start_cycle(int64_t now_us, bool store)
{
    memset(&s_cycle, 0, sizeof(s_cycle));
    s_cycle.active         = true;
    s_cycle.store          = store;
    s_cycle.number         = ++s_cycle_count;
    s_cycle.start_us       = now_us;
    s_cycle.start_uptime_s = (uint32_t)(now_us / 1000000);
    s_cycle.start_epoch_s  = s_epoch_now();

    const sht21_status_t sht_st = sht21_start_measurement(&s_sht);
    if ((sht_st != SHT21_OK) && (sht_st != SHT21_BUSY))
    {
        s_cycle.sht_done   = true;
        s_cycle.sht_status = sht_st;
    }

    const ds18b20_status_t ds_st = ds18b20_start_conversion(&s_probe);
    if ((ds_st != DS18B20_OK) && (ds_st != DS18B20_BUSY))
    {
        s_cycle.ds_done   = true;
        s_cycle.ds_status = ds_st;
    }

    const analog_status_t an_st = analog_sensors_start(&s_analog);
    if ((an_st != ANALOG_OK) && (an_st != ANALOG_BUSY))
    {
        s_cycle.an_done   = true;
        s_cycle.an_status = an_st;
    }
}

/*
 * Servicio continuo: un paso de cada máquina de estados, en CADA vuelta del
 * planificador (también fuera de los ciclos, para que avancen la detección
 * inicial y la recuperación de sensores reconectados). Cuando una máquina
 * termina (DONE o error) se recoge su resultado, lo que la devuelve a reposo.
 * Un resultado que llega fuera de un ciclo (tardío o de la inicialización) se
 * informa y se descarta.
 */
static void s_service_sensors(void)
{
    /* ---- SHT21: aire ---- */
    const sht21_status_t sht_tick = sht21_tick(&s_sht);
    if ((sht_tick != SHT21_BUSY) && (sht_tick != SHT21_OK))
    {
        sht21_reading_t      r;
        const sht21_status_t st = sht21_get_result(&s_sht, &r);
        if (s_cycle.active && !s_cycle.sht_done)
        {
            s_cycle.sht_done   = true;
            s_cycle.sht_status = st;
            s_cycle.sht        = r;
            DAQ_MARK(t_sht_us);
        }
        else if (st != SHT21_OK)
        {
            ESP_LOGW(TAG, "SHT21 (fuera de ciclo): %s", sht21_status_to_str(st));
        }
    }

    /* ---- DS18B20: solución. Su temperatura alimenta la compensación ---- */
    const ds18b20_status_t ds_tick = ds18b20_tick(&s_probe);
    if ((ds_tick != DS18B20_BUSY) && (ds_tick != DS18B20_OK))
    {
        ds18b20_reading_t      r;
        const ds18b20_status_t st = ds18b20_get_result(&s_probe, &r);
        if (s_cycle.active && !s_cycle.ds_done)
        {
            s_cycle.ds_done   = true;
            s_cycle.ds_status = st;
            s_cycle.ds        = r;
            DAQ_MARK(t_ds_us);
            if (st == DS18B20_OK)
            {
                /* Si está fuera de 0-60 °C, analog_sensors la rechaza y usa su respaldo. */
                (void)analog_sensors_set_solution_temperature(&s_analog, r.temperature_c);
            }
        }
        else if (st != DS18B20_OK)
        {
            ESP_LOGW(TAG, "DS18B20 (fuera de ciclo): %s", ds18b20_status_to_str(st));
        }
    }

    /* ---- Sensores analógicos (pH, TDS, irradiancia) a través del ADS1115 ---- */
    const analog_status_t an_tick = analog_sensors_tick(&s_analog);
    if ((an_tick != ANALOG_BUSY) && (an_tick != ANALOG_OK))
    {
        analog_reading_t      r;
        const analog_status_t st = analog_sensors_get_result(&s_analog, &r);
        if (s_cycle.active && !s_cycle.an_done)
        {
            s_cycle.an_done   = true;
            s_cycle.an_status = st;
            s_cycle.an        = r;
            DAQ_MARK(t_an_us);
        }
    }
}

/* Valor válido o NAN, para no guardar números que no son mediciones. */
static float s_value_or_nan(bool valid, float value)
{
    return valid ? value : NAN;
}

/*
 * Arma el registro del ciclo con el formato del contrato (telemetry.h). Cada
 * medida lleva su bit de validez; una medida no válida se guarda como NAN y
 * viajará como null.
 */
static void s_build_record(telemetry_record_t *rec)
{
    memset(rec, 0, sizeof(*rec));
    rec->epoch_s  = s_cycle.start_epoch_s;
    rec->uptime_s = s_cycle.start_uptime_s;
    rec->boot_id  = s_boot_id;

    uint32_t flags = 0U;

    const bool sht_ok = s_cycle.sht_done && (s_cycle.sht_status == SHT21_OK);
    if (sht_ok)
    {
        flags |= TELEMETRY_FLAG_T_AIRE_OK | TELEMETRY_FLAG_HR_OK;
    }
    rec->t_aire_c = s_value_or_nan(sht_ok, s_cycle.sht.temperature_c);
    rec->hr_pct   = s_value_or_nan(sht_ok, s_cycle.sht.humidity_rh);

    const bool ds_ok = s_cycle.ds_done && (s_cycle.ds_status == DS18B20_OK);
    if (ds_ok)
    {
        flags |= TELEMETRY_FLAG_T_SOL_OK;
    }
    rec->t_sol_c = s_value_or_nan(ds_ok, s_cycle.ds.temperature_c);

    const analog_reading_t *an    = &s_cycle.an;
    const bool              an_ok = s_cycle.an_done && an->adc_ok;
    if (an_ok)
    {
        if (an->ph_valid)
        {
            flags |= TELEMETRY_FLAG_PH_OK;
        }
        if (an->tds_valid)
        {
            flags |= TELEMETRY_FLAG_EC_OK;
        }
        if (an->irradiance_valid)
        {
            flags |= TELEMETRY_FLAG_IRR_OK;
        }
        flags |= ((uint32_t)an->temp_source << TELEMETRY_FLAG_TCOMP_SHIFT) & TELEMETRY_FLAG_TCOMP_MASK;
        flags |= ((uint32_t)an->loop_status << TELEMETRY_FLAG_LOOP_SHIFT) & TELEMETRY_FLAG_LOOP_MASK;
    }
    else
    {
        flags |= TELEMETRY_FLAG_ADC_FAIL;   /* el ADC falló o no terminó en el plazo */
    }
    rec->ph       = s_value_or_nan(an_ok && an->ph_valid, an->ph);
    rec->ec_us_cm = s_value_or_nan(an_ok && an->tds_valid, an->ec_us_cm);
    rec->tds_ppm  = s_value_or_nan(an_ok && an->tds_valid, an->tds_ppm);
    rec->irr_wm2  = s_value_or_nan(an_ok && an->irradiance_valid, an->irradiance_wm2);

    rec->flags = (uint16_t)flags;
}

/* Texto de un valor para el resumen del ciclo: "--" si no es válido. */
static const char *s_fmt(char *buf, size_t size, float value, int decimals)
{
    if (isfinite(value))
    {
        (void)snprintf(buf, size, "%.*f", decimals, (double)value);
    }
    else
    {
        (void)snprintf(buf, size, "--");
    }
    return buf;
}

/* Resumen de un ciclo guardado en flash y una advertencia por cada sensor con falla. */
static void s_report_cycle(const telemetry_record_t *rec, uint32_t seq, datalog_status_t log_st)
{
    char t_aire[12], hr[12], t_sol[12], ph[12], ec[12], tds[12], irr[12];

    ESP_LOGI(TAG,
             "Ciclo %" PRIu32 " | seq %" PRIu32 " | T_aire %s C | HR %s %% | T_sol %s C | pH %s | "
             "EC %s uS/cm | TDS %s ppm | Irr %s W/m2",
             s_cycle.number, seq,
             s_fmt(t_aire, sizeof(t_aire), rec->t_aire_c, 2), s_fmt(hr, sizeof(hr), rec->hr_pct, 1),
             s_fmt(t_sol, sizeof(t_sol), rec->t_sol_c, 2), s_fmt(ph, sizeof(ph), rec->ph, 2),
             s_fmt(ec, sizeof(ec), rec->ec_us_cm, 0), s_fmt(tds, sizeof(tds), rec->tds_ppm, 0),
             s_fmt(irr, sizeof(irr), rec->irr_wm2, 1));

    if (!s_cycle.sht_done)
    {
        ESP_LOGW(TAG, "  SHT21: sin respuesta en %u ms", (unsigned)DAQ_CYCLE_TIMEOUT_MS);
    }
    else if (s_cycle.sht_status != SHT21_OK)
    {
        ESP_LOGW(TAG, "  SHT21: %s", sht21_status_to_str(s_cycle.sht_status));
    }

    if (!s_cycle.ds_done)
    {
        ESP_LOGW(TAG, "  DS18B20: sin respuesta en %u ms", (unsigned)DAQ_CYCLE_TIMEOUT_MS);
    }
    else if (s_cycle.ds_status != DS18B20_OK)
    {
        ESP_LOGW(TAG, "  DS18B20: %s", ds18b20_status_to_str(s_cycle.ds_status));
    }

    if (!s_cycle.an_done)
    {
        ESP_LOGW(TAG, "  Analogicos: sin respuesta en %u ms", (unsigned)DAQ_CYCLE_TIMEOUT_MS);
    }
    else if (!s_cycle.an.adc_ok)
    {
        ESP_LOGW(TAG, "  ADS1115: %s", ads1115_status_to_str(s_cycle.an.adc_status));
    }
    else if (s_cycle.an.temp_source != ANALOG_TEMP_FROM_CYCLE)
    {
        ESP_LOGW(TAG, "  pH/TDS compensados con %s",
                 (s_cycle.an.temp_source == ANALOG_TEMP_LAST_KNOWN) ? "la ultima temperatura conocida"
                                                                    : "25 C (sin dato del DS18B20)");
    }

    if (log_st != DATALOG_OK)
    {
        ESP_LOGE(TAG, "  NO se guardo en flash: %s", datalog_status_to_str(log_st));
    }
    else
    {
        datalog_stats_t st;
        (void)datalog_get_stats(&s_log, &st);
        ESP_LOGI(TAG, "  guardado en flash | registros %" PRIu32 "..%" PRIu32 " | capacidad %" PRIu32,
                 st.oldest_seq, st.newest_seq, st.capacity_records);
    }
}

/*
 * Envía la medición al computador como una línea "DAQ>{...}*XX". Se escribe de
 * una sola vez para que ningún mensaje de diagnóstico quede en medio. Sin un
 * computador que lea el puerto, ESP-IDF espera como mucho 50 ms la primera vez
 * y después descarta el texto de inmediato.
 */
static void s_send_usb(const telemetry_record_t *rec)
{
    static char  line[TELEMETRY_USB_LINE_SIZE];
    const size_t len = telemetry_usb_line(line, sizeof(line), DAQ_DEVICE_ID, s_cycle.number,
                                          DAQ_USB_PERIOD_S, rec);
    if (len > 0U)
    {
        (void)fwrite(line, 1U, len, stdout);
        (void)fflush(stdout);
    }
}

/*
 * Cierre del ciclo: con todos los resultados (o agotado el plazo), se arma
 * el registro, se envía por USB y, si toca, se guarda en flash. Es el momento adecuado para escribir:
 * ya no hay ninguna adquisición en curso que pueda verse afectada por la
 * pausa de la caché durante el borrado de un sector.
 */
static void s_finish_cycle(void)
{
    telemetry_record_t rec;
    s_build_record(&rec);

    if (!s_cycle.store)
    {
        s_send_usb(&rec);
        s_cycle.active = false;
        return;
    }

    uint32_t         seq    = 0U;
    datalog_status_t log_st = DATALOG_ERR_INVALID_STATE;
#ifdef DAQ_TEST_TIMING
    const int64_t t_close_us = esp_timer_get_time() - s_cycle.start_us;
    const int64_t t_wr0_us   = esp_timer_get_time();
#endif
    if (s_log_ready)
    {
        log_st = datalog_append(&s_log, &rec, &seq);
    }

    s_report_cycle(&rec, seq, log_st);

#ifdef DAQ_TEST_TIMING
    const int64_t t_write_us = esp_timer_get_time() - t_wr0_us;   /* incluye el resumen */
    /* -1 = ese sensor no terminó dentro del plazo del ciclo. */
    const long t_sht = s_cycle.sht_done ? (long)(s_cycle.t_sht_us / 1000) : -1L;
    const long t_ds  = s_cycle.ds_done ? (long)(s_cycle.t_ds_us / 1000) : -1L;
    const long t_an  = s_cycle.an_done ? (long)(s_cycle.t_an_us / 1000) : -1L;
    ESP_LOGI(TAG,
             "PRUEBA ciclo %" PRIu32 " | SHT21 %ld ms | DS18B20 %ld ms | analogicos %ld ms | "
             "cierre %ld ms | paso max %ld us en %" PRIu32 " pasos | flash+resumen %ld us",
             s_cycle.number, t_sht, t_ds, t_an, (long)(t_close_us / 1000),
             (long)s_cycle.max_step_us, s_cycle.steps, (long)t_write_us);
#endif

    s_send_usb(&rec);   /* al final, para no alterar los tiempos que mide la prueba */
    s_cycle.active = false;
}

/* =============================================================================
 *  6. PLANIFICADOR
 * ===========================================================================*/

/* true si ya se cumplió el instante *next_us; en ese caso programa el siguiente. */
static bool s_is_due(int64_t *next_us, int64_t now_us, uint32_t period_s)
{
    const int64_t period_us = (int64_t)period_s * 1000000;

    if (now_us < *next_us)
    {
        return false;
    }
    *next_us += period_us;
    if (now_us >= *next_us)
    {
        *next_us = now_us + period_us;
    }
    return true;
}

/*
 * Un paso del planificador, en cada latido:
 *   1. ¿Llegó la hora de medir? -> disparar el ciclo (y anotar si toca guardarlo).
 *   2. Servicio de todas las máquinas de estado.
 *   3. ¿Terminó el ciclo (o venció su plazo)? -> enviar (y guardar) el registro.
 *
 * Programación sin deriva: el siguiente instante se calcula sumando el
 * periodo al instante PROGRAMADO, no al actual, de modo que los retrasos de
 * unos milisegundos no se acumulan (288 registros exactos por día en flash). Si por
 * algún motivo el atraso superara un periodo completo, se resincroniza con
 * el reloj actual en lugar de disparar varias muestras seguidas.
 */
static void s_scheduler_step(void)
{
    const int64_t now_us = esp_timer_get_time();

    if (!s_cycle.active && s_is_due(&s_next_sample_us, now_us, DAQ_USB_PERIOD_S))
    {
        const bool store = s_is_due(&s_next_store_us, now_us, DAQ_SAMPLE_PERIOD_S);
        s_start_cycle(now_us, store);
    }

    s_service_sensors();

#ifdef DAQ_TEST_TIMING
    /* Duración de este paso (disparo + servicio), sin el cierre del ciclo. */
    if (s_cycle.active)
    {
        const int64_t step_us = esp_timer_get_time() - now_us;
        if (step_us > s_cycle.max_step_us)
        {
            s_cycle.max_step_us = step_us;
        }
        s_cycle.steps++;
    }
#endif

    if (s_cycle.active)
    {
        const bool all_done  = s_cycle.sht_done && s_cycle.ds_done && s_cycle.an_done;
        const bool timed_out = (esp_timer_get_time() - s_cycle.start_us) >=
                               ((int64_t)DAQ_CYCLE_TIMEOUT_MS * 1000);
        if (all_done || timed_out)
        {
            s_finish_cycle();
        }
    }
}

/* =============================================================================
 *  7. PUNTO DE ENTRADA
 * ===========================================================================*/

void app_main(void)
{
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "  DAQ hidroponico - ESP32-C3 - equipo %s", DAQ_DEVICE_ID);
    ESP_LOGI(TAG, "  Medicion y envio por USB cada %u s", (unsigned)DAQ_USB_PERIOD_S);
    ESP_LOGI(TAG, "  Guardado en flash cada %u s", (unsigned)DAQ_SAMPLE_PERIOD_S);
    ESP_LOGI(TAG, "==============================================");

    s_init_boot_id();
    ESP_LOGI(TAG, "Arranque numero %u", (unsigned)s_boot_id);

    s_init_modules();

    s_next_sample_us = esp_timer_get_time() + ((int64_t)DAQ_FIRST_SAMPLE_DELAY_MS * 1000);
    s_next_store_us  = s_next_sample_us;   /* la primera medición también se guarda */

    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
        s_scheduler_step();
        (void)xTaskDelayUntil(&last_wake, DAQ_LOOP_TICKS);
    }
}
