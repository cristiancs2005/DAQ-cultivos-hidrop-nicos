/**
 * =============================================================================
 * @file    ds18b20.c
 * @brief   Implementación no bloqueante del controlador de la sonda DS18B20.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Memoria interna de la sonda ("scratchpad", 9 bytes) [DS]
 * --------------------------------------------------------
 *   byte 0-1 : temperatura (LSB, MSB), complemento a dos, 1/16 °C por unidad.
 *   byte 2-3 : TH / TL, umbrales de alarma (no se usan; se preservan).
 *   byte 4   : configuración  0 R1 R0 1 1 1 1 1  (R1R0 = resolución - 9).
 *   byte 5-7 : reservados.
 *   byte 8   : CRC-8 Dallas/Maxim de los bytes 0 a 7.
 *
 * Validaciones antes de aceptar una temperatura
 * ---------------------------------------------
 *   1. CRC del scratchpad      -> descarta tramas alteradas por ruido.
 *   2. Bits fijos del byte 4   -> descarta un scratchpad todo a cero (su CRC
 *                                 también es 0, así que el CRC solo no basta)
 *                                 o todo a uno (línea sin respuesta).
 *   3. Resolución del byte 4   -> detecta que la sonda se reinició y volvió a
 *                                 su resolución de fábrica.
 *   4. Valor de reinicio 85 °C -> la conversión no llegó a hacerse.
 *   5. Rango [-55, 125] °C     -> dato físicamente imposible.
 *
 * Este módulo no imprime nada (la consola puede bloquear): toda falla se
 * informa con un ds18b20_status_t.
 * =============================================================================
 */

#include "ds18b20.h"

#include <string.h>

#include "esp_timer.h"

/* =============================================================================
 *  1. ÓRDENES Y FORMATO DE DATOS [DS]
 * =============================================================================*/

#define DS18B20_CMD_READ_ROM          (0x33U) /* leer la ROM (sólo con una sonda en el bus) */
#define DS18B20_CMD_SKIP_ROM          (0xCCU) /* dirigirse a "todas" (aquí, la única)       */
#define DS18B20_CMD_CONVERT_T         (0x44U) /* iniciar una conversión de temperatura      */
#define DS18B20_CMD_READ_SCRATCHPAD   (0xBEU) /* leer los 9 bytes de memoria                */
#define DS18B20_CMD_WRITE_SCRATCHPAD  (0x4EU) /* escribir TH, TL y configuración            */

#define SP_TEMP_LSB    (0U)
#define SP_TEMP_MSB    (1U)
#define SP_TH          (2U)
#define SP_TL          (3U)
#define SP_CONFIG      (4U)
#define SP_CRC         (8U)
#define SP_LEN         (9U)
#define ROM_LEN        (8U)

/* Registro de configuración: bit 7 = 0 y bits 4..0 = 1 siempre; R1R0 en los bits 6..5. */
#define CFG_FIXED_MASK   (0x9FU)
#define CFG_FIXED_VALUE  (0x1FU)
#define CFG_RES_SHIFT    (5U)
#define CFG_RES_MASK     (0x03U)

/* =============================================================================
 *  2. AUXILIARES PRIVADAS
 * =============================================================================*/

static bool s_is_valid_resolution(uint8_t bits)
{
    return (bits >= 9U) && (bits <= 12U);
}

static uint8_t s_config_byte(uint8_t bits)
{
    return (uint8_t)(CFG_FIXED_VALUE | (uint8_t)((uint8_t)(bits - 9U) << CFG_RES_SHIFT));
}

static uint8_t s_resolution_from_config(uint8_t cfg)
{
    return (uint8_t)(9U + ((cfg >> CFG_RES_SHIFT) & CFG_RES_MASK));
}

/* Traduce el resultado del bus 1-Wire y lo guarda para diagnóstico. */
static ds18b20_status_t s_map_bus(ds18b20_dev_t *dev, onewire_status_t ost)
{
    dev->last_bus_status = ost;

    switch (ost)
    {
        case ONEWIRE_OK:
        case ONEWIRE_DONE:            return DS18B20_OK;
        case ONEWIRE_BUSY:            return DS18B20_BUSY;
        case ONEWIRE_ERR_NO_PRESENCE: return DS18B20_ERR_NOT_FOUND;
        case ONEWIRE_ERR_SHORT:       return DS18B20_ERR_SHORT;
        default:                      return DS18B20_ERR_BUS;
    }
}

/*
 * Fallas tras las cuales no se puede asumir que la sonda conserva su
 * identidad o su resolución (se desconectó, se cambió o se reinició): la
 * próxima medición repetirá la identificación y la configuración.
 */
static bool s_needs_reinit(ds18b20_status_t st)
{
    return (st == DS18B20_ERR_NOT_FOUND) || (st == DS18B20_ERR_SHORT) ||
           (st == DS18B20_ERR_BUS) || (st == DS18B20_ERR_POWER_ON) ||
           (st == DS18B20_ERR_CONV_TIMEOUT);
}

static ds18b20_status_t s_fail(ds18b20_dev_t *dev, ds18b20_status_t st)
{
    dev->error           = st;
    dev->state           = DS18B20_STATE_ERROR;
    dev->measure_pending = false;
    if (s_needs_reinit(st))
    {
        dev->configured = false;
    }
    return st;
}

static bool s_is_initializing(ds18b20_state_t state)
{
    return (state == DS18B20_STATE_INIT_READ_ROM) ||
           (state == DS18B20_STATE_INIT_READ_SCRATCHPAD) ||
           (state == DS18B20_STATE_INIT_WRITE_CONFIG);
}

static bool s_is_measuring(ds18b20_state_t state)
{
    return (state == DS18B20_STATE_CONVERT) || (state == DS18B20_STATE_CONVERT_WAIT) ||
           (state == DS18B20_STATE_CONVERT_CHECK) || (state == DS18B20_STATE_READ_SCRATCHPAD);
}

/*
 * Ejecuta UNA transacción 1-Wire repartida en varias llamadas:
 *   - primera llamada: la programa en el bus (si está libre);
 *   - llamadas siguientes: la hacen avanzar con onewire_tick();
 *   - al terminar: recoge los bytes leídos y devuelve DS18B20_OK (o el error).
 * Mientras tanto devuelve DS18B20_BUSY. Los bytes a escribir se copian en el
 * bus al programarla, así que pueden vivir en la pila del llamador.
 */
static ds18b20_status_t s_xfer(ds18b20_dev_t *dev, bool reset, const uint8_t *tx, size_t tx_len,
                               uint8_t *rx, size_t rx_len)
{
    onewire_status_t ost;

    if (!dev->xfer_active)
    {
        ost = onewire_start_transaction(dev->bus, reset, tx, tx_len, rx_len);
        if (ost != ONEWIRE_OK)
        {
            return s_map_bus(dev, ost);   /* BUSY si el bus atiende a otro dispositivo */
        }
        dev->xfer_active = true;
    }

    ost = onewire_tick(dev->bus);
    if (ost == ONEWIRE_BUSY)
    {
        return DS18B20_BUSY;
    }

    dev->xfer_active = false;
    return s_map_bus(dev, onewire_get_result(dev->bus, rx, rx_len));
}

/* Validaciones 1 y 2 del scratchpad. */
static ds18b20_status_t s_check_scratchpad(const uint8_t sp[SP_LEN])
{
    if (onewire_crc8(sp, SP_LEN - 1U) != sp[SP_CRC])
    {
        return DS18B20_ERR_CRC;
    }
    if ((sp[SP_CONFIG] & CFG_FIXED_MASK) != CFG_FIXED_VALUE)
    {
        return DS18B20_ERR_DATA;
    }
    return DS18B20_OK;
}

/* =============================================================================
 *  3. PASOS DE LA MÁQUINA DE ESTADOS
 * =============================================================================*/

/* INIT_READ_ROM: reset + 0x33 + 8 bytes. Comprueba CRC y que sea un DS18B20. */
static ds18b20_status_t s_step_read_rom(ds18b20_dev_t *dev)
{
    const uint8_t cmd = DS18B20_CMD_READ_ROM;
    uint8_t rom[ROM_LEN];

    const ds18b20_status_t st = s_xfer(dev, true, &cmd, 1U, rom, ROM_LEN);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }
    if (onewire_crc8(rom, ROM_LEN - 1U) != rom[ROM_LEN - 1U])
    {
        return s_fail(dev, DS18B20_ERR_CRC);
    }
    if (rom[0] != DS18B20_FAMILY_CODE)
    {
        return s_fail(dev, DS18B20_ERR_WRONG_DEVICE);
    }

    memcpy(dev->rom, rom, ROM_LEN);
    dev->verify_config = false;
    dev->state         = DS18B20_STATE_INIT_READ_SCRATCHPAD;
    return DS18B20_BUSY;
}

/*
 * INIT_READ_SCRATCHPAD: lee la configuración actual. Si la resolución ya es
 * la pedida, la sonda queda lista; si no, se escribe y se vuelve aquí para
 * verificarla (verify_config). Una segunda discrepancia es un error.
 */
static ds18b20_status_t s_step_init_read_scratchpad(ds18b20_dev_t *dev)
{
    const uint8_t cmd[2] = { DS18B20_CMD_SKIP_ROM, DS18B20_CMD_READ_SCRATCHPAD };

    ds18b20_status_t st = s_xfer(dev, true, cmd, sizeof(cmd), dev->scratchpad, SP_LEN);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st == DS18B20_OK)
    {
        st = s_check_scratchpad(dev->scratchpad);
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }

    if (s_resolution_from_config(dev->scratchpad[SP_CONFIG]) == dev->resolution_bits)
    {
        dev->configured    = true;
        dev->verify_config = false;
        if (dev->measure_pending)
        {
            dev->measure_pending = false;
            dev->state           = DS18B20_STATE_CONVERT;
            return DS18B20_BUSY;
        }
        dev->state = DS18B20_STATE_IDLE;
        return DS18B20_OK;
    }

    if (dev->verify_config)
    {
        return s_fail(dev, DS18B20_ERR_DATA);   /* la sonda no aceptó la resolución */
    }
    dev->state = DS18B20_STATE_INIT_WRITE_CONFIG;
    return DS18B20_BUSY;
}

/*
 * INIT_WRITE_CONFIG: reset + Skip ROM + 0x4E + TH + TL + configuración.
 * TH y TL se reescriben con su valor actual. Sólo se modifica la RAM de la
 * sonda (no su EEPROM): tras un corte de alimentación vuelve a la resolución
 * de fábrica, situación que la validación 3 detecta y corrige.
 */
static ds18b20_status_t s_step_write_config(ds18b20_dev_t *dev)
{
    const uint8_t cmd[5] = { DS18B20_CMD_SKIP_ROM, DS18B20_CMD_WRITE_SCRATCHPAD,
                             dev->scratchpad[SP_TH], dev->scratchpad[SP_TL],
                             s_config_byte(dev->resolution_bits) };

    const ds18b20_status_t st = s_xfer(dev, true, cmd, sizeof(cmd), NULL, 0U);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }
    dev->verify_config = true;
    dev->state         = DS18B20_STATE_INIT_READ_SCRATCHPAD;
    return DS18B20_BUSY;
}

/*
 * CONVERT: reset + Skip ROM + Convert T. Desde aquí la sonda convierte sola;
 * se fijan dos instantes:
 *   deadline_us   = tiempo máximo de conversión de [DS] + margen: antes no se
 *                   toca el bus.
 *   timeout_at_us = DS18B20_CONV_TIMEOUT_PCT % de ese tiempo: si la sonda aún
 *                   no informa fin de conversión, se abandona.
 */
static ds18b20_status_t s_step_convert(ds18b20_dev_t *dev)
{
    const uint8_t cmd[2] = { DS18B20_CMD_SKIP_ROM, DS18B20_CMD_CONVERT_T };

    const ds18b20_status_t st = s_xfer(dev, true, cmd, sizeof(cmd), NULL, 0U);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }

    const int64_t  now_us  = esp_timer_get_time();
    const uint32_t conv_ms = ds18b20_conversion_time_ms(dev->resolution_bits);
    dev->deadline_us   = now_us + ((int64_t)(conv_ms + DS18B20_CONV_MARGIN_MS) * 1000);
    dev->timeout_at_us = now_us + ((int64_t)conv_ms * DS18B20_CONV_TIMEOUT_PCT * 10);
    dev->state         = DS18B20_STATE_CONVERT_WAIT;
    return DS18B20_BUSY;
}

/*
 * CONVERT_CHECK: con alimentación externa, la sonda responde a las ranuras de
 * lectura con '0' mientras convierte y con '1' al terminar [DS]. Se leen 8
 * ranuras (un byte): si alguna es '1', la conversión terminó.
 */
static ds18b20_status_t s_step_convert_check(ds18b20_dev_t *dev)
{
    uint8_t busy_bits = 0U;

    const ds18b20_status_t st = s_xfer(dev, false, NULL, 0U, &busy_bits, 1U);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }

    if (busy_bits != 0U)
    {
        dev->state = DS18B20_STATE_READ_SCRATCHPAD;
        return DS18B20_BUSY;
    }

    const int64_t now_us = esp_timer_get_time();
    if (now_us >= dev->timeout_at_us)
    {
        return s_fail(dev, DS18B20_ERR_CONV_TIMEOUT);
    }
    dev->deadline_us = now_us + ((int64_t)DS18B20_POLL_INTERVAL_MS * 1000);
    dev->state       = DS18B20_STATE_CONVERT_WAIT;
    return DS18B20_BUSY;
}

/* READ_SCRATCHPAD: lee los 9 bytes y aplica las cinco validaciones. */
static ds18b20_status_t s_step_read_scratchpad(ds18b20_dev_t *dev)
{
    const uint8_t cmd[2] = { DS18B20_CMD_SKIP_ROM, DS18B20_CMD_READ_SCRATCHPAD };

    ds18b20_status_t st = s_xfer(dev, true, cmd, sizeof(cmd), dev->scratchpad, SP_LEN);
    if (st == DS18B20_BUSY)
    {
        return st;
    }
    if (st == DS18B20_OK)
    {
        st = s_check_scratchpad(dev->scratchpad);          /* validaciones 1 y 2 */
    }
    if (st != DS18B20_OK)
    {
        return s_fail(dev, st);
    }

    if (s_resolution_from_config(dev->scratchpad[SP_CONFIG]) != dev->resolution_bits)
    {
        dev->configured = false;                            /* validación 3 */
        return s_fail(dev, DS18B20_ERR_DATA);
    }

    const int16_t raw = (int16_t)(((uint16_t)dev->scratchpad[SP_TEMP_MSB] << 8) |
                                  dev->scratchpad[SP_TEMP_LSB]);
    if (raw == DS18B20_POWER_ON_RAW)
    {
        return s_fail(dev, DS18B20_ERR_POWER_ON);           /* validación 4 */
    }

    const float t = ds18b20_raw_to_celsius(raw, dev->resolution_bits);
    if ((t < DS18B20_TEMP_MIN_C) || (t > DS18B20_TEMP_MAX_C))
    {
        return s_fail(dev, DS18B20_ERR_DATA);               /* validación 5 */
    }

    dev->result.temperature_c   = t;
    dev->result.raw             = raw;
    dev->result.resolution_bits = dev->resolution_bits;
    dev->result.timestamp_us    = esp_timer_get_time();
    dev->state                  = DS18B20_STATE_DONE;
    return DS18B20_DONE;
}

/* =============================================================================
 *  4. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * =============================================================================*/

ds18b20_status_t ds18b20_init(ds18b20_dev_t *dev, onewire_bus_t *bus, const ds18b20_config_t *config)
{
    if ((dev == NULL) || (bus == NULL))
    {
        return DS18B20_ERR_INVALID_ARG;
    }
    if ((dev->state != DS18B20_STATE_UNINIT) || (onewire_get_state(bus) == ONEWIRE_STATE_UNINIT))
    {
        return DS18B20_ERR_INVALID_STATE;
    }

    ds18b20_config_t cfg = DS18B20_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }
    if (!s_is_valid_resolution(cfg.resolution_bits))
    {
        return DS18B20_ERR_INVALID_ARG;
    }

    memset(dev, 0, sizeof(*dev));
    dev->bus             = bus;
    dev->resolution_bits = cfg.resolution_bits;
    dev->last_bus_status = ONEWIRE_OK;
    dev->state           = DS18B20_STATE_INIT_READ_ROM;
    return DS18B20_OK;
}

ds18b20_status_t ds18b20_deinit(ds18b20_dev_t *dev)
{
    if (dev == NULL)
    {
        return DS18B20_ERR_INVALID_ARG;
    }
    if (dev->state == DS18B20_STATE_UNINIT)
    {
        return DS18B20_ERR_INVALID_STATE;
    }
    memset(dev, 0, sizeof(*dev));
    return DS18B20_OK;
}

ds18b20_status_t ds18b20_tick(ds18b20_dev_t *dev)
{
    if (dev == NULL)
    {
        return DS18B20_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case DS18B20_STATE_UNINIT:               return DS18B20_ERR_INVALID_STATE;
        case DS18B20_STATE_IDLE:                 return DS18B20_OK;
        case DS18B20_STATE_DONE:                 return DS18B20_DONE;
        case DS18B20_STATE_ERROR:                return dev->error;
        case DS18B20_STATE_INIT_READ_ROM:        return s_step_read_rom(dev);
        case DS18B20_STATE_INIT_READ_SCRATCHPAD: return s_step_init_read_scratchpad(dev);
        case DS18B20_STATE_INIT_WRITE_CONFIG:    return s_step_write_config(dev);
        case DS18B20_STATE_CONVERT:              return s_step_convert(dev);

        case DS18B20_STATE_CONVERT_WAIT:
            /* Espera pura: la sonda convierte sola; sólo se compara el reloj. */
            if (esp_timer_get_time() < dev->deadline_us)
            {
                return DS18B20_BUSY;
            }
            dev->state = DS18B20_STATE_CONVERT_CHECK;
            return DS18B20_BUSY;

        case DS18B20_STATE_CONVERT_CHECK:        return s_step_convert_check(dev);
        case DS18B20_STATE_READ_SCRATCHPAD:      return s_step_read_scratchpad(dev);
        default:                                 return s_fail(dev, DS18B20_ERR_INVALID_STATE);
    }
}

ds18b20_status_t ds18b20_start_conversion(ds18b20_dev_t *dev)
{
    if (dev == NULL)
    {
        return DS18B20_ERR_INVALID_ARG;
    }
    if (dev->state == DS18B20_STATE_UNINIT)
    {
        return DS18B20_ERR_INVALID_STATE;
    }
    if (s_is_measuring(dev->state))
    {
        return DS18B20_BUSY;
    }
    if (s_is_initializing(dev->state))
    {
        dev->measure_pending = true;   /* se medirá al terminar la identificación */
        return DS18B20_OK;
    }

    /* IDLE, DONE o ERROR. */
    dev->error = DS18B20_OK;
    if (!dev->configured)
    {
        dev->measure_pending = true;
        dev->verify_config   = false;
        dev->state           = DS18B20_STATE_INIT_READ_ROM;
        return DS18B20_OK;
    }
    dev->state = DS18B20_STATE_CONVERT;
    return DS18B20_OK;
}

bool ds18b20_is_ready(const ds18b20_dev_t *dev)
{
    return (dev != NULL) && (dev->state == DS18B20_STATE_DONE);
}

ds18b20_status_t ds18b20_get_result(ds18b20_dev_t *dev, ds18b20_reading_t *reading)
{
    if ((dev == NULL) || (reading == NULL))
    {
        return DS18B20_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case DS18B20_STATE_DONE:
            *reading   = dev->result;
            dev->state = DS18B20_STATE_IDLE;
            return DS18B20_OK;

        case DS18B20_STATE_ERROR:
        {
            const ds18b20_status_t st = dev->error;
            dev->error = DS18B20_OK;
            dev->state = DS18B20_STATE_IDLE;
            return st;
        }

        case DS18B20_STATE_IDLE:
        case DS18B20_STATE_UNINIT:
            return DS18B20_ERR_INVALID_STATE;

        default:
            return DS18B20_BUSY;
    }
}

ds18b20_state_t ds18b20_get_state(const ds18b20_dev_t *dev)
{
    return (dev != NULL) ? dev->state : DS18B20_STATE_UNINIT;
}

ds18b20_status_t ds18b20_get_rom(const ds18b20_dev_t *dev, uint8_t rom[8])
{
    if ((dev == NULL) || (rom == NULL))
    {
        return DS18B20_ERR_INVALID_ARG;
    }
    if (dev->rom[0] != DS18B20_FAMILY_CODE)
    {
        return DS18B20_ERR_INVALID_STATE;
    }
    memcpy(rom, dev->rom, ROM_LEN);
    return DS18B20_OK;
}

/* =============================================================================
 *  5. UTILIDADES
 * =============================================================================*/

float ds18b20_raw_to_celsius(int16_t raw, uint8_t resolution_bits)
{
    if (!s_is_valid_resolution(resolution_bits))
    {
        resolution_bits = 12U;
    }

    /*
     * Bits no definidos a cero. La máscara se aplica sobre el complemento a
     * dos, de modo que también es correcta con temperaturas negativas.
     */
    const uint16_t undefined_bits = (uint16_t)((1U << (12U - resolution_bits)) - 1U);
    const int16_t  masked         = (int16_t)((uint16_t)raw & (uint16_t)~undefined_bits);
    return (float)masked * (1.0f / 16.0f);
}

/* Tiempos máximos [DS]: 93.75 / 187.5 / 375 / 750 ms, redondeados hacia arriba. */
uint32_t ds18b20_conversion_time_ms(uint8_t resolution_bits)
{
    switch (resolution_bits)
    {
        case 9U:  return 94U;
        case 10U: return 188U;
        case 11U: return 375U;
        case 12U: return 750U;
        default:  return 0U;
    }
}

const char *ds18b20_status_to_str(ds18b20_status_t status)
{
    switch (status)
    {
        case DS18B20_OK:                return "DS18B20_OK";
        case DS18B20_BUSY:              return "DS18B20_BUSY (operacion en curso)";
        case DS18B20_DONE:              return "DS18B20_DONE (temperatura lista)";
        case DS18B20_ERR_INVALID_ARG:   return "DS18B20_ERR_INVALID_ARG (argumento no valido)";
        case DS18B20_ERR_INVALID_STATE: return "DS18B20_ERR_INVALID_STATE (estado no valido)";
        case DS18B20_ERR_NOT_FOUND:     return "DS18B20_ERR_NOT_FOUND (sonda no detectada)";
        case DS18B20_ERR_SHORT:         return "DS18B20_ERR_SHORT (linea en corto a GND)";
        case DS18B20_ERR_BUS:           return "DS18B20_ERR_BUS (falla del bus 1-Wire)";
        case DS18B20_ERR_CRC:           return "DS18B20_ERR_CRC (trama corrupta)";
        case DS18B20_ERR_WRONG_DEVICE:  return "DS18B20_ERR_WRONG_DEVICE (no es un DS18B20)";
        case DS18B20_ERR_CONV_TIMEOUT:  return "DS18B20_ERR_CONV_TIMEOUT (la conversion no termino)";
        case DS18B20_ERR_POWER_ON:      return "DS18B20_ERR_POWER_ON (valor de reinicio 85 C)";
        case DS18B20_ERR_DATA:          return "DS18B20_ERR_DATA (dato incoherente)";
        default:                        return "DS18B20_ERR_??? (codigo desconocido)";
    }
}

onewire_status_t ds18b20_get_last_bus_status(const ds18b20_dev_t *dev)
{
    return (dev != NULL) ? dev->last_bus_status : ONEWIRE_ERR_INVALID_ARG;
}
