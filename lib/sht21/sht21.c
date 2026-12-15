/**
 * =============================================================================
 * @file    sht21.c
 * @brief   Implementación no bloqueante del controlador del SHT21.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 2.0.0 (2026-11-29)
 * =============================================================================
 *
 * Anatomía de una medición "No Hold Master" [DS §5.4, Fig. 16]
 * ------------------------------------------------------------
 *   1) Orden    : S | 0x40+W | ACK | 0xF3 (T) ó 0xF5 (HR) | ACK | P
 *   2) Espera   : el sensor convierte (hasta 85 ms); no reconoce su dirección
 *                 y el bus queda libre para los demás dispositivos.
 *   3) Lectura  : S | 0x40+R | ACK | MSB | ACK | LSB | ACK | CRC | NACK | P
 * Cada paso es un estado distinto de la máquina; la espera (2) no ocupa la
 * CPU: el tick sólo compara el reloj con la marca deadline_us y retorna.
 *
 * Formato de la palabra recibida [DS §5.4, §6]
 * --------------------------------------------
 *   16 bit, MSB primero. Los 2 bits menos significativos son de ESTADO
 *   (bit 1: '0' = temperatura, '1' = humedad; bit 0 sin asignar) y se ponen
 *   a cero antes de convertir. El CRC cubre MSB y LSB, bits de estado incluidos.
 *
 * Validación de cada dato antes de aceptarlo
 * ------------------------------------------
 *   1. CRC-8 correcto            -> descarta tramas alteradas por ruido.
 *   2. Bit de tipo coherente     -> descarta respuestas a otra orden.
 *   3. Temperatura plausible     -> descarta la trama 00 00 00, que tiene CRC
 *                                   válido y es lo que se lee con SDA en bajo.
 *
 * Política de salida
 * ------------------
 * Este módulo no imprime nada: escribir en la consola puede bloquear si su
 * búfer se llena. Toda falla se informa con un sht21_status_t y el código
 * esp_err_t de la última transacción queda disponible para diagnóstico.
 * =============================================================================
 */

#include "sht21.h"

#include <string.h>

#include "esp_timer.h"

/* =============================================================================
 *  1. CONSTANTES DEL PROTOCOLO
 * =============================================================================*/

/*
 * Órdenes [DS Tabla 6]. Las variantes "Hold Master" (0xE3 / 0xE5) no se usan:
 * retendrían SCL durante toda la conversión y bloquearían el bus compartido.
 */
#define SHT21_CMD_TRIG_T_NO_HOLD   (0xF3U)
#define SHT21_CMD_TRIG_RH_NO_HOLD  (0xF5U)
#define SHT21_CMD_WRITE_USER_REG   (0xE6U)
#define SHT21_CMD_READ_USER_REG    (0xE7U)
#define SHT21_CMD_SOFT_RESET       (0xFEU)

/*
 * Registro de usuario [DS Tabla 8]:
 *   bit:   7      6      5   4   3      2        1        0
 *        RES1   EOB   [reservados]   HEATER  OTP_DIS   RES0
 * Los reservados no deben cambiarse y su valor de fábrica puede variar entre
 * lotes, por eso toda escritura parte de una lectura. OTP_DIS se deja como
 * está (valor de fábrica '1').
 */
#define SHT21_UREG_RES_MASK    (0x81U)
#define SHT21_UREG_EOB_BIT     (0x40U)
#define SHT21_UREG_HEATER_BIT  (0x04U)

/* Bits de estado de la palabra de medida [DS §5.4]. */
#define SHT21_STATUS_BITS_MASK (0x0003U)
#define SHT21_STATUS_TYPE_RH   (0x0002U)

/* CRC-8 [DS §5.7]: x^8 + x^5 + x^4 + 1 -> 0x31 (el x^8 es implícito); inicio 0x00. */
#define SHT21_CRC8_POLYNOMIAL  (0x31U)
#define SHT21_CRC8_INIT        (0x00U)

/* =============================================================================
 *  2. TIEMPOS DEL SENSOR
 * =============================================================================*/

#define SHT21_POWER_UP_TIME_MS   (15U)  /* arranque hasta aceptar órdenes [DS §5.1] */
#define SHT21_SOFT_RESET_TIME_MS (15U)  /* duración máxima del reset [DS §5.5]      */

/*
 * Ventana de silencio tras la orden de medición [DS §5.8]: nada de flancos de
 * SCL entre 15 y 18.5 µs después del ACK. El STOP de la propia orden ya llegó
 * (~5 µs a 100 kHz); los 20 µs de [DS Fig. 16] impiden que OTRA transacción
 * empiece dentro de la ventana. Se aplica con daq_i2c_hold_quiet(), sin esperar.
 */
#define SHT21_NO_HOLD_GUARD_US   (20U)

/* =============================================================================
 *  3. AUXILIARES PRIVADAS
 * =============================================================================*/

/*
 * Traduce el resultado de ESP-IDF y lo guarda para diagnóstico. Según la
 * versión de ESP-IDF, el NACK de un dispositivo llega como
 * ESP_ERR_INVALID_STATE o ESP_ERR_INVALID_RESPONSE; ambos se tratan como NACK.
 */
static sht21_status_t s_map_esp_err(sht21_dev_t *dev, esp_err_t err)
{
    dev->last_bus_err = err;

    switch (err)
    {
        case ESP_OK:                   return SHT21_OK;
        case ESP_ERR_TIMEOUT:          return SHT21_ERR_TIMEOUT;
        case ESP_ERR_NO_MEM:           return SHT21_ERR_NO_MEM;
        case ESP_ERR_INVALID_ARG:      return SHT21_ERR_INVALID_ARG;
        case ESP_ERR_NOT_FOUND:        return SHT21_ERR_NOT_FOUND;
        case ESP_ERR_INVALID_STATE:
        case ESP_ERR_INVALID_RESPONSE: return SHT21_ERR_NACK;
        default:                       return SHT21_ERR_BUS;
    }
}

/* Fallas que indican que el sensor puede haber perdido su configuración. */
static bool s_is_comm_error(sht21_status_t st)
{
    return (st == SHT21_ERR_NOT_FOUND) || (st == SHT21_ERR_NACK) ||
           (st == SHT21_ERR_TIMEOUT)   || (st == SHT21_ERR_BUS);
}

/*
 * Lleva la máquina a ERROR. Tras una falla de comunicación no se puede
 * asegurar que el sensor conserve su configuración (pudo desconectarse y
 * volver a encenderse), así que la próxima medición repetirá reset + config.
 */
static sht21_status_t s_fail(sht21_dev_t *dev, sht21_status_t st)
{
    dev->error           = st;
    dev->state           = SHT21_STATE_ERROR;
    dev->measure_pending = false;
    if (s_is_comm_error(st))
    {
        dev->configured = false;
    }
    return st;
}

static bool s_is_valid_resolution(sht21_resolution_t resolution)
{
    return (resolution == SHT21_RES_RH12_T14) || (resolution == SHT21_RES_RH8_T12) ||
           (resolution == SHT21_RES_RH10_T13) || (resolution == SHT21_RES_RH11_T11);
}

static bool s_is_initializing(sht21_state_t state)
{
    return (state == SHT21_STATE_POWER_UP) || (state == SHT21_STATE_RESET) ||
           (state == SHT21_STATE_RESET_WAIT) || (state == SHT21_STATE_CONFIG);
}

static bool s_is_measuring(sht21_state_t state)
{
    return (state == SHT21_STATE_TRIGGER_T) || (state == SHT21_STATE_WAIT_T) ||
           (state == SHT21_STATE_TRIGGER_RH) || (state == SHT21_STATE_WAIT_RH);
}

static void s_begin_measurement(sht21_dev_t *dev)
{
    memset(&dev->result, 0, sizeof(dev->result));
    dev->state = SHT21_STATE_TRIGGER_T;
}

/* =============================================================================
 *  4. TRANSACCIONES I²C ELEMENTALES
 * =============================================================================
 * Cada función es UNA transacción completa (START ... STOP) de 1 a 3 bytes,
 * que el hardware despacha en < 0.5 ms a 100 kHz.
 * ===========================================================================*/

static sht21_status_t s_send_command(sht21_dev_t *dev, uint8_t cmd)
{
    return s_map_esp_err(dev, i2c_master_transmit(dev->i2c_dev, &cmd, 1U,
                                                  SHT21_I2C_XFER_TIMEOUT_MS));
}

/* S | 0x40+W | 0xE7 | Sr | 0x40+R | registro | NACK | P   [DS Fig. 18] */
static sht21_status_t s_read_user_reg(sht21_dev_t *dev, uint8_t *value)
{
    const uint8_t cmd = SHT21_CMD_READ_USER_REG;
    return s_map_esp_err(dev, i2c_master_transmit_receive(dev->i2c_dev, &cmd, 1U, value, 1U,
                                                          SHT21_I2C_XFER_TIMEOUT_MS));
}

static sht21_status_t s_write_user_reg(sht21_dev_t *dev, uint8_t value)
{
    const uint8_t frame[2] = { SHT21_CMD_WRITE_USER_REG, value };
    return s_map_esp_err(dev, i2c_master_transmit(dev->i2c_dev, frame, sizeof(frame),
                                                  SHT21_I2C_XFER_TIMEOUT_MS));
}

/*
 * Lectura-modificación-escritura del registro de usuario [DS §5.6]: sólo se
 * reemplazan los bits de resolución (7 y 0) y del calentador (2). Si el
 * valor no cambia no se escribe; si se escribe, se relee para confirmar que
 * el sensor lo aceptó. Son como mucho 3 transacciones cortas (~1 ms), y este
 * estado sólo se recorre al iniciar o al cambiar la configuración.
 */
static sht21_status_t s_apply_config(sht21_dev_t *dev)
{
    const uint8_t managed = (uint8_t)(SHT21_UREG_RES_MASK | SHT21_UREG_HEATER_BIT);
    uint8_t reg = 0U;

    sht21_status_t st = s_read_user_reg(dev, &reg);
    if (st != SHT21_OK)
    {
        return st;
    }

    const uint8_t wanted = (uint8_t)((reg & (uint8_t)~managed) | (uint8_t)dev->resolution |
                                     (dev->heater_on ? SHT21_UREG_HEATER_BIT : 0U));
    if (wanted == reg)
    {
        return SHT21_OK;
    }

    st = s_write_user_reg(dev, wanted);
    if (st == SHT21_OK)
    {
        st = s_read_user_reg(dev, &reg);
    }
    if ((st == SHT21_OK) && ((reg & managed) != (wanted & managed)))
    {
        st = SHT21_ERR_DATA;
    }
    return st;
}

/*
 * Lee los 3 bytes de una medición y aplica las validaciones 1 y 2.
 * Entrega la palabra SIN bits de estado.
 */
static sht21_status_t s_read_measurement(sht21_dev_t *dev, sht21_meas_t expected, uint16_t *raw)
{
    uint8_t frame[3] = { 0U, 0U, 0U };   /* MSB, LSB, CRC */

    const sht21_status_t st = s_map_esp_err(dev, i2c_master_receive(dev->i2c_dev, frame,
                                                                    sizeof(frame),
                                                                    SHT21_I2C_XFER_TIMEOUT_MS));
    if (st != SHT21_OK)
    {
        return st;
    }
    if (sht21_crc8(frame, 2U) != frame[2])
    {
        return SHT21_ERR_CRC;
    }

    const uint16_t word = (uint16_t)(((uint16_t)frame[0] << 8) | frame[1]);
    const bool is_humidity = ((word & SHT21_STATUS_TYPE_RH) != 0U);
    if (is_humidity != (expected == SHT21_MEAS_HUMIDITY))
    {
        return SHT21_ERR_DATA;
    }

    *raw = (uint16_t)(word & (uint16_t)~SHT21_STATUS_BITS_MASK);
    return SHT21_OK;
}

/* =============================================================================
 *  5. PASOS DE LA MÁQUINA DE ESTADOS
 * =============================================================================
 * Cada paso hace como mucho una operación y retorna. Antes de cualquier
 * transacción se consulta el bus compartido: si hay una ventana de silencio
 * abierta, el paso devuelve BUSY sin tocar nada y se reintenta en el
 * siguiente tick.
 * ===========================================================================*/

/* RESET: envía 0xFE. Si nadie confirma la dirección, el sensor no está. */
static sht21_status_t s_step_reset(sht21_dev_t *dev)
{
    if (!daq_i2c_is_free(dev->bus))
    {
        return SHT21_BUSY;
    }

    sht21_status_t st = s_send_command(dev, SHT21_CMD_SOFT_RESET);
    if (st == SHT21_ERR_NACK)
    {
        st = SHT21_ERR_NOT_FOUND;
    }
    if (st != SHT21_OK)
    {
        return s_fail(dev, st);
    }

    /* El reset devuelve la resolución al valor de fábrica: hay que reconfigurar. */
    dev->configured  = false;
    dev->deadline_us = esp_timer_get_time() + ((int64_t)SHT21_SOFT_RESET_TIME_MS * 1000);
    dev->state       = SHT21_STATE_RESET_WAIT;
    return SHT21_BUSY;
}

/* CONFIG: escribe resolución y calentador; luego mide (si se pidió) o reposa. */
static sht21_status_t s_step_config(sht21_dev_t *dev)
{
    if (!daq_i2c_is_free(dev->bus))
    {
        return SHT21_BUSY;
    }

    const sht21_status_t st = s_apply_config(dev);
    if (st != SHT21_OK)
    {
        return s_fail(dev, st);
    }

    dev->configured = true;
    if (dev->measure_pending)
    {
        dev->measure_pending = false;
        s_begin_measurement(dev);
        return SHT21_BUSY;
    }
    dev->state = SHT21_STATE_IDLE;
    return SHT21_OK;
}

/*
 * TRIGGER_T / TRIGGER_RH: envía la orden de medición, abre la ventana de
 * silencio de [DS §5.8] y fija el instante a partir del cual leer.
 */
static sht21_status_t s_step_trigger(sht21_dev_t *dev, sht21_meas_t what)
{
    if (!daq_i2c_is_free(dev->bus))
    {
        return SHT21_BUSY;
    }

    const uint8_t cmd = (what == SHT21_MEAS_TEMPERATURE) ? SHT21_CMD_TRIG_T_NO_HOLD
                                                         : SHT21_CMD_TRIG_RH_NO_HOLD;
    const sht21_status_t st = s_send_command(dev, cmd);

    /* Incluso si la transmisión informó error: el sensor pudo recibir la orden. */
    daq_i2c_hold_quiet(dev->bus, SHT21_NO_HOLD_GUARD_US);

    if (st != SHT21_OK)
    {
        return s_fail(dev, st);
    }

    /*
     * Plazo = tiempo MÁXIMO de [DS Tabla 7] + margen, contado desde después de
     * la transmisión: el sensor empezó un poco antes, así que es conservador.
     */
    const uint32_t wait_ms = sht21_max_measurement_time_ms(dev->resolution, what) +
                             SHT21_MEAS_TIME_MARGIN_MS;
    dev->deadline_us = esp_timer_get_time() + ((int64_t)wait_ms * 1000);
    dev->retries     = 0U;
    dev->state       = (what == SHT21_MEAS_TEMPERATURE) ? SHT21_STATE_WAIT_T
                                                        : SHT21_STATE_WAIT_RH;
    return SHT21_BUSY;
}

/*
 * WAIT_T / WAIT_RH: mientras no se cumpla el plazo sólo se compara el reloj.
 * Cumplido, se lee el dato. Un NACK en ese momento significa que la
 * conversión se alargó: se dan unos pocos reintentos espaciados (cada uno es
 * otro tick, nunca una espera) antes de declarar el sensor no disponible.
 */
static sht21_status_t s_step_wait(sht21_dev_t *dev, sht21_meas_t what)
{
    const int64_t now_us = esp_timer_get_time();
    if (now_us < dev->deadline_us)
    {
        return SHT21_BUSY;
    }
    if (!daq_i2c_is_free(dev->bus))
    {
        return SHT21_BUSY;
    }

    uint16_t raw = 0U;
    const sht21_status_t st = s_read_measurement(dev, what, &raw);

    if ((st == SHT21_ERR_NACK) && (dev->retries < SHT21_FETCH_MAX_RETRIES))
    {
        dev->retries++;
        dev->deadline_us = now_us + ((int64_t)SHT21_FETCH_RETRY_DELAY_MS * 1000);
        return SHT21_BUSY;
    }
    if (st != SHT21_OK)
    {
        return s_fail(dev, st);
    }

    if (what == SHT21_MEAS_TEMPERATURE)
    {
        /* Validación 3: plausibilidad física. */
        const float t = sht21_raw_to_celsius(raw);
        if ((t < SHT21_TEMP_MIN_C) || (t > SHT21_TEMP_MAX_C))
        {
            return s_fail(dev, SHT21_ERR_DATA);
        }
        dev->result.raw_temperature = raw;
        dev->result.temperature_c   = t;
        dev->state                  = SHT21_STATE_TRIGGER_RH;
        return SHT21_BUSY;
    }

    dev->result.raw_humidity = raw;
    dev->result.humidity_rh  = sht21_raw_to_rh(raw);
    dev->result.timestamp_us = esp_timer_get_time();
    dev->state               = SHT21_STATE_DONE;
    return SHT21_DONE;
}

/* =============================================================================
 *  6. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * =============================================================================*/

sht21_status_t sht21_init(sht21_dev_t *dev, daq_i2c_bus_t *bus, const sht21_config_t *config)
{
    if ((dev == NULL) || (bus == NULL))
    {
        return SHT21_ERR_INVALID_ARG;
    }
    if ((dev->state != SHT21_STATE_UNINIT) || (daq_i2c_get_handle(bus) == NULL))
    {
        return SHT21_ERR_INVALID_STATE;
    }

    sht21_config_t cfg = SHT21_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }
    if ((cfg.scl_speed_hz < SHT21_I2C_SCL_HZ_MIN) || (cfg.scl_speed_hz > SHT21_I2C_SCL_HZ_MAX) ||
        !s_is_valid_resolution(cfg.resolution))
    {
        return SHT21_ERR_INVALID_ARG;
    }

    memset(dev, 0, sizeof(*dev));
    dev->bus          = bus;
    dev->resolution   = cfg.resolution;
    dev->last_bus_err = ESP_OK;

    /* Registrar el dispositivo sólo reserva recursos: no genera tráfico. */
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = SHT21_I2C_ADDRESS,
        .scl_speed_hz    = cfg.scl_speed_hz,
    };
    const sht21_status_t st = s_map_esp_err(dev, i2c_master_bus_add_device(daq_i2c_get_handle(bus),
                                                                           &dev_cfg, &dev->i2c_dev));
    if (st != SHT21_OK)
    {
        memset(dev, 0, sizeof(*dev));
        return st;
    }

    /*
     * Primer estado: esperar el tiempo de arranque. Normalmente el sensor ya
     * lleva más tiempo encendido que lo que tarda en arrancar el ESP32-C3,
     * pero si su alimentación se conmuta desde el firmware es obligatorio.
     */
    dev->deadline_us = esp_timer_get_time() + ((int64_t)SHT21_POWER_UP_TIME_MS * 1000);
    dev->state       = SHT21_STATE_POWER_UP;
    return SHT21_OK;
}

sht21_status_t sht21_deinit(sht21_dev_t *dev)
{
    if (dev == NULL)
    {
        return SHT21_ERR_INVALID_ARG;
    }
    if (dev->state == SHT21_STATE_UNINIT)
    {
        return SHT21_ERR_INVALID_STATE;
    }

    const sht21_status_t st = s_map_esp_err(dev, i2c_master_bus_rm_device(dev->i2c_dev));
    memset(dev, 0, sizeof(*dev));
    return st;
}

sht21_status_t sht21_tick(sht21_dev_t *dev)
{
    if (dev == NULL)
    {
        return SHT21_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case SHT21_STATE_UNINIT:     return SHT21_ERR_INVALID_STATE;
        case SHT21_STATE_IDLE:       return SHT21_OK;
        case SHT21_STATE_DONE:       return SHT21_DONE;
        case SHT21_STATE_ERROR:      return dev->error;

        case SHT21_STATE_POWER_UP:
        case SHT21_STATE_RESET_WAIT:
            /* Esperas puras: sólo se compara el reloj. */
            if (esp_timer_get_time() < dev->deadline_us)
            {
                return SHT21_BUSY;
            }
            dev->state = (dev->state == SHT21_STATE_POWER_UP) ? SHT21_STATE_RESET
                                                              : SHT21_STATE_CONFIG;
            return SHT21_BUSY;

        case SHT21_STATE_RESET:      return s_step_reset(dev);
        case SHT21_STATE_CONFIG:     return s_step_config(dev);
        case SHT21_STATE_TRIGGER_T:  return s_step_trigger(dev, SHT21_MEAS_TEMPERATURE);
        case SHT21_STATE_WAIT_T:     return s_step_wait(dev, SHT21_MEAS_TEMPERATURE);
        case SHT21_STATE_TRIGGER_RH: return s_step_trigger(dev, SHT21_MEAS_HUMIDITY);
        case SHT21_STATE_WAIT_RH:    return s_step_wait(dev, SHT21_MEAS_HUMIDITY);
        default:                     return s_fail(dev, SHT21_ERR_INVALID_STATE);
    }
}

sht21_status_t sht21_start_measurement(sht21_dev_t *dev)
{
    if (dev == NULL)
    {
        return SHT21_ERR_INVALID_ARG;
    }
    if (dev->state == SHT21_STATE_UNINIT)
    {
        return SHT21_ERR_INVALID_STATE;
    }
    if (s_is_measuring(dev->state))
    {
        return SHT21_BUSY;
    }
    if (s_is_initializing(dev->state))
    {
        /* Se medirá en cuanto termine la configuración en curso. */
        dev->measure_pending = true;
        return SHT21_OK;
    }

    /* IDLE, DONE o ERROR: un resultado o error no recogido se descarta. */
    dev->error = SHT21_OK;
    if (!dev->configured)
    {
        /* Tras una falla de comunicación: reset + configuración, luego medir. */
        dev->measure_pending = true;
        dev->state           = SHT21_STATE_RESET;
        return SHT21_OK;
    }
    s_begin_measurement(dev);
    return SHT21_OK;
}

bool sht21_is_ready(const sht21_dev_t *dev)
{
    return (dev != NULL) && (dev->state == SHT21_STATE_DONE);
}

sht21_status_t sht21_get_result(sht21_dev_t *dev, sht21_reading_t *reading)
{
    if ((dev == NULL) || (reading == NULL))
    {
        return SHT21_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case SHT21_STATE_DONE:
            *reading   = dev->result;
            dev->state = SHT21_STATE_IDLE;
            return SHT21_OK;

        case SHT21_STATE_ERROR:
        {
            /* El error se entrega una vez y se da por atendido. */
            const sht21_status_t st = dev->error;
            dev->error = SHT21_OK;
            dev->state = SHT21_STATE_IDLE;
            return st;
        }

        case SHT21_STATE_IDLE:
        case SHT21_STATE_UNINIT:
            return SHT21_ERR_INVALID_STATE;

        default:
            return SHT21_BUSY;
    }
}

sht21_state_t sht21_get_state(const sht21_dev_t *dev)
{
    return (dev != NULL) ? dev->state : SHT21_STATE_UNINIT;
}

/* =============================================================================
 *  7. API - CONFIGURACIÓN Y MANTENIMIENTO
 * =============================================================================*/

/*
 * Común a set_resolution() y set_heater(): el valor deseado ya quedó en el
 * descriptor; aquí sólo se decide CUÁNDO aplicarlo. Durante la secuencia de
 * inicio se aplica en su estado CONFIG; en reposo se pasa a CONFIG (o a un
 * reset completo si el sensor perdió su configuración).
 */
static sht21_status_t s_schedule_config(sht21_dev_t *dev)
{
    if (s_is_initializing(dev->state))
    {
        return SHT21_OK;
    }
    dev->error = SHT21_OK;
    dev->state = dev->configured ? SHT21_STATE_CONFIG : SHT21_STATE_RESET;
    return SHT21_OK;
}

static sht21_status_t s_check_can_configure(const sht21_dev_t *dev)
{
    if (dev == NULL)
    {
        return SHT21_ERR_INVALID_ARG;
    }
    if (dev->state == SHT21_STATE_UNINIT)
    {
        return SHT21_ERR_INVALID_STATE;
    }
    return s_is_measuring(dev->state) ? SHT21_BUSY : SHT21_OK;
}

sht21_status_t sht21_soft_reset(sht21_dev_t *dev)
{
    const sht21_status_t st = s_check_can_configure(dev);
    if (st != SHT21_OK)
    {
        return st;
    }
    if (s_is_initializing(dev->state))
    {
        return SHT21_BUSY;   /* ya hay un reset/configuración en marcha */
    }

    dev->error           = SHT21_OK;
    dev->measure_pending = false;
    dev->state           = SHT21_STATE_RESET;
    return SHT21_OK;
}

sht21_status_t sht21_set_resolution(sht21_dev_t *dev, sht21_resolution_t resolution)
{
    const sht21_status_t st = s_check_can_configure(dev);
    if (st != SHT21_OK)
    {
        return st;
    }
    if (!s_is_valid_resolution(resolution))
    {
        return SHT21_ERR_INVALID_ARG;
    }
    dev->resolution = resolution;
    return s_schedule_config(dev);
}

sht21_status_t sht21_set_heater(sht21_dev_t *dev, bool enable)
{
    const sht21_status_t st = s_check_can_configure(dev);
    if (st != SHT21_OK)
    {
        return st;
    }
    dev->heater_on = enable;
    return s_schedule_config(dev);
}

sht21_status_t sht21_read_battery_status(sht21_dev_t *dev, bool *end_of_battery)
{
    if ((dev == NULL) || (end_of_battery == NULL))
    {
        return SHT21_ERR_INVALID_ARG;
    }
    if ((dev->state == SHT21_STATE_UNINIT) || !dev->configured)
    {
        return SHT21_ERR_INVALID_STATE;
    }
    if (s_is_measuring(dev->state) || s_is_initializing(dev->state) || !daq_i2c_is_free(dev->bus))
    {
        return SHT21_BUSY;
    }

    uint8_t reg = 0U;
    const sht21_status_t st = s_read_user_reg(dev, &reg);
    if (st == SHT21_OK)
    {
        *end_of_battery = ((reg & SHT21_UREG_EOB_BIT) != 0U);
    }
    return st;
}

/* =============================================================================
 *  8. CRC-8 Y CONVERSIÓN A UNIDADES FÍSICAS
 * =============================================================================*/

/*
 * CRC-8 por división polinómica bit a bit, MSB primero: cada byte se mezcla
 * (XOR) con el resto; por cada bit, si el bit alto del resto es '1' el
 * polinomio "cabe" y se resta (XOR) tras desplazar. Se prefiere a una tabla
 * de 256 bytes porque cada medida verifica sólo 2 bytes (16 iteraciones).
 */
uint8_t sht21_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = SHT21_CRC8_INIT;

    if (data == NULL)
    {
        return crc;
    }
    for (size_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)((uint8_t)(crc << 1) ^ SHT21_CRC8_POLYNOMIAL)
                                        : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/*
 * Fórmulas de [DS §6]; S / 2^16 es la fracción del fondo de escala:
 *   T  = -46.85 + 175.72 · S_T  / 65536  [°C]   (-46.85 a 128.86 °C)
 *   HR = -6     + 125    · S_RH / 65536  [%HR]  (-6 a 118.99 %HR)
 * Ejemplo del datasheet: S_RH = 0x6350 -> 42.49 %HR. No dependen de la
 * resolución: con menos bits, los sobrantes llegan a cero.
 * Se multiplica por 1/65536 (exacto en coma flotante). El ESP32-C3 no tiene
 * FPU y emula estas operaciones; cuestan unos microsegundos.
 */
float sht21_raw_to_celsius(uint16_t raw)
{
    raw = (uint16_t)(raw & (uint16_t)~SHT21_STATUS_BITS_MASK);
    return -46.85f + (175.72f * ((float)raw * (1.0f / 65536.0f)));
}

/*
 * La fórmula de humedad excede [0, 100] %HR cerca de los extremos por la
 * tolerancia del sensor; la humedad relativa física no puede salir de ese
 * intervalo, así que se recorta (la palabra cruda se conserva en el resultado).
 */
float sht21_raw_to_rh(uint16_t raw)
{
    raw = (uint16_t)(raw & (uint16_t)~SHT21_STATUS_BITS_MASK);
    float rh = -6.0f + (125.0f * ((float)raw * (1.0f / 65536.0f)));

    if (rh < SHT21_RH_MIN_PCT)
    {
        rh = SHT21_RH_MIN_PCT;
    }
    else if (rh > SHT21_RH_MAX_PCT)
    {
        rh = SHT21_RH_MAX_PCT;
    }
    return rh;
}

/* =============================================================================
 *  9. UTILIDADES
 * =============================================================================*/

/*
 * Tiempos MÁXIMOS de [DS Tabla 7] (el datasheet indica usar los máximos para
 * planificar la comunicación):
 *   T : 14 bit 85 ms | 13 bit 43 ms | 12 bit 22 ms | 11 bit 11 ms
 *   HR: 12 bit 29 ms | 11 bit 15 ms | 10 bit  9 ms |  8 bit  4 ms
 */
uint32_t sht21_max_measurement_time_ms(sht21_resolution_t resolution, sht21_meas_t what)
{
    const bool is_t = (what == SHT21_MEAS_TEMPERATURE);

    if (!is_t && (what != SHT21_MEAS_HUMIDITY))
    {
        return 0U;
    }
    switch (resolution)
    {
        case SHT21_RES_RH12_T14: return is_t ? 85U : 29U;
        case SHT21_RES_RH8_T12:  return is_t ? 22U : 4U;
        case SHT21_RES_RH10_T13: return is_t ? 43U : 9U;
        case SHT21_RES_RH11_T11: return is_t ? 11U : 15U;
        default:                 return 0U;
    }
}

const char *sht21_status_to_str(sht21_status_t status)
{
    switch (status)
    {
        case SHT21_OK:                return "SHT21_OK";
        case SHT21_BUSY:              return "SHT21_BUSY (operacion en curso)";
        case SHT21_DONE:              return "SHT21_DONE (resultado listo)";
        case SHT21_ERR_INVALID_ARG:   return "SHT21_ERR_INVALID_ARG (argumento no valido)";
        case SHT21_ERR_INVALID_STATE: return "SHT21_ERR_INVALID_STATE (estado no valido)";
        case SHT21_ERR_NOT_FOUND:     return "SHT21_ERR_NOT_FOUND (sensor no detectado en 0x40)";
        case SHT21_ERR_NACK:          return "SHT21_ERR_NACK (el sensor no respondio)";
        case SHT21_ERR_TIMEOUT:       return "SHT21_ERR_TIMEOUT (bus I2C bloqueado o sin pull-ups)";
        case SHT21_ERR_BUS:           return "SHT21_ERR_BUS (falla del controlador I2C)";
        case SHT21_ERR_NO_MEM:        return "SHT21_ERR_NO_MEM (memoria insuficiente)";
        case SHT21_ERR_CRC:           return "SHT21_ERR_CRC (trama corrupta)";
        case SHT21_ERR_DATA:          return "SHT21_ERR_DATA (dato incoherente)";
        default:                      return "SHT21_ERR_??? (codigo desconocido)";
    }
}

esp_err_t sht21_get_last_bus_error(const sht21_dev_t *dev)
{
    return (dev != NULL) ? dev->last_bus_err : ESP_ERR_INVALID_ARG;
}
