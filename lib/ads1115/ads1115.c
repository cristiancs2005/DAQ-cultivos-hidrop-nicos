/**
 * =============================================================================
 * @file    ads1115.c
 * @brief   Implementación no bloqueante del controlador del ADS1115.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Una conversión en disparo único tiene tres pasos ([ADC] 4.8):
 *   1. Escribir el registro Config con OS = 1: el ADC despierta (~25 µs),
 *      conecta la entrada pedida con su MUX, convierte y vuelve a dormir.
 *   2. Esperar el tiempo de conversión y confirmar el fin leyendo el bit OS
 *      (al leerlo: 1 = no está convirtiendo, 0 = conversión en curso).
 *   3. Leer el registro de conversión: un entero de 16 bit con signo.
 * Cada paso es un estado; la espera (2) sólo compara el reloj en cada tick.
 *
 * Este módulo no imprime nada (la consola puede bloquear): toda falla se
 * informa con un ads1115_status_t.
 * =============================================================================
 */

#include "ads1115.h"

#include <string.h>

#include "esp_timer.h"

/* =============================================================================
 *  1. REGISTROS Y CAMPOS DEL ADS1115 [TI]
 * =============================================================================
 * El ESP32 elige el registro con un byte "puntero" antes de leer o escribir.
 * ===========================================================================*/

#define ADS1115_REG_CONVERSION   (0x00U)  /* resultado (sólo lectura)          */
#define ADS1115_REG_CONFIG       (0x01U)  /* canal, rango, modo, tasa, comparador */

/*
 * Campos del registro Config (16 bit):
 *     OS[15] | MUX[14:12] | PGA[11:9] | MODE[8] | DR[7:5] | COMP[4:0]
 *   OS   : escrito a 1 inicia una conversión; leído, 1 = ADC en reposo.
 *   MUX  : 100b..111b = AIN0..AIN3 contra GND (modo asimétrico).
 *   MODE : 1 = disparo único (el ADC duerme entre conversiones, ~0.5 µA).
 *   COMP : COMP_QUE = 11b desactiva el comparador y deja ALERT/RDY en alta
 *          impedancia (el pin no está conectado en la PCB).
 */
#define ADS1115_CFG_OS              (0x8000U)
#define ADS1115_CFG_MUX_SINGLE(ch)  ((uint16_t)((4U + (uint16_t)(ch)) << 12))
#define ADS1115_CFG_PGA(pga)        ((uint16_t)((uint16_t)(pga) << 9))
#define ADS1115_CFG_MODE_SINGLE     (0x0100U)
#define ADS1115_CFG_DR(dr)          ((uint16_t)((uint16_t)(dr) << 5))
#define ADS1115_CFG_COMP_DISABLE    (0x0003U)

/*
 * Bits que deben leerse igual que se escribieron (MUX, PGA, MODE, DR). Si al
 * consultar el bit OS no coinciden, el ADC se reinició (p. ej. por una caída
 * de alimentación) o alguien lo reconfiguró: el dato no correspondería al
 * canal pedido.
 */
#define ADS1115_CFG_VERIFY_MASK     (0x7FE0U)

/*
 * El compilador comprueba que el armado de campos reproduce las palabras del
 * documento de caracterización ([ADC] Tabla 14). Si alguien cambia un campo
 * por error, el proyecto deja de compilar en lugar de medir mal.
 */
_Static_assert((ADS1115_CFG_OS | ADS1115_CFG_MUX_SINGLE(0) | ADS1115_CFG_PGA(1) |
                ADS1115_CFG_MODE_SINGLE | ADS1115_CFG_DR(4) | ADS1115_CFG_COMP_DISABLE) == 0xC383U,
               "Palabra Config de AIN0 distinta a [ADC] Tabla 14");
_Static_assert((ADS1115_CFG_OS | ADS1115_CFG_MUX_SINGLE(1) | ADS1115_CFG_PGA(1) |
                ADS1115_CFG_MODE_SINGLE | ADS1115_CFG_DR(4) | ADS1115_CFG_COMP_DISABLE) == 0xD383U,
               "Palabra Config de AIN1 distinta a [ADC] Tabla 14");
_Static_assert((ADS1115_CFG_OS | ADS1115_CFG_MUX_SINGLE(2) | ADS1115_CFG_PGA(1) |
                ADS1115_CFG_MODE_SINGLE | ADS1115_CFG_DR(4) | ADS1115_CFG_COMP_DISABLE) == 0xE383U,
               "Palabra Config de AIN2 distinta a [ADC] Tabla 14");

/* Tiempo para despertar del modo de bajo consumo ([ADC] 4.9). */
#define ADS1115_WAKEUP_US           (25U)

/* =============================================================================
 *  2. AUXILIARES PRIVADAS
 * =============================================================================*/

/* Igual criterio que en sht21.c: el NACK llega como INVALID_STATE o INVALID_RESPONSE. */
static ads1115_status_t s_map_esp_err(ads1115_dev_t *dev, esp_err_t err)
{
    dev->last_bus_err = err;

    switch (err)
    {
        case ESP_OK:                   return ADS1115_OK;
        case ESP_ERR_TIMEOUT:          return ADS1115_ERR_BUS_TIMEOUT;
        case ESP_ERR_NO_MEM:           return ADS1115_ERR_NO_MEM;
        case ESP_ERR_INVALID_ARG:      return ADS1115_ERR_INVALID_ARG;
        case ESP_ERR_NOT_FOUND:        return ADS1115_ERR_NOT_FOUND;
        case ESP_ERR_INVALID_STATE:
        case ESP_ERR_INVALID_RESPONSE: return ADS1115_ERR_NACK;
        default:                       return ADS1115_ERR_BUS;
    }
}

static ads1115_status_t s_fail(ads1115_dev_t *dev, ads1115_status_t st)
{
    dev->error = st;
    dev->state = ADS1115_STATE_ERROR;
    return st;
}

static bool s_is_valid_pga(ads1115_pga_t pga)
{
    return ((unsigned)pga <= (unsigned)ADS1115_PGA_0V256);
}

static bool s_is_valid_rate(ads1115_data_rate_t dr)
{
    return ((unsigned)dr <= (unsigned)ADS1115_DR_860SPS);
}

static bool s_is_valid_channel(ads1115_channel_t ch)
{
    return ((unsigned)ch <= (unsigned)ADS1115_AIN3);
}

/* =============================================================================
 *  3. ACCESO A REGISTROS (una transacción I²C cada una)
 * =============================================================================*/

/* Escritura: S | dir+W | puntero | MSB | LSB | P   (el ADS1115 recibe MSB primero) */
static ads1115_status_t s_write_reg(ads1115_dev_t *dev, uint8_t reg, uint16_t value)
{
    const uint8_t frame[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFFU) };
    return s_map_esp_err(dev, i2c_master_transmit(dev->i2c_dev, frame, sizeof(frame),
                                                  ADS1115_I2C_XFER_TIMEOUT_MS));
}

/* Lectura: S | dir+W | puntero | Sr | dir+R | MSB | LSB | P   (START repetido) */
static ads1115_status_t s_read_reg(ads1115_dev_t *dev, uint8_t reg, uint16_t *value)
{
    uint8_t data[2] = { 0U, 0U };
    const ads1115_status_t st =
        s_map_esp_err(dev, i2c_master_transmit_receive(dev->i2c_dev, &reg, 1U, data, sizeof(data),
                                                       ADS1115_I2C_XFER_TIMEOUT_MS));
    if (st == ADS1115_OK)
    {
        *value = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    }
    return st;
}

/* =============================================================================
 *  4. PASOS DE LA MÁQUINA DE ESTADOS
 * =============================================================================*/

/*
 * PROBE: lee el registro Config. Si el ADC confirma su dirección, está
 * presente (tras un encendido vale 0x8583, pero puede tener otro valor si el
 * ESP32 se reinició sin cortar la alimentación del ADC, así que no se exige).
 */
static ads1115_status_t s_step_probe(ads1115_dev_t *dev)
{
    if (!daq_i2c_is_free(dev->bus))
    {
        return ADS1115_BUSY;
    }

    uint16_t cfg = 0U;
    ads1115_status_t st = s_read_reg(dev, ADS1115_REG_CONFIG, &cfg);
    if (st == ADS1115_ERR_NACK)
    {
        st = ADS1115_ERR_NOT_FOUND;
    }
    if (st != ADS1115_OK)
    {
        return s_fail(dev, st);
    }
    dev->state = ADS1115_STATE_IDLE;
    return ADS1115_OK;
}

/*
 * TRIGGER: escribe la palabra Config con OS = 1 y calcula los dos plazos:
 *   deadline_us   = primera consulta del bit OS (tiempo máximo teórico).
 *   timeout_at_us = plazo máximo: el doble del teórico más 2 ms. Si el bit OS
 *                   sigue en 0 después, el ADC no está convirtiendo bien.
 */
static ads1115_status_t s_step_trigger(ads1115_dev_t *dev)
{
    if (!daq_i2c_is_free(dev->bus))
    {
        return ADS1115_BUSY;
    }

    const ads1115_status_t st = s_write_reg(dev, ADS1115_REG_CONFIG, dev->config_word);
    if (st != ADS1115_OK)
    {
        return s_fail(dev, st);
    }

    const int64_t now_us  = esp_timer_get_time();
    const int64_t conv_us = (int64_t)ads1115_conversion_time_us(dev->data_rate);
    dev->deadline_us   = now_us + conv_us;
    dev->timeout_at_us = now_us + (2 * conv_us) + 2000;
    dev->state         = ADS1115_STATE_CONVERTING;
    return ADS1115_BUSY;
}

/*
 * CONVERTING: antes del plazo sólo se compara el reloj (sin tráfico I²C).
 * Cumplido, una transacción lee Config para ver el bit OS y verificar que la
 * configuración es la pedida; si la conversión terminó, otra lee el resultado.
 */
static ads1115_status_t s_step_converting(ads1115_dev_t *dev)
{
    const int64_t now_us = esp_timer_get_time();
    if (now_us < dev->deadline_us)
    {
        return ADS1115_BUSY;
    }
    if (!daq_i2c_is_free(dev->bus))
    {
        return ADS1115_BUSY;
    }

    uint16_t cfg = 0U;
    ads1115_status_t st = s_read_reg(dev, ADS1115_REG_CONFIG, &cfg);
    if (st != ADS1115_OK)
    {
        return s_fail(dev, st);
    }
    if ((cfg & ADS1115_CFG_VERIFY_MASK) != (dev->config_word & ADS1115_CFG_VERIFY_MASK))
    {
        return s_fail(dev, ADS1115_ERR_DATA);
    }
    if ((cfg & ADS1115_CFG_OS) == 0U)
    {
        /* Aún convirtiendo (oscilador lento): reintentar sin bloquear o abandonar. */
        if (now_us >= dev->timeout_at_us)
        {
            return s_fail(dev, ADS1115_ERR_CONV_TIMEOUT);
        }
        dev->deadline_us = now_us + (int64_t)ADS1115_POLL_INTERVAL_US;
        return ADS1115_BUSY;
    }

    uint16_t raw = 0U;
    st = s_read_reg(dev, ADS1115_REG_CONVERSION, &raw);
    if (st != ADS1115_OK)
    {
        return s_fail(dev, st);
    }

    /*
     * El registro está en complemento a dos: reinterpretado como int16_t da
     * el código N con signo. En modo asimétrico la tensión es positiva, pero
     * el ruido alrededor de 0 V puede dar códigos levemente negativos; se
     * entregan tal cual y la capa de sensores decide qué hacer con ellos.
     */
    const int16_t code = (int16_t)raw;
    dev->result.channel      = dev->channel;
    dev->result.pga          = dev->pga;
    dev->result.code         = code;
    dev->result.voltage_v    = ads1115_code_to_volts(code, dev->pga);
    dev->result.saturated    = (code >= ADS1115_CODE_MAX) || (code <= ADS1115_CODE_MIN);
    dev->result.timestamp_us = esp_timer_get_time();
    dev->state               = ADS1115_STATE_DONE;
    return ADS1115_DONE;
}

/* =============================================================================
 *  5. API - INICIALIZACIÓN, AVANCE Y RESULTADOS
 * =============================================================================*/

ads1115_status_t ads1115_init(ads1115_dev_t *dev, daq_i2c_bus_t *bus, const ads1115_config_t *config)
{
    if ((dev == NULL) || (bus == NULL))
    {
        return ADS1115_ERR_INVALID_ARG;
    }
    if ((dev->state != ADS1115_STATE_UNINIT) || (daq_i2c_get_handle(bus) == NULL))
    {
        return ADS1115_ERR_INVALID_STATE;
    }

    ads1115_config_t cfg = ADS1115_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }
    if ((cfg.address < ADS1115_I2C_ADDR_GND) || (cfg.address > ADS1115_I2C_ADDR_SCL) ||
        (cfg.scl_speed_hz == 0U) || (cfg.scl_speed_hz > ADS1115_I2C_SCL_HZ_MAX) ||
        !s_is_valid_rate(cfg.data_rate))
    {
        return ADS1115_ERR_INVALID_ARG;
    }

    memset(dev, 0, sizeof(*dev));
    dev->bus          = bus;
    dev->data_rate    = cfg.data_rate;
    dev->last_bus_err = ESP_OK;

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = cfg.address,
        .scl_speed_hz    = cfg.scl_speed_hz,
    };
    const ads1115_status_t st = s_map_esp_err(dev, i2c_master_bus_add_device(daq_i2c_get_handle(bus),
                                                                             &dev_cfg, &dev->i2c_dev));
    if (st != ADS1115_OK)
    {
        memset(dev, 0, sizeof(*dev));
        return st;
    }

    dev->state = ADS1115_STATE_PROBE;
    return ADS1115_OK;
}

ads1115_status_t ads1115_deinit(ads1115_dev_t *dev)
{
    if (dev == NULL)
    {
        return ADS1115_ERR_INVALID_ARG;
    }
    if (dev->state == ADS1115_STATE_UNINIT)
    {
        return ADS1115_ERR_INVALID_STATE;
    }

    const ads1115_status_t st = s_map_esp_err(dev, i2c_master_bus_rm_device(dev->i2c_dev));
    memset(dev, 0, sizeof(*dev));
    return st;
}

ads1115_status_t ads1115_tick(ads1115_dev_t *dev)
{
    if (dev == NULL)
    {
        return ADS1115_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case ADS1115_STATE_UNINIT:     return ADS1115_ERR_INVALID_STATE;
        case ADS1115_STATE_IDLE:       return ADS1115_OK;
        case ADS1115_STATE_DONE:       return ADS1115_DONE;
        case ADS1115_STATE_ERROR:      return dev->error;
        case ADS1115_STATE_PROBE:      return s_step_probe(dev);
        case ADS1115_STATE_TRIGGER:    return s_step_trigger(dev);
        case ADS1115_STATE_CONVERTING: return s_step_converting(dev);
        default:                       return s_fail(dev, ADS1115_ERR_INVALID_STATE);
    }
}

ads1115_status_t ads1115_start_conversion(ads1115_dev_t *dev, ads1115_channel_t channel,
                                          ads1115_pga_t pga)
{
    if ((dev == NULL) || !s_is_valid_channel(channel) || !s_is_valid_pga(pga))
    {
        return ADS1115_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case ADS1115_STATE_UNINIT:
            return ADS1115_ERR_INVALID_STATE;

        case ADS1115_STATE_PROBE:
        case ADS1115_STATE_TRIGGER:
        case ADS1115_STATE_CONVERTING:
            return ADS1115_BUSY;

        default:   /* IDLE, DONE o ERROR */
            dev->channel     = channel;
            dev->pga         = pga;
            dev->config_word = ads1115_build_config(channel, pga, dev->data_rate);
            dev->error       = ADS1115_OK;
            dev->state       = ADS1115_STATE_TRIGGER;
            return ADS1115_OK;
    }
}

bool ads1115_is_ready(const ads1115_dev_t *dev)
{
    return (dev != NULL) && (dev->state == ADS1115_STATE_DONE);
}

ads1115_status_t ads1115_get_result(ads1115_dev_t *dev, ads1115_result_t *result)
{
    if ((dev == NULL) || (result == NULL))
    {
        return ADS1115_ERR_INVALID_ARG;
    }

    switch (dev->state)
    {
        case ADS1115_STATE_DONE:
            *result    = dev->result;
            dev->state = ADS1115_STATE_IDLE;
            return ADS1115_OK;

        case ADS1115_STATE_ERROR:
        {
            const ads1115_status_t st = dev->error;
            dev->error = ADS1115_OK;
            dev->state = ADS1115_STATE_IDLE;
            return st;
        }

        case ADS1115_STATE_IDLE:
        case ADS1115_STATE_UNINIT:
            return ADS1115_ERR_INVALID_STATE;

        default:
            return ADS1115_BUSY;
    }
}

ads1115_state_t ads1115_get_state(const ads1115_dev_t *dev)
{
    return (dev != NULL) ? dev->state : ADS1115_STATE_UNINIT;
}

/* =============================================================================
 *  6. UTILIDADES
 * =============================================================================*/

uint16_t ads1115_build_config(ads1115_channel_t channel, ads1115_pga_t pga,
                              ads1115_data_rate_t data_rate)
{
    return (uint16_t)(ADS1115_CFG_OS | ADS1115_CFG_MUX_SINGLE(channel) | ADS1115_CFG_PGA(pga) |
                      ADS1115_CFG_MODE_SINGLE | ADS1115_CFG_DR(data_rate) |
                      ADS1115_CFG_COMP_DISABLE);
}

/* Rangos de escala completa del PGA [TI]; los códigos 5, 6 y 7 valen ±0.256 V. */
float ads1115_fsr_volts(ads1115_pga_t pga)
{
    static const float k_fsr_v[] = { 6.144f, 4.096f, 2.048f, 1.024f, 0.512f, 0.256f };
    return s_is_valid_pga(pga) ? k_fsr_v[pga] : 0.0f;
}

/*
 * LSB = FSR / 2^15 ([ADC] ec. 9): el código es de 16 bit con signo, así que
 * la semiescala positiva tiene 32768 escalones. A ±4.096 V: 125 µV.
 */
float ads1115_lsb_volts(ads1115_pga_t pga)
{
    return ads1115_fsr_volts(pga) * (1.0f / 32768.0f);
}

float ads1115_code_to_volts(int16_t code, ads1115_pga_t pga)
{
    return (float)code * ads1115_lsb_volts(pga);
}

/*
 * t_max = 1.1 / DR (tolerancia ±10 % del oscilador interno) + 25 µs para
 * despertar. A 128 SPS: 7 812.5 µs · 1.1 + 25 = 8 619 µs ([ADC] 4.9).
 * Se redondea hacia arriba para no consultar el bit OS antes de tiempo.
 */
uint32_t ads1115_conversion_time_us(ads1115_data_rate_t data_rate)
{
    static const uint32_t k_sps[] = { 8U, 16U, 32U, 64U, 128U, 250U, 475U, 860U };

    if (!s_is_valid_rate(data_rate))
    {
        return 0U;
    }
    const uint32_t sps = k_sps[data_rate];
    return ((11000000U + (10U * sps) - 1U) / (10U * sps)) + ADS1115_WAKEUP_US;
}

const char *ads1115_status_to_str(ads1115_status_t status)
{
    switch (status)
    {
        case ADS1115_OK:                return "ADS1115_OK";
        case ADS1115_BUSY:              return "ADS1115_BUSY (operacion en curso)";
        case ADS1115_DONE:              return "ADS1115_DONE (conversion lista)";
        case ADS1115_ERR_INVALID_ARG:   return "ADS1115_ERR_INVALID_ARG (argumento no valido)";
        case ADS1115_ERR_INVALID_STATE: return "ADS1115_ERR_INVALID_STATE (estado no valido)";
        case ADS1115_ERR_NOT_FOUND:     return "ADS1115_ERR_NOT_FOUND (ADC no detectado)";
        case ADS1115_ERR_NACK:          return "ADS1115_ERR_NACK (el ADC no respondio)";
        case ADS1115_ERR_BUS_TIMEOUT:   return "ADS1115_ERR_BUS_TIMEOUT (bus I2C bloqueado o sin pull-ups)";
        case ADS1115_ERR_BUS:           return "ADS1115_ERR_BUS (falla del controlador I2C)";
        case ADS1115_ERR_NO_MEM:        return "ADS1115_ERR_NO_MEM (memoria insuficiente)";
        case ADS1115_ERR_CONV_TIMEOUT:  return "ADS1115_ERR_CONV_TIMEOUT (la conversion no termino)";
        case ADS1115_ERR_DATA:          return "ADS1115_ERR_DATA (configuracion leida distinta)";
        default:                        return "ADS1115_ERR_??? (codigo desconocido)";
    }
}

esp_err_t ads1115_get_last_bus_error(const ads1115_dev_t *dev)
{
    return (dev != NULL) ? dev->last_bus_err : ESP_ERR_INVALID_ARG;
}
