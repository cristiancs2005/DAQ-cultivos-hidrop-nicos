/**
 * =============================================================================
 * @file    onewire_uart.c
 * @brief   Implementación del maestro 1-Wire no bloqueante sobre UART.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Cómo se traduce una transacción a bytes de UART
 * -----------------------------------------------
 * Cada bit 1-Wire es UNA ranura = UN byte UART a 115200 baudios:
 *     bit a escribir '1' -> 0xFF        bit a escribir '0' -> 0x00
 *     bit a leer         -> 0xFF  (el sensor decide si la línea se queda baja)
 * Los bytes 1-Wire viajan con el bit menos significativo primero, igual que
 * los bits dentro de una trama UART. Ejemplo, orden Skip ROM 0xCC = 1100'1100b:
 *     bits del 0 al 7 : 0 0 1 1 0 0 1 1
 *     bytes UART      : 00 00 FF FF 00 00 FF FF
 *
 * Interpretación de los ecos
 * --------------------------
 *   - Ranura de escritura: el sensor no interviene, así que el eco debe ser
 *     idéntico a lo enviado. Si difiere, la línea no obedece (sin pull-up,
 *     pin mal configurado o colisión): ONEWIRE_ERR_ECHO.
 *   - Ranura de lectura: decide el bit 0 del eco, que la UART muestrea a
 *     1.5 bits del inicio = 13 µs, dentro de los 15 µs en los que el sensor
 *     garantiza su dato. '1' si la línea ya había vuelto a alto.
 *   - Reset (0xF0 a 9600 Bd): los 4 bits bajos los fuerza el maestro a '0';
 *     los 4 altos se muestrean a 573, 677, 781 y 885 µs del inicio, cuando el
 *     sensor (que espera 15-60 µs tras el fin del reset y baja la línea
 *     60-240 µs) ya está o estuvo dando su pulso de presencia:
 *         eco = 0xF0            -> nadie respondió.
 *         bits bajos != 0       -> la línea no bajó cuando debía (ERR_ECHO).
 *         bit 7 = 0             -> la línea seguía baja a 885 µs, más de lo
 *                                  que dura una presencia: cortocircuito.
 *         otro valor            -> presencia correcta.
 *
 * Por qué no se usa espera activa en ningún punto
 * -----------------------------------------------
 * La UART transmite desde su búfer (anillo de 256 bytes del controlador) y
 * recibe los ecos por interrupción. El tick sólo pregunta cuántos ecos hay
 * (uart_get_buffered_data_len) y, para cambiar de velocidad, si el
 * transmisor quedó vacío (uart_wait_tx_done con espera 0, que no bloquea).
 * =============================================================================
 */

#include "onewire_uart.h"

#include <string.h>

#include "esp_timer.h"

/* =============================================================================
 *  1. CONSTANTES PRIVADAS
 * =============================================================================*/

#define OW_RESET_PATTERN    (0xF0U)  /* START + 4 ceros = 521 µs en bajo a 9600 Bd */
#define OW_SLOT_ONE         (0xFFU)  /* escribir '1' o leer                        */
#define OW_SLOT_ZERO        (0x00U)  /* escribir '0'                               */

/* Duración de una trama de 10 bits (START + 8 datos + STOP), redondeada hacia arriba. */
#define OW_RESET_FRAME_US   (1042)   /* 10 / 9600 s   */
#define OW_SLOT_FRAME_US    (87)     /* 10 / 115200 s */

/*
 * Búferes del controlador UART. ESP-IDF exige que el de recepción supere la
 * FIFO del hardware (128 bytes) y que el de transmisión sea 0 o también la
 * supere. Con 256 bytes cabe una transacción completa (hasta 152 ranuras), de
 * modo que uart_write_bytes() sólo copia y retorna, sin esperar a la FIFO.
 */
#define OW_UART_RX_BUF      (256)
#define OW_UART_TX_BUF      (256)
_Static_assert(ONEWIRE_MAX_SLOTS < (size_t)OW_UART_RX_BUF, "Transaccion mayor que el bufer RX");
_Static_assert(ONEWIRE_MAX_SLOTS < (size_t)OW_UART_TX_BUF, "Transaccion mayor que el bufer TX");

/*
 * Umbral de "fin de ráfaga" de la recepción, en tiempos de símbolo. La UART
 * entrega los bytes al búfer del controlador cuando la FIFO se llena o cuando
 * la línea queda inactiva este tiempo. El valor por defecto de ESP-IDF (10
 * símbolos = ~11 ms a 9600 Bd) retrasaría inútilmente el eco del reset.
 */
#define OW_RX_TOUT_SYMBOLS  (1U)

/* =============================================================================
 *  2. AUXILIARES PRIVADAS
 * =============================================================================*/

static onewire_status_t s_fail(onewire_bus_t *bus, onewire_status_t st)
{
    bus->error = st;
    bus->state = ONEWIRE_STATE_ERROR;
    return st;
}

/* true si el transmisor terminó (consulta sin espera: ticks = 0). */
static bool s_tx_idle(const onewire_bus_t *bus)
{
    return uart_wait_tx_done(bus->uart_num, 0) == ESP_OK;
}

/* Cambia de velocidad y descarta bytes viejos (p. ej. ruido) del búfer de recepción. */
static bool s_begin_phase(const onewire_bus_t *bus, uint32_t baud)
{
    return (uart_set_baudrate(bus->uart_num, baud) == ESP_OK) &&
           (uart_flush_input(bus->uart_num) == ESP_OK);
}

/* Ecos disponibles; -1 si el controlador UART falló. */
static int s_rx_available(const onewire_bus_t *bus)
{
    size_t n = 0U;
    if (uart_get_buffered_data_len(bus->uart_num, &n) != ESP_OK)
    {
        return -1;
    }
    return (int)n;
}

/* =============================================================================
 *  3. PASOS DE LA MÁQUINA DE ESTADOS
 * =============================================================================*/

/* RESET_SEND: a 9600 Bd, un único byte 0xF0 genera el pulso de reset. */
static onewire_status_t s_step_reset_send(onewire_bus_t *bus)
{
    if (!s_tx_idle(bus))
    {
        return ONEWIRE_BUSY;   /* no se cambia de velocidad a mitad de una trama */
    }
    if (!s_begin_phase(bus, ONEWIRE_RESET_BAUD))
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }

    const uint8_t pattern = OW_RESET_PATTERN;
    if (uart_write_bytes(bus->uart_num, &pattern, 1U) != 1)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }

    /* Trama + 1 símbolo de inactividad hasta que el eco pasa al búfer + margen. */
    bus->timeout_at_us = esp_timer_get_time() + (2 * OW_RESET_FRAME_US) + ONEWIRE_TIMEOUT_MARGIN_US;
    bus->state         = ONEWIRE_STATE_RESET_WAIT;
    return ONEWIRE_BUSY;
}

/* RESET_WAIT: clasifica el eco del reset (ver tabla en el encabezado del archivo). */
static onewire_status_t s_step_reset_wait(onewire_bus_t *bus)
{
    const int available = s_rx_available(bus);
    if (available < 0)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }
    if (available < 1)
    {
        /* Si la línea está en corto, la UART puede descartar la trama: también acaba aquí. */
        return (esp_timer_get_time() >= bus->timeout_at_us) ? s_fail(bus, ONEWIRE_ERR_TIMEOUT)
                                                            : ONEWIRE_BUSY;
    }

    uint8_t echo = 0U;
    if (uart_read_bytes(bus->uart_num, &echo, 1U, 0) != 1)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }

    if (echo == OW_RESET_PATTERN)
    {
        return s_fail(bus, ONEWIRE_ERR_NO_PRESENCE);
    }
    if ((echo & 0x0FU) != 0U)
    {
        return s_fail(bus, ONEWIRE_ERR_ECHO);
    }
    if ((echo & 0x80U) == 0U)
    {
        return s_fail(bus, ONEWIRE_ERR_SHORT);
    }

    if (bus->slot_count == 0U)
    {
        bus->state = ONEWIRE_STATE_DONE;   /* transacción de sólo reset: ¿hay alguien? */
        return ONEWIRE_DONE;
    }
    bus->state = ONEWIRE_STATE_DATA_SEND;
    return ONEWIRE_BUSY;
}

/* DATA_SEND: a 115200 Bd, todas las ranuras de una vez (el hardware las temporiza). */
static onewire_status_t s_step_data_send(onewire_bus_t *bus)
{
    if (!s_tx_idle(bus))
    {
        return ONEWIRE_BUSY;
    }
    if (!s_begin_phase(bus, ONEWIRE_DATA_BAUD))
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }
    if (uart_write_bytes(bus->uart_num, bus->slots, bus->slot_count) != (int)bus->slot_count)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }

    bus->timeout_at_us = esp_timer_get_time() +
                         ((int64_t)bus->slot_count * OW_SLOT_FRAME_US) +
                         (2 * OW_SLOT_FRAME_US) + ONEWIRE_TIMEOUT_MARGIN_US;
    bus->state = ONEWIRE_STATE_DATA_WAIT;
    return ONEWIRE_BUSY;
}

/* DATA_WAIT: con todos los ecos recibidos, verifica escrituras y decodifica lecturas. */
static onewire_status_t s_step_data_wait(onewire_bus_t *bus)
{
    const int available = s_rx_available(bus);
    if (available < 0)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }
    if ((size_t)available < bus->slot_count)
    {
        return (esp_timer_get_time() >= bus->timeout_at_us) ? s_fail(bus, ONEWIRE_ERR_TIMEOUT)
                                                            : ONEWIRE_BUSY;
    }

    if (uart_read_bytes(bus->uart_num, bus->echo, (uint32_t)bus->slot_count, 0) !=
        (int)bus->slot_count)
    {
        return s_fail(bus, ONEWIRE_ERR_DRIVER);
    }

    for (size_t i = 0U; i < bus->write_slots; i++)
    {
        if (bus->echo[i] != bus->slots[i])
        {
            return s_fail(bus, ONEWIRE_ERR_ECHO);
        }
    }

    /* Bits leídos: LSB primero, decididos por el bit 0 de cada eco (muestreo a 13 µs). */
    memset(bus->read_data, 0, sizeof(bus->read_data));
    for (size_t k = 0U; k < (bus->read_len * 8U); k++)
    {
        if ((bus->echo[bus->write_slots + k] & 0x01U) != 0U)
        {
            bus->read_data[k / 8U] = (uint8_t)(bus->read_data[k / 8U] | (1U << (k % 8U)));
        }
    }

    bus->state = ONEWIRE_STATE_DONE;
    return ONEWIRE_DONE;
}

/* =============================================================================
 *  4. API
 * =============================================================================*/

onewire_status_t onewire_init(onewire_bus_t *bus, const onewire_config_t *config)
{
    if (bus == NULL)
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }
    if (bus->state != ONEWIRE_STATE_UNINIT)
    {
        return ONEWIRE_ERR_INVALID_STATE;
    }

    onewire_config_t cfg = ONEWIRE_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }
    if (!GPIO_IS_VALID_OUTPUT_GPIO(cfg.gpio) || ((int)cfg.uart_num < 0) ||
        ((int)cfg.uart_num >= (int)UART_NUM_MAX))
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }

    memset(bus, 0, sizeof(*bus));
    bus->uart_num = cfg.uart_num;
    bus->gpio     = cfg.gpio;

    /* 8 bits, sin paridad, 1 bit de STOP: la trama de 10 bits que forma cada ranura. */
    const uart_config_t uart_cfg = {
        .baud_rate  = (int)ONEWIRE_DATA_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_driver_install(cfg.uart_num, OW_UART_RX_BUF, OW_UART_TX_BUF, 0, NULL, 0) != ESP_OK)
    {
        memset(bus, 0, sizeof(*bus));
        return ONEWIRE_ERR_DRIVER;
    }

    /*
     * Pin en drenador abierto con pull-up ANTES de conectarle la UART, como
     * indica ESP-IDF para el modo de un solo hilo (TX y RX en el mismo pin):
     * así el ESP32-C3 nunca fuerza la línea a nivel alto. El nivel de salida
     * se deja en '1' (línea liberada) para no generar un pulso espurio.
     */
    const gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << (uint32_t)cfg.gpio),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    const bool ok = (uart_param_config(cfg.uart_num, &uart_cfg) == ESP_OK) &&
                    (gpio_set_level(cfg.gpio, 1U) == ESP_OK) &&
                    (gpio_config(&io_cfg) == ESP_OK) &&
                    (uart_set_pin(cfg.uart_num, cfg.gpio, cfg.gpio,
                                  UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK) &&
                    (uart_set_rx_timeout(cfg.uart_num, OW_RX_TOUT_SYMBOLS) == ESP_OK);
    if (!ok)
    {
        (void)uart_driver_delete(cfg.uart_num);
        memset(bus, 0, sizeof(*bus));
        return ONEWIRE_ERR_DRIVER;
    }

    bus->state = ONEWIRE_STATE_IDLE;
    return ONEWIRE_OK;
}

onewire_status_t onewire_deinit(onewire_bus_t *bus)
{
    if (bus == NULL)
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }
    if (bus->state == ONEWIRE_STATE_UNINIT)
    {
        return ONEWIRE_ERR_INVALID_STATE;
    }

    const esp_err_t err = uart_driver_delete(bus->uart_num);
    (void)gpio_reset_pin(bus->gpio);
    memset(bus, 0, sizeof(*bus));
    return (err == ESP_OK) ? ONEWIRE_OK : ONEWIRE_ERR_DRIVER;
}

onewire_status_t onewire_start_transaction(onewire_bus_t *bus, bool reset,
                                           const uint8_t *write_data, size_t write_len,
                                           size_t read_len)
{
    if ((bus == NULL) || (write_len > ONEWIRE_MAX_WRITE_BYTES) ||
        (read_len > ONEWIRE_MAX_READ_BYTES) || ((write_len > 0U) && (write_data == NULL)) ||
        (!reset && (write_len == 0U) && (read_len == 0U)))
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }
    if (bus->state == ONEWIRE_STATE_UNINIT)
    {
        return ONEWIRE_ERR_INVALID_STATE;
    }
    if (bus->state != ONEWIRE_STATE_IDLE)
    {
        return ONEWIRE_BUSY;   /* otra transacción en curso o sin recoger */
    }

    /* Expansión de cada bit a su byte de ranura (LSB primero). */
    size_t n = 0U;
    for (size_t i = 0U; i < write_len; i++)
    {
        for (uint32_t bit = 0U; bit < 8U; bit++)
        {
            bus->slots[n++] = (((uint32_t)write_data[i] >> bit) & 1U) ? OW_SLOT_ONE : OW_SLOT_ZERO;
        }
    }
    bus->write_slots = n;
    for (size_t k = 0U; k < (read_len * 8U); k++)
    {
        bus->slots[n++] = OW_SLOT_ONE;
    }

    bus->slot_count = n;
    bus->read_len   = read_len;
    bus->error      = ONEWIRE_OK;
    bus->state      = reset ? ONEWIRE_STATE_RESET_SEND : ONEWIRE_STATE_DATA_SEND;
    return ONEWIRE_OK;
}

onewire_status_t onewire_tick(onewire_bus_t *bus)
{
    if (bus == NULL)
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }

    switch (bus->state)
    {
        case ONEWIRE_STATE_UNINIT:     return ONEWIRE_ERR_INVALID_STATE;
        case ONEWIRE_STATE_IDLE:       return ONEWIRE_OK;
        case ONEWIRE_STATE_DONE:       return ONEWIRE_DONE;
        case ONEWIRE_STATE_ERROR:      return bus->error;
        case ONEWIRE_STATE_RESET_SEND: return s_step_reset_send(bus);
        case ONEWIRE_STATE_RESET_WAIT: return s_step_reset_wait(bus);
        case ONEWIRE_STATE_DATA_SEND:  return s_step_data_send(bus);
        case ONEWIRE_STATE_DATA_WAIT:  return s_step_data_wait(bus);
        default:                       return s_fail(bus, ONEWIRE_ERR_INVALID_STATE);
    }
}

bool onewire_is_ready(const onewire_bus_t *bus)
{
    return (bus != NULL) && (bus->state == ONEWIRE_STATE_DONE);
}

onewire_status_t onewire_get_result(onewire_bus_t *bus, uint8_t *read_data, size_t read_len)
{
    if ((bus == NULL) || ((read_len > 0U) && (read_data == NULL)))
    {
        return ONEWIRE_ERR_INVALID_ARG;
    }

    switch (bus->state)
    {
        case ONEWIRE_STATE_DONE:
            if (read_len != bus->read_len)
            {
                return ONEWIRE_ERR_INVALID_ARG;
            }
            if (read_len > 0U)
            {
                memcpy(read_data, bus->read_data, read_len);
            }
            bus->state = ONEWIRE_STATE_IDLE;
            return ONEWIRE_OK;

        case ONEWIRE_STATE_ERROR:
        {
            const onewire_status_t st = bus->error;
            bus->error = ONEWIRE_OK;
            bus->state = ONEWIRE_STATE_IDLE;
            return st;
        }

        case ONEWIRE_STATE_IDLE:
        case ONEWIRE_STATE_UNINIT:
            return ONEWIRE_ERR_INVALID_STATE;

        default:
            return ONEWIRE_BUSY;
    }
}

onewire_state_t onewire_get_state(const onewire_bus_t *bus)
{
    return (bus != NULL) ? bus->state : ONEWIRE_STATE_UNINIT;
}

/* =============================================================================
 *  5. CRC-8 DALLAS/MAXIM
 * =============================================================================
 * Es el mismo polinomio x^8 + x^5 + x^4 + 1 que el del SHT21, pero calculado
 * con el bit MENOS significativo primero, porque así viajan los bits en 1-Wire.
 * Al invertir el orden de los bits, el polinomio 0x31 se escribe 0x8C. Cada
 * paso equivale al registro de desplazamiento de la nota Maxim AN27:
 *   mezcla = (bit de entrada) XOR (bit 0 del CRC); desplazar a la derecha;
 *   si mezcla = 1, aplicar XOR con 0x8C.
 * Propiedad útil: el CRC de los datos MÁS su propio byte de CRC vale 0.
 * ===========================================================================*/
uint8_t onewire_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0U;

    if (data == NULL)
    {
        return crc;
    }
    for (size_t i = 0U; i < len; i++)
    {
        uint8_t byte = data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            const uint8_t mix = (uint8_t)((crc ^ byte) & 0x01U);
            crc  = (uint8_t)(crc >> 1);
            byte = (uint8_t)(byte >> 1);
            if (mix != 0U)
            {
                crc ^= 0x8CU;
            }
        }
    }
    return crc;
}

const char *onewire_status_to_str(onewire_status_t status)
{
    switch (status)
    {
        case ONEWIRE_OK:                return "ONEWIRE_OK";
        case ONEWIRE_BUSY:              return "ONEWIRE_BUSY (transaccion en curso)";
        case ONEWIRE_DONE:              return "ONEWIRE_DONE (transaccion completa)";
        case ONEWIRE_ERR_INVALID_ARG:   return "ONEWIRE_ERR_INVALID_ARG (argumento no valido)";
        case ONEWIRE_ERR_INVALID_STATE: return "ONEWIRE_ERR_INVALID_STATE (estado no valido)";
        case ONEWIRE_ERR_DRIVER:        return "ONEWIRE_ERR_DRIVER (falla de la UART)";
        case ONEWIRE_ERR_NO_PRESENCE:   return "ONEWIRE_ERR_NO_PRESENCE (ningun sensor respondio)";
        case ONEWIRE_ERR_SHORT:         return "ONEWIRE_ERR_SHORT (linea en corto a GND)";
        case ONEWIRE_ERR_ECHO:          return "ONEWIRE_ERR_ECHO (la linea no sigue lo enviado)";
        case ONEWIRE_ERR_TIMEOUT:       return "ONEWIRE_ERR_TIMEOUT (faltan ecos de la UART)";
        default:                        return "ONEWIRE_ERR_??? (codigo desconocido)";
    }
}
