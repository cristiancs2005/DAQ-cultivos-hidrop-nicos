/**
 * =============================================================================
 * @file    onewire_uart.h
 * @brief   Maestro del bus 1-Wire NO BLOQUEANTE implementado con una UART
 *          del ESP32-C3 (técnica de Maxim AN214).
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4
 * @sdk     ESP-IDF v5.3 o posterior (controlador UART); también
 *          Arduino-ESP32 v3.2 o posterior (sin usar Serial1).
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * El problema
 * -----------
 * El protocolo 1-Wire se basa en pulsos de microsegundos: un reset de
 * >= 480 µs en bajo, ranuras de 60-120 µs por bit y una ventana de lectura de
 * 15 µs. Generarlos "a mano" con un GPIO obliga a esperas activas
 * (busy-wait) e incluso a desactivar interrupciones, lo que va contra la
 * regla de diseño del DAQ: ninguna rutina puede bloquear la CPU.
 *
 * La solución: la UART como generador de ranuras
 * ----------------------------------------------
 * Una UART transmite cada byte como: bit de START (bajo) + 8 bits de datos
 * (primero el menos significativo) + bit de STOP (alto). Con TX y RX unidos
 * en la línea 1-Wire (pin en drenador abierto), cada byte enviado es una
 * ranura 1-Wire completa que el HARDWARE temporiza solo, y el byte recibido
 * (el "eco") cuenta lo que realmente hubo en la línea:
 *
 *   Reset y presencia, a 9600 baudios (bit = 104 µs):
 *     se envía 0xF0 -> START + 4 ceros = 521 µs en bajo (>= 480 µs). Los bits
 *     altos quedan libres: si un sensor responde con su pulso de presencia,
 *     baja la línea y el eco deja de ser 0xF0.
 *
 *   Ranuras de bit, a 115200 baudios (bit = 8.68 µs, byte = 86.8 µs):
 *     escribir '1' / leer : se envía 0xFF -> sólo el START va en bajo
 *                           (8.7 µs < 15 µs). Si el sensor transmite un '0'
 *                           mantiene la línea baja y el eco ya no es 0xFF.
 *                           La UART muestrea el primer bit a los 13 µs,
 *                           dentro de la ventana de 15 µs del sensor.
 *     escribir '0'        : se envía 0x00 -> 78 µs en bajo (60-120 µs).
 *
 * Así una transacción completa (reset + órdenes + lectura) se reduce a
 * escribir N bytes en la UART y, más tarde, comprobar que llegaron los N
 * ecos. La CPU sólo interviene para cambiar de velocidad y decodificar.
 *
 * Conexión en la PCB [ESQ-DAQ-100, bloque 1-WIRE COMM]
 * ----------------------------------------------------
 *     Conector J102: 1 GND, 2 DATA -> IO3, 3 +3.3V_ESP
 *     Pull-up R105 = 4.7 kΩ a +3.3V_ESP; C100 = 100 nF de desacoplo.
 *   Se usa la UART1 (la UART0 queda para la consola). TX y RX se asignan al
 *   mismo GPIO por la matriz de E/S, con el pin en drenador abierto: el
 *   ESP32-C3 sólo puede bajar la línea, nunca forzarla a 3.3 V, así que no
 *   hay conflicto eléctrico con el sensor.
 *
 * Funcionamiento NO bloqueante
 * ----------------------------
 *   onewire_start_transaction(reset?, bytes a escribir, bytes a leer)
 *        |
 *        v
 *   RESET_SEND --(9600 Bd, envía 0xF0)--> RESET_WAIT --(eco: ¿presencia?)-->
 *   DATA_SEND --(115200 Bd, envía 8 ranuras por byte)--> DATA_WAIT --(ecos)-->
 *   DONE --onewire_get_result()--> IDLE
 *   Cada onewire_tick() hace como mucho una de esas acciones y retorna.
 *   Duraciones típicas: reset ~2.2 ms; cada byte ~0.7 ms.
 *
 * Límites
 * -------
 *   Hasta ONEWIRE_MAX_WRITE_BYTES escritos y ONEWIRE_MAX_READ_BYTES leídos
 *   por transacción (suficiente para Read ROM y para leer el scratchpad de
 *   9 bytes del DS18B20). Velocidad estándar de 1-Wire (no "overdrive").
 * =============================================================================
 */

#ifndef ONEWIRE_UART_H
#define ONEWIRE_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONFIGURACIÓN Y CONSTANTES PÚBLICAS
 * ===========================================================================*/

/** @brief UART por defecto: UART1 (la UART0 es la consola). */
#define ONEWIRE_UART_PORT_DEFAULT (UART_NUM_1)

/** @brief Línea de datos 1-Wire de la PCB: IO3. */
#define ONEWIRE_GPIO_DEFAULT      (GPIO_NUM_3)

/** @brief Máximo de bytes escritos por transacción. */
#define ONEWIRE_MAX_WRITE_BYTES   (10U)

/** @brief Máximo de bytes leídos por transacción. */
#define ONEWIRE_MAX_READ_BYTES    (9U)

/** @brief Velocidad de la UART para el pulso de reset y la presencia. */
#define ONEWIRE_RESET_BAUD        (9600U)

/** @brief Velocidad de la UART para las ranuras de bit. */
#define ONEWIRE_DATA_BAUD         (115200U)

/**
 * @brief Margen (µs) sobre la duración teórica de cada fase antes de
 *        declarar ONEWIRE_ERR_TIMEOUT (cubre la latencia de la interrupción
 *        de la UART y del planificador).
 */
#ifndef ONEWIRE_TIMEOUT_MARGIN_US
#define ONEWIRE_TIMEOUT_MARGIN_US (5000)
#endif

/* =============================================================================
 *  2. TIPOS DE DATOS PÚBLICOS
 * ===========================================================================*/

/** @brief Estado devuelto por las funciones (retorno inmediato). */
typedef enum
{
    ONEWIRE_OK = 0,              /**< Orden aceptada / nada pendiente.                    */
    ONEWIRE_BUSY,                /**< Transacción en curso (o bus ocupado).               */
    ONEWIRE_DONE,                /**< Transacción completa, datos en get_result().        */
    ONEWIRE_ERR_INVALID_ARG,     /**< Puntero NULL o longitud excesiva.                   */
    ONEWIRE_ERR_INVALID_STATE,   /**< Función no válida en el estado actual.              */
    ONEWIRE_ERR_DRIVER,          /**< Falló la configuración o el uso de la UART.         */
    ONEWIRE_ERR_NO_PRESENCE,     /**< Ningún dispositivo respondió al reset.              */
    ONEWIRE_ERR_SHORT,           /**< La línea quedó en bajo: cortocircuito a GND.        */
    ONEWIRE_ERR_ECHO,            /**< El eco no coincide con lo enviado (línea que no
                                      baja, sin pull-up o colisión en el bus).            */
    ONEWIRE_ERR_TIMEOUT          /**< No llegaron todos los ecos en el plazo previsto.    */
} onewire_status_t;

/** @brief Estados de la máquina interna. */
typedef enum
{
    ONEWIRE_STATE_UNINIT = 0,    /**< Sin inicializar.                                    */
    ONEWIRE_STATE_IDLE,          /**< Bus libre.                                          */
    ONEWIRE_STATE_RESET_SEND,    /**< Pendiente de enviar el pulso de reset.              */
    ONEWIRE_STATE_RESET_WAIT,    /**< Esperando el eco del reset (presencia).             */
    ONEWIRE_STATE_DATA_SEND,     /**< Pendiente de enviar las ranuras de bit.             */
    ONEWIRE_STATE_DATA_WAIT,     /**< Esperando los ecos de las ranuras.                  */
    ONEWIRE_STATE_DONE,          /**< Transacción completa.                               */
    ONEWIRE_STATE_ERROR          /**< La transacción falló.                               */
} onewire_state_t;

/** @brief Parámetros de inicialización. */
typedef struct
{
    uart_port_t uart_num; /**< UART a usar (UART_NUM_1).   */
    gpio_num_t  gpio;     /**< GPIO de la línea 1-Wire.    */
} onewire_config_t;

/** @brief Configuración de la PCB: UART1 sobre IO3. */
#define ONEWIRE_CONFIG_DEFAULT()                  \
    {                                             \
        .uart_num = ONEWIRE_UART_PORT_DEFAULT,    \
        .gpio     = ONEWIRE_GPIO_DEFAULT,         \
    }

/** @brief Número máximo de ranuras (bytes UART) de una transacción. */
#define ONEWIRE_MAX_SLOTS ((ONEWIRE_MAX_WRITE_BYTES + ONEWIRE_MAX_READ_BYTES) * 8U)

/** @brief Descriptor del bus. Campos PRIVADOS; a cero antes de onewire_init(). */
typedef struct
{
    uart_port_t      uart_num;                         /**< UART asignada.                 */
    gpio_num_t       gpio;                             /**< Línea 1-Wire.                  */
    onewire_state_t  state;                            /**< Estado de la máquina.          */
    onewire_status_t error;                            /**< Causa de la falla.             */
    uint8_t          slots[ONEWIRE_MAX_SLOTS];         /**< Byte UART de cada ranura.      */
    uint8_t          echo[ONEWIRE_MAX_SLOTS];          /**< Ecos recibidos.                */
    size_t           write_slots;                      /**< Ranuras de escritura (primero).*/
    size_t           slot_count;                       /**< Total de ranuras.              */
    uint8_t          read_data[ONEWIRE_MAX_READ_BYTES];/**< Bytes leídos del bus.          */
    size_t           read_len;                         /**< Bytes a leer.                  */
    int64_t          timeout_at_us;                    /**< Plazo de la fase en curso.     */
} onewire_bus_t;

/* =============================================================================
 *  3. API
 * ===========================================================================*/

/**
 * @brief Instala el controlador de la UART y prepara el pin (drenador
 *        abierto con pull-up). Sólo configura periféricos: no espera.
 *
 * @return ONEWIRE_OK, ONEWIRE_ERR_INVALID_ARG, ONEWIRE_ERR_INVALID_STATE (ya
 *         iniciado) u ONEWIRE_ERR_DRIVER (UART en uso o pin no válido).
 */
onewire_status_t onewire_init(onewire_bus_t *bus, const onewire_config_t *config);

/** @brief Desinstala el controlador de la UART y libera el pin. */
onewire_status_t onewire_deinit(onewire_bus_t *bus);

/**
 * @brief Programa una transacción. No toca el bus: la ejecuta onewire_tick().
 *
 * Orden en la línea: [reset + presencia] -> bytes de write_data (LSB primero)
 * -> read_len bytes leídos. Cualquiera de las tres partes puede omitirse
 * (p. ej. sólo leer ranuras para consultar si un DS18B20 terminó).
 *
 * @param[in,out] bus         Bus iniciado.
 * @param[in]     reset       true para empezar con pulso de reset.
 * @param[in]     write_data  Bytes a escribir (puede ser NULL si write_len = 0).
 * @param[in]     write_len   0..ONEWIRE_MAX_WRITE_BYTES.
 * @param[in]     read_len    0..ONEWIRE_MAX_READ_BYTES.
 *
 * @return ONEWIRE_OK (aceptada), ONEWIRE_BUSY (hay otra transacción sin
 *         recoger), ONEWIRE_ERR_INVALID_ARG u ONEWIRE_ERR_INVALID_STATE.
 */
onewire_status_t onewire_start_transaction(onewire_bus_t *bus, bool reset,
                                           const uint8_t *write_data, size_t write_len,
                                           size_t read_len);

/**
 * @brief Avanza la transacción un paso; retorna de inmediato.
 *
 * @return ONEWIRE_OK (reposo), ONEWIRE_BUSY, ONEWIRE_DONE (se repite hasta
 *         get_result()) u ONEWIRE_ERR_* (se repite hasta get_result()).
 */
onewire_status_t onewire_tick(onewire_bus_t *bus);

/** @brief true si la transacción terminó bien (estado DONE). */
bool onewire_is_ready(const onewire_bus_t *bus);

/**
 * @brief Entrega los bytes leídos y deja el bus en IDLE.
 *
 * @param[out] read_data  Destino (puede ser NULL si read_len = 0).
 * @param[in]  read_len   Debe coincidir con el pedido en start_transaction().
 *
 * @return ONEWIRE_OK, ONEWIRE_BUSY, ONEWIRE_ERR_* (la transacción falló; el
 *         error queda atendido) u ONEWIRE_ERR_INVALID_STATE/ARG.
 */
onewire_status_t onewire_get_result(onewire_bus_t *bus, uint8_t *read_data, size_t read_len);

/** @brief Estado actual de la máquina (diagnóstico). */
onewire_state_t onewire_get_state(const onewire_bus_t *bus);

/**
 * @brief CRC-8 de Dallas/Maxim usado por la ROM y el scratchpad de los
 *        dispositivos 1-Wire: polinomio x^8 + x^5 + x^4 + 1 procesado con el
 *        bit menos significativo primero (forma reflejada 0x8C), inicio 0x00.
 *        Vector de Maxim AN27: {02 1C B8 01 00 00 00} -> 0xA2.
 *
 * @return CRC; 0x00 si data es NULL.
 */
uint8_t onewire_crc8(const uint8_t *data, size_t len);

/** @brief Texto legible de un estado (nunca NULL). */
const char *onewire_status_to_str(onewire_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* ONEWIRE_UART_H */
