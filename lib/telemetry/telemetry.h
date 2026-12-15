/**
 * =============================================================================
 * @file    telemetry.h
 * @brief   Formato de los datos del DAQ: el registro que se guarda en flash y
 *          el CONTRATO de la línea que el ESP32-C3 envía por USB al dashboard
 *          del computador (línea JSON con suma de verificación, y CSV).
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 2.0.0 (2026-12-15) - envío por USB en lugar de MQTT.
 * =============================================================================
 *
 * Por qué un módulo de formato
 * ----------------------------
 * Tres piezas deben "hablar el mismo idioma": el registro binario que se
 * guarda en la memoria interna (data_logger), la línea que viaja por USB y el
 * dashboard del computador (carpeta dashboard/). Si cada una definiera sus
 * campos por su cuenta, cualquier cambio rompería las demás. Aquí se definen
 * UNA vez.
 *
 * Flujo de un dato
 * ----------------
 *                                   cada 5 s
 *   sensores --> telemetry_record_t ---------> telemetry_usb_line() --> USB
 *                        |                                               |
 *                        | cada 5 min                                    v
 *                        +------------> data_logger (flash)      dashboard (PC)
 *
 * =============================================================================
 *  CONTRATO USB (versión de formato 2)
 * =============================================================================
 *
 *  Una medición = una línea de texto, por el mismo USB-Serial-JTAG de la consola
 *  ---------------------------------------------------------------------------
 *   DAQ>{"v":2,"dev":"daq01","n":57,"up":283,"per":5,"t_aire":24.31,
 *        "hr":61.2,"t_sol":21.06,"ph":6.12,"ec":1450,"irr":612.4,"fl":63}*5C
 *   (en una sola línea; aquí se parte sólo por legibilidad)
 *
 *   - "DAQ>"  distingue las mediciones de los mensajes de diagnóstico
 *             (ESP_LOGx), que comparten el mismo puerto y el PC ignora.
 *   - "*5C"   suma de verificación: XOR de todos los bytes entre '>' y '*',
 *             en dos cifras hexadecimales (como en NMEA 0183). Si el PC se
 *             retrasa y se pierden bytes, la línea se descarta en lugar de
 *             mostrar un número equivocado.
 *
 *   Campo   Tipo      Unidad      Significado
 *   v       entero    -           Versión del formato (TELEMETRY_FORMAT_VERSION).
 *   dev     texto     -           Identificador del equipo.
 *   n       entero    -           Número de medición desde el arranque (1, 2...).
 *   up      entero    s           Tiempo de encendido al tomar la medición.
 *   per     entero    s           Periodo de envío: el PC lo usa para saber
 *                                 cuándo los datos dejaron de llegar.
 *   t_aire  real      °C          Temperatura del ambiente (SHT21).
 *   hr      real      %HR         Humedad relativa del ambiente (SHT21).
 *   t_sol   real      °C          Temperatura de la solución (DS18B20), usada
 *                                 para compensar pH y conductividad.
 *   ph      real      pH          pH compensado en temperatura.
 *   ec      real      µS/cm       Conductividad eléctrica referida a 25 °C.
 *   irr     real      W/m²        Irradiancia solar (piranómetro).
 *   fl      entero    -           Banderas (ver TELEMETRY_FLAG_*).
 *   Un valor no válido se envía como null, nunca como un número.
 *   Los sólidos disueltos (TDS) no se envían: son la EC multiplicada por 0.5.
 *   La fecha y la hora las pone el PC al recibir la línea: el ESP32-C3 no
 *   tiene reloj con batería y, sin Wi-Fi, no conoce la hora.
 *
 *  Columnas CSV (para una futura exportación del registro en flash)
 *  ---------------------------------------------------------------------------
 *   seq,fecha_utc,calidad_hora,t_aire_C,hr_pct,t_solucion_C,ph,ec_uS_cm,
 *   tds_ppm,irradiancia_W_m2,banderas
 *   Separador ',' y punto decimal (RFC 4180). En un Excel en español se abre
 *   con Datos > Desde texto/CSV eligiendo coma como separador.
 * =============================================================================
 */

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONSTANTES DEL CONTRATO
 * ===========================================================================*/

/** @brief Versión del formato de la línea USB. Subirla si cambian sus campos. */
#define TELEMETRY_FORMAT_VERSION   (2U)

/** @brief Texto con que empieza toda línea de medición. */
#define TELEMETRY_USB_PREFIX       "DAQ>"

/** @brief Longitud máxima del identificador del equipo (sin el '\0'). */
#define TELEMETRY_DEVICE_ID_MAX    (16U)

/** @brief Tamaño del búfer de una línea USB (ocupa como mucho ~200 caracteres). */
#define TELEMETRY_USB_LINE_SIZE    (288U)

/** @brief Tamaño del búfer de una línea CSV. */
#define TELEMETRY_CSV_LINE_SIZE    (192U)

/** @brief Cabecera del CSV (incluye el fin de línea). */
#define TELEMETRY_CSV_HEADER \
    "seq,fecha_utc,calidad_hora,t_aire_C,hr_pct,t_solucion_C,ph,ec_uS_cm,tds_ppm,irradiancia_W_m2,banderas\r\n"

/* =============================================================================
 *  2. BANDERAS DEL REGISTRO (campo flags / "fl")
 * =============================================================================
 * Bits 0..5: validez de cada medida ('1' = válida). EC y TDS comparten bit
 * porque salen de la misma tensión.
 * Bits 8..9: origen de la temperatura usada para compensar pH y TDS.
 * Bits 10..11: estado del lazo 4-20 mA del piranómetro.
 * Bit 12: el ADS1115 falló en este ciclo.
 * ===========================================================================*/

#define TELEMETRY_FLAG_T_AIRE_OK    (1U << 0)
#define TELEMETRY_FLAG_HR_OK        (1U << 1)
#define TELEMETRY_FLAG_T_SOL_OK     (1U << 2)
#define TELEMETRY_FLAG_PH_OK        (1U << 3)
#define TELEMETRY_FLAG_EC_OK        (1U << 4)
#define TELEMETRY_FLAG_IRR_OK       (1U << 5)

#define TELEMETRY_FLAG_TCOMP_SHIFT  (8U)    /* 0 del ciclo, 1 última conocida, 2 referencia 25 °C */
#define TELEMETRY_FLAG_TCOMP_MASK   (0x3U << TELEMETRY_FLAG_TCOMP_SHIFT)
#define TELEMETRY_FLAG_LOOP_SHIFT   (10U)   /* 0 lazo correcto, 1 abierto, 2 sobre rango     */
#define TELEMETRY_FLAG_LOOP_MASK    (0x3U << TELEMETRY_FLAG_LOOP_SHIFT)
#define TELEMETRY_FLAG_ADC_FAIL     (1U << 12)

/* =============================================================================
 *  3. TIPOS DE DATOS
 * ===========================================================================*/

/**
 * @brief Registro de UNA muestra de 5 minutos, tal como se guarda en flash.
 *
 * Tamaño fijo de 40 bytes (comprobado en tiempo de compilación), sin relleno:
 * los campos de 32 bit quedan alineados a 4 bytes. Se guarda en el orden de
 * bytes nativo del ESP32-C3 (little-endian). El número de secuencia NO va
 * aquí: lo asigna data_logger al almacenar el registro.
 */
typedef struct
{
    uint32_t epoch_s;   /**< Hora UTC (s desde 1970) al tomar la muestra; 0 = sin hora. */
    uint32_t uptime_s;  /**< Segundos desde el arranque al tomar la muestra.           */
    uint16_t boot_id;   /**< Número de arranque del equipo (permite reconstruir la hora). */
    uint16_t flags;     /**< TELEMETRY_FLAG_*.                                         */
    float    t_aire_c;  /**< Temperatura del aire, °C.                                 */
    float    hr_pct;    /**< Humedad relativa, %HR.                                    */
    float    t_sol_c;   /**< Temperatura de la solución, °C.                           */
    float    ph;        /**< pH.                                                       */
    float    ec_us_cm;  /**< Conductividad a 25 °C, µS/cm.                             */
    float    tds_ppm;   /**< TDS, ppm.                                                 */
    float    irr_wm2;   /**< Irradiancia, W/m².                                        */
} telemetry_record_t;

/** @brief Calidad de la marca de tiempo (campo "tq"). */
typedef enum
{
    TELEMETRY_TIME_SYNCED = 0,       /**< Tomada con el reloj ya sincronizado por SNTP.  */
    TELEMETRY_TIME_RECONSTRUCTED,    /**< Calculada después, con el tiempo de encendido. */
    TELEMETRY_TIME_UNKNOWN           /**< Imposible de determinar (ts = null).          */
} telemetry_time_quality_t;

/**
 * @brief Estado del reloj del equipo en el momento de ENVIAR, para resolver
 *        la hora de registros tomados antes de que hubiera hora real.
 *
 * El ESP32-C3 no tiene reloj con batería: tras un arranque no conoce la hora
 * hasta sincronizar por SNTP. Si en ese momento se anota (hora real, tiempo
 * de encendido), cualquier muestra del MISMO arranque se puede fechar:
 *     ts = sync_epoch_s - (sync_uptime_s - uptime_s)
 */
typedef struct
{
    uint16_t boot_id;        /**< Arranque actual.                               */
    bool     synced;         /**< true si ya hubo una sincronización SNTP.        */
    uint32_t sync_epoch_s;   /**< Hora UTC en el instante de la sincronización.   */
    uint32_t sync_uptime_s;  /**< Tiempo de encendido en ese mismo instante.      */
} telemetry_clock_t;

/* =============================================================================
 *  4. API (funciones puras: sin E/S, sin memoria dinámica)
 * ===========================================================================*/

/**
 * @brief Determina la hora UTC de un registro.
 *
 * @param[in]  rec      Registro.
 * @param[in]  clock    Estado del reloj al enviar (puede ser NULL: sólo se
 *                      usaría la hora guardada en el registro).
 * @param[out] epoch_s  Hora UTC resuelta (0 si es desconocida).
 * @return Calidad de la hora obtenida.
 */
telemetry_time_quality_t telemetry_resolve_time(const telemetry_record_t *rec,
                                                const telemetry_clock_t *clock,
                                                uint32_t *epoch_s);

/**
 * @brief Escribe una medición como línea del contrato USB, con prefijo, suma
 *        de verificación y fin de línea.
 *
 * @param[out] buf        Búfer de salida (TELEMETRY_USB_LINE_SIZE recomendado).
 * @param[in]  buf_size   Tamaño del búfer.
 * @param[in]  device_id  Identificador del equipo (1..16 caracteres, sin comillas).
 * @param[in]  number     Número de medición desde el arranque.
 * @param[in]  period_s   Periodo de envío, en segundos.
 * @param[in]  rec        Registro.
 * @return Longitud del texto escrito (sin el '\0'); 0 si algún argumento no
 *         es válido o el texto no cabe (en ese caso no se debe enviar).
 */
size_t telemetry_usb_line(char *buf, size_t buf_size, const char *device_id, uint32_t number,
                          uint32_t period_s, const telemetry_record_t *rec);

/**
 * @brief Escribe UNA línea CSV (con "\r\n") en el formato de TELEMETRY_CSV_HEADER.
 *        Los valores no válidos quedan como celda vacía.
 * @return Longitud escrita; 0 si los argumentos no son válidos o no cabe.
 */
size_t telemetry_csv_line(char *buf, size_t buf_size, uint32_t seq,
                          const telemetry_record_t *rec, const telemetry_clock_t *clock);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
