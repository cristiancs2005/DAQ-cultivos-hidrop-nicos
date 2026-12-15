/**
 * =============================================================================
 * @file    data_logger.h
 * @brief   Registro circular en la memoria flash interna (LittleFS) para
 *          "almacenar y reenviar": ninguna muestra se pierde si se cae el
 *          Wi-Fi, el broker o la energía.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @board   PCB DAQ rev. 2.0 con módulo ESP32-C3-WROOM-02-N4 (4 MB de flash)
 * @sdk     ESP-IDF v5.3 o posterior (componente esp_littlefs); también
 *          Arduino-ESP32 v3.2 o posterior.
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * La idea
 * -------
 * Cada muestra se GUARDA PRIMERO en flash y sólo después se envía. Cuando el
 * broker confirma la recepción (PUBACK de MQTT con QoS 1), la aplicación
 * llama a datalog_ack() y el registro queda marcado como entregado. Si no hay
 * conexión, los registros se acumulan y se envían después, del más antiguo
 * al más nuevo.
 *
 *     datalog_append()  -->  [ 1 | 2 | 3 | 4 | 5 | 6 | 7 ]  <-- próximo seq = 8
 *                              ^entregados^  ^ pendientes ^
 *                                        acked_seq = 3
 *     datalog_read(desde 4)  -> registros 4..7  -> se publican por MQTT
 *     PUBACK                 -> datalog_ack(7)  -> acked_seq = 7
 *
 * Organización en la flash
 * ------------------------
 *   /datalog/seg_000000.bin   registros con seq 1..250
 *   /datalog/seg_000001.bin   registros con seq 251..500
 *   ...
 *   /datalog/meta.bin         log_id, acked_seq, perdidos (escritura atómica)
 *
 *   - Cada registro ocupa 8 + payload_size bytes: [seq (4)][datos][CRC-32 (4)].
 *     El CRC cubre seq y datos: un registro dañado se detecta y se omite.
 *   - Direccionamiento DIRECTO: el registro seq está en el segmento
 *     (seq-1) / R y en la posición (seq-1) % R, con R registros por segmento.
 *     Leer un registro cuesta una apertura de archivo y un fseek, nunca una
 *     búsqueda.
 *   - Los segmentos sólo crecen por el final (append). LittleFS confirma cada
 *     escritura de forma atómica al cerrar el archivo: un corte de energía
 *     deja el registro completo o no lo deja, nunca a medias.
 *   - Buffer circular: cuando se supera max_segments se borra el segmento
 *     más antiguo. Los registros de ese segmento que aún no se habían
 *     entregado se cuentan como perdidos (lost_count).
 *
 * Identidad del registro (log_id)
 * -------------------------------
 * Al crear el registro por primera vez se genera un log_id aleatorio de
 * 32 bit. Viaja en cada mensaje, y Node-RED usa (equipo, log_id, seq) como
 * clave única: si alguna vez se borra la flash y seq vuelve a empezar en 1,
 * los registros nuevos no se confunden con los antiguos.
 *
 * Capacidad con la partición "datalog" del proyecto (partitions.csv, 1.1875 MB)
 * ----------------------------------------------------------------------------
 *   Registro de 48 bytes (40 de telemetry_record_t + 8), 250 por segmento
 *   (12 000 bytes = 3 bloques de 4 KB), usando hasta el 80 % de la partición:
 *   81 segmentos = 20 250 registros = ~70 días a una muestra cada 5 min.
 *
 * Tiempo de ejecución y regla de uso (diseño no bloqueante)
 * ---------------------------------------------------------
 * Las funciones son síncronas pero ACOTADAS: no esperan ningún evento
 * externo, sólo hacen la E/S de flash mínima (append de 48 bytes, lectura de
 * hasta un lote, escritura de un archivo de 16 bytes). Lo único costoso es
 * que, al escribir, la flash puede necesitar borrar un sector (decenas de ms)
 * y mientras tanto el ESP32-C3 detiene la caché de la flash. Por eso:
 *   - datalog_append() y datalog_ack() deben llamarse cuando NO haya una
 *     adquisición en curso (p. ej. justo después de cerrar el ciclo de 5 min);
 *   - datalog_init() recorre el directorio una vez al arrancar.
 * El módulo no es apto para usarse desde varias tareas ni desde ISR.
 * =============================================================================
 */

#ifndef DATA_LOGGER_H
#define DATA_LOGGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 *  1. CONFIGURACIÓN Y CONSTANTES PÚBLICAS
 * ===========================================================================*/

/** @brief Punto de montaje del sistema de archivos. */
#define DATALOG_BASE_PATH_DEFAULT       "/datalog"

/**
 * @brief Etiqueta de la partición de datos, tal como figura en partitions.csv
 *        del proyecto. (En la tabla por defecto de Arduino-ESP32 se llama
 *        "spiffs"; LittleFS la usa igual, sólo cambia el nombre.)
 */
#define DATALOG_PARTITION_DEFAULT       "datalog"

/** @brief Tamaño máximo de los datos de un registro, en bytes. */
#define DATALOG_MAX_PAYLOAD             (64U)

/** @brief Bytes que el módulo añade a cada registro (seq + CRC-32). */
#define DATALOG_RECORD_OVERHEAD         (8U)

/** @brief Registros por segmento por defecto (250 x 48 B = 3 bloques de 4 KB). */
#define DATALOG_RECORDS_PER_SEGMENT_DEF (250U)

/** @brief Porcentaje máximo de la partición que ocupan los segmentos. */
#define DATALOG_FILL_LIMIT_PCT          (80U)

/** @brief Longitudes máximas de la ruta de montaje y de la etiqueta. */
#define DATALOG_BASE_PATH_MAX           (15U)
#define DATALOG_LABEL_MAX               (16U)

/* =============================================================================
 *  2. TIPOS DE DATOS
 * ===========================================================================*/

/** @brief Resultado de las operaciones (todas retornan sin esperar eventos). */
typedef enum
{
    DATALOG_OK = 0,             /**< Operación completada.                              */
    DATALOG_ERR_INVALID_ARG,    /**< Puntero NULL o parámetro fuera de rango.           */
    DATALOG_ERR_INVALID_STATE,  /**< Sin inicializar, o ya inicializado.                */
    DATALOG_ERR_MOUNT,          /**< No se pudo montar LittleFS (partición inexistente). */
    DATALOG_ERR_NO_SPACE,       /**< La partición no alcanza ni para dos segmentos.     */
    DATALOG_ERR_IO              /**< Falló una lectura o escritura de archivo.          */
} datalog_status_t;

/** @brief Parámetros de inicialización. Partir de DATALOG_CONFIG_DEFAULT(). */
typedef struct
{
    const char *base_path;           /**< Punto de montaje (≤ 15 caracteres).           */
    const char *partition_label;     /**< Partición de datos (≤ 16 caracteres).         */
    size_t      payload_size;        /**< Bytes de datos por registro (1..64), fijo.    */
    uint32_t    records_per_segment; /**< Registros por archivo (16..4096).             */
    uint32_t    max_segments;        /**< Segmentos retenidos; 0 = calcular según la
                                          partición (DATALOG_FILL_LIMIT_PCT).           */
    bool        format_if_mount_failed; /**< Formatear si la partición no se puede montar
                                          (primer arranque o datos irrecuperables).     */
} datalog_config_t;

/** @brief Configuración por defecto para registros de @p payload bytes. */
#define DATALOG_CONFIG_DEFAULT(payload)                             \
    {                                                               \
        .base_path              = DATALOG_BASE_PATH_DEFAULT,        \
        .partition_label        = DATALOG_PARTITION_DEFAULT,        \
        .payload_size           = (payload),                        \
        .records_per_segment    = DATALOG_RECORDS_PER_SEGMENT_DEF,  \
        .max_segments           = 0U,                               \
        .format_if_mount_failed = true,                             \
    }

/** @brief Estadísticas del registro (para el tópico de estado y el diagnóstico). */
typedef struct
{
    uint32_t log_id;           /**< Identificador del registro.                          */
    uint32_t oldest_seq;       /**< Primer seq aún guardado (0 si está vacío).            */
    uint32_t newest_seq;       /**< Último seq guardado (0 si está vacío).                */
    uint32_t acked_seq;        /**< Último seq confirmado por el broker.                  */
    uint32_t pending;          /**< Registros guardados y aún no confirmados.             */
    uint32_t lost_count;       /**< Registros descartados sin haberse entregado.          */
    uint32_t capacity_records; /**< Registros que caben (max_segments x R).               */
} datalog_stats_t;

/** @brief Descriptor del registro. Campos PRIVADOS; a cero antes de init. */
typedef struct
{
    char     base_path[DATALOG_BASE_PATH_MAX + 1U];  /**< Punto de montaje.             */
    char     label[DATALOG_LABEL_MAX + 1U];          /**< Partición.                    */
    size_t   payload_size;                           /**< Datos por registro.           */
    size_t   record_size;                            /**< payload + 8.                  */
    uint32_t rps;                                    /**< Registros por segmento.       */
    uint32_t max_segments;                           /**< Segmentos retenidos.          */
    uint32_t log_id;                                 /**< Identidad del registro.       */
    uint32_t oldest_seg;                             /**< Índice del segmento más viejo.*/
    uint32_t oldest_seq;                             /**< 0 = registro vacío.           */
    uint32_t next_seq;                               /**< Seq del próximo append.       */
    uint32_t acked_seq;                              /**< Entregados hasta aquí.        */
    uint32_t lost_count;                             /**< Descartados sin entregar.     */
    bool     mounted_here;                           /**< Este módulo montó LittleFS.   */
    bool     initialized;                            /**< Listo para usar.              */
} datalog_t;

/* =============================================================================
 *  3. API
 * ===========================================================================*/

/**
 * @brief Monta LittleFS (si no lo estaba), lee la meta-información y localiza
 *        el segmento más antiguo y el más nuevo para continuar la secuencia.
 *
 * @return DATALOG_OK, DATALOG_ERR_INVALID_ARG, DATALOG_ERR_INVALID_STATE,
 *         DATALOG_ERR_MOUNT, DATALOG_ERR_NO_SPACE o DATALOG_ERR_IO.
 */
datalog_status_t datalog_init(datalog_t *log, const datalog_config_t *config);

/** @brief Desmonta LittleFS si lo montó este módulo y pone el descriptor a cero. */
datalog_status_t datalog_deinit(datalog_t *log);

/**
 * @brief Guarda un registro al final del registro circular.
 *
 * @param[in]  payload  payload_size bytes (p. ej. un telemetry_record_t).
 * @param[out] seq      Número de secuencia asignado (puede ser NULL).
 *
 * @return DATALOG_OK o DATALOG_ERR_IO (el registro NO quedó guardado).
 */
datalog_status_t datalog_append(datalog_t *log, const void *payload, uint32_t *seq);

/**
 * @brief Lee hasta @p max_count registros consecutivos a partir de @p from_seq
 *        (o del más antiguo disponible, si from_seq ya fue descartado).
 *        Omite los registros ausentes o con CRC incorrecto.
 *
 * @param[in]  from_seq   Primer seq deseado (normalmente datalog_next_pending()).
 * @param[in]  max_count  Máximo de registros a leer (p. ej. TELEMETRY_MAX_BATCH).
 * @param[out] payloads   Búfer de max_count x payload_size bytes.
 * @param[out] seqs       Búfer de max_count números de secuencia.
 * @param[out] count      Registros leídos (0 si no hay ninguno desde from_seq).
 *
 * @return DATALOG_OK, DATALOG_ERR_INVALID_ARG o DATALOG_ERR_INVALID_STATE.
 */
datalog_status_t datalog_read(datalog_t *log, uint32_t from_seq, size_t max_count,
                              void *payloads, uint32_t *seqs, size_t *count);

/** @brief Primer seq pendiente de entregar (= newest + 1 si no hay pendientes). */
uint32_t datalog_next_pending(const datalog_t *log);

/**
 * @brief Marca como entregados todos los registros con seq <= @p seq y lo
 *        persiste en flash (escritura atómica de meta.bin).
 *
 * Un seq menor o igual al ya confirmado se ignora (confirmaciones repetidas).
 *
 * @return DATALOG_OK, DATALOG_ERR_INVALID_ARG (seq aún no guardado),
 *         DATALOG_ERR_INVALID_STATE o DATALOG_ERR_IO.
 */
datalog_status_t datalog_ack(datalog_t *log, uint32_t seq);

/** @brief Copia las estadísticas actuales. */
datalog_status_t datalog_get_stats(const datalog_t *log, datalog_stats_t *stats);

/**
 * @brief Borra todos los segmentos y crea un registro nuevo (nuevo log_id,
 *        seq vuelve a 1). Para mantenimiento; los datos no entregados se pierden.
 */
datalog_status_t datalog_clear(datalog_t *log);

/** @brief Texto legible de un resultado (nunca NULL). */
const char *datalog_status_to_str(datalog_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* DATA_LOGGER_H */
