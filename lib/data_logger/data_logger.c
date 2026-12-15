/**
 * =============================================================================
 * @file    data_logger.c
 * @brief   Implementación del registro circular en LittleFS.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * Formato de un registro en flash (record_size = payload_size + 8 bytes)
 * ----------------------------------------------------------------------
 *   offset 0               : seq        (uint32, little-endian)
 *   offset 4               : datos      (payload_size bytes)
 *   offset 4 + payload     : CRC-32     (uint32) de los 4 + payload bytes previos
 * Guardar el seq dentro del registro permite comprobar al leer que el dato
 * hallado en una posición es realmente el esperado (y no un resto de otro).
 *
 * Recuperación al arrancar (datalog_init)
 * ---------------------------------------
 *   1. meta.bin da log_id, acked_seq y la cuenta de perdidos. Si no existe o
 *      su CRC falla, se crea un registro nuevo con otro log_id.
 *   2. Se listan los segmentos: el índice menor es el más antiguo; en el
 *      mayor se mira el tamaño y se valida su último registro:
 *        - tamaño múltiplo exacto y último registro correcto -> se continúa
 *          justo después;
 *        - si no (algo anómalo), se abandona el resto de ese segmento y se
 *          continúa en el siguiente. Los seq saltados nunca existieron, así
 *          que no se pierde ningún dato guardado.
 *
 * CRC-32
 * ------
 * Se usa la rutina de la ROM del ESP32-C3 (esp_rom_crc32_le): es el CRC-32
 * estándar de Ethernet/ZIP (polinomio 0x04C11DB7, forma reflejada), calculado
 * con tablas en ROM, sin ocupar memoria del programa.
 * =============================================================================
 */

#include "data_logger.h"

#include <dirent.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_littlefs.h"
#include "esp_random.h"
#include "esp_rom_crc.h"

/* =============================================================================
 *  1. CONSTANTES PRIVADAS
 * =============================================================================*/

#define DL_META_MAGIC     (0x31474C44U)   /* "DLG1" en ASCII, little-endian */
#define DL_META_VERSION   (1U)
#define DL_META_FILE      "meta.bin"
#define DL_META_TMP_FILE  "meta.tmp"
#define DL_SEG_PREFIX     "seg_"
#define DL_SEG_DIGITS     (6U)
#define DL_SEG_SUFFIX     ".bin"
#define DL_PATH_MAX       (48U)

/*
 * Cálculo de capacidad. LittleFS usa bloques de 4096 bytes (un sector de la
 * flash) y guarda archivos grandes como una lista enlazada de bloques ("CTZ
 * skip-list") cuyos punteros ocupan algunos bytes por bloque. Se toman 4000
 * bytes útiles por bloque, un valor conservador.
 */
#define DL_FLASH_BLOCK    (4096U)
#define DL_BLOCK_USABLE   (4000U)

/* Meta-información persistente (28 bytes). */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t log_id;
    uint32_t acked_seq;
    uint32_t lost_count;
    uint32_t high_seq;    /* último seq asignado al escribir la meta */
    uint32_t crc;         /* CRC-32 de los campos anteriores */
} dl_meta_t;

/* =============================================================================
 *  2. AUXILIARES: DIRECCIONAMIENTO, RUTAS Y CRC
 * =============================================================================*/

static uint32_t s_seg_of(const datalog_t *log, uint32_t seq)
{
    return (seq - 1U) / log->rps;
}

static uint32_t s_slot_of(const datalog_t *log, uint32_t seq)
{
    return (seq - 1U) % log->rps;
}

static uint32_t s_first_seq_of(const datalog_t *log, uint32_t seg)
{
    return (seg * log->rps) + 1U;
}

static void s_seg_path(const datalog_t *log, uint32_t seg, char *path, size_t size)
{
    (void)snprintf(path, size, "%s/" DL_SEG_PREFIX "%06" PRIu32 DL_SEG_SUFFIX, log->base_path, seg);
}

static void s_file_path(const datalog_t *log, const char *name, char *path, size_t size)
{
    (void)snprintf(path, size, "%s/%s", log->base_path, name);
}

static uint32_t s_crc32(const void *data, size_t len)
{
    return esp_rom_crc32_le(0U, (const uint8_t *)data, (uint32_t)len);
}

/* Reconoce "seg_NNNNNN.bin" y extrae el índice. */
static bool s_parse_seg_name(const char *name, uint32_t *seg)
{
    const size_t prefix = sizeof(DL_SEG_PREFIX) - 1U;

    if ((strncmp(name, DL_SEG_PREFIX, prefix) != 0) ||
        (strcmp(name + prefix + DL_SEG_DIGITS, DL_SEG_SUFFIX) != 0))
    {
        return false;
    }

    uint32_t value = 0U;
    for (size_t i = 0U; i < DL_SEG_DIGITS; i++)
    {
        const char c = name[prefix + i];
        if ((c < '0') || (c > '9'))
        {
            return false;
        }
        value = (value * 10U) + (uint32_t)(c - '0');
    }
    *seg = value;
    return true;
}

static uint32_t s_new_log_id(void)
{
    uint32_t id = 0U;
    for (uint32_t tries = 0U; (id == 0U) && (tries < 8U); tries++)
    {
        id = esp_random();   /* generador por hardware del ESP32-C3 */
    }
    return (id != 0U) ? id : 1U;
}

/* =============================================================================
 *  3. META-INFORMACIÓN (escritura atómica)
 * =============================================================================*/

static bool s_read_meta(const datalog_t *log, dl_meta_t *meta)
{
    char path[DL_PATH_MAX];
    s_file_path(log, DL_META_FILE, path, sizeof(path));

    FILE *f = fopen(path, "rb");
    if (f == NULL)
    {
        return false;
    }
    const size_t got = fread(meta, sizeof(*meta), 1U, f);
    (void)fclose(f);

    return (got == 1U) && (meta->magic == DL_META_MAGIC) && (meta->version == DL_META_VERSION) &&
           (meta->crc == s_crc32(meta, offsetof(dl_meta_t, crc)));
}

/*
 * Se escribe un archivo temporal y luego se renombra sobre meta.bin. En
 * LittleFS el renombrado es atómico: tras un corte de energía queda la meta
 * anterior o la nueva, nunca una mezcla. Si el VFS no permitiera reemplazar
 * el destino, se borra y se renombra (queda una ventana mínima sin meta; en
 * ese caso el siguiente arranque crearía un log_id nuevo).
 */
static datalog_status_t s_write_meta(const datalog_t *log)
{
    dl_meta_t meta = {
        .magic      = DL_META_MAGIC,
        .version    = DL_META_VERSION,
        .log_id     = log->log_id,
        .acked_seq  = log->acked_seq,
        .lost_count = log->lost_count,
        .high_seq   = log->next_seq - 1U,
        .crc        = 0U,
    };
    meta.crc = s_crc32(&meta, offsetof(dl_meta_t, crc));

    char tmp[DL_PATH_MAX];
    char dst[DL_PATH_MAX];
    s_file_path(log, DL_META_TMP_FILE, tmp, sizeof(tmp));
    s_file_path(log, DL_META_FILE, dst, sizeof(dst));

    FILE *f = fopen(tmp, "wb");
    if (f == NULL)
    {
        return DATALOG_ERR_IO;
    }
    const size_t written = fwrite(&meta, sizeof(meta), 1U, f);
    const int    closed  = fclose(f);
    if ((written != 1U) || (closed != 0))
    {
        (void)remove(tmp);
        return DATALOG_ERR_IO;
    }

    if (rename(tmp, dst) != 0)
    {
        (void)remove(dst);
        if (rename(tmp, dst) != 0)
        {
            return DATALOG_ERR_IO;
        }
    }
    return DATALOG_OK;
}

/* =============================================================================
 *  4. SEGMENTOS
 * =============================================================================*/

/* Recorre el directorio una vez y obtiene el índice de segmento menor y mayor. */
static datalog_status_t s_scan_segments(const datalog_t *log, bool *any, uint32_t *min_seg,
                                        uint32_t *max_seg)
{
    DIR *dir = opendir(log->base_path);
    if (dir == NULL)
    {
        return DATALOG_ERR_IO;
    }

    *any = false;
    for (struct dirent *e = readdir(dir); e != NULL; e = readdir(dir))
    {
        uint32_t seg = 0U;
        if (!s_parse_seg_name(e->d_name, &seg))
        {
            continue;
        }
        if (!*any || (seg < *min_seg))
        {
            *min_seg = seg;
        }
        if (!*any || (seg > *max_seg))
        {
            *max_seg = seg;
        }
        *any = true;
    }
    (void)closedir(dir);
    return DATALOG_OK;
}

/* Lee y valida el registro de la posición slot de un archivo ya abierto. */
static bool s_read_record(const datalog_t *log, FILE *f, uint32_t slot, uint32_t expected_seq,
                          uint8_t *rec)
{
    const long offset = (long)((size_t)slot * log->record_size);

    if ((fseek(f, offset, SEEK_SET) != 0) || (fread(rec, log->record_size, 1U, f) != 1U))
    {
        return false;
    }

    uint32_t seq = 0U;
    uint32_t crc = 0U;
    memcpy(&seq, rec, sizeof(seq));
    memcpy(&crc, rec + 4U + log->payload_size, sizeof(crc));
    return (seq == expected_seq) && (crc == s_crc32(rec, 4U + log->payload_size));
}

/*
 * Determina el próximo seq a partir del segmento más nuevo: si su tamaño es
 * un múltiplo exacto del registro y el último registro es válido, se continúa
 * a continuación; si no, se abandona el resto del segmento.
 */
static uint32_t s_resume_seq(const datalog_t *log, uint32_t newest_seg)
{
    char path[DL_PATH_MAX];
    s_seg_path(log, newest_seg, path, sizeof(path));

    struct stat st;
    if (stat(path, &st) != 0)
    {
        return s_first_seq_of(log, newest_seg + 1U);
    }

    const size_t   size  = (size_t)st.st_size;
    const uint32_t count = (uint32_t)(size / log->record_size);
    const uint32_t first = s_first_seq_of(log, newest_seg);

    if (((size % log->record_size) != 0U) || (count > log->rps))
    {
        return s_first_seq_of(log, newest_seg + 1U);
    }
    if (count == 0U)
    {
        return first;
    }

    uint8_t rec[DATALOG_MAX_PAYLOAD + DATALOG_RECORD_OVERHEAD];
    FILE   *f  = fopen(path, "rb");
    bool    ok = false;
    if (f != NULL)
    {
        ok = s_read_record(log, f, count - 1U, first + count - 1U, rec);
        (void)fclose(f);
    }
    if (!ok)
    {
        return s_first_seq_of(log, newest_seg + 1U);
    }
    return first + count;   /* si count == rps, es justo el primero del segmento siguiente */
}

/*
 * Antes de abrir el segmento new_seg, borra los más antiguos hasta que el
 * total no supere max_segments. Cuenta como perdidos los registros borrados
 * que aún no se habían entregado.
 */
static datalog_status_t s_make_room(datalog_t *log, uint32_t new_seg)
{
    bool changed = false;

    for (; (log->oldest_seq != 0U) && ((new_seg - log->oldest_seg + 1U) > log->max_segments);
         log->oldest_seg++)
    {
        const uint32_t first = s_first_seq_of(log, log->oldest_seg);
        uint32_t       last  = first + log->rps - 1U;
        if (last >= log->next_seq)
        {
            last = log->next_seq - 1U;
        }
        if (log->acked_seq < last)
        {
            const uint32_t from = (log->acked_seq >= first) ? (log->acked_seq + 1U) : first;
            log->lost_count += (last - from) + 1U;
        }

        char path[DL_PATH_MAX];
        s_seg_path(log, log->oldest_seg, path, sizeof(path));
        (void)remove(path);   /* si ya no existía, no importa */

        log->oldest_seq = s_first_seq_of(log, log->oldest_seg + 1U);
        changed         = true;
    }

    return changed ? s_write_meta(log) : DATALOG_OK;
}

/* =============================================================================
 *  5. API
 * =============================================================================*/

datalog_status_t datalog_init(datalog_t *log, const datalog_config_t *config)
{
    if ((log == NULL) || (config == NULL) || (config->base_path == NULL) ||
        (config->partition_label == NULL))
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }

    const size_t path_len  = strlen(config->base_path);
    const size_t label_len = strlen(config->partition_label);
    if ((path_len < 2U) || (path_len > DATALOG_BASE_PATH_MAX) || (config->base_path[0] != '/') ||
        (label_len == 0U) || (label_len > DATALOG_LABEL_MAX) ||
        (config->payload_size == 0U) || (config->payload_size > DATALOG_MAX_PAYLOAD) ||
        (config->records_per_segment < 16U) || (config->records_per_segment > 4096U))
    {
        return DATALOG_ERR_INVALID_ARG;
    }

    memset(log, 0, sizeof(*log));
    memcpy(log->base_path, config->base_path, path_len + 1U);
    memcpy(log->label, config->partition_label, label_len + 1U);
    log->payload_size = config->payload_size;
    log->record_size  = config->payload_size + DATALOG_RECORD_OVERHEAD;
    log->rps          = config->records_per_segment;

    /* ---- 1. Montaje de LittleFS (si nadie lo montó antes) ---- */
    if (!esp_littlefs_mounted(log->label))
    {
        const esp_vfs_littlefs_conf_t fs_cfg = {
            .base_path              = log->base_path,
            .partition_label        = log->label,
            .format_if_mount_failed = config->format_if_mount_failed ? 1U : 0U,
        };
        if (esp_vfs_littlefs_register(&fs_cfg) != ESP_OK)
        {
            memset(log, 0, sizeof(*log));
            return DATALOG_ERR_MOUNT;
        }
        log->mounted_here = true;
    }

    datalog_status_t st = DATALOG_OK;

    /* ---- 2. Capacidad: cuántos segmentos caben en el 80 % de la partición ---- */
    size_t total = 0U;
    size_t used  = 0U;
    if (esp_littlefs_info(log->label, &total, &used) != ESP_OK)
    {
        st = DATALOG_ERR_MOUNT;
    }
    else
    {
        const size_t seg_bytes      = (size_t)log->rps * log->record_size;
        const size_t blocks_per_seg = (seg_bytes + DL_BLOCK_USABLE - 1U) / DL_BLOCK_USABLE;
        const size_t usable_blocks  = ((total / DL_FLASH_BLOCK) * DATALOG_FILL_LIMIT_PCT) / 100U;
        const size_t fit            = usable_blocks / blocks_per_seg;

        log->max_segments = (uint32_t)fit;
        if ((config->max_segments != 0U) && (config->max_segments < log->max_segments))
        {
            log->max_segments = config->max_segments;
        }
        if (log->max_segments < 2U)
        {
            st = DATALOG_ERR_NO_SPACE;
        }
    }

    /* ---- 3. Meta-información ---- */
    dl_meta_t meta;
    bool      have_meta = false;
    uint32_t  high_seq  = 0U;
    if (st == DATALOG_OK)
    {
        have_meta = s_read_meta(log, &meta);
        if (have_meta)
        {
            log->log_id     = meta.log_id;
            log->acked_seq  = meta.acked_seq;
            log->lost_count = meta.lost_count;
            high_seq        = meta.high_seq;
        }
        else
        {
            log->log_id = s_new_log_id();
        }
    }

    /* ---- 4. Segmentos existentes: dónde empieza y dónde continúa la secuencia ---- */
    if (st == DATALOG_OK)
    {
        bool     any     = false;
        uint32_t min_seg = 0U;
        uint32_t max_seg = 0U;
        st = s_scan_segments(log, &any, &min_seg, &max_seg);

        if ((st == DATALOG_OK) && any)
        {
            log->oldest_seg = min_seg;
            log->oldest_seq = s_first_seq_of(log, min_seg);
            log->next_seq   = s_resume_seq(log, max_seg);
        }
        else if (st == DATALOG_OK)
        {
            /* Sin segmentos: nunca se reutiliza un seq ya asignado. */
            const uint32_t base = (log->acked_seq > high_seq) ? log->acked_seq : high_seq;
            log->next_seq   = base + 1U;
            log->oldest_seq = 0U;
            log->oldest_seg = s_seg_of(log, log->next_seq);
        }

        if (log->acked_seq >= log->next_seq)
        {
            log->acked_seq = log->next_seq - 1U;
        }
    }

    if ((st == DATALOG_OK) && !have_meta)
    {
        st = s_write_meta(log);
    }

    if (st != DATALOG_OK)
    {
        if (log->mounted_here)
        {
            (void)esp_vfs_littlefs_unregister(log->label);
        }
        memset(log, 0, sizeof(*log));
        return st;
    }

    log->initialized = true;
    return DATALOG_OK;
}

datalog_status_t datalog_deinit(datalog_t *log)
{
    if (log == NULL)
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }

    const bool ok = !log->mounted_here || (esp_vfs_littlefs_unregister(log->label) == ESP_OK);
    memset(log, 0, sizeof(*log));
    return ok ? DATALOG_OK : DATALOG_ERR_MOUNT;
}

datalog_status_t datalog_append(datalog_t *log, const void *payload, uint32_t *seq)
{
    if ((log == NULL) || (payload == NULL))
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }

    /*
     * Como mucho dos intentos: si el segmento de destino no tiene el tamaño
     * esperado (situación anómala), se abandona y se escribe en el siguiente.
     */
    for (uint32_t attempt = 0U; attempt < 2U; attempt++)
    {
        const uint32_t s    = log->next_seq;
        const uint32_t seg  = s_seg_of(log, s);
        const uint32_t slot = s_slot_of(log, s);

        if (slot == 0U)
        {
            const datalog_status_t st = s_make_room(log, seg);
            if (st != DATALOG_OK)
            {
                return st;
            }
        }

        char path[DL_PATH_MAX];
        s_seg_path(log, seg, path, sizeof(path));

        /*
         * El archivo debe contener exactamente 'slot' registros completos (0 si
         * aún no existe). Se comprueba ANTES de abrirlo para no crear archivos
         * vacíos en una posición que luego se abandona.
         */
        struct stat info;
        const size_t current = (stat(path, &info) == 0) ? (size_t)info.st_size : 0U;
        if (current != ((size_t)slot * log->record_size))
        {
            log->next_seq = s_first_seq_of(log, seg + 1U);
            continue;
        }

        FILE *f = fopen(path, "ab");
        if (f == NULL)
        {
            return DATALOG_ERR_IO;
        }

        uint8_t rec[DATALOG_MAX_PAYLOAD + DATALOG_RECORD_OVERHEAD];
        memcpy(rec, &s, sizeof(s));
        memcpy(rec + 4U, payload, log->payload_size);
        const uint32_t crc = s_crc32(rec, 4U + log->payload_size);
        memcpy(rec + 4U + log->payload_size, &crc, sizeof(crc));

        /* fclose() confirma la escritura en LittleFS de forma atómica. */
        const size_t written = fwrite(rec, log->record_size, 1U, f);
        const int    closed  = fclose(f);
        if ((written != 1U) || (closed != 0))
        {
            return DATALOG_ERR_IO;
        }

        log->next_seq = s + 1U;
        if (log->oldest_seq == 0U)
        {
            log->oldest_seq = s;
            log->oldest_seg = seg;
        }
        if (seq != NULL)
        {
            *seq = s;
        }
        return DATALOG_OK;
    }
    return DATALOG_ERR_IO;
}

datalog_status_t datalog_read(datalog_t *log, uint32_t from_seq, size_t max_count,
                              void *payloads, uint32_t *seqs, size_t *count)
{
    if ((log == NULL) || (payloads == NULL) || (seqs == NULL) || (count == NULL))
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    *count = 0U;
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }
    if ((log->oldest_seq == 0U) || (max_count == 0U))
    {
        return DATALOG_OK;
    }

    uint8_t  rec[DATALOG_MAX_PAYLOAD + DATALOG_RECORD_OVERHEAD];
    uint8_t *out      = (uint8_t *)payloads;
    FILE    *f        = NULL;
    uint32_t open_seg = UINT32_MAX;
    size_t   n        = 0U;
    uint32_t s        = (from_seq < log->oldest_seq) ? log->oldest_seq : from_seq;

    /*
     * Cada vuelta avanza s al menos en uno (o salta al inicio del segmento
     * siguiente), así que el recorrido está acotado por next_seq.
     */
    for (; (n < max_count) && (s < log->next_seq);)
    {
        const uint32_t seg = s_seg_of(log, s);
        if (seg != open_seg)
        {
            if (f != NULL)
            {
                (void)fclose(f);
            }
            char path[DL_PATH_MAX];
            s_seg_path(log, seg, path, sizeof(path));
            f        = fopen(path, "rb");
            open_seg = seg;
            if (f == NULL)
            {
                s = s_first_seq_of(log, seg + 1U);   /* segmento inexistente */
                continue;
            }
        }

        if (!s_read_record(log, f, s_slot_of(log, s), s, rec))
        {
            /* Más allá del fin del archivo no hay nada: saltar al siguiente segmento.
             * Si el registro existe pero está dañado, sólo se omite ése. */
            long end = -1;
            if (fseek(f, 0, SEEK_END) == 0)
            {
                end = ftell(f);
            }
            const long here = (long)((size_t)s_slot_of(log, s) * log->record_size);
            s = (end <= here) ? s_first_seq_of(log, seg + 1U) : (s + 1U);
            continue;
        }

        memcpy(out + (n * log->payload_size), rec + 4U, log->payload_size);
        seqs[n] = s;
        n++;
        s++;
    }

    if (f != NULL)
    {
        (void)fclose(f);
    }
    *count = n;
    return DATALOG_OK;
}

uint32_t datalog_next_pending(const datalog_t *log)
{
    if ((log == NULL) || !log->initialized)
    {
        return 0U;
    }
    const uint32_t p = log->acked_seq + 1U;
    return ((log->oldest_seq != 0U) && (p < log->oldest_seq)) ? log->oldest_seq : p;
}

datalog_status_t datalog_ack(datalog_t *log, uint32_t seq)
{
    if (log == NULL)
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }
    if (seq <= log->acked_seq)
    {
        return DATALOG_OK;   /* confirmación repetida o atrasada */
    }
    if (seq >= log->next_seq)
    {
        return DATALOG_ERR_INVALID_ARG;   /* no se puede confirmar algo que no existe */
    }

    log->acked_seq = seq;
    return s_write_meta(log);
}

datalog_status_t datalog_get_stats(const datalog_t *log, datalog_stats_t *stats)
{
    if ((log == NULL) || (stats == NULL))
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }

    memset(stats, 0, sizeof(*stats));
    stats->log_id           = log->log_id;
    stats->acked_seq        = log->acked_seq;
    stats->lost_count       = log->lost_count;
    stats->capacity_records = log->max_segments * log->rps;

    if (log->oldest_seq != 0U)
    {
        stats->oldest_seq = log->oldest_seq;
        stats->newest_seq = log->next_seq - 1U;
        const uint32_t first_pending = datalog_next_pending(log);
        stats->pending = (log->next_seq > first_pending) ? (log->next_seq - first_pending) : 0U;
    }
    return DATALOG_OK;
}

datalog_status_t datalog_clear(datalog_t *log)
{
    if (log == NULL)
    {
        return DATALOG_ERR_INVALID_ARG;
    }
    if (!log->initialized)
    {
        return DATALOG_ERR_INVALID_STATE;
    }

    /* Se borra todo archivo de segmento que haya en el directorio. */
    DIR *dir = opendir(log->base_path);
    if (dir == NULL)
    {
        return DATALOG_ERR_IO;
    }
    for (struct dirent *e = readdir(dir); e != NULL; e = readdir(dir))
    {
        uint32_t seg = 0U;
        if (s_parse_seg_name(e->d_name, &seg))
        {
            char path[DL_PATH_MAX];
            s_seg_path(log, seg, path, sizeof(path));
            (void)remove(path);
        }
    }
    (void)closedir(dir);

    log->log_id     = s_new_log_id();
    log->acked_seq  = 0U;
    log->lost_count = 0U;
    log->next_seq   = 1U;
    log->oldest_seq = 0U;
    log->oldest_seg = 0U;
    return s_write_meta(log);
}

const char *datalog_status_to_str(datalog_status_t status)
{
    switch (status)
    {
        case DATALOG_OK:                return "DATALOG_OK";
        case DATALOG_ERR_INVALID_ARG:   return "DATALOG_ERR_INVALID_ARG (argumento no valido)";
        case DATALOG_ERR_INVALID_STATE: return "DATALOG_ERR_INVALID_STATE (estado no valido)";
        case DATALOG_ERR_MOUNT:         return "DATALOG_ERR_MOUNT (no se pudo montar LittleFS)";
        case DATALOG_ERR_NO_SPACE:      return "DATALOG_ERR_NO_SPACE (particion demasiado pequena)";
        case DATALOG_ERR_IO:            return "DATALOG_ERR_IO (fallo de lectura/escritura en flash)";
        default:                        return "DATALOG_ERR_??? (codigo desconocido)";
    }
}
