/**
 * =============================================================================
 * @file    daq_i2c.c
 * @brief   Implementación del bus I²C compartido y de las ventanas de silencio.
 * @project DAQ_principal - Sistema de adquisición de datos para cultivo
 *          hidropónico
 * @version 1.0.0 (2026-11-29)
 * =============================================================================
 *
 * La ventana de silencio es sólo una marca de tiempo (quiet_until_us) en la
 * base de esp_timer: un contador de 64 bits en microsegundos desde el
 * arranque que no se desborda en la vida útil del equipo (~292 000 años).
 * Comprobarla cuesta una lectura del temporizador; nunca se espera.
 * =============================================================================
 */

#include "daq_i2c.h"

#include <string.h>

#include "esp_timer.h"

esp_err_t daq_i2c_init(daq_i2c_bus_t *bus, const daq_i2c_config_t *config)
{
    if (bus == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (bus->initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    daq_i2c_config_t cfg = DAQ_I2C_CONFIG_DEFAULT();
    if (config != NULL)
    {
        cfg = *config;
    }

    /*
     * i2c_new_master_bus() asigna el periférico y enruta SDA/SCL por la matriz
     * de GPIO del ESP32-C3 (cualquier pin sirve). trans_queue_depth = 0 deja
     * el bus en modo síncrono: cada transacción retorna cuando el hardware
     * terminó de desplazar sus bits (< 1 ms para las tramas cortas de este
     * proyecto); los tiempos de CONVERSIÓN de los sensores nunca se esperan
     * dentro de una transacción.
     */
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = cfg.port,
        .sda_io_num        = cfg.sda_gpio,
        .scl_io_num        = cfg.scl_gpio,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = DAQ_I2C_GLITCH_IGNORE_CNT,
        .trans_queue_depth = 0,
        .flags.enable_internal_pullup = cfg.enable_internal_pullup ? 1U : 0U,
    };

    memset(bus, 0, sizeof(*bus));
    const esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus->handle);
    if (err != ESP_OK)
    {
        bus->handle = NULL;
        return err;
    }

    bus->owns_handle = true;
    bus->initialized = true;
    return ESP_OK;
}

esp_err_t daq_i2c_attach(daq_i2c_bus_t *bus, i2c_master_bus_handle_t handle)
{
    if ((bus == NULL) || (handle == NULL))
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (bus->initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    memset(bus, 0, sizeof(*bus));
    bus->handle      = handle;
    bus->owns_handle = false;
    bus->initialized = true;
    return ESP_OK;
}

esp_err_t daq_i2c_deinit(daq_i2c_bus_t *bus)
{
    if (bus == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (!bus->initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (bus->owns_handle)
    {
        /* Falla si aún hay dispositivos registrados: el descriptor se conserva
         * intacto para que la aplicación pueda corregir el orden y reintentar. */
        const esp_err_t err = i2c_del_master_bus(bus->handle);
        if (err != ESP_OK)
        {
            return err;
        }
    }

    memset(bus, 0, sizeof(*bus));
    return ESP_OK;
}

i2c_master_bus_handle_t daq_i2c_get_handle(const daq_i2c_bus_t *bus)
{
    return ((bus != NULL) && bus->initialized) ? bus->handle : NULL;
}

bool daq_i2c_is_free(const daq_i2c_bus_t *bus)
{
    if ((bus == NULL) || !bus->initialized)
    {
        return false;
    }
    return esp_timer_get_time() >= bus->quiet_until_us;
}

void daq_i2c_hold_quiet(daq_i2c_bus_t *bus, uint32_t duration_us)
{
    if ((bus == NULL) || !bus->initialized)
    {
        return;
    }

    const int64_t until_us = esp_timer_get_time() + (int64_t)duration_us;
    if (until_us > bus->quiet_until_us)
    {
        bus->quiet_until_us = until_us;
    }
}
