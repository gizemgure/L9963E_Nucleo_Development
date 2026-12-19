/*
 * "THE BEER-WARE LICENSE" (Revision 69):
 * Squadra Corse firmware team wrote this file. As long as you retain this notice
 * you can do whatever you want with this stuff. If we meet some day, and you 
 * think this stuff is worth it, you can buy us a beer in return.
 * 
 * Authors
 * - Federico Carbone [federico.carbone.sc@gmail.com]
 * - Gizem Gure [gizem.gure.sc@gmail.com]
 */

#include "L9963E.h"

#include <memory.h>
#include <stddef.h>

L9963E_StatusTypeDef L9963E_init(L9963E_HandleTypeDef *handle, L9963E_IfTypeDef interface, uint8_t slave_n) {
#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }

    if (slave_n >= 32) {
        return L9963E_ERROR;
    }
#endif

    handle->slave_n = slave_n;

    return L9963E_DRV_init(&(handle->drv_handle), interface);
}

L9963E_StatusTypeDef L9963E_addressing_procedure(L9963E_HandleTypeDef *handle,
                                                 uint8_t iso_freq_sel,
                                                 uint8_t is_dual_ring,
                                                 uint8_t out_res_tx_iso,
                                                 uint8_t lock_isofreq) {
    L9963E_RegisterUnionTypeDef write_reg;
    L9963E_RegisterUnionTypeDef read_reg;
    L9963E_StatusTypeDef status = L9963E_OK;

    uint32_t tick;
    uint8_t x     = 1;

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif
    tick = L9963E_DRV_GETTICK(&(handle->drv_handle));
    handle->is_dual_ring = is_dual_ring;
    handle->out_res_tx_iso = out_res_tx_iso;


    while (x <= handle->slave_n) {
        write_reg.generic = 0;
        read_reg.generic  = 0;

        //readback, if successful continue, else repeat the same cycle
        if (L9963E_DRV_reg_read(&(handle->drv_handle), x, L9963E_DEV_GEN_CFG_ADDR, &read_reg, 10) == L9963E_OK &&
            read_reg.DEV_GEN_CFG.chip_ID == x) {
            ++x;
            tick = L9963E_DRV_GETTICK(&(handle->drv_handle));
        } else {
            if (L9963E_DRV_GETTICK(&(handle->drv_handle)) - tick >= 100) {
                return L9963E_TIMEOUT;
            }

            status = L9963E_DRV_wakeup(&(handle->drv_handle));

            if (status != L9963E_OK) {
                return status;
            }


            // by default the wakeup procedure needs 2 ms of time (T_WAKEUP)
            L9963E_DRV_DELAY(&(handle->drv_handle), 15);

            //send broadcast command setting the chip_idz
            write_reg.generic                  = L9963E_DEV_GEN_CFG_DEFAULT;
            write_reg.DEV_GEN_CFG.chip_ID      = x;
            write_reg.DEV_GEN_CFG.iso_freq_sel = 0b00;

            write_reg.DEV_GEN_CFG.isotx_en_h = 0b1;


            status = L9963E_DRV_reg_write(
            &(handle->drv_handle),
            L9963E_DEVICE_BROADCAST,
            L9963E_DEV_GEN_CFG_ADDR,
            &write_reg,
            10);

            if (status != L9963E_OK) {
                return status;
            }

        }
    }

    write_reg.generic                    = L9963E_DEV_GEN_CFG_DEFAULT;
    write_reg.DEV_GEN_CFG.isotx_en_h     = 0b1;
    write_reg.DEV_GEN_CFG.out_res_tx_iso = out_res_tx_iso;
    write_reg.DEV_GEN_CFG.iso_freq_sel   = iso_freq_sel;

    if (iso_freq_sel == 0b11)
        L9963E_DRV_ISOFREQ_HIGH(&(handle->drv_handle));
    else
        L9963E_DRV_ISOFREQ_LOW(&(handle->drv_handle));

status = L9963E_DRV_reg_write(
    &(handle->drv_handle),
    L9963E_DEVICE_BROADCAST,
    L9963E_DEV_GEN_CFG_ADDR,
    &write_reg,
    10
);

    if (status != L9963E_OK) {

    L9963E_RegisterUnionTypeDef check_reg;
    check_reg.generic = 0;

    L9963E_StatusTypeDef check_status = L9963E_DRV_reg_read(
        &(handle->drv_handle),
        1,
        L9963E_DEV_GEN_CFG_ADDR,
        &check_reg,
        10
    );

    return status;
}
    write_reg.DEV_GEN_CFG.chip_ID = handle->slave_n;
    write_reg.DEV_GEN_CFG.Farthest_Unit = 0b1;
    if (!handle->is_dual_ring) {
        write_reg.DEV_GEN_CFG.isotx_en_h = 0;
    }

    status = L9963E_DRV_reg_write(
    &(handle->drv_handle),
    handle->slave_n,
    L9963E_DEV_GEN_CFG_ADDR,
    &write_reg,
    10
);

if (status != L9963E_OK) {
    return status;
}

    if (lock_isofreq == 1) {
        write_reg.generic                 = L9963E_BAL_3_DEFAULT;
        write_reg.Bal_3.Lock_isoh_isofreq = 1;

        status = L9963E_DRV_reg_write(
    &(handle->drv_handle),
    L9963E_DEVICE_BROADCAST,
    L9963E_Bal_3_ADDR,
    &write_reg,
    10
);

if (status != L9963E_OK) {
    return status;
}

    }

    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_setCommTimeout(L9963E_HandleTypeDef *handle,
                                           L9963E_CommTimeoutTypeDef commTimeout,
                                           uint8_t device,
                                           uint8_t preserve_reg_value) {
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef fastch_baluv_reg;

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    if (preserve_reg_value && device != L9963E_DEVICE_BROADCAST) {
        errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, L9963E_fastch_baluv_ADDR, &fastch_baluv_reg, 10);

        if (errorcode != L9963E_OK) {
            return errorcode;
        }
    } else {
        fastch_baluv_reg.generic = L9963E_FASTCH_BALUV_DEFAULT;
    }

    fastch_baluv_reg.fastch_baluv.CommTimeout = commTimeout;

    return L9963E_DRV_reg_write(
        &(handle->drv_handle), device, L9963E_fastch_baluv_ADDR, &fastch_baluv_reg, 10);
}

L9963E_StatusTypeDef L9963E_set_enabled_cells(L9963E_HandleTypeDef *handle, uint8_t device, uint16_t cells) {
    L9963E_RegisterUnionTypeDef vcells_en_reg = {0};

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    for(uint8_t i=0; i<14; ++i) {
        if(cells & (1<<i)) {
            switch (i+1)
            {
            case 1:
                vcells_en_reg.VCELLS_EN.VCELL1_EN = 1;
                break;
            case 2:
                vcells_en_reg.VCELLS_EN.VCELL2_EN = 1;
                break;
            case 3:
                vcells_en_reg.VCELLS_EN.VCELL3_EN = 1;
                break;
            case 4:
                vcells_en_reg.VCELLS_EN.VCELL4_EN = 1;
                break;
            case 5:
                vcells_en_reg.VCELLS_EN.VCELL5_EN = 1;
                break;
            case 6:
                vcells_en_reg.VCELLS_EN.VCELL6_EN = 1;
                break;
            case 7:
                vcells_en_reg.VCELLS_EN.VCELL7_EN = 1;
                break;
            case 8:
                vcells_en_reg.VCELLS_EN.VCELL8_EN = 1;
                break;
            case 9:
                vcells_en_reg.VCELLS_EN.VCELL9_EN = 1;
                break;
            case 10:
                vcells_en_reg.VCELLS_EN.VCELL10_EN = 1;
                break;
            case 11:
                vcells_en_reg.VCELLS_EN.VCELL11_EN = 1;
                break;
            case 12:
                vcells_en_reg.VCELLS_EN.VCELL12_EN = 1;
                break;
            case 13:
                vcells_en_reg.VCELLS_EN.VCELL13_EN = 1;
                break;
            case 14:
                vcells_en_reg.VCELLS_EN.VCELL14_EN = 1;
                break;
            default:
                break;
            }
        }
    }

    return L9963E_DRV_reg_write(
        &(handle->drv_handle), device, L9963E_VCELLS_EN_ADDR, &vcells_en_reg, 10);
}

L9963E_StatusTypeDef L9963E_configure_slave(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    const L9963E_SlaveConfigTypeDef *config)
{
    L9963E_StatusTypeDef e;
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL || config == NULL ||
        device == L9963E_DEVICE_BROADCAST ||
        device >= 32)
    {
        return L9963E_ERROR;
    }

    /* Validate configuration values */
    if (config->gpio7_wup_en > 1 ||
        config->gpio3_config > 3 ||
        config->gpio4_config > 3 ||
        config->gpio5_config > 3 ||
        config->gpio6_config > 3 ||
        config->gpio7_config > 3 ||
        config->gpio8_config > 3 ||
        config->gpio9_config > 3 ||
        config->enable_vref > 1 ||
        config->comm_timeout < _32MS ||
        config->comm_timeout > _2048MS ||
        (config->enabled_cells & 0xC000U))
    {
        return L9963E_ERROR;
    }

    /* 1. Configure GPIO pins */
    reg.generic = L9963E_GPIO9_3_CONF_DEFAULT;

    reg.GPIO9_3_CONF.GPIO7_WUP_EN = config->gpio7_wup_en;

    reg.GPIO9_3_CONF.GPIO3_CONFIG = config->gpio3_config;
    reg.GPIO9_3_CONF.GPIO4_CONFIG = config->gpio4_config;
    reg.GPIO9_3_CONF.GPIO5_CONFIG = config->gpio5_config;
    reg.GPIO9_3_CONF.GPIO6_CONFIG = config->gpio6_config;
    reg.GPIO9_3_CONF.GPIO7_CONFIG = config->gpio7_config;
    reg.GPIO9_3_CONF.GPIO8_CONFIG = config->gpio8_config;
    reg.GPIO9_3_CONF.GPIO9_CONFIG = config->gpio9_config;

    e = L9963E_DRV_reg_write(
        &(handle->drv_handle),
        L9963E_DEVICE_BROADCAST,
        L9963E_GPIO9_3_CONF_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;

    /* 2. Configure cell voltage thresholds */
    reg.generic = L9963E_VCELL_THRESH_UV_OV_DEFAULT;

    reg.VCELL_THRESH_UV_OV.threshVcellUV =
        config->vcell_uv_threshold;

    reg.VCELL_THRESH_UV_OV.threshVcellOV =
        config->vcell_ov_threshold;

    e = L9963E_DRV_reg_write(
        &(handle->drv_handle),
        L9963E_DEVICE_BROADCAST,
        L9963E_VCELL_THRESH_UV_OV_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;

    /* 3. Configure battery voltage threshold */
    reg.generic = L9963E_VBATT_SUM_TH_DEFAULT;

    reg.VBATT_SUM_TH.VBATT_SUM_UV_TH =
        config->vbatt_sum_uv_threshold;

    reg.VBATT_SUM_TH.VBATT_SUM_OV_TH =
        config->vbatt_sum_ov_threshold;

    e = L9963E_DRV_reg_write(
        &(handle->drv_handle),
        L9963E_DEVICE_BROADCAST,
        L9963E_VBATT_SUM_TH_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;

    /* 4. Verify GPIO configuration */
    reg.generic = 0;

    e = L9963E_DRV_reg_read(
        &(handle->drv_handle),
        device,
        L9963E_GPIO9_3_CONF_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;

    if (reg.GPIO9_3_CONF.GPIO7_WUP_EN != config->gpio7_wup_en ||
        reg.GPIO9_3_CONF.GPIO3_CONFIG != config->gpio3_config ||
        reg.GPIO9_3_CONF.GPIO4_CONFIG != config->gpio4_config ||
        reg.GPIO9_3_CONF.GPIO5_CONFIG != config->gpio5_config ||
        reg.GPIO9_3_CONF.GPIO6_CONFIG != config->gpio6_config ||
        reg.GPIO9_3_CONF.GPIO7_CONFIG != config->gpio7_config ||
        reg.GPIO9_3_CONF.GPIO8_CONFIG != config->gpio8_config ||
        reg.GPIO9_3_CONF.GPIO9_CONFIG != config->gpio9_config)
    {
        return L9963E_ERROR;
    }

    /* 5. Enable reference voltage */
if (config->enable_vref)
{
    e = L9963E_enable_vref(
        handle,
        device,
        1
    );

    if (e != L9963E_OK) return e;
}

/* 6. Configure communication timeout */
e = L9963E_setCommTimeout(
    handle,
    config->comm_timeout,
    device,
    1
);

if (e != L9963E_OK) return e;
    /* 7. Enable selected cell channels */
    return L9963E_set_enabled_cells(
        handle,
        device,
        config->enabled_cells
    );
}

L9963E_StatusTypeDef L9963E_start_conversion(L9963E_HandleTypeDef *handle, uint8_t device, uint8_t adc_filter_soc, uint8_t options) {
    L9963E_RegisterUnionTypeDef adcv_conv_reg = {0};

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    adcv_conv_reg.ADCV_CONV.ADC_FILTER_SOC = adc_filter_soc;

    adcv_conv_reg.ADCV_CONV.SOC = 1;
    adcv_conv_reg.ADCV_CONV.GPIO_CONV = (options & L9963E_GPIO_CONV) != 0;
    adcv_conv_reg.ADCV_CONV.GPIO_TERM_CONV = (options & L9963E_GPIO_TERM_CONV) != 0;
    adcv_conv_reg.ADCV_CONV.BAL_TERM_CONV = (options & L9963E_BAL_TERM_CONV) != 0;
    adcv_conv_reg.ADCV_CONV.CELL_TERM_CONV = (options & L9963E_CELL_TERM_CONV) != 0;

    return L9963E_DRV_reg_write(&(handle->drv_handle), device, L9963E_ADCV_CONV_ADDR, &adcv_conv_reg, 10);
}

L9963E_StatusTypeDef L9963E_poll_conversion(L9963E_HandleTypeDef *handle, uint8_t device, uint8_t *conversion_done) {
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef adcv_conv_reg = {0};

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    if(device == L9963E_DEVICE_BROADCAST) {
        *conversion_done = 0;
        return L9963E_ERROR;
    }

    errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, L9963E_ADCV_CONV_ADDR, &adcv_conv_reg, 10);

    if(errorcode != L9963E_OK)
        return errorcode;

    *conversion_done = !adcv_conv_reg.ADCV_CONV.SOC;
    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_read_cell_voltage(L9963E_HandleTypeDef *handle, uint8_t device, L9963E_CellsTypeDef cell, uint16_t *vcell, uint8_t *data_ready) {
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef vcell_meas_reg = {0};
    L9963E_RegistersAddrTypeDef addr;

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    if(device == L9963E_DEVICE_BROADCAST) {
        *vcell = 0;
        *data_ready = 0;
        return L9963E_ERROR;
    }

    switch (cell)
    {
    case L9963E_CELL1:
        addr = L9963E_Vcell1_ADDR;
        break;
    case L9963E_CELL2:
        addr = L9963E_Vcell2_ADDR;
        break;
    case L9963E_CELL3:
        addr = L9963E_Vcell3_ADDR;
        break;
    case L9963E_CELL4:
        addr = L9963E_Vcell4_ADDR;
        break;
    case L9963E_CELL5:
        addr = L9963E_Vcell5_ADDR;
        break;
    case L9963E_CELL6:
        addr = L9963E_Vcell6_ADDR;
        break;
    case L9963E_CELL7:
        addr = L9963E_Vcell7_ADDR;
        break;
    case L9963E_CELL8:
        addr = L9963E_Vcell8_ADDR;
        break;
    case L9963E_CELL9:
        addr = L9963E_Vcell9_ADDR;
        break;
    case L9963E_CELL10:
        addr = L9963E_Vcell10_ADDR;
        break;
    case L9963E_CELL11:
        addr = L9963E_Vcell11_ADDR;
        break;
    case L9963E_CELL12:
        addr = L9963E_Vcell12_ADDR;
        break;
    case L9963E_CELL13:
        addr = L9963E_Vcell13_ADDR;
        break;
    case L9963E_CELL14:
        addr = L9963E_Vcell14_ADDR;
        break;
    default:
        addr = L9963E_Vcell1_ADDR;
        break;
    }

    errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, addr, &vcell_meas_reg, 10);

    if(errorcode != L9963E_OK)
        return errorcode;
    
    *vcell = vcell_meas_reg.Vcell1.VCell1;
    *data_ready = vcell_meas_reg.Vcell1.d_rdy_Vcell1;

    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_read_cells(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    const L9963E_CellsTypeDef *cell_list,
    uint8_t count,
    uint32_t timeout_ms,
    L9963E_CellVoltageDataTypeDef *data)
{
    L9963E_StatusTypeDef errorcode;
    uint32_t start_tick;
    uint16_t voltage;
    uint8_t ready;

    if (handle == NULL ||
        cell_list == NULL ||
        data == NULL ||
        count == 0 ||
        count > L9963E_MAX_CELL_CHANNELS ||
        timeout_ms == 0 ||
        device >= 32 ||
        device == L9963E_DEVICE_BROADCAST)
    {
        return L9963E_ERROR;
    }

    /* Validate cell list */
    for (uint8_t i = 0; i < count; i++)
    {
        switch (cell_list[i])
        {
            case L9963E_CELL1:
            case L9963E_CELL2:
            case L9963E_CELL3:
            case L9963E_CELL4:
            case L9963E_CELL5:
            case L9963E_CELL6:
            case L9963E_CELL7:
            case L9963E_CELL8:
            case L9963E_CELL9:
            case L9963E_CELL10:
            case L9963E_CELL11:
            case L9963E_CELL12:
            case L9963E_CELL13:
            case L9963E_CELL14:
                break;

            default:
                return L9963E_ERROR;
        }

        for (uint8_t j = 0; j < i; j++)
        {
            if (cell_list[i] == cell_list[j])
            {
                return L9963E_ERROR;
            }
        }
    }

    memset(data, 0, sizeof(*data));
    data->count = count;

    /* Read selected cell channels */
    for (uint8_t i = 0; i < count; i++)
    {
        start_tick = L9963E_DRV_GETTICK(
            &(handle->drv_handle));

        ready = 0;

        do
        {
            voltage = 0;
            ready = 0;

            errorcode = L9963E_read_cell_voltage(
                handle,
                device,
                cell_list[i],
                &voltage,
                &ready
            );

            if (errorcode != L9963E_OK)
            {
                return errorcode;
            }

            if (ready)
            {
                break;
            }

            if ((L9963E_DRV_GETTICK(
                    &(handle->drv_handle)) - start_tick)
                    >= timeout_ms)
            {
                return L9963E_TIMEOUT;
            }

            L9963E_DRV_DELAY(
                &(handle->drv_handle), 1);

        } while (!ready);

        data->raw[i] = voltage;
        data->ready[i] = 1;
    }

    data->data_ready = 1;

    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_read_batt_voltage(L9963E_HandleTypeDef *handle, uint8_t device, uint16_t *vbatt_monitor, uint32_t *vbatt_sum) {
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef vbattdiv_reg = {0};
    L9963E_RegisterUnionTypeDef vsumbatt_reg = {0};

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    if(device == L9963E_DEVICE_BROADCAST) {
        *vbatt_monitor = 0;
        *vbatt_sum = 0;
        return L9963E_ERROR;
    }

    errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, L9963E_VBATTDIV_ADDR, &vbattdiv_reg, 10);

    if(errorcode != L9963E_OK)
        return errorcode;
    
    errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, L9963E_VSUMBATT_ADDR, &vsumbatt_reg, 10);
    
    *vbatt_monitor = vbattdiv_reg.VBATTDIV.VBATT_DIV;

    if(errorcode != L9963E_OK)
        return errorcode;

    *vbatt_sum = (vsumbatt_reg.VSUMBATT.vsum_batt19_2<<2) | vbattdiv_reg.VBATTDIV.vsum_batt1_0;

    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_read_gpio_voltage(L9963E_HandleTypeDef *handle, uint8_t device, L9963E_GpiosTypeDef gpio, uint16_t *vgpio, uint8_t *data_ready) {
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef vgpio_meas_reg = {0};
    L9963E_RegistersAddrTypeDef addr;

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    switch (gpio)
    {
    case L9963E_GPIO3:
        addr = L9963E_GPIO3_MEAS_ADDR;
        break;
    case L9963E_GPIO4:
        addr = L9963E_GPIO4_MEAS_ADDR;
        break;
    case L9963E_GPIO5:
        addr = L9963E_GPIO5_MEAS_ADDR;
        break;
    case L9963E_GPIO6:
        addr = L9963E_GPIO6_MEAS_ADDR;
        break;
    case L9963E_GPIO7:
        addr = L9963E_GPIO7_MEAS_ADDR;
        break;
    case L9963E_GPIO8:
        addr = L9963E_GPIO8_MEAS_ADDR;
        break;
    case L9963E_GPIO9:
        addr = L9963E_GPIO9_MEAS_ADDR;
        break;
    default:
        addr = L9963E_GPIO3_MEAS_ADDR;
        break;
    }

    if(device == L9963E_DEVICE_BROADCAST) {
        *vgpio = 0;
        *data_ready = 0;
        return L9963E_ERROR;
    }

    errorcode = L9963E_DRV_reg_read(&(handle->drv_handle), device, addr, &vgpio_meas_reg, 10);

    if(errorcode != L9963E_OK)
        return errorcode;
    
    *vgpio = vgpio_meas_reg.GPIO3_MEAS.GPIO3_MEAS;
    *data_ready = vgpio_meas_reg.GPIO3_MEAS.d_rdy_gpio3;

    return L9963E_OK;
}


L9963E_StatusTypeDef L9963E_read_ntc_channels(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    const L9963E_GpiosTypeDef *gpio_list,
    uint8_t count,
    uint32_t timeout_ms,
    L9963E_NTCDataTypeDef *data)
{
    L9963E_StatusTypeDef errorcode;

    uint32_t start_tick;
    uint16_t raw;
    uint8_t ready;

    if (handle == NULL ||
        gpio_list == NULL ||
        data == NULL ||
        count == 0 ||
        count > L9963E_MAX_NTC_CHANNELS ||
        timeout_ms == 0 ||
        device == L9963E_DEVICE_BROADCAST)
    {
        return L9963E_ERROR;
    }

    /* Validate GPIO list */
    for (uint8_t i = 0; i < count; i++)
    {
        switch (gpio_list[i])
        {
            case L9963E_GPIO3:
            case L9963E_GPIO4:
            case L9963E_GPIO5:
            case L9963E_GPIO6:
            case L9963E_GPIO7:
            case L9963E_GPIO8:
            case L9963E_GPIO9:
                break;

            default:
                return L9963E_ERROR;
        }

        for (uint8_t j = 0; j < i; j++)
        {
            if (gpio_list[i] == gpio_list[j])
            {
                return L9963E_ERROR;
            }
        }
    }

    memset(data, 0, sizeof(*data));
    data->count = count;

    /* Read configured GPIO channels */
    for (uint8_t i = 0; i < count; i++)
    {
        start_tick = L9963E_DRV_GETTICK(
            &(handle->drv_handle));

        while (1)
        {
            raw = 0;
            ready = 0;

            errorcode = L9963E_read_gpio_voltage(
                handle,
                device,
                gpio_list[i],
                &raw,
                &ready
            );

            if (errorcode != L9963E_OK)
            {
                return errorcode;
            }

            if (ready)
            {
                break;
            }

            if ((L9963E_DRV_GETTICK(
                    &(handle->drv_handle)) - start_tick)
                    >= timeout_ms)
            {
                return L9963E_TIMEOUT;
            }

            L9963E_DRV_DELAY(
                &(handle->drv_handle), 1);
        }

        data->raw[i] = raw;

        /*
         * Preserve the existing BMS_HV NTC scaling:
         * 89 uV per ADC LSB (absolute measurement mode).
         */
        data->voltage_uV[i] =
            (uint32_t)raw * 89UL;

        data->ready[i] = 1;
    }

    data->data_ready = 1;

    return L9963E_OK;
}


L9963E_StatusTypeDef L9963E_read_die_temperature(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    L9963E_DieTemperatureTypeDef *temperature)
{
    L9963E_StatusTypeDef errorcode;
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL ||
        temperature == NULL ||
        device == L9963E_DEVICE_BROADCAST)
    {
        return L9963E_ERROR;
    }

    temperature->data_ready = 0;

    errorcode = L9963E_DRV_reg_read(
        &(handle->drv_handle),
        device,
        L9963E_TempChip_ADDR,
        &reg,
        10
    );

    if (errorcode != L9963E_OK)
    {
        return errorcode;
    }

    temperature->raw_code =
        (int8_t)(uint8_t)reg.TempChip.TempChip;

    temperature->temperature_C =
        1.3828f * (float)temperature->raw_code
        + 99.733f;

    temperature->overtemperature =
        (uint8_t)reg.TempChip.OTchip;

    temperature->data_ready = 1;

    return L9963E_OK;
}

L9963E_StatusTypeDef L9963E_enable_vref(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    uint8_t preserve_reg_value)
{
    L9963E_StatusTypeDef errorcode = L9963E_OK;
    L9963E_RegisterUnionTypeDef ncycle_prog2_reg;

#if L9963E_DEBUG
    if (handle == NULL) {
        return L9963E_ERROR;
    }
#endif

    if (preserve_reg_value &&
        device != L9963E_DEVICE_BROADCAST) {

        errorcode = L9963E_DRV_reg_read(
            &(handle->drv_handle),
            device,
            L9963E_NCYCLE_PROG_2_ADDR,
            &ncycle_prog2_reg,
            10
        );

        if (errorcode != L9963E_OK) {
            return errorcode;
        }

    } else {
        ncycle_prog2_reg.generic =
            L9963E_NCYCLE_PROG_2_DEFAULT;
    }

    ncycle_prog2_reg.NCYCLE_PROG_2.VTREF_EN = 1;

    return L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_NCYCLE_PROG_2_ADDR,
        &ncycle_prog2_reg,
        10
    );
}

L9963E_StatusTypeDef L9963E_configure_manual_balancing(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    uint16_t cell_mask)
{
    L9963E_StatusTypeDef e;
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL ||
        device == L9963E_DEVICE_BROADCAST ||
        device >= 32 ||
        (cell_mask & 0xC000U))
    {
        return L9963E_ERROR;
    }

    /* 1. Configure manual balancing mode */
    reg.generic = L9963E_BAL_2_DEFAULT;
    reg.Bal_2.Balmode = 1;

    e = L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_Bal_2_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;


    /* 2. Configure balancing for CELL1-CELL6 */
    reg.generic = L9963E_BALCELL6_1ACT_DEFAULT;

    reg.BalCell6_1act.BAL1 = (cell_mask & (1U << 0)) ? 2 : 1;
    reg.BalCell6_1act.BAL2 = (cell_mask & (1U << 1)) ? 2 : 1;
    reg.BalCell6_1act.BAL3 = (cell_mask & (1U << 2)) ? 2 : 1;
    reg.BalCell6_1act.BAL4 = (cell_mask & (1U << 3)) ? 2 : 1;
    reg.BalCell6_1act.BAL5 = (cell_mask & (1U << 4)) ? 2 : 1;
    reg.BalCell6_1act.BAL6 = (cell_mask & (1U << 5)) ? 2 : 1;

    e = L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_BalCell6_1act_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;


    /* 3. Configure balancing for CELL7-CELL14 */
    reg.generic = L9963E_BALCELL14_7ACT_DEFAULT;

    reg.BalCell14_7act.BAL7  = (cell_mask & (1U << 6))  ? 2 : 1;
    reg.BalCell14_7act.BAL8  = (cell_mask & (1U << 7))  ? 2 : 1;
    reg.BalCell14_7act.BAL9  = (cell_mask & (1U << 8))  ? 2 : 1;
    reg.BalCell14_7act.BAL10 = (cell_mask & (1U << 9))  ? 2 : 1;
    reg.BalCell14_7act.BAL11 = (cell_mask & (1U << 10)) ? 2 : 1;
    reg.BalCell14_7act.BAL12 = (cell_mask & (1U << 11)) ? 2 : 1;
    reg.BalCell14_7act.BAL13 = (cell_mask & (1U << 12)) ? 2 : 1;
    reg.BalCell14_7act.BAL14 = (cell_mask & (1U << 13)) ? 2 : 1;

    return L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_BalCell14_7act_ADDR,
        &reg,
        10
    );
}


L9963E_StatusTypeDef L9963E_start_balancing(
    L9963E_HandleTypeDef *handle,
    uint8_t device)
{
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL ||
        device == L9963E_DEVICE_BROADCAST ||
        device >= 32)
    {
        return L9963E_ERROR;
    }

    reg.generic = L9963E_BAL_1_DEFAULT;
    reg.Bal_1.bal_start = 1;
    reg.Bal_1.bal_stop = 0;

    return L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_Bal_1_ADDR,
        &reg,
        10
    );
}


L9963E_StatusTypeDef L9963E_stop_balancing(
    L9963E_HandleTypeDef *handle,
    uint8_t device)
{
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL ||
        device == L9963E_DEVICE_BROADCAST ||
        device >= 32)
    {
        return L9963E_ERROR;
    }

    reg.generic = L9963E_BAL_1_DEFAULT;
    reg.Bal_1.bal_start = 0;
    reg.Bal_1.bal_stop = 1;

    return L9963E_DRV_reg_write(
        &(handle->drv_handle),
        device,
        L9963E_Bal_1_ADDR,
        &reg,
        10
    );
}


L9963E_StatusTypeDef L9963E_get_balancing_status(
    L9963E_HandleTypeDef *handle,
    uint8_t device,
    uint8_t *bal_on,
    uint8_t *eof_bal)
{
    L9963E_StatusTypeDef e;
    L9963E_RegisterUnionTypeDef reg = {0};

    if (handle == NULL ||
        bal_on == NULL ||
        eof_bal == NULL ||
        device == L9963E_DEVICE_BROADCAST ||
        device >= 32)
    {
        return L9963E_ERROR;
    }

    e = L9963E_DRV_reg_read(
        &(handle->drv_handle),
        device,
        L9963E_BalCell6_1act_ADDR,
        &reg,
        10
    );

    if (e != L9963E_OK) return e;

    *bal_on = reg.BalCell6_1act.bal_on;
    *eof_bal = reg.BalCell6_1act.eof_bal;

    return L9963E_OK;
}
