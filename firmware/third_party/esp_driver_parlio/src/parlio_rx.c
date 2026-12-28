#include "driver/parlio_dock_phase.h"
#include "driver/parlio_tx.h"
#include "driver/parlio_dock_layout.h"
/*
 * SPDX-FileCopyrightText: 2023-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_rom_gpio.h"
#include "hal/dma_types.h"
#include "hal/hal_utils.h"
#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "parlio_priv.h"
#if CONFIG_IDF_TARGET_ESP32P4
#include "hal/axi_dma_ll.h"
#include "hal/cache_ll.h"
#include "hal/gdma_ll.h"
#endif

#define ALIGN_UP(num, align)    (((num) + ((align) - 1)) & ~((align) - 1))

#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
#define PARLIO_MAX_ALIGNED_DMA_BUF_SIZE     DMA_DESCRIPTOR_BUFFER_MAX_SIZE_64B_ALIGNED
#else
#define PARLIO_MAX_ALIGNED_DMA_BUF_SIZE     DMA_DESCRIPTOR_BUFFER_MAX_SIZE_4B_ALIGNED
#endif

#if defined(SOC_GDMA_BUS_AHB) && (SOC_GDMA_TRIG_PERIPH_PARLIO0_BUS == SOC_GDMA_BUS_AHB)
typedef dma_descriptor_align4_t     parlio_dma_desc_t;
#elif defined(SOC_GDMA_BUS_AXI) && (SOC_GDMA_TRIG_PERIPH_PARLIO0_BUS == SOC_GDMA_BUS_AXI)
typedef dma_descriptor_align8_t     parlio_dma_desc_t;
#endif

#define PARLIO_DMA_MEM_ALLOC_CAPS    (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA)

/**
 * @brief Parlio RX transaction
 */
typedef struct {
    parlio_rx_delimiter_handle_t    delimiter;              /*!< Delimiter of this transaction */
    void                            *payload;               /*!< The payload of this transaction, will be mounted to DMA descriptor */
    size_t                          size;                   /*!< The payload size in byte */
    size_t                          recv_bytes;             /*!< The received bytes of this transaction
                                                                 will be reset when all data filled in the infinite transaction */
    struct {
        uint32_t                    infinite : 1;           /*!< Whether this is an infinite transaction */
        uint32_t                    indirect_mount : 1;     /*!< Whether the user payload mount to the descriptor indirectly via an internal DMA buffer */
    } flags;
} parlio_rx_transaction_t;

/**
 * @brief Parlio RX unit resource management
 */
typedef struct parlio_rx_unit_t {
    /* Unit general Resources */
    struct parlio_unit_t            base;                   /*!< base unit */
    parlio_clock_source_t           clk_src;                /*!< clock source of the unit */
    parlio_rx_unit_config_t         cfg;                    /*!< basic configuration of the rx unit */
    volatile bool                   is_enabled;             /*!< State flag that indicates whether the unit is enabled */
    /* Mutex Lock */
    SemaphoreHandle_t               mutex;                  /*!< Mutex lock for concurrence safety,
                                                             *   which should be acquired and released in a same function */

    /* Power Management */
    esp_pm_lock_handle_t            pm_lock;                /*!< power management lock */
#if CONFIG_PM_ENABLE
    char                            pm_lock_name[PARLIO_PM_LOCK_NAME_LEN_MAX]; /*!< pm lock name */
#endif

    /* Transaction Resources */
    QueueHandle_t                   trans_que;              /*!< Static transaction queue handle */
    parlio_rx_transaction_t         curr_trans;             /*!< The current transaction */
    SemaphoreHandle_t               trans_sem;              /*!< Binary semaphore to deliver transaction done signal,
                                                             *   which can be acquired and released between different functions */

    /* DMA Resources */
    int dock_dma_global_group, dock_dma_group, dock_dma_channel;
    uint32_t dock_dma_irq_enable;
    gdma_channel_handle_t           dma_chan;               /*!< DMA channel */
    size_t                          dock_block,dock_nodes;
    bool                            dock_mounted;
    void (*dock_before_start)(void *);
    void *dock_start_context;
    volatile bool dock_dma_stopped;
    bool dock_phase_override,dock_sample_positive,dock_phase_verified;
    size_t                          max_recv_size;          /*!< Maximum receive size for a normal transaction */
    size_t                          desc_num;               /*!< DMA descriptor number */
    size_t                          desc_size;              /*!< DMA descriptors total size */
    parlio_dma_desc_t               **dma_descs;            /*!< DMA descriptor array pointer */
    parlio_dma_desc_t               *curr_desc;             /*!< The pointer of the current descriptor */
    void                            *usr_recv_buf;          /*!< The pointe to the user's receiving buffer */
    /* Infinite transaction specific */
    void                            *dma_buf;               /*!< Additional internal DMA buffer only for infinite transactions */

    /* Callback */
    parlio_rx_event_callbacks_t     cbs;                    /*!< The group of callback function pointers */
    void                            *user_data;             /*!< User data that supposed to be transported to the callback functions */

} parlio_rx_unit_t;

/**
 * @brief Delimiter mode
 */
typedef enum {
    PARLIO_RX_LEVEL_MODE,                                   /*!< Delimit by the level of valid signal */
    PARLIO_RX_PULSE_MODE,                                   /*!< Delimit by the pulse of valid signal */
    PARLIO_RX_SOFT_MODE,                                    /*!< Delimit by the length of received data */
} parlio_rx_delimiter_mode_t;

/**
 * @brief Pralio RX delimiter management
 */
typedef struct parlio_rx_delimiter_t {
    parlio_rx_delimiter_mode_t      mode;                   /*!< Delimiter mode */
    bool                            under_using;            /*!< Whether this delimiter is under using */

    uint32_t                        valid_sig;
    gpio_num_t                      valid_sig_line_id;      /*!< The data line id for the valid signal */
    parlio_sample_edge_t            sample_edge;            /*!< The sampling edge of the data */
    parlio_bit_pack_order_t         bit_pack_order;         /*!< The order to pack the bit on the data line */
    uint32_t                        eof_data_len;           /*!< The length of the data to trigger the eof interrupt */
    uint32_t                        timeout_ticks;          /*!< The ticks of source clock that can trigger hardware timeout */
    struct {
        uint32_t                    active_low_en: 1;          /*!< Whether the transmitting data validate when the valid signal at low level  */
        uint32_t                    start_bit_included: 1;     /*!< Whether data bit is included in the start pulse */
        uint32_t                    end_bit_included: 1;       /*!< Whether data bit is included in the end pulse, only valid when `has_end_pulse` is true */
        uint32_t                    has_end_pulse: 1;          /*!< Whether there's an end pulse to terminate the transaction,
                                                                    if no, the transaction will be terminated by user configured transaction length */
        uint32_t                    pulse_invert: 1;           /*!< Whether to invert the pulse */
    } flags;
} parlio_rx_delimiter_t;

#define PRALIO_RX_MOUNT_SIZE_CALC(total_size, div, align)    ((((total_size) / (align)) / (div)) * (align))

static portMUX_TYPE s_rx_spinlock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;

/* Project-local singleton ownership guard; callers serialize allocation/reset. */
static parlio_dock_counters_t s_dock_counts;
static void IRAM_ATTR dock_count(unsigned index, uint64_t amount)
{
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    s_dock_counts.value[index] += amount;
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);
}
void parlio_rx_dock_get_counters(parlio_dock_counters_t *out)
{
    if (!out) return;
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    *out = s_dock_counts;
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);
}
void parlio_dock_count_group_reset(void) { dock_count(PARLIO_DOCK_GROUP_APB_RESETS, 1); }
static esp_err_t IRAM_ATTR dock_cache_sync(void *address, size_t length, int flags)
{
    const bool from_cache = (flags & ESP_CACHE_MSYNC_FLAG_DIR_C2M) != 0;
    dock_count(from_cache ? PARLIO_DOCK_CACHE_C2M_CALLS : PARLIO_DOCK_CACHE_M2C_CALLS, 1);
    dock_count(from_cache ? PARLIO_DOCK_CACHE_C2M_BYTES : PARLIO_DOCK_CACHE_M2C_BYTES, length);
    esp_err_t result = esp_cache_msync(address, length, flags);
    if (result != ESP_OK) dock_count(PARLIO_DOCK_CACHE_ERRORS, 1);
    return result;
}

bool parlio_rx_dock_layout(parlio_rx_unit_handle_t unit,parlio_rx_dock_layout_t *out) {
    if(!unit || !out)return false;
    *out=(parlio_rx_dock_layout_t){0};out->allocated=unit->desc_num;out->mounted=unit->dock_mounted;out->block_size=unit->dock_block;out->node_count=unit->dock_nodes?unit->dock_nodes:unit->desc_num;
    if(!unit->dock_mounted)return true;
    const unsigned count=unit->dock_block?unit->dock_nodes:unit->desc_num;
    if(count>32)return false;
    if(!out->block_size)out->block_size=unit->dma_descs[0]->dw0.size;
    out->linked=true;out->contiguous=true;
    uintptr_t end=(uintptr_t)unit->dma_descs[0]->buffer;
    for(unsigned i=0;i<count;i++) {
        parlio_dma_desc_t *d=unit->dma_descs[i];out->sizes[i]=d->dw0.size;out->buffers[i]=(uintptr_t)d->buffer;out->next[i]=(uintptr_t)d->next;out->total_bytes+=d->dw0.size;
        if((uintptr_t)d->buffer!=end)out->contiguous=false;
        end=(uintptr_t)d->buffer+d->dw0.size;
        if(d->next!=unit->dma_descs[(i+1)%count])out->linked=false;
    }
    return true;
}

bool parlio_rx_unit_dock_exclusive(parlio_rx_unit_handle_t rx_unit)
{
    if (!rx_unit) return false;
    parlio_group_t *group = rx_unit->base.group;
    bool exclusive = true, found = false;
    portENTER_CRITICAL(&group->spinlock);
    for (unsigned i = 0; i < SOC_PARLIO_TX_UNITS_PER_GROUP; ++i) {
        if (group->tx_units[i]) exclusive = false;
    }
    for (unsigned i = 0; i < SOC_PARLIO_RX_UNITS_PER_GROUP; ++i) {
        if (group->rx_units[i] == &rx_unit->base) found = true;
        else if (group->rx_units[i]) exclusive = false;
    }
    portEXIT_CRITICAL(&group->spinlock);
    return exclusive && found;
}

bool parlio_rx_dock_snapshot(parlio_rx_unit_handle_t rx_unit, parlio_rx_dock_snapshot_t *out)
{
    if (!rx_unit || !out) return false;
    memset(out, 0, sizeof(*out));
#if CONFIG_IDF_TARGET_ESP32P4
    axi_dma_dev_t *hw = AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group);
    const unsigned channel = rx_unit->dock_dma_channel;
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    out->global_group = rx_unit->dock_dma_global_group;out->local_group = rx_unit->dock_dma_group;out->channel = channel;
    out->irq_raw = axi_dma_ll_rx_get_interrupt_status(hw, channel, true);
    out->irq_masked = axi_dma_ll_rx_get_interrupt_status(hw, channel, false);
    out->prefetched_desc = axi_dma_ll_rx_get_prefetched_desc_addr(hw, channel);
    out->prefetched_bf0 = hw->in[channel].conf.in_dscr_bf0.val;out->prefetched_bf1 = hw->in[channel].conf.in_dscr_bf1.val;
    out->fifo_status = hw->in[channel].conf.infifo_status.val;out->channel_state = hw->in[channel].conf.in_state.val;
    out->inlink1 = hw->in[channel].conf.in_link1.val;out->inlink2 = hw->in[channel].conf.in_link2.val;
    out->success_eof_desc = axi_dma_ll_rx_get_success_eof_desc_addr(hw, channel);
    out->error_eof_desc = axi_dma_ll_rx_get_error_eof_desc_addr(hw, channel);
    out->desc_idle = axi_dma_ll_rx_is_desc_fsm_idle(hw, channel);
    out->software_desc = (uint32_t)(uintptr_t)rx_unit->curr_desc;
    for (unsigned i = 0; i < 2 && i < rx_unit->desc_num; ++i) {
        parlio_dma_desc_t *d = rx_unit->dma_descs[i];
        out->desc_address[i] = (uint32_t)(uintptr_t)d;out->desc_owner[i] = d->dw0.owner;
        out->desc_length[i] = d->dw0.length;out->desc_size[i] = d->dw0.size;
        out->desc_next[i] = (uint32_t)(uintptr_t)d->next;out->desc_buffer[i] = (uint32_t)(uintptr_t)d->buffer;
    }
    out->captured = 1;
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);
    return true;
#else
    return false;
#endif
}

bool parlio_rx_dock_snapshot_stopped(parlio_rx_unit_handle_t rx_unit, parlio_rx_dock_snapshot_t *out)
{
    if (!rx_unit || !out || rx_unit->is_enabled) return false;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    for (unsigned i = 0; i < 2 && i < rx_unit->desc_num; ++i) {
        if (dock_cache_sync(rx_unit->dma_descs[i], rx_unit->desc_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) return false;
    }
#endif
    return parlio_rx_dock_snapshot(rx_unit, out);
}

bool parlio_rx_dock_irq_pending(parlio_rx_unit_handle_t rx_unit)
{
#if CONFIG_IDF_TARGET_ESP32P4
    if (!rx_unit) return false;
    return axi_dma_ll_rx_get_interrupt_status(AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group), rx_unit->dock_dma_channel, false) != 0;
#else
    return false;
#endif
}

esp_err_t parlio_rx_unit_dock_input_inversion(parlio_rx_unit_handle_t unit,bool inverted){(void)unit;(void)inverted;return ESP_ERR_NOT_SUPPORTED;}
esp_err_t parlio_rx_unit_dock_sample_edge(parlio_rx_unit_handle_t unit,parlio_sample_edge_t edge){
    if(!unit || unit->is_enabled || !unit->cfg.flags.free_clk || !parlio_rx_unit_dock_exclusive(unit) || (edge!=PARLIO_SAMPLE_EDGE_NEG && edge!=PARLIO_SAMPLE_EDGE_POS))return ESP_ERR_INVALID_STATE;
    unit->dock_phase_override=true;unit->dock_sample_positive=edge==PARLIO_SAMPLE_EDGE_POS;unit->dock_phase_verified=false;return ESP_OK;
}
bool parlio_rx_unit_dock_phase_verified(parlio_rx_unit_handle_t unit){return unit && unit->dock_phase_verified;}
static void IRAM_ATTR parlio_rx_dock_reset_dma(parlio_rx_unit_handle_t rx_unit)
{
    if (!rx_unit->cfg.flags.free_clk) return;
    /* Peripheral clock is stopped. Mask only this owned RX channel; mounting
       below performs cache maintenance outside a CPU critical section. */
#if CONFIG_IDF_TARGET_ESP32P4
    axi_dma_dev_t *hw = AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group);
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    rx_unit->dock_dma_irq_enable = hw->in[rx_unit->dock_dma_channel].intr.ena.val;
    axi_dma_ll_rx_enable_interrupt(hw, rx_unit->dock_dma_channel, UINT32_MAX, false);
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);
#endif
    dock_count(PARLIO_DOCK_GDMA_RESET_CALLS, 1);
    gdma_reset(rx_unit->dma_chan);
#if CONFIG_IDF_TARGET_ESP32P4
    axi_dma_ll_rx_clear_interrupt_status(hw, rx_unit->dock_dma_channel, UINT32_MAX);
#endif
}

static void IRAM_ATTR parlio_rx_dock_reset_done(parlio_rx_unit_handle_t rx_unit)
{
#if CONFIG_IDF_TARGET_ESP32P4
    if (!rx_unit->cfg.flags.free_clk) return;
    axi_dma_dev_t *hw = AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group);
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    hw->in[rx_unit->dock_dma_channel].intr.ena.val = rx_unit->dock_dma_irq_enable;
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);
#endif
}

size_t parlio_rx_mount_transaction_buffer(parlio_rx_unit_handle_t rx_unit, parlio_rx_transaction_t *trans)
{
    dock_count(PARLIO_DOCK_DESCRIPTOR_MOUNTS, 1);
    parlio_dma_desc_t **p_desc = rx_unit->dma_descs;
    /* Update the current transaction to the next one, and declare the delimiter is under using of the rx unit */
    memcpy(&rx_unit->curr_trans, trans, sizeof(parlio_rx_transaction_t));
    dock_count(PARLIO_DOCK_COPY_BYTES, sizeof(parlio_rx_transaction_t));
    portENTER_CRITICAL_SAFE(&s_rx_spinlock);
    if (trans->delimiter) {
        trans->delimiter->under_using = true;
    }
    portEXIT_CRITICAL_SAFE(&s_rx_spinlock);

    uint32_t desc_num = trans->size / PARLIO_MAX_ALIGNED_DMA_BUF_SIZE;
    uint32_t remain_num = trans->size % PARLIO_MAX_ALIGNED_DMA_BUF_SIZE;
    /* If there are still data remained, need one more descriptor */
    desc_num += remain_num ? 1 : 0;
    if (trans->flags.infinite && desc_num < 2) {
        /* At least 2 descriptors needed */
        desc_num = 2;
    }
    if (rx_unit->dock_block) { desc_num=rx_unit->dock_nodes; }
    size_t mount_size = 0;
    size_t offset = 0;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    uint32_t alignment = rx_unit->base.group->dma_align;
#else
    uint32_t alignment = 4;
#endif
    /* Loop the descriptors to assign the data */
    for (int i = 0; i < desc_num; i++) {
        size_t rest_size = trans->size - offset;

        if (rest_size >= 2 * PARLIO_MAX_ALIGNED_DMA_BUF_SIZE) {
            mount_size = PRALIO_RX_MOUNT_SIZE_CALC(trans->size, desc_num, alignment);
        } else if (rest_size <= PARLIO_MAX_ALIGNED_DMA_BUF_SIZE) {
            mount_size = (desc_num == 2) && (i == 0) ? PRALIO_RX_MOUNT_SIZE_CALC(rest_size, 2, alignment) : rest_size;
        } else {
            mount_size = PRALIO_RX_MOUNT_SIZE_CALC(rest_size, 2, alignment);
        }
        if (rx_unit->dock_block) { mount_size=rx_unit->dock_block; }
        p_desc[i]->buffer = (void *)((uint8_t *)trans->payload + offset);
        p_desc[i]->dw0.size = mount_size;
        p_desc[i]->dw0.length = mount_size;
        p_desc[i]->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        // Link the descriptor
        if (i < desc_num - 1) {
            p_desc[i]->next = p_desc[i + 1];
        } else {
            /* For infinite transaction, link the descriptor as a ring */
            p_desc[i]->next = trans->flags.infinite ? p_desc[0] : NULL;
        }
        offset += mount_size;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
        dock_cache_sync(p_desc[i], rx_unit->desc_size, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
    }
    /* Reset the current DMA node */
    rx_unit->curr_desc = p_desc[0];
    rx_unit->dock_mounted=true;

    return offset;
}

static void parlio_rx_set_delimiter_config(parlio_rx_unit_handle_t rx_unit, parlio_rx_delimiter_handle_t deli)
{
    parlio_hal_context_t *hal = &(rx_unit->base.group->hal);

    /* Set the clock sampling edge and the bit order */
    parlio_ll_rx_set_sample_clock_edge(hal->regs, deli->sample_edge);
    if(rx_unit->dock_phase_override){rx_unit->dock_phase_verified=parlio_dock_phase_matches(rx_unit->dock_sample_positive,hal->regs->rx_clk_cfg.rx_clk_i_inv,hal->regs->rx_clk_cfg.rx_clk_o_inv); }

    parlio_ll_rx_set_bit_pack_order(hal->regs, deli->bit_pack_order);

    /* Set receive mode according to the delimiter */
    switch (deli->mode) {
    case PARLIO_RX_LEVEL_MODE:
        /* Select the level receive mode */
        parlio_ll_rx_set_level_recv_mode(hal->regs, deli->flags.active_low_en);
        parlio_ll_rx_treat_data_line_as_en(hal->regs, deli->valid_sig_line_id);
        break;
    case PARLIO_RX_PULSE_MODE:
        /* Select the pulse receive mode */
        parlio_ll_rx_set_pulse_recv_mode(hal->regs, deli->flags.start_bit_included,
                                         deli->flags.end_bit_included,
                                         !deli->flags.has_end_pulse,
                                         deli->flags.pulse_invert);
        parlio_ll_rx_treat_data_line_as_en(hal->regs, deli->valid_sig_line_id);
        break;
    default:
        /* Select the soft receive mode */
        parlio_ll_rx_set_soft_recv_mode(hal->regs);
        break;
    }

    /* Set EOF configuration */
    if (deli->eof_data_len) {
        /* If EOF data length specified, set the eof condition to data length and set data bytes */
        parlio_ll_rx_set_recv_bit_len(hal->regs, deli->eof_data_len * 8);
        parlio_ll_rx_set_eof_condition(hal->regs, PARLIO_LL_RX_EOF_COND_RX_FULL);
    } else {
        /* If EOF data length not specified, set the eof condition to the external enable signal */
        parlio_ll_rx_set_eof_condition(hal->regs, PARLIO_LL_RX_EOF_COND_EN_INACTIVE);
    }

    /* Set timeout configuration */
    if (deli->timeout_ticks) {
        parlio_ll_rx_enable_timeout(hal->regs, true);
        parlio_ll_rx_set_timeout_thres(hal->regs, deli->timeout_ticks);
    } else {
        parlio_ll_rx_enable_timeout(hal->regs, false);
    }

    /* Set the validation signal if the validation signal number is set for level or pulse delimiter */
    if (deli->mode != PARLIO_RX_SOFT_MODE) {
        esp_rom_gpio_connect_in_signal(rx_unit->cfg.valid_gpio_num, deli->valid_sig, false);
        /* Update the valid_sig_line_num */
        parlio_ll_rx_treat_data_line_as_en(hal->regs, deli->valid_sig_line_id);
    }

    /* Update/synchronize the new configurations */
    parlio_ll_rx_update_config(hal->regs);
}

static esp_err_t parlio_rx_unit_set_gpio(parlio_rx_unit_handle_t rx_unit, const parlio_rx_unit_config_t *config)
{
    int group_id = rx_unit->base.group->group_id;
    int unit_id = rx_unit->base.unit_id;

    /* When the source clock comes from external, enable the gpio input direction and connect to the clock input signal */
    if (config->clk_src == PARLIO_CLK_SRC_EXTERNAL) {
        ESP_RETURN_ON_FALSE(config->clk_in_gpio_num >= 0, ESP_ERR_INVALID_ARG, TAG, "clk_in_gpio_num must be set while the clock input from external");
        /* Connect the clock in signal to the GPIO matrix if it is set */
        gpio_input_enable(config->clk_in_gpio_num);

        // deprecated, to be removed in in esp-idf v6.0
        if (config->flags.io_loop_back) {
            gpio_output_enable(config->clk_in_gpio_num);
        }

        esp_rom_gpio_connect_in_signal(config->clk_in_gpio_num,
                                       parlio_periph_signals.groups[group_id].rx_units[unit_id].clk_in_sig, false);
    }
    /* When the source clock comes from internal and supported to output the internal clock,
     * enable the gpio output direction and connect to the clock output signal */
    if (config->clk_out_gpio_num >= 0) {
#if SOC_PARLIO_RX_CLK_SUPPORT_OUTPUT
        gpio_func_sel(config->clk_out_gpio_num, PIN_FUNC_GPIO);

        // deprecated, to be removed in in esp-idf v6.0
        if (config->flags.io_loop_back) {
            gpio_input_enable(config->clk_out_gpio_num);
        }

        // connect the signal to the GPIO by matrix, it will also enable the output path properly
        esp_rom_gpio_connect_out_signal(config->clk_out_gpio_num,
                                        parlio_periph_signals.groups[group_id].rx_units[unit_id].clk_out_sig, false, false);
#else
        ESP_RETURN_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, TAG, "this target not support to output the clock");
#endif // SOC_PARLIO_RX_CLK_SUPPORT_OUTPUT
    }

    /* Initialize the valid GPIO as input */
    if (config->valid_gpio_num >= 0) {
        gpio_input_enable(config->valid_gpio_num);

        // deprecated, to be removed in in esp-idf v6.0
        if (config->flags.io_loop_back) {
            gpio_output_enable(config->valid_gpio_num);
        }

        /* Not connect the signal here, the signal is lazy connected until the delimiter takes effect */
    }

    /* Initialize the data GPIO as input and bind them to the corresponding data line signals */
    for (int i = 0; i < config->data_width; i++) {
        /* Loop the data_gpio_nums to connect data and valid signals via GPIO matrix */
        if (config->data_gpio_nums[i] >= 0) {
            gpio_input_enable(config->data_gpio_nums[i]);

            // deprecated, to be removed in in esp-idf v6.0
            if (config->flags.io_loop_back) {
                gpio_output_enable(config->data_gpio_nums[i]);
            }

            esp_rom_gpio_connect_in_signal(config->data_gpio_nums[i],
                                           parlio_periph_signals.groups[group_id].rx_units[unit_id].data_sigs[i], false);
        } else {
            ESP_LOGW(TAG, "data line %d not assigned", i);
        }
    }

    return ESP_OK;
}

static bool parlio_rx_default_eof_callback(gdma_channel_handle_t dma_chan, gdma_event_data_t *event_data, void *user_data)
{
    parlio_rx_unit_handle_t rx_unit = (parlio_rx_unit_handle_t)user_data;
    dock_count(event_data->flags.abnormal_eof ? PARLIO_DOCK_ERROR_EOF : PARLIO_DOCK_NORMAL_EOF, 1);
    BaseType_t high_task_woken = pdFALSE;
    bool need_yield = false;

    parlio_rx_event_data_t evt_data = {
        .delimiter = rx_unit->curr_trans.delimiter,
    };

    if (event_data->flags.abnormal_eof) {
        /* If received an abnormal EOF, it's a timeout event on parlio RX */
        if (rx_unit->cbs.on_timeout) {
            need_yield |= rx_unit->cbs.on_timeout(rx_unit, &evt_data, rx_unit->user_data);
        }
    } else {
        /* If received a normal EOF, it's a receive done event on parlio RX */
        if (rx_unit->cbs.on_receive_done) {
            evt_data.data = rx_unit->usr_recv_buf;
            evt_data.recv_bytes = rx_unit->curr_trans.recv_bytes;
            need_yield |= rx_unit->cbs.on_receive_done(rx_unit, &evt_data, rx_unit->user_data);
        }
    }

    if (rx_unit->curr_trans.flags.infinite) {
        /* For infinite transactions, reset the receiving bytes when the transaction is done */
        rx_unit->curr_trans.recv_bytes = 0;
    } else {
        parlio_rx_transaction_t next_trans = {};
        /* The current transaction finished, try to get the next transaction from the transaction queue */
        if (xQueueReceiveFromISR(rx_unit->trans_que, &next_trans, &high_task_woken) == pdTRUE) {
            if (rx_unit->cfg.flags.free_clk) {
                PARLIO_CLOCK_SRC_ATOMIC() {
                    parlio_ll_rx_enable_clock(rx_unit->base.group->hal.regs, false);
                }
            }
            /* If the delimiter of the next transaction is not same as the current one, need to re-config the hardware */
            if ((next_trans.delimiter != NULL) && (next_trans.delimiter != rx_unit->curr_trans.delimiter)) {
                parlio_rx_set_delimiter_config(rx_unit, next_trans.delimiter);
            }
            /* Mount the new transaction buffer and start the new transaction */
            parlio_rx_dock_reset_dma(rx_unit);
            parlio_rx_mount_transaction_buffer(rx_unit, &next_trans);
            dock_count(PARLIO_DOCK_GDMA_START_CALLS, 1);
            rx_unit->dock_dma_stopped=false;
            gdma_start(rx_unit->dma_chan, (intptr_t)rx_unit->dma_descs[0]);
            parlio_rx_dock_reset_done(rx_unit);
            if (rx_unit->cfg.flags.free_clk) {
                parlio_ll_rx_start(rx_unit->base.group->hal.regs, true);
                PARLIO_CLOCK_SRC_ATOMIC() {
                    parlio_ll_rx_enable_clock(rx_unit->base.group->hal.regs, true);
                }
            }
        } else if (rx_unit->curr_trans.delimiter) {  // Add condition in case the curr_trans has been cleared in the last timeout isr
            /* No more transaction pending to receive, clear the current transaction */
            portENTER_CRITICAL_ISR(&s_rx_spinlock);
            rx_unit->curr_trans.delimiter->under_using = false;
            memset(&rx_unit->curr_trans, 0, sizeof(parlio_rx_transaction_t));
            portEXIT_CRITICAL_ISR(&s_rx_spinlock);
            need_yield |= high_task_woken == pdTRUE;
            xSemaphoreGiveFromISR(rx_unit->trans_sem, &high_task_woken);
        }
    }

    need_yield |= high_task_woken == pdTRUE;
    return need_yield;
}

static volatile uint32_t s_dock_recovered, s_dock_empty;
void parlio_rx_dock_resync_counts(uint32_t *recovered, uint32_t *empty) { *recovered = s_dock_recovered; *empty = s_dock_empty; }
#if CONFIG_IDF_TARGET_ESP32P4
/* The descriptor as the DMA sees it, past the cache. */
static inline volatile parlio_dma_desc_t *parlio_rx_dock_raw(parlio_dma_desc_t *desc)
{
    return (volatile parlio_dma_desc_t *)CACHE_LL_L2MEM_NON_CACHE_ADDR(desc);
}
#endif
/* Number of ring descriptors completed by the DMA but not yet delivered.
 * The descriptor-done interrupt is level-like: two descriptors finished before the
 * ISR runs raise it only once, so interrupts cannot be counted. Nor does the address of
 * the prefetched descriptor tell: under memory load the prefetch runs ahead of, or behind,
 * the data. The DMA itself hands a descriptor to the CPU after its last byte; deliver()
 * hands it back. */
static unsigned IRAM_ATTR parlio_rx_dock_pending(parlio_rx_unit_handle_t rx_unit)
{
#if CONFIG_IDF_TARGET_ESP32P4
    /* Disabling erases the transaction. A descriptor finished just before that may still be
     * reported afterwards, to an ISR on the other core: there is nobody to hand it to. */
    if (!rx_unit->curr_trans.delimiter) return 0;
    const unsigned count = rx_unit->dock_nodes;
    if (rx_unit->dock_block && count >= 4) {
        unsigned pending = 0;
        for (parlio_dma_desc_t *desc = rx_unit->curr_desc; pending < count - 1; desc = desc->next, pending++) {
            if (parlio_rx_dock_raw(desc)->dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) break;
        }
        if (pending > 1) s_dock_recovered += pending - 1;
        return pending;
    }
#endif
    return 1;
}

static bool IRAM_ATTR parlio_rx_dock_deliver(parlio_rx_unit_handle_t rx_unit)
{
    bool need_yield = false;
    /* Get the finished descriptor from the current descriptor */
    parlio_dma_desc_t *finished_desc = rx_unit->curr_desc;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    esp_err_t ret = ESP_OK;
    ret |= dock_cache_sync((void *)finished_desc, rx_unit->desc_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    ret |= dock_cache_sync((void *)(finished_desc->buffer), finished_desc->dw0.size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    if (ret != ESP_OK) {
        ESP_EARLY_LOGW(TAG, "failed to sync dma buffer from memory to cache");
    }
#endif
    parlio_rx_event_data_t evt_data = {
        .delimiter = rx_unit->curr_trans.delimiter,
        .data = finished_desc->buffer,
        .recv_bytes = finished_desc->dw0.length,
    };
    if (rx_unit->cbs.on_partial_receive) {
        need_yield |= rx_unit->cbs.on_partial_receive(rx_unit, &evt_data, rx_unit->user_data);
    }
    /* For the infinite transaction, need to copy the data in DMA buffer to the user receiving buffer */
    if (rx_unit->curr_trans.flags.infinite && rx_unit->curr_trans.flags.indirect_mount) {
        memcpy(rx_unit->usr_recv_buf + rx_unit->curr_trans.recv_bytes, evt_data.data, evt_data.recv_bytes);
        dock_count(PARLIO_DOCK_COPY_BYTES, evt_data.recv_bytes);
    } else {
        portENTER_CRITICAL_ISR(&s_rx_spinlock);
        rx_unit->curr_trans.delimiter->under_using = false;
        portEXIT_CRITICAL_ISR(&s_rx_spinlock);
    }
    /* Update received bytes */
    if (rx_unit->curr_trans.recv_bytes >= rx_unit->curr_trans.size) {
        rx_unit->curr_trans.recv_bytes = 0;
    }
    rx_unit->curr_trans.recv_bytes += evt_data.recv_bytes;
#if CONFIG_IDF_TARGET_ESP32P4
    if (rx_unit->dock_block) parlio_rx_dock_raw(finished_desc)->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
#endif
    /* Move to the next DMA descriptor */
    rx_unit->curr_desc = rx_unit->curr_desc->next;

    return need_yield;
}

/* One deliverer at a time: the ISR on its core, or the polling reader on the other. */
static portMUX_TYPE s_dock_deliver_mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
bool parlio_rx_dock_set_priority(parlio_rx_unit_handle_t rx_unit, unsigned priority)
{
    return rx_unit && rx_unit->dma_chan && gdma_set_priority(rx_unit->dma_chan, priority) == ESP_OK;
}
bool parlio_rx_dock_set_polling(parlio_rx_unit_handle_t rx_unit, bool polling)
{
#if CONFIG_IDF_TARGET_ESP32P4
    if (!rx_unit || !rx_unit->dock_block) return false;
    portENTER_CRITICAL_SAFE(&s_dock_deliver_mux);
    /* An event raised while masked stays latched: unmasking hands it to the ISR. */
    axi_dma_ll_rx_enable_interrupt(AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group), rx_unit->dock_dma_channel, GDMA_LL_EVENT_RX_DONE, !polling);
    portEXIT_CRITICAL_SAFE(&s_dock_deliver_mux);
    return true;
#else
    return false;
#endif
}
bool IRAM_ATTR parlio_rx_dock_poll(parlio_rx_unit_handle_t rx_unit)
{
#if CONFIG_IDF_TARGET_ESP32P4
    axi_dma_dev_t *hw = AXI_DMA_LL_GET_HW(rx_unit->dock_dma_group);
    if (parlio_rx_dock_raw(rx_unit->curr_desc)->dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) return false;
    portENTER_CRITICAL_SAFE(&s_dock_deliver_mux);
    axi_dma_ll_rx_clear_interrupt_status(hw, rx_unit->dock_dma_channel, GDMA_LL_EVENT_RX_DONE);
    for (unsigned pending = parlio_rx_dock_pending(rx_unit); pending; pending--) {
        parlio_rx_dock_deliver(rx_unit);
    }
    portEXIT_CRITICAL_SAFE(&s_dock_deliver_mux);
    return true;
#else
    return false;
#endif
}
static bool IRAM_ATTR parlio_rx_default_desc_done_callback(gdma_channel_handle_t dma_chan, gdma_event_data_t *event_data, void *user_data)
{
    parlio_rx_unit_handle_t rx_unit = (parlio_rx_unit_handle_t)user_data;
    bool need_yield = false;
    /* No need to process the data if error EOF (i.e. timeout) happened */
    if (event_data->flags.abnormal_eof) {
        return false;
    }

    dock_count(PARLIO_DOCK_DESCRIPTOR_DONE, 1);
    portENTER_CRITICAL_ISR(&s_dock_deliver_mux);
    unsigned pending = parlio_rx_dock_pending(rx_unit);
    /* The event may be seen a moment before the descriptor. */
    for (unsigned wait = 0; !pending && wait < 64; wait++) pending = parlio_rx_dock_pending(rx_unit);
    if (!pending) s_dock_empty++;
    for (; pending; pending--) {
        need_yield |= parlio_rx_dock_deliver(rx_unit);
    }
    portEXIT_CRITICAL_ISR(&s_dock_deliver_mux);
    return need_yield;
}

static esp_err_t parlio_rx_create_dma_descriptors(parlio_rx_unit_handle_t rx_unit, uint32_t max_recv_size)
{
    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid param");
    esp_err_t ret = ESP_OK;
    uint32_t desc_num = max_recv_size / DMA_DESCRIPTOR_BUFFER_MAX_SIZE_4B_ALIGNED + 1;
    /* set at least 2 descriptors */
    if (desc_num < 2) {
        desc_num = 2;
    }
    if (rx_unit->dock_block) { desc_num=rx_unit->dock_nodes; }
    rx_unit->desc_num = desc_num;

    /* Allocated and link the descriptor nodes */
    rx_unit->dma_descs = heap_caps_calloc(desc_num, sizeof(parlio_dma_desc_t *), MALLOC_CAP_DMA);
    ESP_RETURN_ON_FALSE(rx_unit->dma_descs, ESP_ERR_NO_MEM, TAG, "no memory for DMA descriptor array");
    uint32_t cache_line_size = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_INT_MEM, CACHE_TYPE_DATA);
    size_t alignment = MAX(cache_line_size, PARLIO_DMA_DESC_ALIGNMENT);
    rx_unit->desc_size = ALIGN_UP(sizeof(parlio_dma_desc_t), alignment);
    for (int i = 0; i < desc_num; i++) {
        rx_unit->dma_descs[i] = heap_caps_aligned_calloc(alignment, 1, rx_unit->desc_size, PARLIO_DMA_MEM_ALLOC_CAPS);
        ESP_GOTO_ON_FALSE(rx_unit->dma_descs[i], ESP_ERR_NO_MEM, err, TAG, "no memory for DMA descriptors");
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
        dock_cache_sync(rx_unit->dma_descs[i], rx_unit->desc_size, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
    }

    rx_unit->max_recv_size = max_recv_size;

    return ret;
err:
    for (int i = 0; i < desc_num; i++) {
        if (rx_unit->dma_descs[i]) {
            free(rx_unit->dma_descs[i]);
            rx_unit->dma_descs[i] = NULL;
        }
    }
    free(rx_unit->dma_descs);
    rx_unit->dma_descs = NULL;
    return ret;
}

static esp_err_t parlio_rx_unit_init_dma(parlio_rx_unit_handle_t rx_unit)
{
    /* Allocate and connect the GDMA channel */
    gdma_channel_alloc_config_t dma_chan_config = {
        .direction = GDMA_CHANNEL_DIRECTION_RX,
#if CONFIG_PARLIO_RX_ISR_CACHE_SAFE
        .flags.isr_cache_safe = true,
#endif
    };
    ESP_RETURN_ON_ERROR(PARLIO_GDMA_NEW_CHANNEL(&dma_chan_config, &rx_unit->dma_chan), TAG, "allocate RX DMA channel failed");
#if CONFIG_IDF_TARGET_ESP32P4
    ESP_RETURN_ON_ERROR(gdma_get_group_channel_id(rx_unit->dma_chan, &rx_unit->dock_dma_global_group,
                                                &rx_unit->dock_dma_channel), TAG, "identify owned RX DMA failed");
    /* Public GDMA IDs span both buses. AXI LL expects a bus-local ID,
       exactly as gdma_hal_axi.c::gdma_hal_init does. */
    rx_unit->dock_dma_group = rx_unit->dock_dma_global_group - GDMA_LL_AXI_GROUP_START_ID;
    ESP_RETURN_ON_FALSE(rx_unit->dock_dma_group >= 0 &&
                        rx_unit->dock_dma_group < GDMA_LL_AXI_NUM_GROUPS &&
                        rx_unit->dock_dma_channel >= 0 &&
                        rx_unit->dock_dma_channel < GDMA_LL_AXI_PAIRS_PER_GROUP,
                        ESP_ERR_INVALID_STATE, TAG, "owned RX channel is not valid AXI GDMA");
#endif
    gdma_connect(rx_unit->dma_chan, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_PARLIO, 0));

    /* Set GDMA strategy */
    gdma_strategy_config_t gdma_strategy_conf = {
        .auto_update_desc = true,
        .owner_check = false,   // no need to check owner
    };
    gdma_apply_strategy(rx_unit->dma_chan, &gdma_strategy_conf);

    /* Register callbacks */
    gdma_rx_event_callbacks_t cbs = {
        .on_recv_eof = parlio_rx_default_eof_callback,
        .on_recv_done = parlio_rx_default_desc_done_callback,
    };
    gdma_register_rx_event_callbacks(rx_unit->dma_chan, &cbs, rx_unit);

    return ESP_OK;
}

static esp_err_t parlio_select_periph_clock(parlio_rx_unit_handle_t rx_unit, const parlio_rx_unit_config_t *config)
{
    parlio_hal_context_t *hal = &rx_unit->base.group->hal;
    parlio_clock_source_t clk_src = config->clk_src;
    rx_unit->clk_src = clk_src;
    uint32_t src_freq_hz = 0;
    uint32_t exp_freq_hz = 0;
    hal_utils_clk_div_t clk_div = {
        .integer = 1,
    };
    /* if the source clock is input from the GPIO, then we're in the slave mode */
    if (clk_src != PARLIO_CLK_SRC_EXTERNAL) {
        ESP_RETURN_ON_FALSE(config->exp_clk_freq_hz, ESP_ERR_INVALID_ARG, TAG, "output clock frequency not set");
        exp_freq_hz = config->exp_clk_freq_hz;
        /* get the internal clock source frequency */
        esp_clk_tree_src_get_freq_hz(clk_src, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &src_freq_hz);
    } else {
        ESP_RETURN_ON_FALSE(config->ext_clk_freq_hz, ESP_ERR_INVALID_ARG, TAG, "input clock frequency not set");
        exp_freq_hz = config->exp_clk_freq_hz > 0 ? config->exp_clk_freq_hz : config->ext_clk_freq_hz;
        src_freq_hz = config->ext_clk_freq_hz;
    }
    /* set clock division, round up */
    hal_utils_clk_info_t clk_info = {
        .src_freq_hz = src_freq_hz,
        .exp_freq_hz = exp_freq_hz,
        .max_integ = PARLIO_LL_RX_MAX_CLK_INT_DIV,
        .min_integ = 1,
        .round_opt = HAL_DIV_ROUND,
    };
#if PARLIO_LL_RX_MAX_CLK_FRACT_DIV
    clk_info.max_fract = PARLIO_LL_RX_MAX_CLK_FRACT_DIV;
    rx_unit->cfg.exp_clk_freq_hz = hal_utils_calc_clk_div_frac_accurate(&clk_info, &clk_div);
#else
    rx_unit->cfg.exp_clk_freq_hz = hal_utils_calc_clk_div_integer(&clk_info, &clk_div.integer);
#endif

#if CONFIG_PM_ENABLE
    if (clk_src != PARLIO_CLK_SRC_EXTERNAL) {
        // XTAL and PLL clock source will be turned off in light sleep, so basically a NO_LIGHT_SLEEP lock is sufficient
        esp_pm_lock_type_t lock_type = ESP_PM_NO_LIGHT_SLEEP;
        sprintf(rx_unit->pm_lock_name, "parlio_rx_%d_%d", rx_unit->base.group->group_id, rx_unit->base.unit_id); // e.g. parlio_rx_0_0
#if CONFIG_IDF_TARGET_ESP32P4
        // use CPU_MAX lock to ensure PSRAM bandwidth and usability during DFS
        lock_type = ESP_PM_CPU_FREQ_MAX;
#endif
        esp_err_t ret  = esp_pm_lock_create(lock_type, 0, rx_unit->pm_lock_name, &rx_unit->pm_lock);
        ESP_RETURN_ON_ERROR(ret, TAG, "create pm lock failed");
    }
#endif

    /* Set clock configuration */
    PARLIO_CLOCK_SRC_ATOMIC() {
        parlio_ll_rx_set_clock_source(hal->regs, clk_src);
        parlio_ll_rx_set_clock_div(hal->regs, &clk_div);
    }

    /* warning if precision lost due to division */
    if ((clk_src != PARLIO_CLK_SRC_EXTERNAL) &&
            (config->exp_clk_freq_hz != rx_unit->cfg.exp_clk_freq_hz)) {
        ESP_LOGW(TAG, "precision loss, real output frequency: %"PRIu32, rx_unit->cfg.exp_clk_freq_hz);
    }

    return ESP_OK;
}

static esp_err_t parlio_destroy_rx_unit(parlio_rx_unit_handle_t rx_unit)
{
    /* Free the transaction queue */
    if (rx_unit->trans_que) {
        vQueueDeleteWithCaps(rx_unit->trans_que);
    }
    /* Free the mutex lock */
    if (rx_unit->mutex) {
        vSemaphoreDeleteWithCaps(rx_unit->mutex);
    }
    /* Free the transaction semaphore */
    if (rx_unit->trans_sem) {
        vSemaphoreDeleteWithCaps(rx_unit->trans_sem);
    }
    /* Free the power management lock */
    if (rx_unit->pm_lock) {
        ESP_RETURN_ON_ERROR(esp_pm_lock_delete(rx_unit->pm_lock), TAG, "delete pm lock failed");
    }
    /* Delete the GDMA channel */
    if (rx_unit->dma_chan) {
        ESP_RETURN_ON_ERROR(gdma_disconnect(rx_unit->dma_chan), TAG, "disconnect dma channel failed");
        ESP_RETURN_ON_ERROR(gdma_del_channel(rx_unit->dma_chan), TAG, "delete dma channel failed");
    }
    /* Free the DMA descriptors */
    if (rx_unit->dma_descs) {
        for (int i = 0; i < rx_unit->desc_num; i++) {
            if (rx_unit->dma_descs[i]) {
                free(rx_unit->dma_descs[i]);
                rx_unit->dma_descs[i] = NULL;
            }
        }
        free(rx_unit->dma_descs);
        rx_unit->dma_descs = NULL;
    }
    /* Free the internal DMA buffer */
    if (rx_unit->dma_buf) {
        free(rx_unit->dma_buf);
    }
    /* Unregister the RX unit from the PARLIO group */
    if (rx_unit->base.group) {
        parlio_unregister_unit_from_group(&rx_unit->base);
    }
    if (rx_unit->clk_src) {
        ESP_RETURN_ON_ERROR(esp_clk_tree_enable_src((soc_module_clk_t)rx_unit->clk_src, false), TAG, "clock source disable failed");
    }
    /* Free the RX unit */
    free(rx_unit);
    return ESP_OK;
}

esp_err_t parlio_new_rx_unit(const parlio_rx_unit_config_t *config, parlio_rx_unit_handle_t *ret_unit)
{
    ESP_RETURN_ON_FALSE(config && ret_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    /* Check the data width to be the the power of 2 */
    ESP_RETURN_ON_FALSE(__builtin_popcount(config->data_width) == 1, ESP_ERR_INVALID_ARG, TAG,
                        "data line number should be the power of 2 without counting valid signal");
    ESP_RETURN_ON_FALSE(config->data_width <= (int)PARLIO_RX_UNIT_MAX_DATA_WIDTH, ESP_ERR_INVALID_ARG, TAG,
                        "data line number should be within %d", (int)PARLIO_RX_UNIT_MAX_DATA_WIDTH);

    ESP_RETURN_ON_FALSE(parlio_dock_layout_valid(config->dock_block_size,config->dock_node_count,config->max_recv_size),ESP_ERR_INVALID_ARG,TAG,"invalid project ring layout");
    esp_err_t ret = ESP_OK;
    parlio_rx_unit_handle_t unit = NULL;

#if !SOC_PARLIO_SUPPORT_SLEEP_RETENTION
    ESP_RETURN_ON_FALSE(config->flags.allow_pd == 0, ESP_ERR_NOT_SUPPORTED, TAG, "register back up is not supported");
#endif // SOC_PARLIO_SUPPORT_SLEEP_RETENTION

    /* Allocate unit memory */
    unit = heap_caps_calloc(1, sizeof(parlio_rx_unit_t), PARLIO_MEM_ALLOC_CAPS);
    ESP_GOTO_ON_FALSE(unit, ESP_ERR_NO_MEM, err, TAG, "no memory for rx unit");
    unit->base.dir = PARLIO_DIR_RX;
    unit->is_enabled = false;

    /* Initialize mutex lock */
    unit->mutex = xSemaphoreCreateMutexWithCaps(PARLIO_MEM_ALLOC_CAPS);
    ESP_GOTO_ON_FALSE(unit->mutex, ESP_ERR_NO_MEM, err, TAG, "no memory for mutex semaphore");
    /* Create transaction binary semaphore */
    unit->trans_sem = xSemaphoreCreateBinaryWithCaps(PARLIO_MEM_ALLOC_CAPS);
    ESP_GOTO_ON_FALSE(unit->trans_sem, ESP_ERR_NO_MEM, err, TAG, "no memory for transaction semaphore");
    xSemaphoreGive(unit->trans_sem);

    /* Create the transaction queue. Choose `parlio_rx_transaction_t` as the queue element instead of its pointer
     * Because the queue will do the copy to the element, no need to worry about the item in the queue will expire,
     * so that we don't have to allocate additional memory to store the transaction. */
    unit->trans_que = xQueueCreateWithCaps(config->trans_queue_depth, sizeof(parlio_rx_transaction_t), PARLIO_MEM_ALLOC_CAPS);
    ESP_GOTO_ON_FALSE(unit->trans_que, ESP_ERR_NO_MEM, err, TAG, "no memory for transaction queue");

    unit->dock_block=config->dock_block_size;unit->dock_nodes=config->dock_node_count;
    ESP_GOTO_ON_ERROR(parlio_rx_create_dma_descriptors(unit, config->max_recv_size), err, TAG, "create dma descriptor failed");
    /* Register and attach the rx unit to the group */
    ESP_GOTO_ON_ERROR(parlio_register_unit_to_group(&unit->base), err, TAG, "failed to register the rx unit to the group");
    memcpy(&unit->cfg, config, sizeof(parlio_rx_unit_config_t));
    dock_count(PARLIO_DOCK_COPY_BYTES, sizeof(parlio_rx_unit_config_t));
    /* If not using external clock source, the internal clock is always a free running clock */
    if (config->clk_src != PARLIO_CLK_SRC_EXTERNAL) {
        unit->cfg.flags.free_clk = 1;
    }

    parlio_group_t *group = unit->base.group;
    parlio_hal_context_t *hal = &group->hal;
    /* Initialize GPIO */
    ESP_GOTO_ON_ERROR(parlio_rx_unit_set_gpio(unit, config), err, TAG, "failed to set GPIO");
    /* Install DMA service */
    ESP_GOTO_ON_ERROR(parlio_rx_unit_init_dma(unit), err, TAG, "install rx DMA failed");
    unit->dock_dma_stopped=true;
    /* Reset RX module */
    PARLIO_RCC_ATOMIC() {
        parlio_ll_rx_reset_clock(hal->regs);
    }
    dock_count(PARLIO_DOCK_CORE_RESETS, 1);
    parlio_ll_rx_reset_fifo(hal->regs);
    dock_count(PARLIO_DOCK_FIFO_RESETS, 1);
    PARLIO_CLOCK_SRC_ATOMIC() {
        parlio_ll_rx_enable_clock(hal->regs, false);
    }
    parlio_ll_rx_start(hal->regs, false);
    /* parlio_ll_clock_source_t and parlio_clock_source_t are binary compatible if the clock source is from internal */
    ESP_GOTO_ON_ERROR(esp_clk_tree_enable_src((soc_module_clk_t)(config->clk_src), true), err, TAG, "clock source enable failed");
    ESP_GOTO_ON_ERROR(parlio_select_periph_clock(unit, config), err, TAG, "set clock source failed");
    /* Set the data width */
    parlio_ll_rx_set_bus_width(hal->regs, config->data_width);
#if SOC_PARLIO_RX_CLK_SUPPORT_GATING
    parlio_ll_rx_enable_clock_gating(hal->regs, config->flags.clk_gate_en);
#else
    if (config->flags.clk_gate_en) {
        ESP_LOGW(TAG, "The current target does not support clock gating");
    }
#endif  // SOC_PARLIO_RX_CLK_SUPPORT_GATING

#if PARLIO_USE_RETENTION_LINK
    if (config->flags.allow_pd != 0) {
        parlio_create_retention_module(group);
    }
#endif // PARLIO_USE_RETENTION_LINK

    /* return RX unit handle */
    *ret_unit = unit;

    ESP_LOGD(TAG, "new rx unit(%d,%d) at %p, trans_queue_depth=%zu",
             group->group_id, unit->base.unit_id, (void *)unit, unit->cfg.trans_queue_depth);
    return ESP_OK;

err:
    if (unit) {
        parlio_destroy_rx_unit(unit);
    }
    return ret;
}

esp_err_t parlio_del_rx_unit(parlio_rx_unit_handle_t rx_unit)
{
    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    // Not necessary to take the semaphore while checking the flag because it's going to be deleted
    ESP_RETURN_ON_FALSE(!rx_unit->is_enabled, ESP_ERR_INVALID_STATE, TAG, "the unit has not disabled");

    ESP_LOGD(TAG, "del rx unit (%d, %d)", rx_unit->base.group->group_id, rx_unit->base.unit_id);
    return parlio_destroy_rx_unit(rx_unit);
}

// Called only with the module's single transport owner. The driver mutex
// excludes receive/enable/disable and the semaphore proves ISR completion.
static bool parlio_rx_dock_idle_locked(parlio_rx_unit_handle_t unit)
{
    if (!unit->dock_dma_stopped || unit->is_enabled || unit->curr_trans.delimiter ||
        uxQueueMessagesWaiting(unit->trans_que) != 0) return false;
    if (xSemaphoreTake(unit->trans_sem, 0) != pdTRUE) return false;
    xSemaphoreGive(unit->trans_sem);
    return true;
}

esp_err_t parlio_rx_unit_dock_start_observer(parlio_rx_unit_handle_t unit,void (*observer)(void *),void *context){
    if(!unit)return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(unit->mutex,portMAX_DELAY);
    esp_err_t result=ESP_ERR_INVALID_STATE;
    if(parlio_rx_dock_idle_locked(unit)){unit->dock_before_start=observer;unit->dock_start_context=context;result=ESP_OK;}
    xSemaphoreGive(unit->mutex);return result;
}

bool parlio_rx_unit_dock_idle(parlio_rx_unit_handle_t unit)
{
    if (!unit) return false;
    xSemaphoreTake(unit->mutex, portMAX_DELAY);
    bool idle = parlio_rx_dock_idle_locked(unit);
    xSemaphoreGive(unit->mutex);
    return idle;
}

esp_err_t parlio_rx_soft_delimiter_dock_length(parlio_rx_unit_handle_t unit,
    parlio_rx_delimiter_handle_t delimiter, size_t length)
{
    if (!unit || !delimiter || !length || length > unit->max_recv_size ||
        length > PARLIO_LL_RX_MAX_BYTES_PER_FRAME) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(unit->mutex, portMAX_DELAY);
    esp_err_t result = ESP_ERR_INVALID_STATE;
    if (delimiter->mode == PARLIO_RX_SOFT_MODE && !delimiter->under_using &&
        parlio_rx_dock_idle_locked(unit)) {
        delimiter->eof_data_len = length;
        result = ESP_OK;
    }
    xSemaphoreGive(unit->mutex);
    return result;
}

esp_err_t parlio_rx_unit_enable(parlio_rx_unit_handle_t rx_unit, bool reset_queue)
{
    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");

    esp_err_t ret = ESP_OK;
    parlio_hal_context_t *hal = &rx_unit->base.group->hal;

    xSemaphoreTake(rx_unit->mutex, portMAX_DELAY);
    ESP_GOTO_ON_FALSE(!rx_unit->is_enabled, ESP_ERR_INVALID_STATE, err, TAG, "the unit has enabled or running");
    rx_unit->is_enabled = true;

    /* Acquire the power management lock in case */
    if (rx_unit->pm_lock) {
        esp_pm_lock_acquire(rx_unit->pm_lock);
    }

    /* For non-free running clock, the unit can't stop once enabled, otherwise the data alignment will go wrong */
    if (!rx_unit->cfg.flags.free_clk) {
        parlio_ll_rx_reset_fifo(hal->regs);
        dock_count(PARLIO_DOCK_FIFO_RESETS, 1);
        parlio_ll_rx_start(hal->regs, true);
        PARLIO_CLOCK_SRC_ATOMIC() {
            parlio_ll_rx_enable_clock(hal->regs, true);
        }
    }

    /* Check if we need to start a pending transaction */
    parlio_rx_transaction_t trans = {};
    if (reset_queue) {
        xQueueReset(rx_unit->trans_que);
        xSemaphoreGive(rx_unit->trans_sem);
    } else if (xQueueReceive(rx_unit->trans_que, &trans, 0) == pdTRUE) {
        // The semaphore always supposed to be taken successfully
        assert(xSemaphoreTake(rx_unit->trans_sem, 0) == pdTRUE);
        if (rx_unit->cfg.flags.free_clk) {
            PARLIO_CLOCK_SRC_ATOMIC() {
                parlio_ll_rx_enable_clock(hal->regs, false);
            }
        }
        assert(trans.delimiter);
        parlio_rx_set_delimiter_config(rx_unit, trans.delimiter);
        parlio_rx_dock_reset_dma(rx_unit);
        parlio_rx_mount_transaction_buffer(rx_unit, &trans);
        dock_count(PARLIO_DOCK_GDMA_START_CALLS, 1);
        rx_unit->dock_dma_stopped=false;
        gdma_start(rx_unit->dma_chan, (intptr_t)rx_unit->curr_desc);
        parlio_rx_dock_reset_done(rx_unit);
        if (rx_unit->cfg.flags.free_clk) {
            parlio_ll_rx_start(hal->regs, true);
            PARLIO_CLOCK_SRC_ATOMIC() {
                parlio_ll_rx_enable_clock(hal->regs, true);
            }
        }
    }
err:
    xSemaphoreGive(rx_unit->mutex);

    return ret;
}

esp_err_t parlio_rx_unit_disable(parlio_rx_unit_handle_t rx_unit)
{
    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");

    esp_err_t ret = ESP_OK;
    parlio_hal_context_t *hal = &rx_unit->base.group->hal;

    xSemaphoreTake(rx_unit->mutex, portMAX_DELAY);
    ESP_GOTO_ON_FALSE(rx_unit->is_enabled, ESP_ERR_INVALID_STATE, err, TAG, "the unit has disabled");
    rx_unit->is_enabled = false;
    /* stop the RX engine */
    ret=gdma_stop(rx_unit->dma_chan);
    rx_unit->dock_dma_stopped=ret==ESP_OK;
    PARLIO_CLOCK_SRC_ATOMIC() {
        parlio_ll_rx_enable_clock(hal->regs, false);
    }
    parlio_ll_rx_start(hal->regs, false);
    if (rx_unit->curr_trans.delimiter) {
        portENTER_CRITICAL(&s_rx_spinlock);
        rx_unit->curr_trans.delimiter->under_using = false;
        portEXIT_CRITICAL(&s_rx_spinlock);
    }
    xSemaphoreGive(rx_unit->trans_sem);

    /* For continuous receiving, free the temporary buffer and stop the DMA */
    if (rx_unit->dma_buf) {
        free(rx_unit->dma_buf);
        rx_unit->dma_buf = NULL;
    }
    /* release power management lock */
    if (rx_unit->pm_lock) {
        esp_pm_lock_release(rx_unit->pm_lock);
    }
    /* Erase the current transaction, but not while a descriptor is being delivered */
    portENTER_CRITICAL(&s_dock_deliver_mux);
    memset(&rx_unit->curr_trans, 0, sizeof(parlio_rx_transaction_t));
    portEXIT_CRITICAL(&s_dock_deliver_mux);
err:
    xSemaphoreGive(rx_unit->mutex);

    return ret;
}

esp_err_t parlio_new_rx_level_delimiter(const parlio_rx_level_delimiter_config_t *config,
                                        parlio_rx_delimiter_handle_t *ret_delimiter)
{
    ESP_RETURN_ON_FALSE(config && ret_delimiter, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    /* Validation signal line must specified for level delimiter */
    ESP_RETURN_ON_FALSE(config->valid_sig_line_id < PARLIO_RX_UNIT_MAX_DATA_WIDTH,
                        ESP_ERR_INVALID_ARG, TAG, "no valid signal line specified");

    parlio_rx_delimiter_handle_t delimiter = NULL;

    /* Allocate memory for the delimiter */
    delimiter = (parlio_rx_delimiter_handle_t)heap_caps_calloc(1, sizeof(parlio_rx_delimiter_t), PARLIO_MEM_ALLOC_CAPS);
    ESP_RETURN_ON_FALSE(delimiter, ESP_ERR_NO_MEM, TAG, "no memory for rx delimiter");

    /* Assign configuration for the level delimiter */
    delimiter->mode = PARLIO_RX_LEVEL_MODE;
    delimiter->valid_sig_line_id = config->valid_sig_line_id;
    delimiter->sample_edge = config->sample_edge;
    delimiter->bit_pack_order = config->bit_pack_order;
    delimiter->eof_data_len = config->eof_data_len;
    delimiter->timeout_ticks = config->timeout_ticks;
    delimiter->flags.active_low_en = config->flags.active_low_en;

    *ret_delimiter = delimiter;

    return ESP_OK;
}

esp_err_t parlio_new_rx_pulse_delimiter(const parlio_rx_pulse_delimiter_config_t *config,
                                        parlio_rx_delimiter_handle_t *ret_delimiter)
{
    ESP_RETURN_ON_FALSE(config && ret_delimiter, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    /* Validation signal line must specified for pulse delimiter */
    ESP_RETURN_ON_FALSE(config->valid_sig_line_id < PARLIO_RX_UNIT_MAX_DATA_WIDTH,
                        ESP_ERR_INVALID_ARG, TAG, "no valid signal line specified");
    /* Guarantee there is an end symbol, end by length or pulse */
    ESP_RETURN_ON_FALSE(config->eof_data_len || config->flags.has_end_pulse,
                        ESP_ERR_INVALID_ARG, TAG, "Either eof_data_len or has_end_pulse should be set");
    /* If end by length, the maximum length is limited */
    ESP_RETURN_ON_FALSE(config->eof_data_len <= PARLIO_LL_RX_MAX_BYTES_PER_FRAME, ESP_ERR_INVALID_ARG,
                        TAG, "EOF data length exceed the max value %d", PARLIO_LL_RX_MAX_BYTES_PER_FRAME);

    parlio_rx_delimiter_handle_t delimiter = NULL;

    /* Allocate memory for the delimiter */
    delimiter = (parlio_rx_delimiter_handle_t)heap_caps_calloc(1, sizeof(parlio_rx_delimiter_t), PARLIO_MEM_ALLOC_CAPS);
    ESP_RETURN_ON_FALSE(delimiter, ESP_ERR_NO_MEM, TAG, "no memory for rx delimiter");

    /* Assign configuration for the pulse delimiter */
    delimiter->mode = PARLIO_RX_PULSE_MODE;
    delimiter->valid_sig_line_id = config->valid_sig_line_id;
    delimiter->sample_edge = config->sample_edge;
    delimiter->bit_pack_order = config->bit_pack_order;
    delimiter->eof_data_len = config->eof_data_len;
    delimiter->timeout_ticks = config->timeout_ticks;
    delimiter->flags.start_bit_included = config->flags.start_bit_included;
    delimiter->flags.has_end_pulse = config->flags.has_end_pulse;
    delimiter->flags.end_bit_included = config->flags.end_bit_included;
    delimiter->flags.pulse_invert = config->flags.pulse_invert;

    *ret_delimiter = delimiter;

    return ESP_OK;
}

esp_err_t parlio_new_rx_soft_delimiter(const parlio_rx_soft_delimiter_config_t *config,
                                       parlio_rx_delimiter_handle_t *ret_delimiter)
{
    ESP_RETURN_ON_FALSE(config && ret_delimiter, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    /* The soft delimiter can only end by length, EOF length should be within range (0, PARLIO_LL_RX_MAX_BYTES_PER_FRAME] */
    ESP_RETURN_ON_FALSE(config->eof_data_len > 0 && config->eof_data_len <= PARLIO_LL_RX_MAX_BYTES_PER_FRAME, ESP_ERR_INVALID_ARG,
                        TAG, "EOF data length is 0 or exceed the max value %d", PARLIO_LL_RX_MAX_BYTES_PER_FRAME);

    parlio_rx_delimiter_handle_t delimiter = NULL;

    /* Allocate memory for the delimiter */
    delimiter = (parlio_rx_delimiter_handle_t)heap_caps_calloc(1, sizeof(parlio_rx_delimiter_t), PARLIO_MEM_ALLOC_CAPS);
    ESP_RETURN_ON_FALSE(delimiter, ESP_ERR_NO_MEM, TAG, "no memory for rx delimiter");

    /* Assign configuration for the soft delimiter */
    delimiter->mode = PARLIO_RX_SOFT_MODE;
    delimiter->under_using = false;
    delimiter->sample_edge = config->sample_edge;
    delimiter->bit_pack_order = config->bit_pack_order;
    delimiter->eof_data_len = config->eof_data_len;
    delimiter->timeout_ticks = config->timeout_ticks;

    *ret_delimiter = delimiter;

    return ESP_OK;
}

esp_err_t parlio_rx_soft_delimiter_start_stop(parlio_rx_unit_handle_t rx_unit, parlio_rx_delimiter_handle_t delimiter, bool start_stop)
{
    ESP_RETURN_ON_FALSE(rx_unit && delimiter, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(delimiter->mode == PARLIO_RX_SOFT_MODE, ESP_ERR_INVALID_ARG, TAG, "The delimiter is not soft delimiter");

    esp_err_t ret = ESP_OK;

    xSemaphoreTake(rx_unit->mutex, portMAX_DELAY);
    ESP_GOTO_ON_FALSE(rx_unit->is_enabled, ESP_ERR_INVALID_STATE, err, TAG, "the unit has not enabled");
    parlio_hal_context_t *hal = &(rx_unit->base.group->hal);
    parlio_ll_rx_start_soft_recv(hal->regs, start_stop);
err:
    xSemaphoreGive(rx_unit->mutex);
    return ret;
}

esp_err_t parlio_del_rx_delimiter(parlio_rx_delimiter_handle_t delimiter)
{
    ESP_RETURN_ON_FALSE(delimiter, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(!delimiter->under_using, ESP_ERR_INVALID_STATE, TAG, "the delimiter is under using");
    free(delimiter);
    return ESP_OK;
}

static esp_err_t parlio_rx_unit_do_transaction(parlio_rx_unit_handle_t rx_unit, parlio_rx_transaction_t *trans)
{
    bool is_stopped = false;
    /* Get whether DMA stopped atomically */
    portENTER_CRITICAL_ISR(&s_rx_spinlock);
    is_stopped = rx_unit->curr_trans.delimiter == NULL;
    portEXIT_CRITICAL_ISR(&s_rx_spinlock);
    if (is_stopped) {
        if (rx_unit->cfg.flags.free_clk) {
            PARLIO_CLOCK_SRC_ATOMIC() {
                parlio_ll_rx_enable_clock(rx_unit->base.group->hal.regs, false);
            }
        }
        if (trans->delimiter != rx_unit->curr_trans.delimiter) {
            parlio_rx_set_delimiter_config(rx_unit, trans->delimiter);
        }
        ESP_RETURN_ON_FALSE(!rx_unit->dock_phase_override || rx_unit->dock_phase_verified,ESP_ERR_INVALID_STATE,TAG,"Dock SDK sample-edge register pair mismatch");
        parlio_rx_dock_reset_dma(rx_unit);
        parlio_rx_mount_transaction_buffer(rx_unit, trans);
        // Take semaphore without block time here, only indicate there are transactions on receiving
        xSemaphoreTake(rx_unit->trans_sem, 0);
        dock_count(PARLIO_DOCK_GDMA_START_CALLS, 1);
        rx_unit->dock_dma_stopped=false;
        gdma_start(rx_unit->dma_chan, (intptr_t)rx_unit->curr_desc);
        parlio_rx_dock_reset_done(rx_unit);
        if (rx_unit->cfg.flags.free_clk) {
            if(rx_unit->dock_before_start)rx_unit->dock_before_start(rx_unit->dock_start_context);
            parlio_ll_rx_start(rx_unit->base.group->hal.regs, true);
            PARLIO_CLOCK_SRC_ATOMIC() {
                parlio_ll_rx_enable_clock(rx_unit->base.group->hal.regs, true);
            }
        }
    } else { // Otherwise send to the queue
        /* Send the transaction to the queue */
        ESP_RETURN_ON_FALSE(xQueueSend(rx_unit->trans_que, trans, 0) == pdTRUE,
                            ESP_ERR_INVALID_STATE, TAG, "transaction queue is full, failed to send transaction to the queue");
    }
    return ESP_OK;
}

esp_err_t parlio_rx_unit_receive(parlio_rx_unit_handle_t rx_unit,
                                 void *payload,
                                 size_t payload_size,
                                 const parlio_receive_config_t* recv_cfg)
{
    ESP_RETURN_ON_FALSE(rx_unit && payload && recv_cfg, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(recv_cfg->delimiter, ESP_ERR_INVALID_ARG, TAG, "no delimiter specified");
    ESP_RETURN_ON_FALSE(payload_size <= rx_unit->max_recv_size, ESP_ERR_INVALID_ARG, TAG, "trans length too large");
    ESP_RETURN_ON_FALSE(!rx_unit->dock_block || (recv_cfg->flags.partial_rx_en && !recv_cfg->flags.indirect_mount && parlio_dock_layout_count(rx_unit->dock_block,rx_unit->dock_nodes,payload_size)),ESP_ERR_INVALID_ARG,TAG,"fixed layout requires exact direct infinite ring");
    uint32_t alignment = rx_unit->base.group->dma_align;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    ESP_RETURN_ON_FALSE(payload_size % alignment == 0, ESP_ERR_INVALID_ARG, TAG, "The payload size should align with %"PRIu32, alignment);
    if (recv_cfg->flags.partial_rx_en) {
        ESP_RETURN_ON_FALSE(payload_size >= 2 * alignment, ESP_ERR_INVALID_ARG, TAG, "The payload size should greater than %"PRIu32, 2 * alignment);
    }
#endif
#if CONFIG_PARLIO_RX_ISR_CACHE_SAFE
    ESP_RETURN_ON_FALSE(esp_ptr_internal(payload), ESP_ERR_INVALID_ARG, TAG, "payload not in internal RAM");
#else
    ESP_RETURN_ON_FALSE(recv_cfg->flags.indirect_mount || esp_ptr_internal(payload), ESP_ERR_INVALID_ARG, TAG, "payload not in internal RAM");
#endif
    if (recv_cfg->delimiter->eof_data_len) {
        ESP_RETURN_ON_FALSE(payload_size >= recv_cfg->delimiter->eof_data_len, ESP_ERR_INVALID_ARG,
                            TAG, "payload size should be greater than eof_data_len");
    }
    if (recv_cfg->delimiter->mode != PARLIO_RX_SOFT_MODE) {
        ESP_RETURN_ON_FALSE(rx_unit->cfg.valid_gpio_num >= 0, ESP_ERR_INVALID_ARG, TAG, "The validate gpio of this unit is not set");
        /* Check if the valid_sig_line_id is equal or greater than data width, otherwise valid_sig_line_id is conflict with data signal.
         * Specifically, level or pulse delimiter requires one data line as valid signal, so these two delimiters can't support PARLIO_RX_UNIT_MAX_DATA_WIDTH */
        ESP_RETURN_ON_FALSE(recv_cfg->delimiter->valid_sig_line_id >= rx_unit->cfg.data_width,
                            ESP_ERR_INVALID_ARG, TAG, "the valid_sig_line_id of this delimiter is conflict with rx unit data width");
        /* Assign the signal here to ensure iram safe */
        recv_cfg->delimiter->valid_sig = parlio_periph_signals.groups[rx_unit->base.group->group_id].
                                         rx_units[rx_unit->base.unit_id].
                                         data_sigs[recv_cfg->delimiter->valid_sig_line_id];
    }
    void *p_buffer = payload;

    /* Create the internal DMA buffer for the infinite transaction if indirect_mount is set */
    if (recv_cfg->flags.partial_rx_en && recv_cfg->flags.indirect_mount) {
        ESP_RETURN_ON_FALSE(!rx_unit->dma_buf, ESP_ERR_INVALID_STATE, TAG, "infinite transaction is using the internal DMA buffer");
        /* Allocate the internal DMA buffer to store the data temporary */
        rx_unit->dma_buf = heap_caps_aligned_calloc(alignment, 1, payload_size, PARLIO_DMA_MEM_ALLOC_CAPS);
        ESP_RETURN_ON_FALSE(rx_unit->dma_buf, ESP_ERR_NO_MEM, TAG, "No memory for the internal DMA buffer");
        /* Use the internal DMA buffer so that the user buffer can always be available */
        p_buffer = rx_unit->dma_buf;
    }

    /* Create the transaction */
    parlio_rx_transaction_t transaction = {
        .delimiter = recv_cfg->delimiter,
        .payload = p_buffer,
        .size = payload_size,
        .recv_bytes = 0,
        .flags.infinite = recv_cfg->flags.partial_rx_en,
        .flags.indirect_mount = recv_cfg->flags.indirect_mount,
    };
    rx_unit->usr_recv_buf = payload;

    xSemaphoreTake(rx_unit->mutex, portMAX_DELAY);
    esp_err_t ret = parlio_rx_unit_do_transaction(rx_unit, &transaction);
    xSemaphoreGive(rx_unit->mutex);
    return ret;
}

esp_err_t parlio_rx_unit_wait_all_done(parlio_rx_unit_handle_t rx_unit, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");

    TickType_t ticks = timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    /* Waiting for the all transactions done */
    ESP_RETURN_ON_FALSE(xSemaphoreTake(rx_unit->trans_sem, ticks) == pdTRUE, ESP_ERR_TIMEOUT, TAG, "wait all transactions done timeout");
    /* Put back the signal */
    xSemaphoreGive(rx_unit->trans_sem);

    return ESP_OK;
}

esp_err_t parlio_rx_unit_register_event_callbacks(parlio_rx_unit_handle_t rx_unit, const parlio_rx_event_callbacks_t *cbs, void *user_data)
{
    esp_err_t ret = ESP_OK;

    ESP_RETURN_ON_FALSE(rx_unit, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(cbs, ESP_ERR_INVALID_ARG, TAG, "invalid argument");

#if CONFIG_PARLIO_RX_ISR_CACHE_SAFE
    ESP_RETURN_ON_FALSE(!cbs->on_partial_receive || esp_ptr_in_iram(cbs->on_partial_receive), ESP_ERR_INVALID_ARG,
                        TAG, "on_partial_receive not in IRAM");
    ESP_RETURN_ON_FALSE(!cbs->on_receive_done || esp_ptr_in_iram(cbs->on_receive_done), ESP_ERR_INVALID_ARG,
                        TAG, "on_receive_done not in IRAM");
    ESP_RETURN_ON_FALSE(!cbs->on_timeout || esp_ptr_in_iram(cbs->on_timeout), ESP_ERR_INVALID_ARG,
                        TAG, "on_timeout not in IRAM");
    ESP_RETURN_ON_FALSE(!user_data || esp_ptr_internal(user_data), ESP_ERR_INVALID_ARG,
                        TAG, "user_data not in internal RAM");
#endif
    xSemaphoreTake(rx_unit->mutex, portMAX_DELAY);
    ESP_GOTO_ON_FALSE(!rx_unit->is_enabled, ESP_ERR_INVALID_STATE, err, TAG, "the unit has enabled or running");

    memcpy(&rx_unit->cbs, cbs, sizeof(parlio_rx_event_callbacks_t));
    dock_count(PARLIO_DOCK_COPY_BYTES, sizeof(parlio_rx_event_callbacks_t));
    rx_unit->user_data = user_data;
err:
    xSemaphoreGive(rx_unit->mutex);
    return ret;
}

bool parlio_rx_unit_dock_pair(parlio_rx_unit_handle_t rx_unit,const void *tx_base) {
    if(!rx_unit || !tx_base)return false;
    parlio_group_t *group=rx_unit->base.group;
    bool found_rx=false,found_tx=false,other=false;
    portENTER_CRITICAL(&group->spinlock);
    for(unsigned i=0;i<SOC_PARLIO_RX_UNITS_PER_GROUP;i++) {
        if(group->rx_units[i]==&rx_unit->base)found_rx=true;
        else if(group->rx_units[i])other=true;
    }
    for(unsigned i=0;i<SOC_PARLIO_TX_UNITS_PER_GROUP;i++) {
        if(group->tx_units[i]==tx_base)found_tx=true;
        else if(group->tx_units[i])other=true;
    }
    portEXIT_CRITICAL(&group->spinlock);
    return found_rx && found_tx && !other;
}

// TX base is its first SDK struct member. Validate exact group membership
// before using it as a handle. Never admit an unrelated or merely allocated TX.
bool parlio_rx_unit_dock_idle_pair(parlio_rx_unit_handle_t unit,const void *tx_base) {
    return parlio_rx_unit_dock_pair(unit,tx_base) &&
        parlio_tx_unit_dock_idle((parlio_tx_unit_handle_t)tx_base) && parlio_rx_unit_dock_idle(unit);
}
esp_err_t parlio_rx_unit_dock_sample_edge_pair(parlio_rx_unit_handle_t unit,const void *tx_base,parlio_sample_edge_t edge) {
    if(!parlio_rx_unit_dock_idle_pair(unit,tx_base) || !unit->cfg.flags.free_clk ||
       (edge!=PARLIO_SAMPLE_EDGE_NEG && edge!=PARLIO_SAMPLE_EDGE_POS))return ESP_ERR_INVALID_STATE;
    unit->dock_phase_override=true;unit->dock_sample_positive=edge==PARLIO_SAMPLE_EDGE_POS;unit->dock_phase_verified=false;return ESP_OK;
}

typedef struct {
    parlio_rx_unit_handle_t rx;
    const void *tx_base;
    TaskHandle_t owner;
    uint32_t generation;
    bool active,phase_used,restore_used;
} dock_guard_scope_t;
static dock_guard_scope_t dock_guard_storage;
static _Atomic(dock_guard_scope_t *) dock_active_guard;
static _Atomic(TaskHandle_t) dock_guard_owner_task;
static uint32_t dock_guard_generation;
static dock_guard_scope_t *dock_guard_owned(parlio_dock_pair_guard_t guard){
    // Generation is copied by value, so a later scope reusing the same static
    // storage cannot revive an earlier token. Check identity before dereference.
    if(xPortInIsrContext()||atomic_load_explicit(&dock_guard_owner_task,memory_order_acquire)!=xTaskGetCurrentTaskHandle())return NULL;
    dock_guard_scope_t *scope=atomic_load_explicit(&dock_active_guard,memory_order_acquire);
    if(!scope||guard.scope!=scope||guard.generation!=scope->generation||!scope->active||scope->owner!=xTaskGetCurrentTaskHandle()||scope->generation!=dock_guard_generation)return NULL;
    return scope;
}
bool parlio_rx_unit_dock_guard_valid(parlio_rx_unit_handle_t unit,parlio_dock_pair_guard_t guard){dock_guard_scope_t *scope=dock_guard_owned(guard);return scope&&scope->rx==unit;}
bool parlio_dock_guard_claim_restore(parlio_dock_pair_guard_t guard,const void *tx_base){
    dock_guard_scope_t *scope=dock_guard_owned(guard);
    if(!scope||scope->tx_base!=tx_base||scope->restore_used)return false;
    scope->restore_used=true;return true;
}
esp_err_t parlio_rx_unit_dock_sample_edge_guarded(parlio_rx_unit_handle_t unit,parlio_dock_pair_guard_t guard,parlio_sample_edge_t edge){
    dock_guard_scope_t *scope=dock_guard_owned(guard);
    if(!scope||scope->rx!=unit||scope->phase_used||!unit->cfg.flags.free_clk||
       (edge!=PARLIO_SAMPLE_EDGE_NEG&&edge!=PARLIO_SAMPLE_EDGE_POS))return ESP_ERR_INVALID_STATE;
    scope->phase_used=true;
    unit->dock_phase_override=true;unit->dock_sample_positive=edge==PARLIO_SAMPLE_EDGE_POS;unit->dock_phase_verified=false;return ESP_OK;
}
esp_err_t parlio_rx_unit_dock_owned_operation(parlio_rx_unit_handle_t unit,const void *tx_base,parlio_dock_guard_operation_t operation,void *context){
    if(!unit||!tx_base||!operation)return ESP_ERR_INVALID_ARG;
    if(xPortInIsrContext()||atomic_load_explicit(&dock_active_guard,memory_order_acquire))return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(unit->mutex,portMAX_DELAY);
    esp_err_t result=ESP_ERR_INVALID_STATE;
    if(parlio_rx_dock_idle_locked(unit)&&parlio_rx_unit_dock_pair(unit,tx_base)&&parlio_tx_unit_dock_idle((parlio_tx_unit_handle_t)tx_base)){
        dock_guard_storage=(dock_guard_scope_t){.rx=unit,.tx_base=tx_base,.owner=xTaskGetCurrentTaskHandle(),.generation=++dock_guard_generation,.active=true};
        const parlio_dock_pair_guard_t guard={.scope=&dock_guard_storage,.generation=dock_guard_storage.generation};
        atomic_store_explicit(&dock_guard_owner_task,dock_guard_storage.owner,memory_order_release);
        atomic_store_explicit(&dock_active_guard,&dock_guard_storage,memory_order_release);
        result=operation(guard,context);
        if(result==ESP_OK&&(!dock_guard_storage.phase_used||!dock_guard_storage.restore_used))result=ESP_ERR_INVALID_STATE;
        atomic_store_explicit(&dock_active_guard,(dock_guard_scope_t *)NULL,memory_order_release);
        atomic_store_explicit(&dock_guard_owner_task,(TaskHandle_t)NULL,memory_order_release);
        dock_guard_storage.active=false;
    }
    xSemaphoreGive(unit->mutex);return result;
}
