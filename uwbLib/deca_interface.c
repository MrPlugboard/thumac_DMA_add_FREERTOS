/* @file deca_interface.c
 *
 * implementation of the common interface fn()
 * if driver require different implementation, it can override it with a
 * static fn() in the dwXXXX_device.c
 *
 */

//#include "deca_dbg.h"
#include "deca_interface.h"
#include "deca_device_api.h"

/* Default interface implementation */

int interface_init(struct dwchip_s *chip)
{
    (void)chip;
    return DWT_SUCCESS;
}

void interface_deinit(struct dwchip_s *p)
{
    (void)p;
    return;
}

struct dw_tx_frame_info_s
{
    uint32_t tx_date_dtu; /* 4ns time units: */
    int rx_delay_dly; /* sy: 1.0256us */
    uint32_t rx_timeout_pac; /* SFD Timeout ? */
    int flag; /* flag */
};

int interface_tx_frame(struct dwchip_s *dw, uint8_t *data, size_t len, struct dw_tx_frame_info_s *info)
{
    const struct dwt_ops_s *ops = dw->dwt_driver->dwt_ops;

    if (len)
    {
        struct dwt_rw_data_s wr = { data, len, 0 };
        ops->ioctl(dw, DWT_WRITETXDATA, 0, (void *)&wr);
        struct dwt_tx_fctrl_s txfctrl = { len, 0, 1 };
        ops->ioctl(dw, DWT_WRITETXFCTRL, 0, (void *)&txfctrl); // Ranging bit shall not be set for non-ranging frames
    }

    struct dwt_enable_auto_ack_s ack = {
        .responseDelayTime = 0, // local->ack_time,
        .enable = 0 /*local->ack_time << DW3000_ACK_RESP_ACK_TIM_BIT_OFFSET | info->rx_delay_dly; */
    };

    if (ack.enable)
    {
        ops->ioctl(dw, DWT_ENABLEAUTOACK, 0, (void *)&ack);
    }

    // Setup for delayed Transmit time (units are 4ns)
    if (info->flag & (DWT_START_TX_DELAYED | DWT_START_TX_DLY_REF | DWT_START_TX_DLY_RS | DWT_START_TX_DLY_TS))
    {
        ops->ioctl(dw, DWT_SETDELAYEDTRXTIME, 0, (void *)&info->tx_date_dtu);
    }

    // Setup for delayed Receive after Tx (units are sy = 1.0256 us)
    if (info->rx_delay_dly >= 0)
    {
        ops->ioctl(dw, DWT_SETRXAFTERTXDELAY, 0, (void *)&info->rx_delay_dly);
        ops->ioctl(dw, DWT_SETRXTIMEOUT, 0, (void *)&info->rx_timeout_pac);
    }

    return ops->ioctl(dw, DWT_STARTTX, 0, (void *)&info->flag);
}

uint64_t interface_get_timestamp(struct dwchip_s *dw)
{
    uint64_t ts = 0;
    const struct dwt_ops_s *ops = dw->dwt_driver->dwt_ops;
    ops->ioctl(dw, DWT_READRXTIMESTAMP, 0, (void *)&ts);
    return ts;
}

int interface_rx_disable(struct dwchip_s *dw)
{
    const struct dwt_ops_s *ops = dw->dwt_driver->dwt_ops;
    ops->ioctl(dw, DWT_FORCETRXOFF, 0, 0);
    return DWT_SUCCESS;
}

int interface_rx_enable(struct dwchip_s *dw, struct dw_rx_frame_info_s *info)
{
    int mode;
    if (info->rx_delayed)
    {
        mode = DWT_START_RX_DELAYED;
    }
    else
    {
        mode = DWT_START_RX_IMMEDIATE;
    }
    const struct dwt_ops_s *ops = dw->dwt_driver->dwt_ops;
    ops->compat.rx_enable(dw, mode);
    // ops->rx_enable(dw, mode);
    return DWT_SUCCESS;
}

void interface_get_rx_frame(struct dwchip_s *dw, uint8_t *ptr, size_t len)
{
    (void)dw;
    (void)ptr;
    (void)len;
    return;
}
