#ifndef OWT_ZLAC8015D_DRV_H
#define OWT_ZLAC8015D_DRV_H

#include "motor_driver.h"
#include "zlac_canopen.h"

typedef struct {
    owt_zlac_t zlac;
} owt_zlac_drv_t;

const owt_motor_ops_t *zlac8015d_get_ops(void);
owt_zlac_t            *zlac8015d_core(owt_zlac_drv_t *drv);

/* Synchronous bounded-timeout SDO inspector for CLI `zlac read` / `zlac write` */
bool zlac8015d_cli_sdo_read(owt_zlac_drv_t *drv, uint16_t idx, uint8_t sub,
                            uint32_t *val_out, uint32_t *abort_out, uint32_t timeout_ms);
bool zlac8015d_cli_sdo_write(owt_zlac_drv_t *drv, uint16_t idx, uint8_t sub,
                             uint8_t nbytes, uint32_t val,
                             uint32_t *abort_out, uint32_t timeout_ms);

#endif /* OWT_ZLAC8015D_DRV_H */
