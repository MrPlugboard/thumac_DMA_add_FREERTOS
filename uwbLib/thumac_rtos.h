#ifndef THUMAC_RTOS_H
#define THUMAC_RTOS_H

#include "rand_rgrsp_type.h"

typedef struct {
    uint8 self_id;
    uint8 peer_id;
    int16 pdoa1[RAND_RGRSP_PDOA_WIN_LEN];
    int16 pdoa2[RAND_RGRSP_PDOA_WIN_LEN];
} aoa_event_t;

void thumac_aoa_submit(const aoa_event_t *sample);

#endif
