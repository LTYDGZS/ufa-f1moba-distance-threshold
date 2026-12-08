#ifndef UFA_ZOOM_H_
#define UFA_ZOOM_H_

#include <stdint.h>

/* Runtime curve for the zoom state machine: speed (Q16 counts/ms) -> factor. */
struct ufa_zoom_params {
    uint32_t enabled;
    uint32_t x[5];
    uint32_t y[5];
};

extern volatile struct ufa_zoom_params ufa_zoom_cfg;

#endif
