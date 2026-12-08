#ifndef UFA_ZOOM_H_
#define UFA_ZOOM_H_

#include <stdint.h>

/* Two independent curves: growing (zoom in) and shrinking (zoom out). */
struct ufa_zoom_params {
    uint32_t enabled;
    uint32_t grow_x[5];
    uint32_t grow_y[5];
    uint32_t shrink_x[5];
    uint32_t shrink_y[5];
};

extern volatile struct ufa_zoom_params ufa_zoom_cfg;

#endif
