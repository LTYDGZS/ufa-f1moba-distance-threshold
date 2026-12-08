#ifndef UFA_ZOOM_H_
#define UFA_ZOOM_H_

#include <stdint.h>

/* Runtime tunables for the zoom factor state machine (all milli units). */
struct ufa_zoom_params {
    uint32_t enabled;
    uint32_t zoom_gain; /* x1000, larger = zoom changes more than movement */
    uint32_t v_low;     /* 0.001 counts/ms */
    uint32_t v_high;
    uint32_t k_in; /* x1000 */
    uint32_t k_out;
    uint32_t accum; /* x1000 per second of slow motion */
    uint32_t t_in;  /* ms */
    uint32_t t_out;
    uint32_t t_cool;
    uint32_t hyst;     /* 0.001 counts/ms */
    uint32_t rate_in;  /* 0.001 Z per second */
    uint32_t rate_out;
    uint32_t zf_min; /* 0.001 */
    uint32_t zf_max;
    uint32_t alpha; /* 0.001 */
};

extern volatile struct ufa_zoom_params ufa_zoom_cfg;

#endif
