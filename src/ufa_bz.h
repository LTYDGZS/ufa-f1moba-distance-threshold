/*
 * Shared runtime parameters for the ballistic-Z processor.
 *
 * win_accel owns the persisted config and publishes these values here; the
 * ballistic processor reads them on every report so the user can retune from
 * the config tool without rebuilding.
 */

#ifndef UFA_BZ_H_
#define UFA_BZ_H_

#include <stdint.h>

struct ufa_bz_params {
    uint32_t enabled;    /* 0 = hold Z at 1.0 */
    uint32_t v_low;      /* 0.001 counts/ms */
    uint32_t v_high;     /* 0.001 counts/ms */
    uint32_t k_up;       /* x1000 */
    uint32_t k_down;     /* x1000 */
    uint32_t k_down_max; /* x1000 */
    uint32_t t_hold;     /* ms */
    uint32_t z_min;      /* x1000 */
    uint32_t z_max;      /* x1000 */
    uint32_t up_rate;    /* 0.001 Z per second */
    uint32_t out_cap;    /* max |delta| per report, 0 = unlimited */
};

extern volatile struct ufa_bz_params ufa_bz_cfg;

#endif /* UFA_BZ_H_ */
