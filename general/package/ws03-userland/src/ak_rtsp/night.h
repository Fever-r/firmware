#pragma once
#include <stdint.h>

int  night_start(void);
void night_stop(void);

typedef enum {
    NIGHT_MODE_AUTO              = 0,
    NIGHT_MODE_FORCE_DAY         = 1,
    NIGHT_MODE_FORCE_NIGHT       = 2,
    NIGHT_MODE_FORCE_NIGHT_NO_IR = 3,
} night_override_t;

typedef struct {
    uint32_t         trigger_hw_exp;
    uint32_t         day_hw_exp;
    int              confirm_samples;
    int              lock_ms;
    night_override_t override;
} night_tuning_t;

void night_get_tuning(night_tuning_t *out);
void night_set_tuning(const night_tuning_t *in);
int  night_is_night(void);       /* 0 = day, 1 = night (with IR), 2 = night_no_ir */
