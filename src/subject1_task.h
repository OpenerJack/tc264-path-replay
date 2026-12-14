#ifndef CODE_SUBJECT1_TASK_H_
#define CODE_SUBJECT1_TASK_H_

#include "zf_common_headfile.h"

#define SUBJECT1_CH3_MID                    (992)
#define SUBJECT1_CH4_MID                    (992)
#define SUBJECT1_CH5_MID                    (992)
#define SUBJECT1_CH1_NEUTRAL                (992)
#define SUBJECT1_CH2_NEUTRAL                (992)
#define SUBJECT1_RX_NEUTRAL_MARGIN          (220)
#define SUBJECT1_RX_STABLE_TOLERANCE        (4)
#define SUBJECT1_RX_STABLE_TIME_MS          (1000)
#define SUBJECT1_SELF_CHECK_TIME_MS         (3000)

#define SUBJECT1_COUNTS_PER_METER           (1250.0f)
#define SUBJECT1_DEFAULT_SPEED_CMD          (1800.0f)
#define SUBJECT1_REVERSE_SPEED_CMD          (-1200.0f)
#define SUBJECT1_MAX_POS_STEER_DEG          (28.0f)
#define SUBJECT1_MAX_NEG_STEER_DEG          (-22.0f)
#define SUBJECT1_STEER_CMD_PER_DEG          (32.0f)

typedef enum
{
    SUBJECT1_MODE_SELF_CHECK = 0,
    SUBJECT1_MODE_MANUAL = 1,
    SUBJECT1_MODE_CONE_SIMPLE = 2,
    SUBJECT1_MODE_PARK_SIMPLE = 3,
    SUBJECT1_MODE_DONE = 4,
    SUBJECT1_MODE_ESTOP = 5,
    SUBJECT1_MODE_FAULT = 6,
} subject1_mode_t;

typedef struct
{
    subject1_mode_t mode;
    uint8 step;
    float step_start_count;
    float target_speed;
    float target_steer_deg;
    uint16 self_check_ms;
    uint8 motor_enabled;
    uint8 gnss_valid;
    float gnss_speed;
    float gnss_direction;
} subject1_status_t;

void subject1_task_init(void);
void subject1_task_update_main(void);
void subject1_task_update_8ms(void);
void subject1_task_get_status(subject1_status_t *status);

#endif
