#include "subject1_task.h"
#include "Init.h"
#include "Motor.h"
#include "remote_control.h"
#include "record.h"

typedef struct
{
    float distance_m;
    float speed_cmd;
    float steer_deg;
} subject1_segment_t;

static const subject1_segment_t g_cone_simple_path[] =
{
    {0.80f,  SUBJECT1_DEFAULT_SPEED_CMD,    0.0f},
    {1.10f,  SUBJECT1_DEFAULT_SPEED_CMD,   24.0f},
    {1.70f,  SUBJECT1_DEFAULT_SPEED_CMD,  -24.0f},
    {1.70f,  SUBJECT1_DEFAULT_SPEED_CMD,   24.0f},
    {1.10f,  SUBJECT1_DEFAULT_SPEED_CMD,  -18.0f},
    {0.80f,  SUBJECT1_DEFAULT_SPEED_CMD,    0.0f},
};

static const subject1_segment_t g_park_simple_path[] =
{
    {0.50f,  SUBJECT1_DEFAULT_SPEED_CMD,     0.0f},
    {0.85f,  SUBJECT1_REVERSE_SPEED_CMD,   -22.0f},
    {0.75f,  SUBJECT1_REVERSE_SPEED_CMD,    28.0f},
    {0.35f,  SUBJECT1_REVERSE_SPEED_CMD,     0.0f},
    {0.30f,  SUBJECT1_DEFAULT_SPEED_CMD,     0.0f},
};

static subject1_status_t g_subject1;
static uint8 g_ch3_state = 0;
static uint8 g_ch4_state = 0;
static uint8 g_ch5_state = 0;
static uint8 g_ch3_raw = 0;
static uint8 g_ch4_raw = 0;
static uint8 g_ch5_raw = 0;
static uint8 g_ch3_stable = 0;
static uint8 g_ch4_stable = 0;
static uint8 g_ch5_stable = 0;
static uint16 g_self_check_ms = 0;
static uint16 g_rx_candidate_ch1 = SUBJECT1_CH1_NEUTRAL;
static uint16 g_rx_candidate_ch2 = SUBJECT1_CH2_NEUTRAL;
static uint16 g_rx_stable_ms = 0;

/* CH3 record/replay cycle state:
 * 0 = IDLE (ready to record)
 * 1 = RECORDING
 * 2 = IDLE (ready to replay)
 * 3 = REPLAYING
 */
static uint8 g_ch3_cycle = 0;
static car_mode_t g_prev_car_mode = MODE_IDLE;
static uint16 g_buzzer_ms = 0;

static float subject1_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float subject1_limitf(float value, float min_value, float max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}

static float subject1_average_count(void)
{
    return ((float)motor_l.total_encoder + (float)motor_r.total_encoder) * 0.5f;
}

static float subject1_steer_deg_to_cmd(float steer_deg)
{
    steer_deg = subject1_limitf(steer_deg,
                                SUBJECT1_MAX_NEG_STEER_DEG,
                                SUBJECT1_MAX_POS_STEER_DEG);
    return steer_deg * SUBJECT1_STEER_CMD_PER_DEG;
}

static uint8 subject1_channel_edge(uint16 channel, uint16 mid, uint8 *state, uint8 *raw, uint8 *stable)
{
    uint8 now = (channel > mid) ? 1 : 0;

    if(now == *raw)
    {
        if(*stable < 6)
        {
            (*stable)++;
        }
    }
    else
    {
        *raw = now;
        *stable = 0;
    }

    if((*stable >= 6) && (*state != *raw))
    {
        *state = *raw;
        return 1;
    }
    return 0;
}

static void subject1_stop_motion(subject1_mode_t next_mode)
{
    Base_Speed = 0.0f;
    Base_Turn = 0.0f;
    Motor_Stop_All();
    g_subject1.target_speed = 0.0f;
    g_subject1.target_steer_deg = 0.0f;
    g_subject1.mode = next_mode;
    g_subject1.motor_enabled = Motor_Is_Output_Enabled();
}

static uint8 subject1_channel_near(uint16 channel, uint16 center, uint16 margin)
{
    if(channel > (uint16)(center + margin))
    {
        return 0;
    }
    if(channel < (uint16)(center - margin))
    {
        return 0;
    }
    return 1;
}

static uint8 subject1_rx_safe_to_arm(void)
{
    if((0 == uart_receiver.finsh_flag) || (0 == uart_receiver.state))
    {
        return 0;
    }
    if(!subject1_channel_near(uart_receiver.channel[0], SUBJECT1_CH1_NEUTRAL, SUBJECT1_RX_NEUTRAL_MARGIN))
    {
        return 0;
    }
    if(!subject1_channel_near(uart_receiver.channel[1], SUBJECT1_CH2_NEUTRAL, SUBJECT1_RX_NEUTRAL_MARGIN))
    {
        return 0;
    }
    return 1;
}

static void subject1_rx_stability_reset(void)
{
    g_rx_candidate_ch1 = uart_receiver.channel[0];
    g_rx_candidate_ch2 = uart_receiver.channel[1];
    g_rx_stable_ms = 0;
}

static uint8 subject1_rx_stable_to_calibrate(void)
{
    uint16 ch1 = uart_receiver.channel[0];
    uint16 ch2 = uart_receiver.channel[1];

    if(!subject1_rx_safe_to_arm())
    {
        subject1_rx_stability_reset();
        return 0;
    }

    if(!subject1_channel_near(ch1, g_rx_candidate_ch1,
                              SUBJECT1_RX_STABLE_TOLERANCE)
       || !subject1_channel_near(ch2, g_rx_candidate_ch2,
                                 SUBJECT1_RX_STABLE_TOLERANCE))
    {
        g_rx_candidate_ch1 = ch1;
        g_rx_candidate_ch2 = ch2;
        g_rx_stable_ms = 0;
        return 0;
    }

    if(g_rx_stable_ms < SUBJECT1_RX_STABLE_TIME_MS)
    {
        g_rx_stable_ms += 20U;
    }
    return (g_rx_stable_ms >= SUBJECT1_RX_STABLE_TIME_MS) ? 1U : 0U;
}

static uint8 subject1_rx_valid(void)
{
    return ((0 != uart_receiver.finsh_flag) && (0 != uart_receiver.state)) ? 1 : 0;
}

static void subject1_begin_self_check(void)
{
    g_self_check_ms = 0;
    subject1_rx_stability_reset();
    Motor_Set_Output_Enable(0);
    subject1_stop_motion(SUBJECT1_MODE_SELF_CHECK);
    g_subject1.step = 0;
    g_subject1.self_check_ms = 0;
}

static void subject1_start(subject1_mode_t mode)
{
    if(!Motor_Is_Output_Enabled())
    {
        return;
    }

    motor_l.total_encoder = 0;
    motor_r.total_encoder = 0;
    g_subject1.step = 0;
    g_subject1.step_start_count = subject1_average_count();
    g_subject1.mode = mode;
    g_subject1.motor_enabled = Motor_Is_Output_Enabled();
    car_mode = MODE_IDLE;
}

static void subject1_run_segments(const subject1_segment_t *segments, uint8 count, subject1_mode_t finish_mode)
{
    const subject1_segment_t *segment;
    float traveled;
    float target_count;

    if(g_subject1.step >= count)
    {
        subject1_stop_motion(finish_mode);
        return;
    }

    segment = &segments[g_subject1.step];
    traveled = subject1_absf(subject1_average_count() - g_subject1.step_start_count);
    target_count = subject1_absf(segment->distance_m) * SUBJECT1_COUNTS_PER_METER;

    g_subject1.target_speed = segment->speed_cmd;
    g_subject1.target_steer_deg = segment->steer_deg;
    Base_Speed = segment->speed_cmd;
    Base_Turn = subject1_steer_deg_to_cmd(segment->steer_deg);

    if(traveled >= target_count)
    {
        g_subject1.step++;
        g_subject1.step_start_count = subject1_average_count();
    }
}

void subject1_task_init(void)
{
    g_ch3_state = (uart_receiver.channel[2] > SUBJECT1_CH3_MID) ? 1 : 0;
    g_ch4_state = (uart_receiver.channel[3] > SUBJECT1_CH4_MID) ? 1 : 0;
    g_ch5_state = (uart_receiver.channel[4] > SUBJECT1_CH5_MID) ? 1 : 0;
    g_ch3_raw = g_ch3_state;
    g_ch4_raw = g_ch4_state;
    g_ch5_raw = g_ch5_state;
    g_ch3_stable = 6;
    g_ch4_stable = 6;
    g_ch5_stable = 6;

    g_self_check_ms = 0;
    subject1_rx_stability_reset();
    g_ch3_cycle = 0;
    g_prev_car_mode = MODE_IDLE;
    g_buzzer_ms = 0;
    car_mode = MODE_IDLE;

    Motor_Set_Output_Enable(0);
    g_subject1.mode = g_ch5_state ? SUBJECT1_MODE_ESTOP : SUBJECT1_MODE_SELF_CHECK;
    g_subject1.step = 0;
    g_subject1.step_start_count = 0.0f;
    g_subject1.target_speed = 0.0f;
    g_subject1.target_steer_deg = 0.0f;
    g_subject1.self_check_ms = 0;
    g_subject1.motor_enabled = Motor_Is_Output_Enabled();
    g_subject1.gnss_valid = 0;
    g_subject1.gnss_speed = 0.0f;
    g_subject1.gnss_direction = 0.0f;
}

void subject1_task_update_main(void)
{
    uint8 ch3_edge;
    uint8 ch4_edge;
    uint8 ch5_edge;

    remote_control_update_speed_mode();

    if(gnss_flag)
    {
        gnss_flag = 0;
        gnss_data_parse();
        record_gnss_update();
        g_subject1.gnss_valid = gnss.state;
        g_subject1.gnss_speed = gnss.speed;
        g_subject1.gnss_direction = gnss.direction;
    }

    /* Distance resampling and curvature generation are deliberately kept out
     * of the 8 ms ISR; the raw log is compacted here after recording stops. */
    record_process_pending();

    ch3_edge = subject1_channel_edge(uart_receiver.channel[2], SUBJECT1_CH3_MID, &g_ch3_state, &g_ch3_raw, &g_ch3_stable);
    ch4_edge = subject1_channel_edge(uart_receiver.channel[3], SUBJECT1_CH4_MID, &g_ch4_state, &g_ch4_raw, &g_ch4_stable);
    ch5_edge = subject1_channel_edge(uart_receiver.channel[4], SUBJECT1_CH5_MID, &g_ch5_state, &g_ch5_raw, &g_ch5_stable);

    /* A full recording stops in the ISR. Advance CH3 to replay-ready so the
     * next rising edge starts replay instead of requiring an extra toggle. */
    if(g_prev_car_mode == MODE_RECORD && car_mode == MODE_IDLE && g_ch3_cycle == 1)
    {
        g_ch3_cycle = 2;
        gpio_set_level(P33_10, GPIO_HIGH);
        g_buzzer_ms = 8;
    }

    /* ---- 回放自然完成检测 ---- */
    if(g_prev_car_mode == MODE_REPLAY && car_mode == MODE_IDLE && g_ch3_cycle == 3)
    {
        /* replay_step() 在 replay_index >= path_count 时自动调用 stop_replay() */
        gpio_set_level(P33_10, GPIO_HIGH);
        g_buzzer_ms = 25;   /* 25 x 20ms = 500ms */
        g_ch3_cycle = 0;
    }
    g_prev_car_mode = car_mode;

    /* ---- 蜂鸣器超时关闭 ---- */
    if(g_buzzer_ms > 0)
    {
        g_buzzer_ms--;
        if(g_buzzer_ms == 0)
        {
            gpio_set_level(P33_10, GPIO_LOW);
        }
    }

    if(SUBJECT1_MODE_SELF_CHECK == g_subject1.mode)
    {
        if(!Motor_Self_Check_Zero())
        {
            Motor_Set_Output_Enable(0);
            g_self_check_ms = 0;
            g_subject1.self_check_ms = 0;
            g_subject1.motor_enabled = Motor_Is_Output_Enabled();
            return;
        }

        Motor_Set_Output_Enable(0);
        Motor_Stop_All();
        g_subject1.self_check_ms = g_self_check_ms;
        g_subject1.motor_enabled = Motor_Is_Output_Enabled();

        if(ch5_edge && (uart_receiver.channel[4] > SUBJECT1_CH5_MID))
        {
            subject1_stop_motion(SUBJECT1_MODE_ESTOP);
            return;
        }

        if(!subject1_rx_stable_to_calibrate())
        {
            g_self_check_ms = 0;
            g_subject1.self_check_ms = 0;
            return;
        }

        if(g_self_check_ms < SUBJECT1_SELF_CHECK_TIME_MS)
        {
            g_self_check_ms += 20;
            return;
        }

        Init_translate();
        Steer_Apply_Calibrated_Center();
        subject1_stop_motion(SUBJECT1_MODE_MANUAL);
        Motor_Set_Output_Enable(1);
        g_subject1.motor_enabled = Motor_Is_Output_Enabled();
        gpio_set_level(P33_10, GPIO_HIGH);
        g_buzzer_ms = 8;   /* 8 x 20ms = 160ms self-check done beep */
        return;
    }

    if(ch5_edge && (uart_receiver.channel[4] > SUBJECT1_CH5_MID))
    {
        Motor_Set_Output_Enable(0);
        /* 急停时停止录制/回放并重置 CH3 周期 */
        if(car_mode == MODE_RECORD) { stop_record(); }
        if(car_mode == MODE_REPLAY) { stop_replay(); }
        g_ch3_cycle = 0;
        g_buzzer_ms = 0;
        gpio_set_level(P33_10, GPIO_LOW);
        subject1_stop_motion(SUBJECT1_MODE_ESTOP);
        return;
    }

    if(SUBJECT1_MODE_ESTOP == g_subject1.mode)
    {
        Motor_Set_Output_Enable(0);
        Motor_Stop_All();
        g_subject1.motor_enabled = Motor_Is_Output_Enabled();

        if(ch5_edge && (uart_receiver.channel[4] <= SUBJECT1_CH5_MID))
        {
            subject1_begin_self_check();
        }
        return;
    }

    if(!subject1_rx_valid())
    {
        Motor_Set_Output_Enable(0);
        /* 遥控丢帧时停止录制/回放并重置 CH3 周期 */
        if(car_mode == MODE_RECORD) { stop_record(); }
        if(car_mode == MODE_REPLAY) { stop_replay(); }
        g_ch3_cycle = 0;
        g_buzzer_ms = 0;
        gpio_set_level(P33_10, GPIO_LOW);
        subject1_stop_motion(SUBJECT1_MODE_FAULT);
        return;
    }

    /* ---- CH3 录制/回放循环 ---- */
    if(ch3_edge && (uart_receiver.channel[2] > SUBJECT1_CH3_MID))
    {
        switch(g_ch3_cycle)
        {
        case 0:
            /* IDLE → 开始录制 */
            if(SUBJECT1_MODE_MANUAL == g_subject1.mode || SUBJECT1_MODE_DONE == g_subject1.mode)
            {
                start_record();
                if(MODE_RECORD == car_mode)
                {
                    g_ch3_cycle = 1;
                }
            }
            break;
        case 1:
            /* RECORDING → 停止录制 */
            stop_record();
            g_ch3_cycle = 2;
            break;
        case 2:
            /* IDLE → 开始回放 (需有录制数据) */
            if(path_count > 0 && (SUBJECT1_MODE_MANUAL == g_subject1.mode || SUBJECT1_MODE_DONE == g_subject1.mode))
            {
                start_replay();
                if(MODE_REPLAY == car_mode)
                {
                    g_ch3_cycle = 3;
                }
            }
            break;
        case 3:
            /* REPLAYING → 手动停止回放 (不响蜂鸣器) */
            stop_replay();
            g_ch3_cycle = 0;
            break;
        default:
            g_ch3_cycle = 0;
            break;
        }
        /* 按键操作时关闭蜂鸣器 */
        g_buzzer_ms = 0;
        gpio_set_level(P33_10, GPIO_LOW);
        return;
    }

    /* ---- CH4 倒车入库路径 (保持不变) ---- */
    if(ch4_edge && (uart_receiver.channel[3] > SUBJECT1_CH4_MID))
    {
        if(SUBJECT1_MODE_MANUAL == g_subject1.mode || SUBJECT1_MODE_DONE == g_subject1.mode)
        {
            subject1_start(SUBJECT1_MODE_PARK_SIMPLE);
        }
        else
        {
            subject1_stop_motion(SUBJECT1_MODE_MANUAL);
        }
        return;
    }

    if(SUBJECT1_MODE_MANUAL == g_subject1.mode)
    {
        /* 回放时 translate() 会覆盖 replay_step() 设的 Base_Speed/Base_Turn, 跳过 */
        if(car_mode != MODE_REPLAY)
        {
            translate();
        }
        g_subject1.target_speed = Base_Speed;
        g_subject1.target_steer_deg = Base_Turn / SUBJECT1_STEER_CMD_PER_DEG;
        g_subject1.motor_enabled = Motor_Is_Output_Enabled();
    }

    if(SUBJECT1_MODE_FAULT == g_subject1.mode)
    {
        Motor_Set_Output_Enable(0);
        Motor_Stop_All();
        g_subject1.motor_enabled = Motor_Is_Output_Enabled();

        if(subject1_rx_safe_to_arm())
        {
            subject1_begin_self_check();
        }
    }
}

void subject1_task_update_8ms(void)
{
    if(!Motor_Is_Output_Enabled())
    {
        Motor_Stop_All();
        return;
    }

    if(SUBJECT1_MODE_CONE_SIMPLE == g_subject1.mode)
    {
        subject1_run_segments(
            g_cone_simple_path,
            (uint8)(sizeof(g_cone_simple_path) / sizeof(g_cone_simple_path[0])),
            SUBJECT1_MODE_DONE);
    }
    else if(SUBJECT1_MODE_PARK_SIMPLE == g_subject1.mode)
    {
        subject1_run_segments(
            g_park_simple_path,
            (uint8)(sizeof(g_park_simple_path) / sizeof(g_park_simple_path[0])),
            SUBJECT1_MODE_DONE);
    }
}

void subject1_task_get_status(subject1_status_t *status)
{
    if(NULL == status)
    {
        return;
    }
    *status = g_subject1;
}
