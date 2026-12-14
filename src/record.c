/*
 * record.c - bounded-RAM path recording and replay.
 */

#include "record.h"
#include <math.h>
#include <string.h>

static path_point_t path[PATH_MAX_SAMPLES];

/* Preserve the complete 40 ms trajectory and its 225 s capacity, while a
 * compact side log timestamps material steering changes on the native 8 ms
 * trajectory clock. */
typedef struct {
    uint16 time_tick;
    int16  steer_cmd;
    uint32 travel_count;
} steer_event_t;

#define STEER_EVENT_MAX              (1024U)
#define STEER_EVENT_CHANGE_TICKS     (32)
#define STEER_EVENT_CENTER_TICKS     (16)
#define STEER_EVENT_TRAVEL_TOLERANCE (2.0f)

static steer_event_t steer_events[STEER_EVENT_MAX];
static uint16 record_elapsed_ticks = 0U;
static uint16 replay_steer_event_index = 0U;
static uint16 final_segment_duration_ms = PATH_SAMPLE_PERIOD_MS;
static volatile float record_abs_travel_count = 0.0f;
static volatile float replay_abs_travel_count = 0.0f;

static volatile float enc_l_sum = 0.0f;
static volatile float enc_r_sum = 0.0f;
static volatile float record_enc_l_sum = 0.0f;
static volatile float record_enc_r_sum = 0.0f;
static uint8 record_tick_divider = 0;
static uint8 replay_control_divider = 0;
static uint16 replay_no_progress_ticks = 0;
static uint16 replay_path_count = 0;
static uint8 path_finalize_pending = 0;

typedef struct {
    float q0;
    float q1;
    float q2;
    float q3;
    float integral_x;
    float integral_y;
    float integral_z;
    float yaw;
    float roll;
    float pitch;
    float yaw_rate_dps;
    float mag_norm_reference;
    float last_mag_norm;
    uint16 update_count;
} imu_fusion_state_t;

static imu_fusion_state_t imu_fusion;
static float idle_gyro_bias_x = 0.0f;
static float idle_gyro_bias_y = 0.0f;
static float idle_gyro_bias_z = 0.0f;
static uint16 idle_gyro_bias_samples = 0;
static int16 imu_last_acc_x = 0;
static int16 imu_last_acc_y = 0;
static int16 imu_last_acc_z = 0;
static int16 imu_last_gyro_x = 0;
static int16 imu_last_gyro_y = 0;
static int16 imu_last_gyro_z = 0;
static int16 imu_last_mag_x = 0;
static int16 imu_last_mag_y = 0;
static int16 imu_last_mag_z = 0;
static uint8 imu_acc_sample_valid = 0;
static uint8 imu_gyro_sample_valid = 0;
static uint8 imu_mag_sample_valid = 0;
static uint16 imu_gyro_valid_samples = 0;
static uint8 imu_gyro_reject_streak = 0;
static float imu_gyro_lpf_x_dps = 0.0f;
static float imu_gyro_lpf_y_dps = 0.0f;
static float imu_gyro_lpf_z_dps = 0.0f;
static uint8 imu_gyro_lpf_ready = 0;
static float record_turn_gyro_correlation = 0.0f;
static float record_turn_encoder_correlation = 0.0f;
static float odom_x_f_mm = 0.0f;
static float odom_y_f_mm = 0.0f;
static float odom_yaw_rad = 0.0f;
static float odom_velocity_f_mmps = 0.0f;
static float odom_last_ds_mm = 0.0f;
static float replay_travel_f_mm = 0.0f;
static uint16 replay_last_nearest = 0;
static float replay_target_l_f_count = 0.0f;
static float replay_target_r_f_count = 0.0f;
static float replay_actual_l_f_count = 0.0f;
static float replay_actual_r_f_count = 0.0f;
static float replay_target_travel_f_mm = 0.0f;

typedef struct {
    double latitude;
    double longitude;
    float speed_kmh;
    uint16 sequence;
    uint8 valid;
} record_gnss_snapshot_t;

static volatile record_gnss_snapshot_t gnss_snapshot;
static uint16 gnss_consumed_sequence = 0;
static double gnss_origin_latitude = 0.0;
static double gnss_origin_longitude = 0.0;
static float gnss_alignment_rad = 0.0f;
static uint8 gnss_origin_valid = 0;
static uint8 gnss_alignment_valid = 0;

#define PATH_ISR_DT_S              ((float)PATH_ISR_PERIOD_MS * 0.001f)
#define PATH_DEG_TO_RAD            (0.0174532925f)
#define PATH_RAD_TO_DEG            (57.2957795f)
#define PATH_RAD_TO_DEG100         (5729.578f)
#define PATH_DEG100_TO_RAD         (0.000174532925f)
#define AHRS_ACC_KP                (1.8f)
#define AHRS_MAG_KP                (0.00f)
#define AHRS_KI                    (0.025f)
#define AHRS_INTEGRAL_LIMIT        (0.20f)
#define AHRS_ACC_NORM_TOLERANCE_G  (0.35f)
#define AHRS_MAG_NORM_TOLERANCE    (0.55f)
#define AHRS_DYNAMIC_ACC_WEIGHT    (0.35f)
#define AHRS_DYNAMIC_MAG_WEIGHT    (0.00f)
#define AHRS_MAG_REFERENCE_ALPHA   (0.01f)
#define AHRS_MAG_INNOVATION_START  (0.15f)
#define AHRS_MAG_INNOVATION_STOP   (0.45f)
#define AHRS_MIN_VECTOR_SQ         (1.0f)
#define AHRS_MIN_HORIZONTAL_SQ     (0.000001f)
#define AHRS_READY_SAMPLES         (128U)
#define ODOM_LEFT_MM_PER_COUNT     (0.800f)
#define ODOM_RIGHT_MM_PER_COUNT    (0.800f)
#define ODOM_TRACK_MM              (640.0f)
#define ODOM_WHEELBASE_MM          (670.0f)
#define ODOM_STEER_TICKS_PER_DEG   (32.0f)
#define ODOM_STEER_TO_YAW_SIGN     (-1.0f)
#define ODOM_GYRO_WEIGHT           (0.35f)
#define ODOM_ENCODER_WEIGHT        (0.45f)
#define ODOM_STEER_WEIGHT          (0.20f)
#define REPLAY_CONTROL_DIVIDER     (1U)
#define MOTOR_CONTROL_PERIOD_MS    (2U)
#define PATH_ENCODER_TICKS_PER_SAMPLE ((float)PATH_SAMPLE_PERIOD_MS / (float)MOTOR_CONTROL_PERIOD_MS)
#define REPLAY_NO_PROGRESS_TICKS   (375U)
#define REPLAY_STALL_SPEED_MIN     (500.0f)
#define REPLAY_WHEEL_ERROR_KP      (4.0f)
#define REPLAY_WHEEL_ERROR_LIMIT   (1200.0f)
#define REPLAY_WHEEL_MIN_COMMAND   (700.0f)
#define REPLAY_SEGMENT_COUNT_TOLERANCE (1.0f)
#define REPLAY_FINAL_COUNT_TOLERANCE (3.0f)
#define REPLAY_FINAL_SETTLE_MAX_MS  (1500U)
#define REPLAY_HEADING_GAIN        (0.08f)
#define REPLAY_HEADING_TICK_LIMIT  (96.0f)
#define REPLAY_CROSS_TICK_PER_MM   (0.04f)
#define REPLAY_CROSS_TICK_LIMIT    (60.0f)
#define REPLAY_STEER_TRACK_GAIN    (0.80f)
#define REPLAY_STEER_TRACK_LIMIT   (160.0f)
#define REPLAY_SPEED_CMD_LIMIT     (9500.0f)
#define REPLAY_HEADING_WARNING_DEG (75.0f)
#define REPLAY_CROSS_WARNING_MM    (1200.0f)
#define RECORD_CORRELATION_TURN_MIN (120.0f)
#define RECORD_CORRELATION_GYRO_MIN (0.0005f)
#define RECORD_CORRELATION_WHEEL_MIN (1.0f)
#define IDLE_SPEED_LIMIT           (60.0f)
#define IDLE_ENCODER_LIMIT         (2.0f)
#define IDLE_GYRO_RAW_LIMIT        (1200.0f)
#define IDLE_GYRO_FILTER_ALPHA     (0.02f)
#define IMU_GYRO_RAW_ABS_LIMIT     (6000.0f)
#define IMU_ACC_RAW_ABS_LIMIT      (30000.0f)
#define IMU_MAG_RAW_ABS_LIMIT      (32000.0f)
#define IMU_GYRO_LPF_ALPHA         (0.25f)
#define IMU_GYRO_STARTUP_LIMIT     (1200.0f)
#define IMU_GYRO_IDLE_STEP_LIMIT   (180.0f)
#define IMU_GYRO_DYNAMIC_STEP_LIMIT (300.0f)
#define IMU_YAW_RATE_IDLE_BOUND_DPS (4.0f)
#define IMU_YAW_RATE_BASE_BOUND_DPS (6.0f)
#define IMU_YAW_RATE_PER_TURN_TICK  (0.10f)
#define IMU_YAW_RATE_MAX_BOUND_DPS  (120.0f)
#define GNSS_MIN_SATELLITES          (5U)
#define GNSS_ALIGNMENT_DISTANCE_MM   (2000.0f)
#define GNSS_CORRECTION_GAIN         (0.02f)
#define GNSS_REJECT_DISTANCE_MM      (5000.0f)

volatile car_mode_t car_mode = MODE_IDLE;
volatile uint16 path_count = 0;
volatile uint16 replay_index = 0;
volatile uint32 record_duration_ms = 0U;
volatile uint16 steer_event_count = 0;
volatile uint8 steer_event_overflow = 0;
volatile uint8 path_record_full = 0;
volatile int16 replay_heading_error_deg10 = 0;
volatile int16 replay_wheel_diff_error = 0;
volatile int16 replay_cross_track_error = 0;
volatile int16 replay_along_track_error = 0;
volatile uint8 replay_stall_fault = 0;
volatile uint8 replay_pose_warning = 0;
volatile int8 replay_gyro_control_sign = 1;
volatile int8 replay_encoder_control_sign = 1;
volatile uint16 replay_timeout_count = 0;
volatile int16 replay_nearest_index = 0;
volatile int16 replay_target_curvature_q10000 = 0;
volatile int32 odom_x_mm = 0;
volatile int32 odom_y_mm = 0;
volatile int16 odom_yaw_deg10 = 0;
volatile int16 odom_velocity_mmps = 0;
volatile int32 path_total_length_mm = 0;
volatile int32 replay_travel_mm = 0;
volatile int32 replay_target_left_count = 0;
volatile int32 replay_target_right_count = 0;
volatile int32 replay_actual_left_count = 0;
volatile int32 replay_actual_right_count = 0;
volatile float replay_left_wheel_command = 0.0f;
volatile float replay_right_wheel_command = 0.0f;
volatile uint32 replay_elapsed_ms = 0U;
volatile int16 imu_fused_yaw_deg10 = 0;
volatile int16 imu_fused_roll_deg10 = 0;
volatile int16 imu_fused_pitch_deg10 = 0;
volatile int16 imu_yaw_rate_deg10 = 0;
volatile uint8 imu_acc_quality_pct = 0;
volatile uint8 imu_mag_quality_pct = 0;
volatile uint8 imu_fusion_ready = 0;
volatile uint16 imu_gyro_reject_count = 0;

static float replay_limitf(float value, float min_value, float max_value)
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

static float replay_wrap_heading(float heading)
{
    while(heading > 3.1415927f)
    {
        heading -= 6.2831853f;
    }
    while(heading < -3.1415927f)
    {
        heading += 6.2831853f;
    }
    return heading;
}

static int16 record_float_to_int16(float value)
{
    if(value > 32767.0f)
    {
        return (int16)32767;
    }
    if(value < -32768.0f)
    {
        return (int16)-32768;
    }
    return (int16)value;
}

static float record_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void record_capture_steer_event(uint8 force)
{
    int16 current = (int16)Motor_Steer_Limit_Target(Base_Turn);
    int16 previous;
    int32 change;
    uint8 center_crossing;

    if(0U == steer_event_count)
    {
        steer_events[0].time_tick = record_elapsed_ticks;
        steer_events[0].steer_cmd = current;
        steer_events[0].travel_count =
            (uint32)(record_abs_travel_count + 0.5f);
        steer_event_count = 1U;
        return;
    }

    previous = steer_events[steer_event_count - 1U].steer_cmd;
    change = (int32)current - (int32)previous;
    if(change < 0) change = -change;
    center_crossing = ((current >= -STEER_EVENT_CENTER_TICKS)
                    && (current <= STEER_EVENT_CENTER_TICKS)
                    && ((previous < -STEER_EVENT_CENTER_TICKS)
                     || (previous > STEER_EVENT_CENTER_TICKS))) ? 1U : 0U;
    if(!force && change < STEER_EVENT_CHANGE_TICKS && !center_crossing)
    {
        return;
    }
    if(current == previous)
    {
        return;
    }
    if(steer_event_count >= STEER_EVENT_MAX)
    {
        steer_event_overflow = 1U;
        return;
    }
    steer_events[steer_event_count].time_tick = record_elapsed_ticks;
    steer_events[steer_event_count].steer_cmd = current;
    steer_events[steer_event_count].travel_count =
        (uint32)(record_abs_travel_count + 0.5f);
    steer_event_count++;
}

static uint8 imu_raw_vector_valid(int16 x, int16 y, int16 z, float abs_limit)
{
    if((0 == x) && (0 == y) && (0 == z))
    {
        return 0U;
    }
    if((record_absf((float)x) > abs_limit)
       || (record_absf((float)y) > abs_limit)
       || (record_absf((float)z) > abs_limit))
    {
        return 0U;
    }
    return 1U;
}

static uint8 imu_gyro_candidate_valid(int16 x, int16 y, int16 z)
{
    float step_limit;

    if(!imu_raw_vector_valid(x, y, z, IMU_GYRO_RAW_ABS_LIMIT))
    {
        return 0U;
    }
    if(!imu_gyro_sample_valid)
    {
        return ((record_absf((float)x) <= IMU_GYRO_STARTUP_LIMIT)
             && (record_absf((float)y) <= IMU_GYRO_STARTUP_LIMIT)
             && (record_absf((float)z) <= IMU_GYRO_STARTUP_LIMIT)) ? 1U : 0U;
    }

    step_limit = (record_absf(Base_Speed) <= IDLE_SPEED_LIMIT
               && record_absf(motor_l.encoder_speed) <= IDLE_ENCODER_LIMIT
               && record_absf(motor_r.encoder_speed) <= IDLE_ENCODER_LIMIT)
               ? IMU_GYRO_IDLE_STEP_LIMIT : IMU_GYRO_DYNAMIC_STEP_LIMIT;
    if((record_absf((float)x - (float)imu_last_gyro_x) > step_limit)
       || (record_absf((float)y - (float)imu_last_gyro_y) > step_limit)
       || (record_absf((float)z - (float)imu_last_gyro_z) > step_limit))
    {
        return 0U;
    }
    return 1U;
}

static float imu_fast_inv_sqrt(float value)
{
    union {
        float f;
        uint32 u;
    } conv;
    float half_value;

    if(value <= 0.0f)
    {
        return 0.0f;
    }

    half_value = value * 0.5f;
    conv.f = value;
    conv.u = 0x5f3759dfU - (conv.u >> 1);
    conv.f = conv.f * (1.5f - half_value * conv.f * conv.f);
    conv.f = conv.f * (1.5f - half_value * conv.f * conv.f);
    return conv.f;
}

static uint8 imu_quality_to_percent(float quality)
{
    quality = replay_limitf(quality, 0.0f, 1.0f);
    return (uint8)(quality * 100.0f + 0.5f);
}

static void imu_fusion_reset(void)
{
    memset(&imu_fusion, 0, sizeof(imu_fusion));
    imu_fusion.q0 = 1.0f;
    imu_fused_yaw_deg10 = 0;
    imu_fused_roll_deg10 = 0;
    imu_fused_pitch_deg10 = 0;
    imu_acc_quality_pct = 0;
    imu_mag_quality_pct = 0;
    imu_fusion_ready = 0;
}

void record_imu_update(void)
{
    uint32 interrupt_state;
    int16 raw_acc_x;
    int16 raw_acc_y;
    int16 raw_acc_z;
    int16 raw_gyro_x;
    int16 raw_gyro_y;
    int16 raw_gyro_z;
    int16 raw_mag_x;
    int16 raw_mag_y;
    int16 raw_mag_z;
    float ax;
    float ay;
    float az;
    float mx;
    float my;
    float mz;
    float gyro_factor = imu963ra_transition_factor[1];
    float acc_factor = imu963ra_transition_factor[0];
    float gx_dps;
    float gy_dps;
    float gz_dps;
    float yaw_rate_bound_dps;
    float gx;
    float gy;
    float gz;
    float acc_sq;
    float mag_sq;
    float inv_norm;
    float acc_norm_g;
    float mag_norm;
    float acc_weight = 0.0f;
    float mag_weight = 0.0f;
    float acc_ex = 0.0f;
    float acc_ey = 0.0f;
    float acc_ez = 0.0f;
    float mag_ex = 0.0f;
    float mag_ey = 0.0f;
    float mag_ez = 0.0f;
    float mag_innovation;
    float mag_innovation_sq;
    float mag_direction_weight;
    float q0 = imu_fusion.q0;
    float q1 = imu_fusion.q1;
    float q2 = imu_fusion.q2;
    float q3 = imu_fusion.q3;
    float q0q0;
    float q0q1;
    float q0q2;
    float q0q3;
    float q1q1;
    float q1q2;
    float q1q3;
    float q2q2;
    float q2q3;
    float q3q3;
    float halfvx;
    float halfvy;
    float halfvz;
    float hx;
    float hy;
    float bx;
    float bz;
    float horizontal_mag_sq;
    float halfwx;
    float halfwy;
    float halfwz;
    float feedback_x;
    float feedback_y;
    float feedback_z;
    float qa;
    float qb;
    float qc;
    float sin_pitch;
    float gravity_x;
    float gravity_y;
    float gravity_z;

    interrupt_state = interrupt_global_disable();
    /* Sensor mounting: sensor Z points forward, X points left and Y points
     * upward. Convert to the vehicle frame X-forward, Y-left, Z-up before
     * running the AHRS. This is a cyclic permutation and preserves handedness. */
    raw_acc_x = imu963ra_acc_x;
    raw_acc_y = imu963ra_acc_y;
    raw_acc_z = imu963ra_acc_z;
    raw_gyro_x = imu963ra_gyro_x;
    raw_gyro_y = imu963ra_gyro_y;
    raw_gyro_z = imu963ra_gyro_z;
    raw_mag_x = imu963ra_mag_x;
    raw_mag_y = imu963ra_mag_y;
    raw_mag_z = imu963ra_mag_z;
    interrupt_global_enable(interrupt_state);

    if(imu_raw_vector_valid(raw_acc_x, raw_acc_y, raw_acc_z,
                            IMU_ACC_RAW_ABS_LIMIT))
    {
        imu_last_acc_x = raw_acc_x;
        imu_last_acc_y = raw_acc_y;
        imu_last_acc_z = raw_acc_z;
        imu_acc_sample_valid = 1U;
    }
    if(imu_gyro_candidate_valid(raw_gyro_x, raw_gyro_y, raw_gyro_z))
    {
        imu_last_gyro_x = raw_gyro_x;
        imu_last_gyro_y = raw_gyro_y;
        imu_last_gyro_z = raw_gyro_z;
        imu_gyro_sample_valid = 1U;
        imu_gyro_reject_streak = 0;
        if(imu_gyro_valid_samples < 65535U)
        {
            imu_gyro_valid_samples++;
        }
    }
    else
    {
        if(imu_gyro_reject_count < 65535U)
        {
            imu_gyro_reject_count++;
        }
        if(imu_gyro_reject_streak < 255U)
        {
            imu_gyro_reject_streak++;
        }
        if((imu_gyro_reject_streak >= 25U)
           && (record_absf(Base_Speed) <= IDLE_SPEED_LIMIT)
           && (record_absf(motor_l.encoder_speed) <= IDLE_ENCODER_LIMIT)
           && (record_absf(motor_r.encoder_speed) <= IDLE_ENCODER_LIMIT))
        {
            imu_gyro_sample_valid = 0;
            imu_gyro_lpf_ready = 0;
            imu_gyro_reject_streak = 0;
        }
    }
    if(imu_raw_vector_valid(raw_mag_x, raw_mag_y, raw_mag_z,
                            IMU_MAG_RAW_ABS_LIMIT))
    {
        imu_last_mag_x = raw_mag_x;
        imu_last_mag_y = raw_mag_y;
        imu_last_mag_z = raw_mag_z;
        imu_mag_sample_valid = 1U;
    }

    ax = imu_acc_sample_valid ? (float)imu_last_acc_z : 0.0f;
    ay = imu_acc_sample_valid ? (float)imu_last_acc_x : 0.0f;
    az = imu_acc_sample_valid ? (float)imu_last_acc_y : 0.0f;
    mx = imu_mag_sample_valid ? (float)imu_last_mag_z : 0.0f;
    my = imu_mag_sample_valid ? (float)imu_last_mag_x : 0.0f;
    mz = imu_mag_sample_valid ? (float)imu_last_mag_y : 0.0f;
    gx_dps = imu_gyro_sample_valid ? (float)imu_last_gyro_z : 0.0f;
    gy_dps = imu_gyro_sample_valid ? (float)imu_last_gyro_x : 0.0f;
    gz_dps = imu_gyro_sample_valid ? (float)imu_last_gyro_y : 0.0f;

    if(gyro_factor <= 0.0f)
    {
        gyro_factor = 14.3f;
    }
    if(acc_factor <= 0.0f)
    {
        acc_factor = 4098.0f;
    }

    gx_dps = (gx_dps - idle_gyro_bias_z) / gyro_factor;
    gy_dps = (gy_dps - idle_gyro_bias_x) / gyro_factor;
    gz_dps = (gz_dps - idle_gyro_bias_y) / gyro_factor;
    if(!imu_gyro_lpf_ready)
    {
        imu_gyro_lpf_x_dps = gx_dps;
        imu_gyro_lpf_y_dps = gy_dps;
        imu_gyro_lpf_z_dps = gz_dps;
        imu_gyro_lpf_ready = 1U;
    }
    else
    {
        imu_gyro_lpf_x_dps += (gx_dps - imu_gyro_lpf_x_dps)
                            * IMU_GYRO_LPF_ALPHA;
        imu_gyro_lpf_y_dps += (gy_dps - imu_gyro_lpf_y_dps)
                            * IMU_GYRO_LPF_ALPHA;
        imu_gyro_lpf_z_dps += (gz_dps - imu_gyro_lpf_z_dps)
                            * IMU_GYRO_LPF_ALPHA;
    }
    gx_dps = imu_gyro_lpf_x_dps;
    gy_dps = imu_gyro_lpf_y_dps;
    gz_dps = imu_gyro_lpf_z_dps;
    if((record_absf(Base_Speed) <= IDLE_SPEED_LIMIT)
       && (record_absf(motor_l.encoder_speed) <= IDLE_ENCODER_LIMIT)
       && (record_absf(motor_r.encoder_speed) <= IDLE_ENCODER_LIMIT))
    {
        yaw_rate_bound_dps = IMU_YAW_RATE_IDLE_BOUND_DPS;
    }
    else
    {
        yaw_rate_bound_dps = IMU_YAW_RATE_BASE_BOUND_DPS
                           + record_absf(Base_Turn)
                           * IMU_YAW_RATE_PER_TURN_TICK;
        yaw_rate_bound_dps = replay_limitf(yaw_rate_bound_dps,
                                            IMU_YAW_RATE_IDLE_BOUND_DPS,
                                            IMU_YAW_RATE_MAX_BOUND_DPS);
    }
    gz_dps = replay_limitf(gz_dps, -yaw_rate_bound_dps, yaw_rate_bound_dps);
    gx = gx_dps * PATH_DEG_TO_RAD;
    gy = gy_dps * PATH_DEG_TO_RAD;
    gz = gz_dps * PATH_DEG_TO_RAD;

    q0q0 = q0 * q0;
    q0q1 = q0 * q1;
    q0q2 = q0 * q2;
    q0q3 = q0 * q3;
    q1q1 = q1 * q1;
    q1q2 = q1 * q2;
    q1q3 = q1 * q3;
    q2q2 = q2 * q2;
    q2q3 = q2 * q3;
    q3q3 = q3 * q3;

    acc_sq = ax * ax + ay * ay + az * az;
    if(acc_sq > AHRS_MIN_VECTOR_SQ)
    {
        inv_norm = imu_fast_inv_sqrt(acc_sq);
        acc_norm_g = (acc_sq * inv_norm) / acc_factor;
        acc_weight = 1.0f
                   - record_absf(acc_norm_g - 1.0f) / AHRS_ACC_NORM_TOLERANCE_G;
        acc_weight = replay_limitf(acc_weight, 0.0f, 1.0f);
        if(record_absf(Base_Speed) > IDLE_SPEED_LIMIT
           || record_absf(motor_l.encoder_speed) > IDLE_ENCODER_LIMIT
           || record_absf(motor_r.encoder_speed) > IDLE_ENCODER_LIMIT)
        {
            acc_weight *= AHRS_DYNAMIC_ACC_WEIGHT;
        }
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        halfvx = q1q3 - q0q2;
        halfvy = q0q1 + q2q3;
        halfvz = q0q0 - 0.5f + q3q3;
        acc_ex = ay * halfvz - az * halfvy;
        acc_ey = az * halfvx - ax * halfvz;
        acc_ez = ax * halfvy - ay * halfvx;
    }

    mag_sq = mx * mx + my * my + mz * mz;
    if(mag_sq > AHRS_MIN_VECTOR_SQ)
    {
        inv_norm = imu_fast_inv_sqrt(mag_sq);
        mag_norm = mag_sq * inv_norm;
        imu_fusion.last_mag_norm = mag_norm;
        if(imu_fusion.mag_norm_reference <= 1.0f)
        {
            imu_fusion.mag_norm_reference = mag_norm;
        }
        mag_weight = 1.0f
                   - record_absf(mag_norm / imu_fusion.mag_norm_reference - 1.0f)
                     / AHRS_MAG_NORM_TOLERANCE;
        mag_weight = replay_limitf(mag_weight, 0.0f, 1.0f);
        if(record_absf(Base_Speed) > IDLE_SPEED_LIMIT)
        {
            mag_weight *= AHRS_DYNAMIC_MAG_WEIGHT;
        }
        mx *= inv_norm;
        my *= inv_norm;
        mz *= inv_norm;

        hx = 2.0f * (mx * (0.5f - q2q2 - q3q3)
             + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
        hy = 2.0f * (mx * (q1q2 + q0q3)
             + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
        horizontal_mag_sq = hx * hx + hy * hy;
        if(horizontal_mag_sq > AHRS_MIN_HORIZONTAL_SQ)
        {
            bx = horizontal_mag_sq * imu_fast_inv_sqrt(horizontal_mag_sq);
            bz = 2.0f * (mx * (q1q3 - q0q2)
                 + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));
            halfwx = bx * (0.5f - q2q2 - q3q3) + bz * (q1q3 - q0q2);
            halfwy = bx * (q1q2 - q0q3) + bz * (q0q1 + q2q3);
            halfwz = bx * (q0q2 + q1q3) + bz * (0.5f - q1q1 - q2q2);
            mag_ex = my * halfwz - mz * halfwy;
            mag_ey = mz * halfwx - mx * halfwz;
            mag_ez = mx * halfwy - my * halfwx;
            if(imu_fusion_ready)
            {
                mag_innovation_sq = mag_ex * mag_ex
                                  + mag_ey * mag_ey
                                  + mag_ez * mag_ez;
                if(mag_innovation_sq
                   > (AHRS_MAG_INNOVATION_START * AHRS_MAG_INNOVATION_START))
                {
                    mag_innovation = mag_innovation_sq
                                   * imu_fast_inv_sqrt(mag_innovation_sq);
                    mag_direction_weight =
                        (AHRS_MAG_INNOVATION_STOP - mag_innovation)
                        / (AHRS_MAG_INNOVATION_STOP - AHRS_MAG_INNOVATION_START);
                    mag_weight *= replay_limitf(mag_direction_weight, 0.0f, 1.0f);
                }
            }
        }
        else
        {
            mag_weight = 0.0f;
        }
    }
    else
    {
        imu_fusion.last_mag_norm = 0.0f;
    }

    feedback_x = AHRS_ACC_KP * acc_weight * acc_ex
               + AHRS_MAG_KP * mag_weight * mag_ex;
    feedback_y = AHRS_ACC_KP * acc_weight * acc_ey
               + AHRS_MAG_KP * mag_weight * mag_ey;
    feedback_z = AHRS_ACC_KP * acc_weight * acc_ez
               + AHRS_MAG_KP * mag_weight * mag_ez;
    imu_fusion.integral_x += AHRS_KI * acc_weight * acc_ex
                           * PATH_ISR_DT_S;
    imu_fusion.integral_y += AHRS_KI * acc_weight * acc_ey
                           * PATH_ISR_DT_S;
    imu_fusion.integral_z += AHRS_KI * acc_weight * acc_ez
                           * PATH_ISR_DT_S;
    imu_fusion.integral_x = replay_limitf(imu_fusion.integral_x,
                                          -AHRS_INTEGRAL_LIMIT, AHRS_INTEGRAL_LIMIT);
    imu_fusion.integral_y = replay_limitf(imu_fusion.integral_y,
                                          -AHRS_INTEGRAL_LIMIT, AHRS_INTEGRAL_LIMIT);
    imu_fusion.integral_z = replay_limitf(imu_fusion.integral_z,
                                          -AHRS_INTEGRAL_LIMIT, AHRS_INTEGRAL_LIMIT);
    gx += feedback_x + imu_fusion.integral_x;
    gy += feedback_y + imu_fusion.integral_y;
    gz += feedback_z + imu_fusion.integral_z;

    gx *= 0.5f * PATH_ISR_DT_S;
    gy *= 0.5f * PATH_ISR_DT_S;
    gz *= 0.5f * PATH_ISR_DT_S;
    qa = q0;
    qb = q1;
    qc = q2;
    q0 += -qb * gx - qc * gy - q3 * gz;
    q1 +=  qa * gx + qc * gz - q3 * gy;
    q2 +=  qa * gy - qb * gz + q3 * gx;
    q3 +=  qa * gz + qb * gy - qc * gx;
    inv_norm = imu_fast_inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= inv_norm;
    q1 *= inv_norm;
    q2 *= inv_norm;
    q3 *= inv_norm;
    imu_fusion.q0 = q0;
    imu_fusion.q1 = q1;
    imu_fusion.q2 = q2;
    imu_fusion.q3 = q3;

    imu_fusion.roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                             1.0f - 2.0f * (q1 * q1 + q2 * q2));
    sin_pitch = 2.0f * (q0 * q2 - q3 * q1);
    sin_pitch = replay_limitf(sin_pitch, -1.0f, 1.0f);
    imu_fusion.pitch = asinf(sin_pitch);
    imu_fusion.yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                            1.0f - 2.0f * (q2 * q2 + q3 * q3));

    gravity_x = 2.0f * (q1 * q3 - q0 * q2);
    gravity_y = 2.0f * (q0 * q1 + q2 * q3);
    gravity_z = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    imu_fusion.yaw_rate_dps = gx_dps * gravity_x
                            + gy_dps * gravity_y
                            + gz_dps * gravity_z;
    imu_yaw_rate_deg10 = record_float_to_int16(imu_fusion.yaw_rate_dps * 10.0f);

    if(imu_fusion.update_count < 65535U)
    {
        imu_fusion.update_count++;
    }
    imu_acc_quality_pct = imu_quality_to_percent(acc_weight);
    imu_mag_quality_pct = imu_quality_to_percent(mag_weight);
    if((imu_fusion.update_count >= AHRS_READY_SAMPLES)
       && (imu_gyro_valid_samples >= AHRS_READY_SAMPLES)
       && (imu_acc_quality_pct >= 20U))
    {
        imu_fusion_ready = 1U;
    }
    imu_fused_roll_deg10 = record_float_to_int16(imu_fusion.roll * PATH_RAD_TO_DEG * 10.0f);
    imu_fused_pitch_deg10 = record_float_to_int16(imu_fusion.pitch * PATH_RAD_TO_DEG * 10.0f);
    imu_fused_yaw_deg10 = record_float_to_int16(imu_fusion.yaw * PATH_RAD_TO_DEG * 10.0f);
}

static void record_take_encoder_sum(float *left, float *right)
{
    uint32 interrupt_state = interrupt_global_disable();

    *left = enc_l_sum;
    *right = enc_r_sum;
    enc_l_sum = 0.0f;
    enc_r_sum = 0.0f;
    interrupt_global_enable(interrupt_state);
}

static void record_reset_encoder_sum(void)
{
    float unused_left;
    float unused_right;

    record_take_encoder_sum(&unused_left, &unused_right);
}

static void record_take_sample_encoder_sum(float *left, float *right)
{
    uint32 interrupt_state = interrupt_global_disable();

    *left = record_enc_l_sum;
    *right = record_enc_r_sum;
    record_enc_l_sum = 0.0f;
    record_enc_r_sum = 0.0f;
    interrupt_global_enable(interrupt_state);
}

static void record_reset_sample_encoder_sum(void)
{
    float unused_left;
    float unused_right;

    record_take_sample_encoder_sum(&unused_left, &unused_right);
}

static int32 record_float_to_int32(float value)
{
    if(value > 2147483000.0f) return (int32)2147483000;
    if(value < -2147483000.0f) return (int32)-2147483000;
    return (int32)value;
}

static void odom_publish(void)
{
    odom_x_mm = record_float_to_int32(odom_x_f_mm);
    odom_y_mm = record_float_to_int32(odom_y_f_mm);
    odom_yaw_deg10 = record_float_to_int16(odom_yaw_rad * PATH_RAD_TO_DEG * 10.0f);
    odom_velocity_mmps = record_float_to_int16(odom_velocity_f_mmps);
}

static void odom_reset(void)
{
    odom_x_f_mm = 0.0f;
    odom_y_f_mm = 0.0f;
    odom_yaw_rad = 0.0f;
    odom_velocity_f_mmps = 0.0f;
    odom_last_ds_mm = 0.0f;
    gnss_consumed_sequence = gnss_snapshot.sequence;
    gnss_origin_valid = 0;
    gnss_alignment_valid = 0;
    record_reset_encoder_sum();
    odom_publish();
}

static void odom_apply_gnss(void)
{
    record_gnss_snapshot_t sample;
    uint32 interrupt_state;
    double lat_rad;
    float east_mm;
    float north_mm;
    float local_x_mm;
    float local_y_mm;
    float dx;
    float dy;
    float error_sq;

    interrupt_state = interrupt_global_disable();
    sample = gnss_snapshot;
    interrupt_global_enable(interrupt_state);
    if(!sample.valid || sample.sequence == gnss_consumed_sequence)
    {
        return;
    }
    gnss_consumed_sequence = sample.sequence;
    if(!gnss_origin_valid)
    {
        gnss_origin_latitude = sample.latitude;
        gnss_origin_longitude = sample.longitude;
        gnss_origin_valid = 1U;
        return;
    }

    lat_rad = gnss_origin_latitude * (double)PATH_DEG_TO_RAD;
    north_mm = (float)((sample.latitude - gnss_origin_latitude)
             * 111319.4908 * 1000.0);
    east_mm = (float)((sample.longitude - gnss_origin_longitude)
            * 111319.4908 * cos(lat_rad) * 1000.0);
    if(!gnss_alignment_valid)
    {
        float gnss_distance_sq = east_mm * east_mm + north_mm * north_mm;
        float odom_distance_sq = odom_x_f_mm * odom_x_f_mm + odom_y_f_mm * odom_y_f_mm;
        if(gnss_distance_sq >= GNSS_ALIGNMENT_DISTANCE_MM * GNSS_ALIGNMENT_DISTANCE_MM
           && odom_distance_sq >= GNSS_ALIGNMENT_DISTANCE_MM * GNSS_ALIGNMENT_DISTANCE_MM
           && sample.speed_kmh >= 2.0f)
        {
            gnss_alignment_rad = atan2f(odom_y_f_mm, odom_x_f_mm)
                               - atan2f(north_mm, east_mm);
            gnss_alignment_valid = 1U;
        }
        return;
    }

    local_x_mm = east_mm * cosf(gnss_alignment_rad)
               - north_mm * sinf(gnss_alignment_rad);
    local_y_mm = east_mm * sinf(gnss_alignment_rad)
               + north_mm * cosf(gnss_alignment_rad);
    dx = local_x_mm - odom_x_f_mm;
    dy = local_y_mm - odom_y_f_mm;
    error_sq = dx * dx + dy * dy;
    if(error_sq <= GNSS_REJECT_DISTANCE_MM * GNSS_REJECT_DISTANCE_MM)
    {
        odom_x_f_mm += dx * GNSS_CORRECTION_GAIN;
        odom_y_f_mm += dy * GNSS_CORRECTION_GAIN;
    }
}

static void odom_step(void)
{
    float enc_l_delta;
    float enc_r_delta;
    float dl_mm;
    float dr_mm;
    float ds_mm;
    float gyro_delta;
    float encoder_delta;
    float steer_delta;
    float steer_rad;
    float yaw_delta;
    float mid_yaw;

    record_take_encoder_sum(&enc_l_delta, &enc_r_delta);
    dl_mm = enc_l_delta * ODOM_LEFT_MM_PER_COUNT;
    dr_mm = enc_r_delta * ODOM_RIGHT_MM_PER_COUNT;
    ds_mm = (dl_mm + dr_mm) * 0.5f;
    gyro_delta = imu_fusion.yaw_rate_dps * PATH_DEG_TO_RAD * PATH_ISR_DT_S;
    encoder_delta = (dr_mm - dl_mm) / ODOM_TRACK_MM;
    /* The rack feedback sign is opposite to the left-positive vehicle yaw
     * convention.  Keep steering, rear-wheel differential and gyro yaw in
     * the same frame instead of letting the steering term cancel them. */
    steer_rad = ODOM_STEER_TO_YAW_SIGN
              * ((float)Angle / ODOM_STEER_TICKS_PER_DEG) * PATH_DEG_TO_RAD;
    steer_delta = (ds_mm / ODOM_WHEELBASE_MM) * tanf(steer_rad);
    if(record_absf(ds_mm) < 0.20f)
    {
        yaw_delta = gyro_delta;
    }
    else
    {
        yaw_delta = ODOM_GYRO_WEIGHT * gyro_delta
                  + ODOM_ENCODER_WEIGHT * encoder_delta
                  + ODOM_STEER_WEIGHT * steer_delta;
    }
    mid_yaw = odom_yaw_rad + yaw_delta * 0.5f;
    odom_x_f_mm += ds_mm * cosf(mid_yaw);
    odom_y_f_mm += ds_mm * sinf(mid_yaw);
    odom_yaw_rad = replay_wrap_heading(odom_yaw_rad + yaw_delta);
    odom_velocity_f_mmps += ((ds_mm / PATH_ISR_DT_S) - odom_velocity_f_mmps) * 0.25f;
    odom_last_ds_mm = ds_mm;
    if(MODE_REPLAY == car_mode)
    {
        replay_travel_f_mm += record_absf(ds_mm);
        replay_travel_mm = record_float_to_int32(replay_travel_f_mm);
        replay_actual_l_f_count += enc_l_delta;
        replay_actual_r_f_count += enc_r_delta;
        replay_actual_left_count = record_float_to_int32(replay_actual_l_f_count);
        replay_actual_right_count = record_float_to_int32(replay_actual_r_f_count);
    }
    odom_apply_gnss();
    odom_publish();
}

static void replay_reset_runtime(void)
{
    replay_index = 0;
    replay_path_count = 0;
    replay_control_divider = 0;
    replay_no_progress_ticks = 0;
    replay_pose_warning = 0;
    replay_last_nearest = 0;
    replay_heading_error_deg10 = 0;
    replay_wheel_diff_error = 0;
    replay_cross_track_error = 0;
    replay_along_track_error = 0;
    replay_nearest_index = 0;
    replay_target_curvature_q10000 = 0;
    replay_gyro_control_sign = 1;
    replay_encoder_control_sign = 1;
    replay_target_l_f_count = 0.0f;
    replay_target_r_f_count = 0.0f;
    replay_actual_l_f_count = 0.0f;
    replay_actual_r_f_count = 0.0f;
    replay_target_travel_f_mm = 0.0f;
    replay_target_left_count = 0;
    replay_target_right_count = 0;
    replay_actual_left_count = 0;
    replay_actual_right_count = 0;
    replay_left_wheel_command = 0.0f;
    replay_right_wheel_command = 0.0f;
    replay_elapsed_ms = 0U;
    replay_steer_event_index = 0U;
    replay_abs_travel_count = 0.0f;
    record_reset_encoder_sum();
}

static uint16 replay_segment_duration(uint16 index)
{
    if(index == (replay_path_count - 1U))
    {
        return final_segment_duration_ms;
    }
    return PATH_SAMPLE_PERIOD_MS;
}

static float replay_wheel_command(int16 segment_delta,
                                  float cumulative_error,
                                  uint16 segment_duration_ms)
{
    float motor_ticks = (float)segment_duration_ms
                      / (float)MOTOR_CONTROL_PERIOD_MS;
    float target_per_tick;
    float command;
    float correction = replay_limitf(cumulative_error * REPLAY_WHEEL_ERROR_KP,
                                     -REPLAY_WHEEL_ERROR_LIMIT,
                                     REPLAY_WHEEL_ERROR_LIMIT);

    if(motor_ticks < 1.0f) motor_ticks = 1.0f;
    target_per_tick = (float)segment_delta / motor_ticks;
    command = Motor_Encoder_Target_To_Command(target_per_tick);

    command += correction;
    if(record_absf(cumulative_error) >= REPLAY_SEGMENT_COUNT_TOLERANCE
       && record_absf(command) < REPLAY_WHEEL_MIN_COMMAND)
    {
        command = (cumulative_error < 0.0f)
                ? -REPLAY_WHEEL_MIN_COMMAND : REPLAY_WHEEL_MIN_COMMAND;
    }
    /* Do not reverse within a recorded one-way segment.  If inertia has
     * already carried this wheel past its cumulative target, hold it stopped
     * and let the following samples catch up instead of introducing a false
     * opposite-direction pulse. */
    if(segment_delta > 0 && command < 0.0f) command = 0.0f;
    if(segment_delta < 0 && command > 0.0f) command = 0.0f;
    return replay_limitf(command, -REPLAY_SPEED_CMD_LIMIT, REPLAY_SPEED_CMD_LIMIT);
}

static float replay_target_motion_direction(const path_point_t *target)
{
    int32 delta_sum = (int32)target->enc_l_delta + (int32)target->enc_r_delta;

    if(delta_sum > 1) return 1.0f;
    if(delta_sum < -1) return -1.0f;
    if(target->speed_cmd > 0) return 1.0f;
    if(target->speed_cmd < 0) return -1.0f;
    return (Base_Speed < 0.0f) ? -1.0f : 1.0f;
}

void record_init(void)
{
    car_mode = MODE_IDLE;
    memset(path, 0, sizeof(path));
    gnss_snapshot.latitude = 0.0;
    gnss_snapshot.longitude = 0.0;
    gnss_snapshot.speed_kmh = 0.0f;
    gnss_snapshot.sequence = 0U;
    gnss_snapshot.valid = 0U;
    path_count = 0;
    path_record_full = 0;
    path_finalize_pending = 0;
    path_total_length_mm = 0;
    record_duration_ms = 0U;
    final_segment_duration_ms = PATH_SAMPLE_PERIOD_MS;
    record_abs_travel_count = 0.0f;
    replay_travel_mm = 0;
    replay_travel_f_mm = 0.0f;
    record_reset_sample_encoder_sum();
    replay_timeout_count = 0;
    replay_stall_fault = 0;
    record_tick_divider = 0;
    idle_gyro_bias_x = (float)imu963ra_gyro_x;
    idle_gyro_bias_y = (float)imu963ra_gyro_y;
    idle_gyro_bias_z = (float)imu963ra_gyro_z;
    idle_gyro_bias_samples = 0;
    imu_acc_sample_valid = 0;
    imu_gyro_sample_valid = 0;
    imu_mag_sample_valid = 0;
    imu_gyro_valid_samples = 0;
    imu_gyro_reject_streak = 0;
    imu_gyro_lpf_ready = 0;
    imu_gyro_reject_count = 0;
    imu_fusion_reset();
    replay_reset_runtime();
    odom_reset();
}

void record_background_step(void)
{
    float gyro_x;
    float gyro_y;
    float gyro_z;

    if(MODE_IDLE != car_mode) return;
    if(record_absf(Base_Speed) > IDLE_SPEED_LIMIT
       || record_absf(motor_l.encoder_speed) > IDLE_ENCODER_LIMIT
       || record_absf(motor_r.encoder_speed) > IDLE_ENCODER_LIMIT) return;
    if(!imu_gyro_sample_valid) return;
    gyro_x = (float)imu_last_gyro_x;
    gyro_y = (float)imu_last_gyro_y;
    gyro_z = (float)imu_last_gyro_z;
    if(record_absf(gyro_x) > IDLE_GYRO_RAW_LIMIT
       || record_absf(gyro_y) > IDLE_GYRO_RAW_LIMIT
       || record_absf(gyro_z) > IDLE_GYRO_RAW_LIMIT) return;

    if(0U == idle_gyro_bias_samples)
    {
        idle_gyro_bias_x = gyro_x;
        idle_gyro_bias_y = gyro_y;
        idle_gyro_bias_z = gyro_z;
    }
    else
    {
        idle_gyro_bias_x += (gyro_x - idle_gyro_bias_x) * IDLE_GYRO_FILTER_ALPHA;
        idle_gyro_bias_y += (gyro_y - idle_gyro_bias_y) * IDLE_GYRO_FILTER_ALPHA;
        idle_gyro_bias_z += (gyro_z - idle_gyro_bias_z) * IDLE_GYRO_FILTER_ALPHA;
    }
    if(idle_gyro_bias_samples < 65535U) idle_gyro_bias_samples++;
    if(imu_fusion.last_mag_norm > 1.0f)
    {
        imu_fusion.mag_norm_reference +=
            (imu_fusion.last_mag_norm - imu_fusion.mag_norm_reference)
            * AHRS_MAG_REFERENCE_ALPHA;
    }
}

void record_encoder_accumulate(void)
{
    enc_l_sum += motor_l.encoder_raw;
    enc_r_sum += motor_r.encoder_raw;
    if(MODE_RECORD == car_mode)
    {
        record_enc_l_sum += motor_l.encoder_raw;
        record_enc_r_sum += motor_r.encoder_raw;
        record_abs_travel_count +=
            (record_absf(motor_l.encoder_raw)
           + record_absf(motor_r.encoder_raw)) * 0.5f;
    }
    else if(MODE_REPLAY == car_mode)
    {
        replay_abs_travel_count +=
            (record_absf(motor_l.encoder_raw)
           + record_absf(motor_r.encoder_raw)) * 0.5f;
    }
}

void record_gnss_update(void)
{
    uint32 interrupt_state;
    uint8 valid = (gnss.state && gnss.satellite_used >= GNSS_MIN_SATELLITES) ? 1U : 0U;
    interrupt_state = interrupt_global_disable();
    gnss_snapshot.latitude = (gnss.ns == 'S') ? -gnss.latitude : gnss.latitude;
    gnss_snapshot.longitude = (gnss.ew == 'W') ? -gnss.longitude : gnss.longitude;
    gnss_snapshot.speed_kmh = gnss.speed;
    gnss_snapshot.valid = valid;
    gnss_snapshot.sequence++;
    interrupt_global_enable(interrupt_state);
}

void record_sample(void)
{
    float turn_cmd;
    float gyro_step;
    float wheel_step;
    float enc_l_delta;
    float enc_r_delta;
    float motion_direction;

    if(MODE_RECORD != car_mode) return;
    if(record_elapsed_ticks < 65535U) record_elapsed_ticks++;
    record_duration_ms = (uint32)record_elapsed_ticks * PATH_ISR_PERIOD_MS;
    record_capture_steer_event(0U);
    odom_step();
    turn_cmd = Base_Turn;
    gyro_step = imu_fusion.yaw_rate_dps * PATH_ISR_DT_S;
    wheel_step = ((motor_r.encoder_speed * ODOM_RIGHT_MM_PER_COUNT)
                - (motor_l.encoder_speed * ODOM_LEFT_MM_PER_COUNT));
    motion_direction = (Base_Speed < 0.0f) ? -1.0f : 1.0f;
    if(record_absf(turn_cmd) >= RECORD_CORRELATION_TURN_MIN
       && record_absf(Base_Speed) > IDLE_SPEED_LIMIT)
    {
        if(record_absf(gyro_step) >= RECORD_CORRELATION_GYRO_MIN)
            record_turn_gyro_correlation += turn_cmd * gyro_step
                                          * motion_direction;
        if(record_absf(wheel_step) >= RECORD_CORRELATION_WHEEL_MIN)
            record_turn_encoder_correlation += turn_cmd * wheel_step
                                             * motion_direction;
    }

    record_tick_divider++;
    if(record_tick_divider < PATH_SAMPLE_DIVIDER) return;
    record_tick_divider = 0;
    if(path_count >= PATH_MAX_SAMPLES)
    {
        path_record_full = 1U;
        car_mode = MODE_IDLE;
        path_finalize_pending = 1U;
        return;
    }
    record_take_sample_encoder_sum(&enc_l_delta, &enc_r_delta);
    path[path_count].x_cm = record_float_to_int16(odom_x_f_mm * 0.1f);
    path[path_count].y_cm = record_float_to_int16(odom_y_f_mm * 0.1f);
    path[path_count].heading_deg100 = record_float_to_int16(odom_yaw_rad * PATH_RAD_TO_DEG100);
    path[path_count].speed_cmd = record_float_to_int16(Base_Speed * 0.1f);
    path[path_count].steer_cmd = record_float_to_int16(Base_Turn);
    path[path_count].steer_tick = record_float_to_int16((float)Angle);
    path[path_count].enc_l_delta = record_float_to_int16(enc_l_delta);
    path[path_count].enc_r_delta = record_float_to_int16(enc_r_delta);
    path_count++;
    if(path_count >= PATH_MAX_SAMPLES)
    {
        path_record_full = 1U;
        car_mode = MODE_IDLE;
        path_finalize_pending = 1U;
    }
}

void record_process_pending(void)
{
    uint16 index;
    float distance_mm;
    float ds_mm;

    if(!path_finalize_pending || MODE_REPLAY == car_mode) return;
    path_finalize_pending = 0U;
    distance_mm = 0.0f;
    for(index = 1U; index < path_count; index++)
    {
        ds_mm = ((float)path[index].enc_l_delta * ODOM_LEFT_MM_PER_COUNT
               + (float)path[index].enc_r_delta * ODOM_RIGHT_MM_PER_COUNT) * 0.5f;
        distance_mm += record_absf(ds_mm);
    }
    path_total_length_mm = record_float_to_int32(distance_mm);
}

static void replay_add_target_point(uint16 index)
{
    float ds_mm;

    replay_target_l_f_count += (float)path[index].enc_l_delta;
    replay_target_r_f_count += (float)path[index].enc_r_delta;
    ds_mm = ((float)path[index].enc_l_delta * ODOM_LEFT_MM_PER_COUNT
           + (float)path[index].enc_r_delta * ODOM_RIGHT_MM_PER_COUNT) * 0.5f;
    replay_target_travel_f_mm += record_absf(ds_mm);
    replay_target_left_count = record_float_to_int32(replay_target_l_f_count);
    replay_target_right_count = record_float_to_int32(replay_target_r_f_count);
}

void replay_step(void)
{
    path_point_t *target;
    path_point_t *steer_target;
    float target_x_mm;
    float target_y_mm;
    float dx;
    float dy;
    float target_heading;
    float heading_error;
    float heading_error_deg;
    float cross_error_mm;
    float along_error_mm;
    float left_error_count;
    float right_error_count;
    float wheel_diff_error_count;
    float heading_correction;
    float cross_correction;
    float steer_tracking_correction;
    float desired_steer_tick;
    float motion_direction;
    float segment_phase;
    float expected_left_count;
    float expected_right_count;
    float recorded_steer_command;
    uint32 segment_start_ms;
    uint16 segment_duration_ms;

    if(MODE_REPLAY != car_mode) return;
    odom_step();
    if(replay_elapsed_ms <= (0xFFFFFFFFU - PATH_ISR_PERIOD_MS))
    {
        replay_elapsed_ms += PATH_ISR_PERIOD_MS;
    }
    replay_control_divider++;
    if(replay_control_divider < REPLAY_CONTROL_DIVIDER) return;
    replay_control_divider = 0;
    if(replay_path_count < 2U)
    {
        stop_replay();
        return;
    }

    /* Wheel-distance targets advance on the original 40 ms trajectory clock.
     * Steering transitions use their separate 8 ms time-and-travel anchors
     * below, so a slightly slower replay cannot enter or leave a turn early. */
    while((replay_index + 1U) < replay_path_count
          && replay_elapsed_ms >= ((uint32)replay_index * PATH_SAMPLE_PERIOD_MS))
    {
        /* The segment that has just elapsed is now a completed wheel-distance
         * target.  Previously the next complete 40 ms delta was added before
         * the wheels had travelled it, so the PI correction was permanently
         * one segment ahead and replay distance ran fast. */
        replay_add_target_point(replay_index);
        replay_index++;
    }
    replay_nearest_index = (int16)replay_index;
    target = &path[replay_index];
    steer_target = &path[replay_index - 1U];
    while((replay_steer_event_index + 1U) < steer_event_count
          && replay_elapsed_ms >=
             ((uint32)steer_events[replay_steer_event_index + 1U].time_tick
              * PATH_ISR_PERIOD_MS)
          && (replay_abs_travel_count + STEER_EVENT_TRAVEL_TOLERANCE) >=
             (float)steer_events[replay_steer_event_index + 1U].travel_count)
    {
        replay_steer_event_index++;
    }
    if((steer_event_count > 0U) && !steer_event_overflow)
    {
        recorded_steer_command =
            (float)steer_events[replay_steer_event_index].steer_cmd;
    }
    else
    {
        recorded_steer_command = (float)steer_target->steer_cmd;
    }
    segment_start_ms = ((uint32)replay_index - 1U) * PATH_SAMPLE_PERIOD_MS;
    segment_duration_ms = replay_segment_duration(replay_index);
    segment_phase = (float)(replay_elapsed_ms - segment_start_ms)
                  / (float)segment_duration_ms;
    segment_phase = replay_limitf(segment_phase, 0.0f, 1.0f);
    expected_left_count = replay_target_l_f_count
                        + (float)target->enc_l_delta * segment_phase;
    expected_right_count = replay_target_r_f_count
                         + (float)target->enc_r_delta * segment_phase;
    replay_target_left_count = record_float_to_int32(expected_left_count);
    replay_target_right_count = record_float_to_int32(expected_right_count);
    target_x_mm = ((float)steer_target->x_cm
                + ((float)target->x_cm - (float)steer_target->x_cm)
                * segment_phase) * 10.0f;
    target_y_mm = ((float)steer_target->y_cm
                + ((float)target->y_cm - (float)steer_target->y_cm)
                * segment_phase) * 10.0f;
    dx = target_x_mm - odom_x_f_mm;
    dy = target_y_mm - odom_y_f_mm;
    target_heading = (float)steer_target->heading_deg100 * PATH_DEG100_TO_RAD
                   + replay_wrap_heading(
                       ((float)target->heading_deg100
                      - (float)steer_target->heading_deg100)
                       * PATH_DEG100_TO_RAD) * segment_phase;
    target_heading = replay_wrap_heading(target_heading);
    heading_error = replay_wrap_heading(target_heading - odom_yaw_rad);
    heading_error_deg = heading_error * PATH_RAD_TO_DEG;
    cross_error_mm = -sinf(target_heading) * dx + cosf(target_heading) * dy;
    along_error_mm = cosf(target_heading) * dx + sinf(target_heading) * dy;
    replay_target_curvature_q10000 = 0;

    left_error_count = expected_left_count - replay_actual_l_f_count;
    right_error_count = expected_right_count - replay_actual_r_f_count;
    wheel_diff_error_count = (expected_right_count - expected_left_count)
                           - (replay_actual_r_f_count - replay_actual_l_f_count);
    motion_direction = replay_target_motion_direction(target);
    heading_correction = heading_error_deg * ODOM_STEER_TICKS_PER_DEG
                       * REPLAY_HEADING_GAIN
                       * (float)replay_encoder_control_sign
                       * motion_direction;
    heading_correction = replay_limitf(heading_correction,
                                       -REPLAY_HEADING_TICK_LIMIT,
                                       REPLAY_HEADING_TICK_LIMIT);
    cross_correction = replay_limitf(cross_error_mm * REPLAY_CROSS_TICK_PER_MM,
                                      -REPLAY_CROSS_TICK_LIMIT,
                                      REPLAY_CROSS_TICK_LIMIT);
    cross_correction *= (float)replay_encoder_control_sign;
    /* Preserve the actual front-wheel trajectory as well as the remote
     * target.  This bounded outer correction removes run-to-run actuator lag
     * without replacing the recorded remote steering command. */
    steer_tracking_correction = replay_limitf(
        ((float)steer_target->steer_tick - (float)Angle) * REPLAY_STEER_TRACK_GAIN,
        -REPLAY_STEER_TRACK_LIMIT,
        REPLAY_STEER_TRACK_LIMIT);
    /* The event log supplies 8 ms transition timing.  If it ever overflows,
     * recorded_steer_command safely falls back to path[index-1], whose command
     * belongs to the beginning of this 40 ms wheel-distance interval. */
    desired_steer_tick = recorded_steer_command
                       + steer_tracking_correction
                       + heading_correction + cross_correction;
#if MOTOR_BENCH_TEST
    /* Suspended validation has no real chassis yaw or GNSS displacement, but
     * it can and should validate recorded front-wheel angle tracking. */
    desired_steer_tick = recorded_steer_command
                       + steer_tracking_correction;
#endif
    Base_Turn = Motor_Steer_Limit_Target(desired_steer_tick);

    replay_left_wheel_command = replay_wheel_command(target->enc_l_delta,
                                                     left_error_count,
                                                     segment_duration_ms);
    replay_right_wheel_command = replay_wheel_command(target->enc_r_delta,
                                                      right_error_count,
                                                      segment_duration_ms);
    Base_Speed = (replay_left_wheel_command + replay_right_wheel_command) * 0.5f;

    replay_heading_error_deg10 = record_float_to_int16(heading_error_deg * 10.0f);
    replay_cross_track_error = record_float_to_int16(cross_error_mm);
    replay_along_track_error = record_float_to_int16(along_error_mm);
    replay_wheel_diff_error = record_float_to_int16(wheel_diff_error_count);

    /* IMU/GNSS pose is secondary to the recorded commands and wheel counts.
     * A disagreement remains visible in telemetry, but it must not truncate a
     * valid encoder-driven replay. */
    replay_pose_warning = 0U;
    if(record_absf(heading_error_deg) > REPLAY_HEADING_WARNING_DEG)
    {
        replay_pose_warning |= 1U;
    }
    if(record_absf(cross_error_mm) > REPLAY_CROSS_WARNING_MM)
    {
        replay_pose_warning |= 2U;
    }

    /* Do not stop merely because wall-clock time elapsed: a slower wheel
     * response would leave the parking manoeuvre short.  Hold the final
     * recorded steering command and let the cumulative encoder loop close,
     * with a hard 1.5 s bound for safety if a wheel cannot reach target. */
    if(replay_index >= (replay_path_count - 1U)
       && replay_elapsed_ms >= record_duration_ms
       && ((record_absf(left_error_count) <= REPLAY_FINAL_COUNT_TOLERANCE
         && record_absf(right_error_count) <= REPLAY_FINAL_COUNT_TOLERANCE)
        || replay_elapsed_ms >=
           (record_duration_ms + REPLAY_FINAL_SETTLE_MAX_MS)))
    {
        stop_replay();
        return;
    }

    if(replay_index > replay_last_nearest)
    {
        replay_no_progress_ticks = 0;
        replay_last_nearest = replay_index;
    }
    else if(record_absf(Base_Speed) >= REPLAY_STALL_SPEED_MIN)
    {
        if(replay_no_progress_ticks < 65535U) replay_no_progress_ticks++;
        if(replay_no_progress_ticks >= REPLAY_NO_PROGRESS_TICKS)
        {
            stop_replay();
            replay_stall_fault = 1U;
            if(replay_timeout_count < 65535U) replay_timeout_count++;
            return;
        }
    }
}

void start_record(void)
{
    car_mode = MODE_IDLE;
    replay_reset_runtime();
    memset(path, 0, sizeof(path));
    path_count = 1U;
    path_record_full = 0;
    path_finalize_pending = 0;
    path_total_length_mm = 0;
    record_duration_ms = 0U;
    final_segment_duration_ms = PATH_SAMPLE_PERIOD_MS;
    replay_travel_mm = 0;
    replay_travel_f_mm = 0.0f;
    replay_timeout_count = 0;
    replay_stall_fault = 0;
    record_tick_divider = 0;
    record_elapsed_ticks = 0U;
    record_abs_travel_count = 0.0f;
    steer_event_count = 0U;
    steer_event_overflow = 0U;
    record_reset_sample_encoder_sum();
    record_turn_gyro_correlation = 0.0f;
    record_turn_encoder_correlation = 0.0f;
    odom_reset();
    /* Sample zero is the command/feedback at the beginning of the first
     * interval.  Later points retain end-of-interval pose and wheel deltas. */
    path[0].x_cm = 0;
    path[0].y_cm = 0;
    path[0].heading_deg100 = 0;
    path[0].speed_cmd = record_float_to_int16(Base_Speed * 0.1f);
    path[0].steer_cmd = record_float_to_int16(Base_Turn);
    path[0].steer_tick = record_float_to_int16((float)Angle);
    path[0].enc_l_delta = 0;
    path[0].enc_r_delta = 0;
    record_capture_steer_event(1U);
    car_mode = MODE_RECORD;
}

void stop_record(void)
{
    if(MODE_RECORD == car_mode)
    {
        float enc_l_delta;
        float enc_r_delta;

        record_capture_steer_event(1U);
        record_take_sample_encoder_sum(&enc_l_delta, &enc_r_delta);
        /* Keep the final partial interval even when its wheel delta is zero.
         * Its exact duration preserves a last steering/parking command that
         * would otherwise be silently truncated by up to 32 ms. */
        if(path_count < PATH_MAX_SAMPLES && record_tick_divider > 0U)
        {
            final_segment_duration_ms =
                (uint16)record_tick_divider * PATH_ISR_PERIOD_MS;
            path[path_count].x_cm = record_float_to_int16(odom_x_f_mm * 0.1f);
            path[path_count].y_cm = record_float_to_int16(odom_y_f_mm * 0.1f);
            path[path_count].heading_deg100 = record_float_to_int16(
                odom_yaw_rad * PATH_RAD_TO_DEG100);
            path[path_count].speed_cmd = record_float_to_int16(Base_Speed * 0.1f);
            path[path_count].steer_cmd = record_float_to_int16(Base_Turn);
            path[path_count].steer_tick = record_float_to_int16((float)Angle);
            path[path_count].enc_l_delta = record_float_to_int16(enc_l_delta);
            path[path_count].enc_r_delta = record_float_to_int16(enc_r_delta);
            path_count++;
        }
        car_mode = MODE_IDLE;
        path_finalize_pending = 1U;
    }
}

void start_replay(void)
{
    record_process_pending();
    car_mode = MODE_IDLE;
    replay_reset_runtime();
    if(path_count < 2U)
    {
        Base_Speed = 0.0f;
        Base_Turn = 0.0f;
        return;
    }
    replay_path_count = path_count;
    replay_timeout_count = 0;
    replay_stall_fault = 0;
    replay_travel_f_mm = 0.0f;
    replay_travel_mm = 0;
    /* This chassis has a negative command-to-left-yaw steering sign.  A
     * direction-normalised recording can override the fallback if hardware
     * polarity changes, while a weak/zero correlation remains safe. */
    replay_gyro_control_sign = (record_turn_gyro_correlation > 0.0f) ? 1 : -1;
    replay_encoder_control_sign = (record_turn_encoder_correlation > 0.0f) ? 1 : -1;
    motor_l.total_encoder = 0;
    motor_r.total_encoder = 0;
    odom_reset();
    replay_index = 1U;
    replay_elapsed_ms = 0U;
    if((steer_event_count > 0U) && !steer_event_overflow)
    {
        Base_Turn = Motor_Steer_Limit_Target((float)steer_events[0].steer_cmd);
    }
    else
    {
        Base_Turn = Motor_Steer_Limit_Target((float)path[0].steer_cmd);
    }
    replay_left_wheel_command = replay_wheel_command(
        path[replay_index].enc_l_delta, 0.0f,
        replay_segment_duration(replay_index));
    replay_right_wheel_command = replay_wheel_command(
        path[replay_index].enc_r_delta, 0.0f,
        replay_segment_duration(replay_index));
    Base_Speed = (replay_left_wheel_command + replay_right_wheel_command) * 0.5f;
    car_mode = MODE_REPLAY;
}

void stop_replay(void)
{
    car_mode = MODE_IDLE;
    Base_Speed = 0.0f;
    Base_Turn = 0.0f;
    replay_left_wheel_command = 0.0f;
    replay_right_wheel_command = 0.0f;
    replay_path_count = 0;
    replay_control_divider = 0;
    replay_no_progress_ticks = 0;
    record_reset_encoder_sum();
}
