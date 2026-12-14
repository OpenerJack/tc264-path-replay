/*
 * record.h  路径记录与复现模块 (IMU963RA + 编码器闭环版)
 */

#ifndef CODE_RECORD_H_
#define CODE_RECORD_H_

#include "zf_common_headfile.h"

#define PATH_ISR_PERIOD_MS       (8U)
#define PATH_SAMPLE_PERIOD_MS    (40U)
#define PATH_SAMPLE_DIVIDER      (PATH_SAMPLE_PERIOD_MS / PATH_ISR_PERIOD_MS)
#define PATH_MAX_SAMPLES         (5625U)  // 40 ms raw log, 225 s; 90 kB TASKING-aligned buffer
#define PATH_MAX_DURATION_MS     ((PATH_MAX_SAMPLES - 1U) * PATH_SAMPLE_PERIOD_MS)

#if ((PATH_SAMPLE_PERIOD_MS % PATH_ISR_PERIOD_MS) != 0U)
#error "PATH_SAMPLE_PERIOD_MS must be a multiple of PATH_ISR_PERIOD_MS"
#endif

typedef enum {
    MODE_IDLE = 0,
    MODE_RECORD,
    MODE_REPLAY,
} car_mode_t;

// Command/encoder-primary trajectory. Pose is retained only for low-gain
// IMU/GNSS drift correction; sequence progress is driven by wheel distance.
typedef struct {
    int16  x_cm;             // local forward position, centimetres
    int16  y_cm;             // local left position, centimetres
    int16  heading_deg100;   // fused local yaw, 0.01 degree; left turn positive
    int16  speed_cmd;        // recorded remote speed command / 10
    int16  steer_cmd;        // recorded remote steering target, controller ticks
    int16  steer_tick;       // measured front steering position
    int16  enc_l_delta;      // left encoder increment in this 40 ms interval
    int16  enc_r_delta;      // right encoder increment in this 40 ms interval
} path_point_t;

typedef char path_point_size_must_be_16_bytes[(sizeof(path_point_t) == 16U) ? 1 : -1];

extern volatile car_mode_t car_mode;
extern volatile uint16    path_count;
extern volatile uint16    replay_index;
extern volatile uint32    record_duration_ms;
extern volatile uint16    steer_event_count;
extern volatile uint8     steer_event_overflow;
extern volatile uint8     path_record_full;
extern volatile int16     replay_heading_error_deg10;
extern volatile int16     replay_wheel_diff_error;
extern volatile int16     replay_cross_track_error;
extern volatile int16     replay_along_track_error;
extern volatile uint8     replay_stall_fault;
extern volatile uint8     replay_pose_warning;
extern volatile int8      replay_gyro_control_sign;
extern volatile int8      replay_encoder_control_sign;
extern volatile uint16    replay_timeout_count;
extern volatile int16     replay_nearest_index;
extern volatile int16     replay_target_curvature_q10000;
extern volatile int32     odom_x_mm;
extern volatile int32     odom_y_mm;
extern volatile int16     odom_yaw_deg10;
extern volatile int16     odom_velocity_mmps;
extern volatile int32     path_total_length_mm;
extern volatile int32     replay_travel_mm;
extern volatile int32     replay_target_left_count;
extern volatile int32     replay_target_right_count;
extern volatile int32     replay_actual_left_count;
extern volatile int32     replay_actual_right_count;
extern volatile float     replay_left_wheel_command;
extern volatile float     replay_right_wheel_command;
extern volatile uint32    replay_elapsed_ms;
extern volatile int16     imu_fused_yaw_deg10;
extern volatile int16     imu_fused_roll_deg10;
extern volatile int16     imu_fused_pitch_deg10;
extern volatile int16     imu_yaw_rate_deg10;
extern volatile uint8     imu_acc_quality_pct;
extern volatile uint8     imu_mag_quality_pct;
extern volatile uint8     imu_fusion_ready;
extern volatile uint16    imu_gyro_reject_count;

void record_init(void);
void record_imu_update(void);
void record_background_step(void);
void record_encoder_accumulate(void);
void record_gnss_update(void);
void record_process_pending(void);
void record_sample(void);
void replay_step(void);
void start_record(void);
void stop_record(void);
void start_replay(void);
void stop_replay(void);

#endif
