/**
 * @file    types.h
 * @brief   Common type definitions for self-aiming device project
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#ifndef SHARED_TYPES_H
#define SHARED_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* --- Mathematical constants --- */
#ifndef M_PI
#define M_PI        3.14159265358979323846f
#endif

#define DEG_TO_RAD  (M_PI / 180.0f)
#define RAD_TO_DEG  (180.0f / M_PI)

/* --- Physical constants --- */
#define WHEEL_DIAMETER      6.5f        /* cm */
#define WHEEL_CIRCUM        (M_PI * WHEEL_DIAMETER)  /* cm */
#define PPR_PER_REV         330         /* Output shaft pulses per revolution */
#define LAP_LENGTH          400.0f      /* Single lap track length (cm) */
#define TRACK_SIDE_LENGTH   100.0f      /* Square track side length (cm) */

/* --- Vehicle dimension constraints --- */
#define CAR_MAX_LENGTH      25.0f       /* cm */
#define CAR_MAX_WIDTH       15.0f       /* cm */
#define CAR_MAX_HEIGHT      25.0f       /* cm */

/* --- Cloud deck (gimbal) installation offsets --- */
#define GIMBAL_OFFSET_X     5.0f        /* cm, forward offset from car center */
#define GIMBAL_OFFSET_Y     0.0f        /* cm, lateral offset */
#define GIMBAL_HEIGHT       15.0f       /* cm, height above ground */

/* --- Target surface --- */
#define TARGET_CENTER_X     50.0f       /* cm, world X (midpoint of AB) */
#define TARGET_CENTER_Y     -50.0f      /* cm, world Y (50cm in front of AB) */
#define TARGET_CENTER_Z     25.0f       /* cm, world Z (half target height) */
#define TARGET_RADIUS       6.0f        /* cm, circle drawing radius */

/* --- Image processing --- */
#define IMAGE_WIDTH         320         /* pixels, QVGA */
#define IMAGE_HEIGHT        240         /* pixels, QVGA */
#define IMAGE_WIDTH_QQVGA   160         /* pixels, QQVGA for fast detection */
#define IMAGE_HEIGHT_QQVGA  120         /* pixels, QQVGA */
#define TARGET_CENTER_U     160.0f      /* Expected target center in image (u) */
#define TARGET_CENTER_V     120.0f      /* Expected target center in image (v) */

/* --- Laser spot detection --- */
#define SPOT_AREA_MIN       10          /* Min pixel area for valid spot */
#define SPOT_AREA_MAX       200         /* Max pixel area for valid spot */
#define SPOT_CIRCULARITY_MIN 0.7f       /* Minimum circularity for valid spot */
#define LASER_THRESHOLD     220         /* Binary threshold for laser spot */

/* --- PID control parameters --- */
#define PID_LOOP_FREQ       1000.0f     /* Hz, position control loop */
#define PID_SPEED_LOOP_FREQ 100.0f      /* Hz, speed control loop */
#define PID_LOOP_DT         (1.0f / PID_LOOP_FREQ)
#define PID_SPEED_DT        (1.0f / PID_SPEED_LOOP_FREQ)

/* --- PWM limits --- */
#define PWM_MAX             1000
#define PWM_MIN             -1000

/* --- Servo limits --- */
#define SERVO_PAN_MIN       -90.0f      /* degrees */
#define SERVO_PAN_MAX       90.0f       /* degrees */
#define SERVO_TILT_MIN      -30.0f      /* degrees */
#define SERVO_TILT_MAX      60.0f       /* degrees */

/* --- Timing constraints --- */
#define STATIC_AIM_TIMEOUT  2000        /* ms, static aiming timeout */
#define TRACK_AIM_TIMEOUT   4000        /* ms, track position aiming timeout */
#define LAP_TIME_MAX        20000       /* ms, max single lap time */
#define LAP_TIME_TARGET     15000       /* ms, target single lap time */
#define AIMING_LOOP_FREQ    100.0f      /* Hz, aiming control loop */

/* --- UART communication --- */
#define UART_BAUDRATE       115200      /* bps */
#define UART_FRAME_HEADER   0xAA
#define UART_FRAME_FOOTER   0x55
#define UART_TX_FREQ_HZ     20          /* Hz, car state transmission rate */

/* --- IR sensor --- */
#define IR_NUM              5           /* Number of IR sensors */
#define IR_THRESHOLD        300         /* Normalized threshold for black line */
#define IR_POSITION_SCALE   500.0f      /* Scale factor for position */

/* --- Corner detection --- */
#define CORNER_DELTA_THRESH 300.0f      /* Position error jump threshold */
#define CORNER_COOLDOWN_MS  100         /* ms, cooldown between corner detections */
#define CORNERS_PER_LAP     4           /* 4 corners per lap */

/* --- Circle sync --- */
#define CIRCLE_SYNC_ERROR_MAX   0.25f   /* Max sync error (1/4 lap) */

/* --- Aim mode --- */
typedef enum {
    AIM_MODE_IDLE = 0,          /* Idle, no aiming */
    AIM_MODE_SEARCH,            /* Searching for target */
    AIM_MODE_COARSE,            /* Coarse aiming (open-loop) */
    AIM_MODE_FINE,              /* Fine aiming (visual servo) */
    AIM_MODE_LOCKED,            /* Target locked */
    AIM_MODE_CIRCLE             /* Circle drawing mode */
} AimMode_t;

/* --- Aim status (reported to car subsystem) --- */
typedef enum {
    AIM_STATUS_SEARCHING = 0,   /* Searching for target/spot */
    AIM_STATUS_LOCKED    = 1,   /* Spot locked on target */
    AIM_STATUS_LOST      = 2    /* Spot lost / target not found */
} AimStatus_t;

/* --- Car state structure --- */
typedef struct {
    float x;                    /* World X coordinate (cm) */
    float y;                    /* World Y coordinate (cm) */
    float z;                    /* World Z coordinate (cm), always 0 */
    float theta;                /* Heading angle (radians) */
    float velocity;             /* Current speed (cm/s) */
    float lap_progress;         /* Current lap progress (0.0 ~ 1.0) */
    int   lap_count;            /* Completed lap count */
    bool  is_moving;            /* Whether the car is moving */
} CarState_t;

/* --- Target position structure --- */
typedef struct {
    float x;                    /* World X (cm) */
    float y;                    /* World Y (cm) */
    float z;                    /* World Z (cm) */
} TargetPos_t;

/* --- Gimbal angles structure --- */
typedef struct {
    float pan_angle;            /* Horizontal angle (degrees) */
    float tilt_angle;           /* Vertical angle (degrees) */
} GimbalAngles_t;

/* --- Laser spot detection result --- */
typedef struct {
    float cx;                   /* Centroid X in image (pixels) */
    float cy;                   /* Centroid Y in image (pixels) */
    int   area;                 /* Spot area (pixels) */
    float circularity;          /* Spot circularity (0~1) */
    bool  detected;             /* Whether spot was detected */
} SpotResult_t;

/* --- Target detection result --- */
typedef struct {
    float cx;                   /* Target center X in image (pixels) */
    float cy;                   /* Target center Y in image (pixels) */
    float radius;               /* Target radius in image (pixels) */
    bool  detected;             /* Whether target was detected */
} TargetResult_t;

/* --- Generic 2D point --- */
typedef struct {
    float x;
    float y;
} Point2D_t;

/* --- Image binary data (for processing) --- */
typedef struct {
    uint8_t *data;              /* Pixel data buffer */
    int      width;
    int      height;
    int      size;              /* Total bytes */
} Image_t;

#endif /* SHARED_TYPES_H */
