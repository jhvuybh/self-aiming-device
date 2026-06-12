/**
 * @file    protocol.h
 * @brief   UART communication protocol definitions for self-aiming device
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * Communication protocol between MSPM0G3507 (car) and STM32F103 (aiming).
 *
 * Frame format:
 *   | 0xAA | CMD | LEN | DATA[0..N] | CHECKSUM | 0x55 |
 *
 * - 0xAA: Frame header
 * - CMD:  Command byte
 * - LEN:  Data length (0~255)
 * - DATA: Payload (LEN bytes)
 * - CHECKSUM: XOR of CMD, LEN, and all DATA bytes
 * - 0x55: Frame footer
 */

#ifndef SHARED_PROTOCOL_H
#define SHARED_PROTOCOL_H

#include <stdint.h>
#include <string.h>

/* --- Frame constants --- */
#define PROTO_FRAME_HEADER  0xAA
#define PROTO_FRAME_FOOTER  0x55
#define PROTO_MAX_DATA_LEN  64      /* Max payload bytes */
#define PROTO_FRAME_MAX     (PROTO_MAX_DATA_LEN + 5) /* Full frame max size */

/* --- Command definitions --- */
/* Car -> Aiming: Car state report */
#define CMD_CAR_STATE       0x01    /* Car position/orientation/speed report */
#define CMD_CAR_LAP_DONE    0x02    /* Lap completed notification */
#define CMD_CAR_STOPPED     0x03    /* Car has stopped */
#define CMD_CAR_STARTED     0x04    /* Car started moving */

/* Car -> Aiming: Commands */
#define CMD_LASER_ON        0x10    /* Turn laser on */
#define CMD_LASER_OFF       0x11    /* Turn laser off */
#define CMD_CIRCLE_START    0x12    /* Start circle drawing mode (with radius) */
#define CMD_CIRCLE_STOP     0x13    /* Stop circle drawing mode */
#define CMD_AIM_NOW         0x20    /* Immediate static aiming */
#define CMD_AIM_TRACK       0x21    /* Track-position aiming (4s) */

/* Aiming -> Car: Status report */
#define CMD_AIM_STATUS      0x30    /* Aiming status report */
#define CMD_AIM_RESULT      0x31    /* Aiming result (distance to target center) */
#define CMD_AIM_ERROR       0x3F    /* Error report */

/* --- Data structures for each command --- */

/*
 * CMD_CAR_STATE (0x01) - 16 bytes data
 * Sent at 20Hz from car to aiming module.
 */
typedef struct __attribute__((packed)) {
    float x;            /* Car X (cm) */
    float y;            /* Car Y (cm) */
    float theta;        /* Heading (radians) */
    float velocity;     /* Speed (cm/s) */
} CarStateData_t;

/*
 * CMD_AIM_STATUS (0x30) - 5 bytes data
 * Sent from aiming module to car.
 */
typedef struct __attribute__((packed)) {
    uint8_t status;     /* 0=searching, 1=locked, 2=lost */
    float   distance;   /* Distance from spot to target center (cm) */
} AimStatusData_t;

/*
 * CMD_CIRCLE_START (0x12) - 4 bytes data
 */
typedef struct __attribute__((packed)) {
    float radius;       /* Circle radius (cm), default 6.0 */
} CircleStartData_t;

/*
 * CMD_AIM_RESULT (0x31) - 8 bytes data
 */
typedef struct __attribute__((packed)) {
    float spot_dist;    /* Distance from laser spot to target center (cm) */
    float sync_error;   /* Circle sync error (0~1, fraction of lap) */
} AimResultData_t;

/* --- Protocol parser state --- */
typedef enum {
    PROTO_STATE_IDLE = 0,       /* Waiting for 0xAA header */
    PROTO_STATE_CMD,            /* Reading command byte */
    PROTO_STATE_LEN,            /* Reading length byte */
    PROTO_STATE_DATA,           /* Reading data bytes */
    PROTO_STATE_CHECKSUM,       /* Reading checksum */
    PROTO_STATE_FOOTER          /* Reading footer (0x55) */
} ProtoState_t;

/* --- Protocol frame structure --- */
typedef struct {
    uint8_t cmd;                        /* Command byte */
    uint8_t len;                        /* Data length */
    uint8_t data[PROTO_MAX_DATA_LEN];  /* Payload */
    uint8_t checksum;                   /* XOR checksum */
} ProtoFrame_t;

/* --- Protocol parser context --- */
typedef struct {
    ProtoState_t state;         /* Current parser state */
    ProtoFrame_t frame;         /* Frame being constructed */
    uint8_t     data_idx;       /* Current data byte index */
    uint8_t     calc_checksum;  /* Running XOR checksum */
} ProtoParser_t;

/*
 * Initialize the protocol parser.
 */
static inline void proto_parser_init(ProtoParser_t *parser) {
    parser->state = PROTO_STATE_IDLE;
    parser->data_idx = 0;
    parser->calc_checksum = 0;
    memset(&parser->frame, 0, sizeof(ProtoFrame_t));
}

/*
 * Calculate XOR checksum over: CMD ^ LEN ^ DATA[0] ^ ... ^ DATA[N-1]
 */
static inline uint8_t proto_calc_checksum(const ProtoFrame_t *frame) {
    uint8_t cs = frame->cmd ^ frame->len;
    for (uint8_t i = 0; i < frame->len; i++) {
        cs ^= frame->data[i];
    }
    return cs;
}

/*
 * Feed one byte into the protocol parser.
 * Returns true when a complete valid frame has been received.
 * The parsed frame is stored in parser->frame.
 */
static inline bool proto_parse_byte(ProtoParser_t *parser, uint8_t byte) {
    switch (parser->state) {
    case PROTO_STATE_IDLE:
        if (byte == PROTO_FRAME_HEADER) {
            parser->state = PROTO_STATE_CMD;
        }
        break;

    case PROTO_STATE_CMD:
        parser->frame.cmd = byte;
        parser->calc_checksum = byte;
        parser->state = PROTO_STATE_LEN;
        break;

    case PROTO_STATE_LEN:
        parser->frame.len = byte;
        parser->calc_checksum ^= byte;
        if (byte == 0) {
            /* No data, go straight to checksum */
            parser->state = PROTO_STATE_CHECKSUM;
        } else if (byte > PROTO_MAX_DATA_LEN) {
            /* Invalid length, reset */
            parser->state = PROTO_STATE_IDLE;
        } else {
            parser->data_idx = 0;
            parser->state = PROTO_STATE_DATA;
        }
        break;

    case PROTO_STATE_DATA:
        parser->frame.data[parser->data_idx] = byte;
        parser->calc_checksum ^= byte;
        parser->data_idx++;
        if (parser->data_idx >= parser->frame.len) {
            parser->state = PROTO_STATE_CHECKSUM;
        }
        break;

    case PROTO_STATE_CHECKSUM:
        parser->frame.checksum = byte;
        parser->state = PROTO_STATE_FOOTER;
        break;

    case PROTO_STATE_FOOTER:
        if (byte == PROTO_FRAME_FOOTER &&
            parser->frame.checksum == parser->calc_checksum) {
            parser->state = PROTO_STATE_IDLE;
            return true; /* Valid frame received */
        }
        /* Invalid frame, reset */
        parser->state = PROTO_STATE_IDLE;
        break;
    }

    return false;
}

/*
 * Build a complete frame into a byte buffer.
 * Returns the total frame length.
 * Buffer must be at least PROTO_FRAME_MAX bytes.
 */
static inline int proto_build_frame(uint8_t cmd, const uint8_t *data,
                                      uint8_t len, uint8_t *buffer) {
    int idx = 0;
    buffer[idx++] = PROTO_FRAME_HEADER;
    buffer[idx++] = cmd;
    buffer[idx++] = len;

    uint8_t cs = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) {
        buffer[idx++] = data[i];
        cs ^= data[i];
    }
    buffer[idx++] = cs;
    buffer[idx++] = PROTO_FRAME_FOOTER;

    return idx; /* Total frame length */
}

/*
 * Convenience: pack a CarStateData_t into a UART frame buffer.
 * Returns frame length.
 */
static inline int proto_pack_car_state(const CarStateData_t *state,
                                         uint8_t *buffer) {
    return proto_build_frame(CMD_CAR_STATE, (const uint8_t *)state,
                             sizeof(CarStateData_t), buffer);
}

/*
 * Convenience: unpack a UART frame into a CarStateData_t.
 */
static inline void proto_unpack_car_state(const ProtoFrame_t *frame,
                                            CarStateData_t *state) {
    if (frame->len >= sizeof(CarStateData_t)) {
        memcpy(state, frame->data, sizeof(CarStateData_t));
    }
}

/*
 * Convenience: pack an AimStatusData_t into a UART frame buffer.
 */
static inline int proto_pack_aim_status(const AimStatusData_t *status,
                                          uint8_t *buffer) {
    return proto_build_frame(CMD_AIM_STATUS, (const uint8_t *)status,
                             sizeof(AimStatusData_t), buffer);
}

/*
 * Convenience: unpack a UART frame into an AimStatusData_t.
 */
static inline void proto_unpack_aim_status(const ProtoFrame_t *frame,
                                             AimStatusData_t *status) {
    if (frame->len >= sizeof(AimStatusData_t)) {
        memcpy(status, frame->data, sizeof(AimStatusData_t));
    }
}

#endif /* SHARED_PROTOCOL_H */
