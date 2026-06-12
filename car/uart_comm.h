/**
 * @file    uart_comm.h
 * @brief   UART communication module (MSPM0 side)
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * MSPM0 UART pins:
 *   PA9  (UART0 RX) <- STM32 TX
 *   PA10 (UART0 TX) -> STM32 RX
 */

#ifndef CAR_UART_COMM_H
#define CAR_UART_COMM_H

#include <stdint.h>
#include <stdbool.h>
#include "../shared/types.h"
#include "../shared/protocol.h"

/* --- UART communication context --- */
typedef struct {
    ProtoParser_t parser;       /* Protocol frame parser */
    uint8_t       tx_buffer[PROTO_FRAME_MAX]; /* Transmit buffer */
    uint16_t      tx_len;       /* Transmit length */
    bool          tx_busy;      /* Transmit in progress */
    uint32_t      last_tx_ms;   /* Last transmit timestamp */
    uint32_t      tx_interval_ms; /* Transmit interval */
} UartComm_t;

/*
 * Initialize UART0 at 115200 bps.
 */
void uart_comm_init(UartComm_t *comm);

/*
 * Transmit car state data to aiming module.
 * Called at ~20Hz.
 */
void uart_comm_send_car_state(UartComm_t *comm, const CarState_t *state);

/*
 * Send a command to the aiming module.
 * cmd: command byte (see protocol.h)
 * data: payload
 * len: payload length
 */
void uart_comm_send_command(UartComm_t *comm, uint8_t cmd,
                            const uint8_t *data, uint8_t len);

/*
 * Process received data (call from UART RX ISR or main loop).
 * byte: received byte
 * Returns true if a complete valid frame was received.
 */
bool uart_comm_process_rx(UartComm_t *comm, uint8_t byte);

/*
 * Check if there's a pending received frame.
 */
bool uart_comm_has_frame(UartComm_t *comm);

/*
 * Get the last received frame.
 */
const ProtoFrame_t *uart_comm_get_frame(UartComm_t *comm);

#endif /* CAR_UART_COMM_H */
