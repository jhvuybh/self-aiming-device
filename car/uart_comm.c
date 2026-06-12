/**
 * @file    uart_comm.c
 * @brief   UART communication implementation (MSPM0 side)
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "uart_comm.h"

/* --- MSPM0G3507 UART0 registers --- */
#define UART0_BASE          0x40018000UL

/* UART register offsets */
#define UART_TXDATA_OFFSET  0x00
#define UART_RXDATA_OFFSET  0x04
#define UART_CTL0_OFFSET    0x08
#define UART_STAT_OFFSET    0x0C

#define UART0_TXDATA    (*(volatile uint16_t *)(UART0_BASE + UART_TXDATA_OFFSET))
#define UART0_RXDATA    (*(volatile uint16_t *)(UART0_BASE + UART_RXDATA_OFFSET))
#define UART0_CTL0      (*(volatile uint16_t *)(UART0_BASE + UART_CTL0_OFFSET))
#define UART0_STAT      (*(volatile uint16_t *)(UART0_BASE + UART_STAT_OFFSET))

/* UART status flags */
#define UART_STAT_TX_EMPTY   (1 << 0)
#define UART_STAT_RX_FULL    (1 << 1)
#define UART_STAT_TX_BUSY    (1 << 2)

/* Transmit interval (50ms for 20Hz) */
#define TX_INTERVAL_MS  50

void uart_comm_init(UartComm_t *comm) {
    proto_parser_init(&comm->parser);
    comm->tx_len = 0;
    comm->tx_busy = false;
    comm->last_tx_ms = 0;
    comm->tx_interval_ms = TX_INTERVAL_MS;

    /*
     * Hardware UART initialization (conceptual):
     *
     * 1. Enable UART0 clock in PSCM
     * 2. Configure GPIO:
     *    - PA9: UART0 RX (input)
     *    - PA10: UART0 TX (output, push-pull)
     * 3. Set baud rate: 115200
     *    - Bus clock = 80MHz / prescaler
     *    - BRDIV = bus_clk / (16 * baudrate)
     * 4. Configure UART:
     *    - 8 data bits, no parity, 1 stop bit
     *    - Enable TX and RX
     * 5. Enable UART RX interrupt
     *
     * With TI DriverLib:
     *   DL_UART_init(UART0, &uart_config);
     *   DL_UART_setBaudRate(UART0, 115200);
     *   DL_UART_enable(UART0);
     *   DL_UART_enableInterrupt(UART0, DL_UART_INTERRUPT_RX);
     */
}

static void uart_send_byte(uint8_t byte) {
    /* Wait for TX buffer to be empty */
    while (!(UART0_STAT & UART_STAT_TX_EMPTY)) {
        /* wait */
    }
    UART0_TXDATA = byte;
}

static void uart_send_bytes(const uint8_t *data, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        uart_send_byte(data[i]);
    }
}

void uart_comm_send_car_state(UartComm_t *comm, const CarState_t *state) {
    /* Pack car state into proto frame */
    CarStateData_t csdata;
    csdata.x = state->x;
    csdata.y = state->y;
    csdata.theta = state->theta;
    csdata.velocity = state->velocity;

    int frame_len = proto_pack_car_state(&csdata, comm->tx_buffer);
    uart_send_bytes(comm->tx_buffer, frame_len);
}

void uart_comm_send_command(UartComm_t *comm, uint8_t cmd,
                            const uint8_t *data, uint8_t len) {
    int frame_len = proto_build_frame(cmd, data, len, comm->tx_buffer);
    uart_send_bytes(comm->tx_buffer, frame_len);
}

bool uart_comm_process_rx(UartComm_t *comm, uint8_t byte) {
    return proto_parse_byte(&comm->parser, byte);
}

bool uart_comm_has_frame(UartComm_t *comm) {
    /* This is managed externally — the caller should check
     * the return value of process_rx and handle the frame immediately.
     * This function is a placeholder for polling-based designs. */
    (void)comm;
    return false;
}

const ProtoFrame_t *uart_comm_get_frame(UartComm_t *comm) {
    return &comm->parser.frame;
}

/*
 * UART RX Interrupt Service Routine (conceptual).
 * This should be connected to the actual interrupt vector.
 *
 * void UART0_IRQHandler(void) {
 *     if (DL_UART_getInterruptStatus(UART0) & DL_UART_INTERRUPT_RX) {
 *         uint8_t byte = DL_UART_readByte(UART0);
 *         if (uart_comm_process_rx(&g_uart_comm, byte)) {
 *             const ProtoFrame_t *frame = uart_comm_get_frame(&g_uart_comm);
 *             // Handle received frame
 *             handle_aiming_response(frame);
 *         }
 *         DL_UART_clearInterruptStatus(UART0, DL_UART_INTERRUPT_RX);
 *     }
 * }
 */
