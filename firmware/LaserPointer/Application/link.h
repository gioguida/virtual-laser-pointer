/*
 * link.h -- Public interface for the non-interleaving USART2 serial link.
 *
 * Enforces one UART transmission per 120 Hz sample (R4): each sample builds a
 * frame starting with its P or R line, appends as many complete queued text
 * lines (I/S/E from printf) as fit within LINK_FRAME_BYTES, and sends the
 * frame either via blocking HAL_UART_Transmit() or double-buffered DMA
 * (selected at compile time by LINK_TX_MODE in config.h).
 *
 * Also receives single-character host commands asynchronously via UART RX
 * interrupt into a 16-byte ring buffer, and provides a fast integer formatter
 * fmt_int() to avoid slow snprintf/float formatting in the 120 Hz hot path.
 */

#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

/* Reset queues/counters, disable stdout buffering, and arm UART RX interrupt. */
void     link_init(void);

/* Append one stream line (P or R) to the current outgoing frame. */
bool     link_line(const char *s, uint16_t len);

/* Push asynchronous text (I/S/E) into the 512-byte RAM ring buffer. */
void     link_text(const char *s, uint16_t len);

/* Pack complete queued text lines into the frame and start one UART TX. */
void     link_flush(void);

/* Flush all queued text lines and block until the final stop bit leaves TX. */
void     link_drain(void);

/* Return true when no UART transmission is currently in progress. */
bool     link_idle(void);

/* Pop the next received command byte from the RX ring buffer, or -1 if empty. */
int      link_getc(void);

/* Return total dropped frames or text writes since boot (never busy-waits). */
uint32_t link_drops(void);

/* Append integer v to p, zero-padded to width digits (0 = minimal width),
 * writing '-' for negative and '+' if with_sign is true. Returns new end ptr. */
char    *fmt_int(char *p, int32_t v, uint8_t width, bool with_sign);

#endif /* LINK_H */
