/*
 * link.c -- Non-interleaving USART2 serial link with double-buffered DMA TX.
 *
 * Outgoing traffic uses two layers:
 *   - A 512-byte circular text queue fed by link_text() / _write() (printf).
 *   - Two static frame buffers frame[2][LINK_FRAME_BYTES] (ping-pong buffers).
 *
 * On each sample, app.c writes a P or R line with link_line(), then calls
 * link_flush(). link_flush() pulls as many complete newline-terminated lines
 * from the text queue as still fit in LINK_FRAME_BYTES, then sends the frame.
 * In DMA mode, the CPU flips the active buffer index and returns immediately
 * so it can re-enter WFI while DMA1 Channel 7 feeds USART2; HAL invokes
 * HAL_UART_TxCpltCallback() only after the final stop bit has shifted out.
 *
 * Incoming single-character commands are captured one byte at a time by
 * HAL_UART_Receive_IT() into a lock-free 16-byte SPSC ring buffer.
 */

#include "link.h"
#include "config.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

#define TEXT_Q_SIZE 1024u
#define RX_Q_SIZE   16u

/* Circular RAM queue for asynchronous I/S/E text lines (never touches UART). */
static char     txt_q[TEXT_Q_SIZE];
static uint16_t txt_head;
static uint16_t txt_tail;
static uint16_t txt_count;

/* Double-buffered static TX frames so DMA can read one while CPU fills the other. */
static char          frame[2][LINK_FRAME_BYTES];
static uint16_t      frame_len;
static uint8_t       fill;
static volatile bool tx_busy;
static uint32_t      drops;

/* Single-producer (RX ISR) / single-consumer (main loop) command ring buffer. */
static uint8_t          rx_byte;
static volatile uint8_t rx_q[RX_Q_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool    rx_rearm;

/*
 * Arm one-shot 1-byte interrupt-driven UART reception. If HAL is momentarily
 * busy, sets rx_rearm so link_getc() retries safely from main context.
 */
static void rx_start(void) {
    if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1u) == HAL_OK) {
        rx_rearm = false;
    } else {
        rx_rearm = true;
    }
}

/*
 * Return the length (including '\n') of the oldest complete line in txt_q,
 * or 0 if no newline is present yet.
 */
static uint16_t text_next_line_len(void) {
    for (uint16_t i = 0u; i < txt_count; i++) {
        uint16_t idx = (uint16_t)((txt_tail + i) % TEXT_Q_SIZE);
        if (txt_q[idx] == '\n') {
            return (uint16_t)(i + 1u);
        }
    }
    return 0u;
}

/*
 * Remove n bytes from txt_q, copying them into dst if dst is non-NULL.
 */
static void text_pop(char *dst, uint16_t n) {
    for (uint16_t i = 0u; i < n; i++) {
        if (dst != NULL) {
            dst[i] = txt_q[txt_tail];
        }
        txt_tail = (uint16_t)((txt_tail + 1u) % TEXT_Q_SIZE);
    }
    txt_count -= n;
}

/*
 * Race-free sleep loop until any in-flight DMA transfer finishes and clears
 * tx_busy inside HAL_UART_TxCpltCallback().
 */
static void wait_tx_idle(void) {
    __disable_irq();
    while (tx_busy) {
        __WFI();
        __enable_irq();
        __disable_irq();
    }
    __enable_irq();
}

/*
 * Reset all ring buffers and counters, turn off newlib stdout buffering so
 * every printf() reaches _write() immediately, and start UART RX interrupts.
 */
void link_init(void) {
    txt_head  = 0u;
    txt_tail  = 0u;
    txt_count = 0u;
    frame_len = 0u;
    fill      = 0u;
    tx_busy   = false;
    drops     = 0u;
    rx_head   = 0u;
    rx_tail   = 0u;
    rx_rearm  = false;

    setvbuf(stdout, NULL, _IONBF, 0);
    rx_start();
}

/*
 * Copy one stream line (P or R) into the currently active CPU frame buffer.
 * Returns false and increments drops if it would exceed LINK_FRAME_BYTES.
 */
bool link_line(const char *s, uint16_t len) {
    if (len == 0u || (frame_len + len) > LINK_FRAME_BYTES) {
        drops++;
        return false;
    }
    memcpy(&frame[fill][frame_len], s, len);
    frame_len += len;
    return true;
}

/*
 * Enqueue asynchronous text bytes into the 512-byte circular text queue.
 * Never blocks; if the queue lacks space, drops the write and counts it.
 */
void link_text(const char *s, uint16_t len) {
    if (len == 0u) {
        return;
    }
    if (len > (TEXT_Q_SIZE - txt_count)) {
        drops++;
        return;
    }
    for (uint16_t i = 0u; i < len; i++) {
        txt_q[txt_head] = s[i];
        txt_head = (uint16_t)((txt_head + 1u) % TEXT_Q_SIZE);
    }
    txt_count += len;
}

/*
 * Finalize the current frame by appending as many complete queued text lines
 * as still fit inside LINK_FRAME_BYTES, then start a single UART transfer.
 * In DMA mode, never busy-waits: if the prior DMA transfer is still running,
 * drops the pending stream line while keeping queued text intact for later.
 */
void link_flush(void) {
#if LINK_TX_MODE == LINK_TX_DMA
    if (tx_busy) {
        if (frame_len > 0u) {
            drops++;
            frame_len = 0u;
        }
        return;
    }
#endif

    while (txt_count > 0u) {
        uint16_t n = text_next_line_len();
        if (n == 0u) {
            break;
        }
        if (n > LINK_FRAME_BYTES) {
            text_pop(NULL, n);      /* Oversized line: discard to avoid jam */
            drops++;
            continue;
        }
        if ((frame_len + n) > LINK_FRAME_BYTES) {
            break;                  /* Leave whole line for next sample */
        }
        text_pop(&frame[fill][frame_len], n);
        frame_len += n;
    }

    if (frame_len == 0u) {
        return;
    }

#if LINK_TX_MODE == LINK_TX_DMA
    tx_busy = true;
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)frame[fill], frame_len) != HAL_OK) {
        tx_busy = false;
        drops++;
    } else {
        /* Half-transfer interrupt is unused; disabling it saves 1 wake/frame. */
        if (huart2.hdmatx != NULL) {
            __HAL_DMA_DISABLE_IT(huart2.hdmatx, DMA_IT_HT);
        }
        fill ^= 1u;                 /* Flip to the other buffer for next sample */
    }
#else
    if (HAL_UART_Transmit(&huart2, (uint8_t *)frame[fill], frame_len, 20u) != HAL_OK) {
        drops++;
    }
#endif

    frame_len = 0u;
}

/*
 * Drain every complete line sitting in the text queue and wait until the UART
 * shift register has finished sending the final stop bit. Called right before
 * entering Stop 2 so no message is truncated when clocks halt.
 */
void link_drain(void) {
    wait_tx_idle();
    while (text_next_line_len() > 0u || frame_len > 0u) {
        link_flush();
        wait_tx_idle();
    }
}

/* Return true when no asynchronous DMA transfer is in flight. */
bool link_idle(void) {
    return !tx_busy;
}

/*
 * Return the next received host command byte, or -1 if the RX queue is empty.
 * Also re-arms UART RX reception if an earlier ISR re-arm failed.
 */
int link_getc(void) {
    if (rx_rearm) {
        rx_start();
    }
    if (rx_head == rx_tail) {
        return -1;
    }
    uint8_t c = rx_q[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1u) % RX_Q_SIZE);
    return (int)c;
}

/* Return total dropped frames/text chunks since link_init(). */
uint32_t link_drops(void) {
    return drops;
}

/*
 * Format signed integer v into buffer p as ASCII decimal digits, zero-padded
 * to at least width digits (width = 0 for minimal digits). Always writes '-'
 * for negative numbers, and writes '+' for non-negative when with_sign is true.
 * Returns pointer to the byte immediately after the last written character.
 */
char *fmt_int(char *p, int32_t v, uint8_t width, bool with_sign) {
    uint32_t mag;
    if (v < 0) {
        *p++ = '-';
        mag = (uint32_t)(-(v + 1)) + 1u;    /* Safe even for INT32_MIN */
    } else {
        if (with_sign) {
            *p++ = '+';
        }
        mag = (uint32_t)v;
    }

    char tmp[11];
    uint8_t n = 0u;
    do {
        tmp[n++] = (char)('0' + (mag % 10u));
        mag /= 10u;
    } while (mag > 0u);

    while (n < width) {
        tmp[n++] = '0';
    }
    while (n > 0u) {
        *p++ = tmp[--n];
    }
    return p;
}

/*
 * Newlib syscall hook: redirects all printf() output into the RAM text queue
 * so prints never touch USART2 directly and stay safe in DMA mode.
 */
int _write(int file, char *ptr, int len) {
    (void)file;
    if (len > 0) {
        link_text(ptr, (uint16_t)len);
    }
    return len;
}

/*
 * HAL callback fired by USART2 TC interrupt once the final stop bit of a DMA
 * frame has physically left the TX pin. Marks the link idle.
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) {
    if (h == &huart2) {
        tx_busy = false;
    }
}

/*
 * HAL callback fired on each received command byte from the host PC. Pushes
 * the byte into the SPSC ring buffer and re-arms single-byte RX reception.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
    if (h != &huart2) {
        return;
    }
    uint8_t next = (uint8_t)((rx_head + 1u) % RX_Q_SIZE);
    if (next != rx_tail) {
        rx_q[rx_head] = rx_byte;
        rx_head = next;
    }
    rx_start();
}

/*
 * HAL callback fired on UART framing/overrun/noise error. Re-arms reception so
 * commands continue working after any transient line glitch.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
    if (h != &huart2) {
        return;
    }
    rx_start();
}
