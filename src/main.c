/*
 * Copyright (c) 2022 Libre Solar Technologies GmbH
 *
 * SPDX-License-Identifier: Apache-2.0
 */


#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <string.h>

#if !defined(PLACA1) && !defined(PLACA2)
#error "Defina PLACA1 ou PLACA2 antes de compilar!"
#endif

/* change this to any other UART peripheral if desired */
#if defined(PLACA1)
#define UART_DEVICE_NODE DT_NODELABEL(uart0)
#define UART_DEVICE_NODE2 DT_NODELABEL(uart0)
#elif defined(PLACA2)
#define UART_DEVICE_NODE DT_NODELABEL(uart0)
#define UART_DEVICE_NODE2 DT_NODELABEL(uart0)
#endif

#define MSG_SIZE 32


/* queue to store up to 10 messages (aligned to 4-byte boundary) */
K_MSGQ_DEFINE(uart_msgq, MSG_SIZE, 10, 4);


static const struct device *const uart_dev = DEVICE_DT_GET(UART_DEVICE_NODE);
static const struct device *const uart_placa = DEVICE_DT_GET(UART_DEVICE_NODE2);


/* receive buffer used in UART ISR callback */
static char rx_buf[MSG_SIZE];
static int rx_buf_pos;


/*
 * Read characters from UART until line end is detected. Afterwards push the
 * data to the message queue.
 */
void serial_cb(const struct device *dev, void *user_data)
{
    uint8_t c;

    if (!uart_irq_update(dev)) {
        return;
    }

    if (!uart_irq_rx_ready(dev)) {
        return;
    }

    while (uart_fifo_read(dev, &c, 1) == 1) {
        if (c == '\n' || c == '\r') {
            if (rx_buf_pos > 0) {
                rx_buf[rx_buf_pos] = '\0';
                k_msgq_put(&uart_msgq, &rx_buf, K_NO_WAIT);
                rx_buf_pos = 0;
            }
            /* Se rx_buf_pos == 0, apenas ignora o \r ou \n extra */
        } else if (rx_buf_pos < (sizeof(rx_buf) - 1)) {
            rx_buf[rx_buf_pos++] = c;
        }
    }
}


/*
 * Print a null-terminated string character by character to the UART interface
 */
void print_uart(char *buf)
{
    int msg_len = strlen(buf);


    for (int i = 0; i < msg_len; i++) {
        uart_poll_out(uart_placa, buf[i]);
    }
}


int main(void)
{
    char tx_buf[MSG_SIZE];


    if (!device_is_ready(uart_dev)) {
        printk("UART    dev device not found!");
        return 0;
    }


    if (!device_is_ready(uart_placa)) {
        printk("UART    placa device not found!");
        return 0;
    }


    /* configure interrupt and callback to receive data */
    int ret = uart_irq_callback_user_data_set(uart_dev, serial_cb, NULL);


    if (ret < 0) {
        if (ret == -ENOTSUP) {
            printk("Interrupt-driven UART API support not enabled\n");
        } else if (ret == -ENOSYS) {
            printk("UART device does not support interrupt-driven API\n");
        } else {
            printk("Error setting UART callback: %d\n", ret);
        }
        return 0;
    }
    uart_irq_rx_enable(uart_dev);


    print_uart("salve dog.\r\n");


    /* indefinitely wait for input from the user */
    while (k_msgq_get(&uart_msgq, &tx_buf, K_FOREVER) == 0) {
        print_uart("Fredsdfedfsd: ");
        print_uart(tx_buf);
        print_uart("\r\n");
    }
    return 0;
}


