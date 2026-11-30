#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>


/* Dispositivo UART1 */
const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));

/* LED */
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Wrapper da Interrupção (ISR) */
static void uart1_isr_wrapper(const void *arg)
{
    const struct device *dev = (const struct device *)arg;
    
    if (uart_irq_rx_ready(dev)) {
        uint8_t c;
        /* Esvazia o FIFO */
        while(uart_fifo_read(dev, &c, 1) > 0) {
            gpio_pin_toggle_dt(&led);
            // uart_poll_out(dev, c); /* Opcional: Eco */
        }
    }
}

int main(void)
{
    /* Verificações de segurança */
    if (!device_is_ready(uart1)) {
        return 0;
    }

    if (!gpio_is_ready_dt(&led)) {
        return 0;
    }
    gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

    /* 1. Conexão Manual da IRQ (Correção do NVIC) */
    IRQ_CONNECT(UART1_IRQn, 0, uart1_isr_wrapper, uart1, 0);
    irq_enable(UART1_IRQn);

    /* 2. Força Bruta: Habilita Interrupção e RX/TX direto no hardware 
     * Usando as macros oficiais do MKL25Z4.h:
     * UART_C2_RIE_MASK = Receiver Interrupt Enable (0x20)
     */
    UART1->C2 |= (UART_C2_RIE_MASK);

    while (1) {
        /* Envia 'Z' a cada 2 segundos */
        uart_poll_out(uart1, 'Z');
        k_msleep(2000);
    }
    return 0;
}