#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>

/* Dispositivos UART */
static const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));

/* LED onboard para indicar tráfego de dados */
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Interrupção da UART0 (PC -> Placa -> Outra Placa) */
static void uart0_cb(const struct device *dev, void *user_data)
{
	uint8_t c;

	if (!uart_irq_update(dev)) {
		return;
	}

	uart_err_check(dev);

	if (uart_irq_rx_ready(dev)) {
		while (uart_fifo_read(dev, &c, 1) == 1) {
			uart_poll_out(uart0, c); /* Ecoa no monitor serial local */
			uart_poll_out(uart1, c); /* Envia para a outra placa */
		}
	}
}

/* Interrupção da UART1 (Outra Placa -> Placa -> PC) */
static void uart1_isr_wrapper(const void *arg)
{
	ARG_UNUSED(arg);

	if (uart_irq_rx_ready(uart1)) {
		uint8_t c;
		while (uart_fifo_read(uart1, &c, 1) > 0) {
			uart_poll_out(uart0, c); /* Mostra no monitor serial local */
			gpio_pin_toggle_dt(&led);
		}
	}
}

int main(void)
{
	if (!device_is_ready(uart0) || !device_is_ready(uart1)) {
		return 0;
	}

	if (!gpio_is_ready_dt(&led)) {
		return 0;
	}
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	/* Configura interrupção padrão da UART0 (PC) */
	uart_irq_callback_user_data_set(uart0, uart0_cb, NULL);
	uart_irq_rx_enable(uart0);

	/* Configura interrupção da UART1 (Hardware + NVIC) */
	IRQ_CONNECT(UART1_IRQn, 0, uart1_isr_wrapper, NULL, 0);
	irq_enable(UART1_IRQn);
	UART1->C2 |= UART_C2_RIE_MASK;

	while (1) {
		k_sleep(K_FOREVER);
	}

	return 0;
}