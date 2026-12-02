#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <stdbool.h>

#if !defined(PLACA1) && !defined(PLACA2)
#error "Defina PLACA1 ou PLACA2 antes de compilar!"
#endif

/* =========================================================================
 * PAPEL DA PLACA NA REDE:
 * - Placa 1 (Mestre):  true  (controla o relógio de 5s e inicia a troca)
 * - Placa 2 (Escravo): false (obedece ao Mestre e responde com ACK)
 * ========================================================================= */

#if defined(PLACA1)
#define MESTRE true

#elif defined(PLACA2)
#define MESTRE false
#endif

/* Bytes de controle reservados para o Handshake (fora dos caracteres ASCII imprimíveis) */
#define CMD_TROCAR 0x01 /* Mestre -> Escravo: "Hora de inverter os papéis" */
#define CMD_ACK    0x02 /* Escravo -> Mestre: "Recebido, já inverti meu papel" */

/* Dispositivos UART e LED */
static const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Estado atual da placa:
 * Mestre começa como EMISSOR (true); Escravo começa como RECEPTOR (false) */
static volatile bool modo_emissor = MESTRE;

/* Semáforos para sincronizar as interrupções (ISR) com o loop main() */
K_SEM_DEFINE(sem_ack_recebido, 0, 1);   /* Usado pelo Mestre para aguardar o Escravo */
K_SEM_DEFINE(sem_escravo_trocou, 0, 1); /* Usado pelo Escravo para imprimir o novo status */

/* Interrupção da UART0 (Teclado do PC -> Placa) */
static void uart0_cb(const struct device *dev, void *user_data)
{
	uint8_t c;

	if (!uart_irq_update(dev)) {
		return;
	}
	uart_err_check(dev);

	if (uart_irq_rx_ready(dev)) {
		while (uart_fifo_read(dev, &c, 1) == 1) {
			/* Filtra caracteres de controle para o usuário não enviá-los por engano */
			if (c == CMD_TROCAR || c == CMD_ACK) {
				continue;
			}

			/* Só transmite se estiver na sua vez de ser EMISSOR */
			if (modo_emissor) {
				uart_poll_out(uart0, c); /* Ecoa no PC local */
				uart_poll_out(uart1, c); /* Envia para a outra placa */
			}
		}
	}
}

/* Interrupção da UART1 (Comunicação entre as Placas) */
static void uart1_isr_wrapper(const void *arg)
{
	ARG_UNUSED(arg);

	if (uart_irq_rx_ready(uart1)) {
		uint8_t c;
		while (uart_fifo_read(uart1, &c, 1) > 0) {

			/* 1. ESCRAVO recebe pedido de troca do Mestre */
			if (!MESTRE && c == CMD_TROCAR) {
				modo_emissor = !modo_emissor;       /* Escravo inverte seu papel */
				uart_poll_out(uart1, CMD_ACK);      /* Responde ACK imediatamente */
				k_sem_give(&sem_escravo_trocou);    /* Avisa o main() para imprimir */
				continue;
			}

			/* 2. MESTRE recebe confirmação (ACK) do Escravo */
			if (MESTRE && c == CMD_ACK) {
				k_sem_give(&sem_ack_recebido);      /* Libera o Mestre para trocar */
				continue;
			}

			/* 3. Dados normais de texto (apenas se estiver no modo RECEPTOR) */
			if (!modo_emissor && c != CMD_TROCAR && c != CMD_ACK) {
				uart_poll_out(uart0, c);            /* Exibe no monitor do PC */
				gpio_pin_toggle_dt(&led);           /* Pisca LED ao receber dado */
			}
		}
	}
}

/* Função auxiliar para imprimir o estado atual no monitor serial */
static void imprimir_status(void)
{
	if (modo_emissor) {
		printk("\r\n[%s] MODO: EMISSOR  -> Pode digitar para enviar:\r\n",
		       MESTRE ? "MESTRE" : "ESCRAVO");
	} else {
		printk("\r\n[%s] MODO: RECEPTOR -> Aguardando mensagens...\r\n",
		       MESTRE ? "MESTRE" : "ESCRAVO");
	}
}

int main(void)
{
	if (!device_is_ready(uart0) || !device_is_ready(uart1)) {
		printk("ERRO: UART0 ou UART1 nao estao prontas!\r\n");
		return 0;
	}

	if (!gpio_is_ready_dt(&led)) {
		printk("ERRO: LED nao esta pronto!\r\n");
		return 0;
	}
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	/* Configura interrupção da UART0 (PC) */
	uart_irq_callback_user_data_set(uart0, uart0_cb, NULL);
	uart_irq_rx_enable(uart0);

	/* Configura interrupção da UART1 (Placas) */
	IRQ_CONNECT(UART1_IRQn, 0, uart1_isr_wrapper, NULL, 0);
	irq_enable(UART1_IRQn);
	UART1->C2 |= UART_C2_RIE_MASK;

	printk("\r\n=== Sistema Mestre-Escravo Sincronizado Iniciado ===\r\n");
	imprimir_status();

	if (MESTRE) {
		/* ================= LOOP DO MESTRE ================= */
		while (1) {
			/* Conta os 5 segundos no papel atual */
			k_msleep(5000);

			/* Limpa qualquer ACK antigo e envia pedido de troca ao Escravo */
			k_sem_reset(&sem_ack_recebido);
			uart_poll_out(uart1, CMD_TROCAR);

			/* Aguarda até 500 ms pela confirmação (ACK) do Escravo */
			if (k_sem_take(&sem_ack_recebido, K_MSEC(500)) == 0) {
				/* Escravo confirmou! Agora o Mestre também inverte o papel */
				modo_emissor = !modo_emissor;
				imprimir_status();
			} else {
				/* Segurança: se o Escravo não respondeu, não troca para evitar conflito */
				printk("\r\n[MESTRE] AVISO: Escravo nao respondeu ACK! Mantendo estado atual.\r\n");
			}
		}
	} else {
		/* ================= LOOP DO ESCRAVO ================= */
		while (1) {
			/* Dorme sem gastar CPU até receber CMD_TROCAR do Mestre */
			k_sem_take(&sem_escravo_trocou, K_FOREVER);
			imprimir_status();
		}
	}

	return 0;
}