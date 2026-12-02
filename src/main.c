#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <stdbool.h>
#include "pwm_z42.h"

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

/* =========================================================================
 * MAPEAMENTO DOS CANAIS PWM DO LED RGB NA FRDM-KL25Z
 * Vermelho: PTB18 (TPM2_CH0) | Verde: PTB19 (TPM2_CH1) | Azul: PTD1 (TPM0_CH1)
 * ========================================================================= */
#define PWM_MODULO      255

#define RED_TPM         TPM2
#define RED_CH          0
#define GREEN_TPM       TPM2
#define GREEN_CH        1
#define BLUE_TPM        TPM0
#define BLUE_CH         1

/* =========================================================================
 * DEFINIÇÕES DO PROTOCOLO RGB (6 bytes: ID | R | G | B | AÇÃO | CRC-8)
 * ========================================================================= */
#define DEVICE_ID       0x01
#define PACKET_SIZE     6
#define RX_TIMEOUT_MS   50

#define ACT_LIGAR       0x01
#define ACT_DESLIGAR    0x02
#define ACT_TOGGLE      0x03
#define ACT_PISCA_1S    0x04
#define ACT_PISCA_2S    0x05

/* Comandos de Handshake Mestre-Escravo (enviados na UART1) */
#define CMD_TROCAR      0xFE
#define CMD_ACK         0xFF

/* Dispositivos UART */
static const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));

/* Estado atual da placa:
 * Mestre inicia como EMISSOR (true); Escravo inicia como RECEPTOR (false) */
static volatile bool modo_emissor = MESTRE;

/* Buffers de montagem de pacote (UART0 quando Emissor, UART1 quando Receptor) */
static uint8_t tx_pc_buf[PACKET_SIZE];
static uint8_t tx_pc_idx = 0;

static uint8_t rx_pkt_buf[PACKET_SIZE];
static uint8_t rx_pkt_idx = 0;

/* Fila de pacotes recebidos da outra placa para processar no main() */
K_MSGQ_DEFINE(pkt_queue, PACKET_SIZE, 8, 1);

/* Semáforos de sincronismo entre ISR e main() */
K_SEM_DEFINE(sem_ack_recebido, 0, 1);
K_SEM_DEFINE(sem_escravo_trocou, 0, 1);

/* Estado atual do LED RGB (0 a 255) e temporização */
static uint8_t val_r = 0;
static uint8_t val_g = 0;
static uint8_t val_b = 0;
static bool led_ligado = false;
static uint32_t intervalo_pisca_ms = 0;

/* =========================================================================
 * CÁLCULO DE CRC-8 (Polinômio 0x07, Init 0x00, MSB-first)
 * ========================================================================= */
static uint8_t calcular_crc8(const uint8_t *dados, size_t len)
{
	uint8_t crc = 0x00;

	for (size_t i = 0; i < len; i++) {
		crc ^= dados[i];
		for (uint8_t bit = 0; bit < 8; bit++) {
			if (crc & 0x80) {
				crc = (crc << 1) ^ 0x07;
			} else {
				crc <<= 1;
			}
		}
	}

	return crc;
}

/* =========================================================================
 * CONTROLE PWM DO LED RGB E PISCA-PISCA
 * ========================================================================= */
static uint16_t ajustar_duty(uint8_t intensidade)
{
	return (intensidade == 255) ? (PWM_MODULO + 1) : intensidade;
}

static void atualizar_leds(bool ligar)
{
	led_ligado = ligar;

	if (ligar) {
		pwm_tpm_CnV(RED_TPM,   RED_CH,   ajustar_duty(val_r));
		pwm_tpm_CnV(GREEN_TPM, GREEN_CH, ajustar_duty(val_g));
		pwm_tpm_CnV(BLUE_TPM,  BLUE_CH,  ajustar_duty(val_b));
	} else {
		pwm_tpm_CnV(RED_TPM,   RED_CH,   0);
		pwm_tpm_CnV(GREEN_TPM, GREEN_CH, 0);
		pwm_tpm_CnV(BLUE_TPM,  BLUE_CH,  0);
	}
}

static void blink_work_cb(struct k_work *work)
{
	if (intervalo_pisca_ms > 0) {
		atualizar_leds(!led_ligado);
		k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(intervalo_pisca_ms));
	}
}

K_WORK_DELAYABLE_DEFINE(blink_work, blink_work_cb);

/* =========================================================================
 * TIMEOUT PARA PACOTES TRUNCADOS (Menos de 6 bytes recebidos em 50 ms)
 * ========================================================================= */
static void rx_timeout_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	unsigned int key = irq_lock();
	tx_pc_idx = 0;
	rx_pkt_idx = 0;
	irq_unlock(key);
}

K_TIMER_DEFINE(rx_timeout_timer, rx_timeout_cb, NULL);

/* =========================================================================
 * INTERRUPÇÃO DA UART0 (PC -> Placa Emissora -> UART1)
 * Lê 6 bytes enviados pelo PC e encaminha o pacote completo para a outra placa
 * ========================================================================= */
static void uart0_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t c;

	if (!uart_irq_update(dev)) {
		return;
	}

	uart_err_check(dev);

	if (uart_irq_rx_ready(dev)) {
		while (uart_fifo_read(dev, &c, 1) == 1) {
			/* Ignora dados do PC se não estiver no modo EMISSOR */
			if (!modo_emissor) {
				continue;
			}

			unsigned int key = irq_lock();
			tx_pc_buf[tx_pc_idx++] = c;

			if (tx_pc_idx == PACKET_SIZE) {
				k_timer_stop(&rx_timeout_timer);
				tx_pc_idx = 0;
				irq_unlock(key);

				/* Envia os 6 bytes do pacote para a placa receptora via UART1 */
				for (int i = 0; i < PACKET_SIZE; i++) {
					uart_poll_out(uart1, tx_pc_buf[i]);
				}
			} else {
				k_timer_start(&rx_timeout_timer, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
				irq_unlock(key);
			}
		}
	}
}

/* =========================================================================
 * INTERRUPÇÃO DA UART1 (Comunicação entre as Placas)
 * Gerencia o Handshake (CMD_TROCAR / CMD_ACK) e recebe os 6 bytes no Receptor
 * ========================================================================= */
static void uart1_isr_wrapper(const void *arg)
{
	ARG_UNUSED(arg);

	if (uart_irq_rx_ready(uart1)) {
		uint8_t c;
		while (uart_fifo_read(uart1, &c, 1) > 0) {

			/* 1. ESCRAVO recebe pedido de troca fora de um pacote em andamento */
			if (!MESTRE && rx_pkt_idx == 0 && c == CMD_TROCAR) {
				k_timer_stop(&rx_timeout_timer);
				tx_pc_idx = 0;
				modo_emissor = !modo_emissor;
				uart_poll_out(uart1, CMD_ACK);
				k_sem_give(&sem_escravo_trocou);
				continue;
			}

			/* 2. MESTRE recebe confirmação ACK do Escravo */
			if (MESTRE && rx_pkt_idx == 0 && c == CMD_ACK) {
				k_sem_give(&sem_ack_recebido);
				continue;
			}

			/* 3. Recepção de pacote de 6 bytes quando está no modo RECEPTOR */
			if (!modo_emissor) {
				unsigned int key = irq_lock();
				rx_pkt_buf[rx_pkt_idx++] = c;

				if (rx_pkt_idx == PACKET_SIZE) {
					k_timer_stop(&rx_timeout_timer);
					rx_pkt_idx = 0;
					irq_unlock(key);

					/* Envia o pacote completo para processamento no main() */
					k_msgq_put(&pkt_queue, rx_pkt_buf, K_NO_WAIT);
				} else {
					k_timer_start(&rx_timeout_timer, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
					irq_unlock(key);
				}
			}
		}
	}
}

/* =========================================================================
 * VALIDAÇÃO (ID e CRC-8) E EXECUÇÃO DAS AÇÕES NO LED RGB
 * ========================================================================= */
static void processar_pacote(const uint8_t pkt[PACKET_SIZE])
{
	uint8_t id    = pkt[0];
	uint8_t r     = pkt[1];
	uint8_t g     = pkt[2];
	uint8_t b     = pkt[3];
	uint8_t acao  = pkt[4];
	uint8_t check = pkt[5];

	/* 1. Validação do ID */
	if (id != DEVICE_ID) {
		printk("[RECEPTOR] Erro: ID invalido (0x%02X)\r\n", id);
		return;
	}

	/* 2. Validação do CRC-8 sobre os 5 primeiros bytes */
	uint8_t crc_esperado = calcular_crc8(pkt, PACKET_SIZE - 1);
	if (check != crc_esperado) {
		printk("[RECEPTOR] Erro: CRC-8 incorreto (recebido 0x%02X, esperado 0x%02X)\r\n",
		       check, crc_esperado);
		return;
	}

	k_work_cancel_delayable(&blink_work);
	intervalo_pisca_ms = 0;

	/* 3. Execução da Ação no LED RGB */
	switch (acao) {
	case ACT_LIGAR:
		val_r = r;
		val_g = g;
		val_b = b;
		atualizar_leds(true);
		printk("[RECEPTOR] OK: LIGAR PWM (R=%u G=%u B=%u)\r\n", val_r, val_g, val_b);
		break;

	case ACT_DESLIGAR:
		atualizar_leds(false);
		printk("[RECEPTOR] OK: DESLIGAR\r\n");
		break;

	case ACT_TOGGLE:
		if (r > 0 || g > 0 || b > 0) {
			val_r = r;
			val_g = g;
			val_b = b;
		}
		atualizar_leds(!led_ligado);
		printk("[RECEPTOR] OK: TOGGLE -> %s (R=%u G=%u B=%u)\r\n",
		       led_ligado ? "LIGADO" : "DESLIGADO", val_r, val_g, val_b);
		break;

	case ACT_PISCA_1S:
		val_r = r;
		val_g = g;
		val_b = b;
		intervalo_pisca_ms = 1000;
		atualizar_leds(true);
		k_work_reschedule(&blink_work, K_MSEC(intervalo_pisca_ms));
		printk("[RECEPTOR] OK: PISCA 1s PWM (R=%u G=%u B=%u)\r\n", val_r, val_g, val_b);
		break;

	case ACT_PISCA_2S:
		val_r = r;
		val_g = g;
		val_b = b;
		intervalo_pisca_ms = 2000;
		atualizar_leds(true);
		k_work_reschedule(&blink_work, K_MSEC(intervalo_pisca_ms));
		printk("[RECEPTOR] OK: PISCA 2s PWM (R=%u G=%u B=%u)\r\n", val_r, val_g, val_b);
		break;

	default:
		printk("[RECEPTOR] Erro: Acao desconhecida (0x%02X)\r\n", acao);
		break;
	}
}

static void imprimir_status(void)
{
	if (modo_emissor) {
		printk("\r\n[%s] MODO: EMISSOR  -> Envie 6 bytes (ID|R|G|B|ACAO|CRC) pela serial:\r\n",
		       MESTRE ? "MESTRE" : "ESCRAVO");
	} else {
		printk("\r\n[%s] MODO: RECEPTOR -> Aguardando pacote RGB da outra placa...\r\n",
		       MESTRE ? "MESTRE" : "ESCRAVO");
	}
}

int main(void)
{
	/* Inicialização dos Timers TPM para PWM RGB */
	if (!pwm_tpm_Init(TPM2, TPM_PLLFLL, PWM_MODULO, TPM_CLK, PS_128, EDGE_PWM) ||
	    !pwm_tpm_Init(TPM0, TPM_PLLFLL, PWM_MODULO, TPM_CLK, PS_128, EDGE_PWM)) {
		printk("Erro ao inicializar timers TPM!\r\n");
		return -EIO;
	}

	if (!pwm_tpm_Ch_Init(RED_TPM,   RED_CH,   TPM_PWM_L, GPIOB, 18) ||
	    !pwm_tpm_Ch_Init(GREEN_TPM, GREEN_CH, TPM_PWM_L, GPIOB, 19) ||
	    !pwm_tpm_Ch_Init(BLUE_TPM,  BLUE_CH,  TPM_PWM_L, GPIOD, 1)) {
		printk("Erro ao inicializar canais PWM RGB!\r\n");
		return -EIO;
	}

	atualizar_leds(false);

	/* Verificação e configuração da UART0 e UART1 */
	if (!device_is_ready(uart0) || !device_is_ready(uart1)) {
		printk("Erro: UART0 ou UART1 nao estao prontas!\r\n");
		return -ENODEV;
	}

	const struct uart_config uart_cfg = {
		.baudrate  = 115200,
		.parity    = UART_CFG_PARITY_NONE,
		.stop_bits = UART_CFG_STOP_BITS_1,
		.data_bits = UART_CFG_DATA_BITS_8,
		.flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
	};
	uart_configure(uart0, &uart_cfg);

	uart_irq_callback_user_data_set(uart0, uart0_cb, NULL);
	uart_irq_rx_enable(uart0);

	IRQ_CONNECT(UART1_IRQn, 0, uart1_isr_wrapper, NULL, 0);
	irq_enable(UART1_IRQn);
	UART1->C2 |= UART_C2_RIE_MASK;

	printk("\r\n=== Sistema Mestre-Escravo RGB (PWM + CRC-8) Iniciado ===\r\n");
	imprimir_status();

	uint8_t pacote[PACKET_SIZE];
	int64_t proxima_troca = k_uptime_get() + 5000;

	while (1) {
		/* Verifica se chegou algum pacote RGB na fila (aguarda até 50 ms) */
		if (k_msgq_get(&pkt_queue, pacote, K_MSEC(50)) == 0) {
			processar_pacote(pacote);
		}

		/* Se for o MESTRE, verifica se já passaram os 5 segundos para trocar */
		if (MESTRE && k_uptime_get() >= proxima_troca) {
			unsigned int key = irq_lock();
			tx_pc_idx = 0;
			rx_pkt_idx = 0;
			irq_unlock(key);

			k_sem_reset(&sem_ack_recebido);
			uart_poll_out(uart1, CMD_TROCAR);

			/* Aguarda até 500 ms pelo ACK do Escravo */
			if (k_sem_take(&sem_ack_recebido, K_MSEC(500)) == 0) {
				modo_emissor = !modo_emissor;
				imprimir_status();
			} else {
				printk("\r\n[MESTRE] AVISO: Escravo nao respondeu ACK! Mantendo estado.\r\n");
			}

			proxima_troca = k_uptime_get() + 5000;
		}

		/* Se for o ESCRAVO, verifica se o Mestre ordenou a troca */
		if (!MESTRE && k_sem_take(&sem_escravo_trocou, K_NO_WAIT) == 0) {
			imprimir_status();
		}
	}

	return 0;
}