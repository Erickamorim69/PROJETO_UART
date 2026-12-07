#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <stdbool.h>
#include "pwm_z42.h"

#if !defined(PLACA1) && !defined(PLACA2)
#error "Defina PLACA1 ou PLACA2 antes de compilar!"
#endif

/* =========================================================================
 * 1. CONFIGURAÇÕES GERAIS
 * ========================================================================= */
#if defined(PLACA1)
	#define SOU_MESTRE      true
#elif defined(PLACA2)
	#define SOU_MESTRE      false  /* true = Placa 1 (Mestre) | false = Placa 2 (Escravo) */
#endif

#define DEVICE_ID       0x01  /* Endereço desta placa no protocolo */
#define PACKET_SIZE     6     /* Tamanho fixo do pacote: [ID, R, G, B, AÇÃO, CRC] */
#define RX_TIMEOUT_MS   50    /* Tempo máximo para completar os 6 bytes */

/* Ações aceitas no byte 4 do pacote */
#define ACT_LIGAR       0x01
#define ACT_DESLIGAR    0x02
#define ACT_TOGGLE      0x03
#define ACT_PISCA_1S    0x04
#define ACT_PISCA_2S    0x05

/* Comandos internos de sincronia entre as placas (UART1) */
#define CMD_TROCAR      0xFE  /* Mestre avisa: "Vamos trocar de papel" */
#define CMD_ACK         0xFF  /* Escravo responde: "Ok, já troquei" */

static const struct device *port_a = DEVICE_DT_GET(DT_NODELABEL(gpioa));


#define PIN_BOTAO         13  // PTA13 (J2-2) - Botão de Sincronizacao (ligado ao GND)


volatile bool acao_botao_rodando = false;


/* =========================================================================
 * 2. HARDWARE E VARIÁVEIS DE ESTADO
 * ========================================================================= */
static const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0)); /* PC */
static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1)); /* Outra Placa */

/* Papel atual: Mestre começa enviando (true), Escravo começa recebendo (false) */
static volatile bool modo_emissor = SOU_MESTRE;

/* Buffer compartilhado para montar os 6 bytes (usado na UART0 ou UART1) */
static uint8_t buf[PACKET_SIZE];
static uint8_t idx = 0;

/* Fila que entrega pacotes completos da interrupção para o main() */
K_MSGQ_DEFINE(fila_pacotes, PACKET_SIZE, 8, 1);

/* Semáforos para avisar o main() que houve troca de estado */
K_SEM_DEFINE(sem_ack, 0, 1);
K_SEM_DEFINE(sem_troca_escravo, 0, 1);

/* Estado atual do LED RGB */
static uint8_t cor_r = 0, cor_g = 0, cor_b = 0;
static bool led_aceso = false;
static uint32_t tempo_pisca_ms = 0;

/* =========================================================================
 * 3. CONTROLE DO LED RGB (PWM) E PISCA-PISCA
 * ========================================================================= */
static void atualizar_leds(bool ligar)
{
	led_aceso = ligar;

	/* Se ligar == true, aplica o brilho (256 garante 100% no PWM de módulo 255) */
	uint16_t r = ligar ? (cor_r == 255 ? 256 : cor_r) : 0;
	uint16_t g = ligar ? (cor_g == 255 ? 256 : cor_g) : 0;
	uint16_t b = ligar ? (cor_b == 255 ? 256 : cor_b) : 0;

	pwm_tpm_CnV(TPM2, 0, r); /* Vermelho: PTB18 */
	pwm_tpm_CnV(TPM2, 1, g); /* Verde:    PTB19 */
	pwm_tpm_CnV(TPM0, 1, b); /* Azul:     PTD1  */
}

/* Tarefa agendada que inverte o LED automaticamente no modo pisca */
static void tarefa_pisca(struct k_work *work)
{
	if (tempo_pisca_ms > 0) {
		atualizar_leds(!led_aceso);
		k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(tempo_pisca_ms));
	}
}
K_WORK_DELAYABLE_DEFINE(work_pisca, tarefa_pisca);

/* =========================================================================
 * 4. VALIDAÇÃO (CRC-8) E TIMEOUT DE RECEPÇÃO
 * ========================================================================= */
static uint8_t calcular_crc8(const uint8_t *dados, size_t len)
{
	uint8_t crc = 0x00;
	for (size_t i = 0; i < len; i++) {
		crc ^= dados[i];
		for (uint8_t bit = 0; bit < 8; bit++) {
			crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
		}
	}
	return crc;
}

/* Se demorar mais de 50ms entre um byte e outro, descarta o pacote incompleto */
static void timeout_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	idx = 0;
}
K_TIMER_DEFINE(timer_rx, timeout_cb, NULL);

/* =========================================================================
 * 5. INTERRUPÇÕES DAS UARTS
 * ========================================================================= */

/* UART0 (PC -> Placa): Lê 6 bytes do computador e repassa para a outra placa */
static void uart0_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t byte;

	if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
		return;
	}

	while (uart_fifo_read(dev, &byte, 1) == 1) {
		if (!modo_emissor) {
			continue; /* Se estiver no modo Receptor, ignora o PC */
		}

		buf[idx++] = byte;

		if (idx == PACKET_SIZE) {
			k_timer_stop(&timer_rx);
			idx = 0;
			/* Envia os 6 bytes completos para a outra placa via UART1 */
			for (int i = 0; i < PACKET_SIZE; i++) {
				uart_poll_out(uart1, buf[i]);
			}
		} else {
			k_timer_start(&timer_rx, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
		}
	}
}

/* UART1 (Placa <-> Placa): Trata sincronismo e recebe pacotes RGB */
static void uart1_isr(const void *arg)
{
	ARG_UNUSED(arg);
	uint8_t byte;

	if (!uart_irq_rx_ready(uart1)) {
		return;
	}

	while (uart_fifo_read(uart1, &byte, 1) > 0) {
		/* A) Escravo recebeu ordem de troca do Mestre */
		if (!SOU_MESTRE && idx == 0 && byte == CMD_TROCAR) {
			k_timer_stop(&timer_rx);
			modo_emissor = !modo_emissor;
			uart_poll_out(uart1, CMD_ACK); /* Confirma troca ao Mestre */
			k_sem_give(&sem_troca_escravo);
			continue;
		}

		/* B) Mestre recebeu confirmação (ACK) do Escravo */
		if (SOU_MESTRE && idx == 0 && byte == CMD_ACK) {
			k_sem_give(&sem_ack);
			continue;
		}

		/* C) Recepção de pacote RGB (apenas quando estiver no modo Receptor) */
		if (!modo_emissor) {
			buf[idx++] = byte;

			if (idx == PACKET_SIZE) {
				k_timer_stop(&timer_rx);
				idx = 0;
				k_msgq_put(&fila_pacotes, buf, K_NO_WAIT); /* Entrega ao main() */
			} else {
				k_timer_start(&timer_rx, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
			}
		}
	}
}

/* =========================================================================
 * 6. PROCESSAMENTO DO PACOTE E LOOP PRINCIPAL
 * ========================================================================= */
static void executar_pacote(const uint8_t pkt[PACKET_SIZE])
{
	/* Valida ID e CRC-8 antes de qualquer ação */
	if (pkt[0] != DEVICE_ID) {
		printk("Erro: ID invalido (0x%02X)\r\n", pkt[0]);
		return;
	}
	if (pkt[5] != calcular_crc8(pkt, 5)) {
		printk("Erro: CRC-8 incorreto (esperado 0x%02X)\r\n", calcular_crc8(pkt, 5));
		return;
	}

	/* Para qualquer pisca-pisca anterior */
	k_work_cancel_delayable(&work_pisca);
	tempo_pisca_ms = 0;

	uint8_t acao = pkt[4];
	if (acao == ACT_LIGAR || acao == ACT_PISCA_1S || acao == ACT_PISCA_2S ||
	   (acao == ACT_TOGGLE && (pkt[1] || pkt[2] || pkt[3]))) {
		cor_r = pkt[1];
		cor_g = pkt[2];
		cor_b = pkt[3];
	}

	switch (acao) {
	case ACT_LIGAR:
		atualizar_leds(true);
		printk("OK: LIGAR (R=%u G=%u B=%u)\r\n", cor_r, cor_g, cor_b);
		break;
	case ACT_DESLIGAR:
		atualizar_leds(false);
		printk("OK: DESLIGAR\r\n");
		break;
	case ACT_TOGGLE:
		atualizar_leds(!led_aceso);
		printk("OK: TOGGLE -> %s\r\n", led_aceso ? "LIGADO" : "DESLIGADO");
		break;
	case ACT_PISCA_1S:
	case ACT_PISCA_2S:
		tempo_pisca_ms = (acao == ACT_PISCA_1S) ? 1000 : 2000;
		atualizar_leds(true);
		k_work_reschedule(&work_pisca, K_MSEC(tempo_pisca_ms));
		printk("OK: PISCA %us (R=%u G=%u B=%u)\r\n", tempo_pisca_ms / 1000, cor_r, cor_g, cor_b);
		break;
	default:
		printk("Erro: Acao invalida (0x%02X)\r\n", acao);
	}
}

static void mostrar_status(void)
{
	printk("\r\n[%s] MODO: %s\r\n",
	       SOU_MESTRE ? "MESTRE" : "ESCRAVO",
	       modo_emissor ? "EMISSOR (Envie 6 bytes)" : "RECEPTOR (Aguardando...)");
}

int main(void)
{
	/* Inicializa timers e canais PWM dos 3 LEDs (Vermelho, Verde, Azul) */
	pwm_tpm_Init(TPM2, TPM_PLLFLL, 255, TPM_CLK, PS_128, EDGE_PWM);
	pwm_tpm_Init(TPM0, TPM_PLLFLL, 255, TPM_CLK, PS_128, EDGE_PWM);
	pwm_tpm_Ch_Init(TPM2, 0, TPM_PWM_L, GPIOB, 18);
	pwm_tpm_Ch_Init(TPM2, 1, TPM_PWM_L, GPIOB, 19);
	pwm_tpm_Ch_Init(TPM0, 1, TPM_PWM_L, GPIOD, 1);
	atualizar_leds(false);

	/* Configura interrupção da UART0 (PC) */
	uart_irq_callback_user_data_set(uart0, uart0_cb, NULL);
	uart_irq_rx_enable(uart0);

	/* Configura interrupção da UART1 (Comunicação entre placas) */
	IRQ_CONNECT(UART1_IRQn, 0, uart1_isr, NULL, 0);
	irq_enable(UART1_IRQn);
	UART1->C2 |= UART_C2_RIE_MASK;

	// Configura botão de sincronizacao (PTA13 ligado ao GND)
    gpio_pin_configure(port_a, PIN_BOTAO, GPIO_INPUT | GPIO_PULL_UP);


	mostrar_status();

	uint8_t pacote[PACKET_SIZE];
	
	bool botao_anterior = true; /* true = solto (pull-up) */

	while (1) {
		/* 1. Se chegou pacote RGB na fila, executa a ação no LED */
		if (k_msgq_get(&fila_pacotes, pacote, K_MSEC(50)) == 0) {
			executar_pacote(pacote);
		}

		/* 2. MESTRE: Detecta apenas o instante em que o botão foi pressionado */
		bool botao_atual = (gpio_pin_get(port_a, PIN_BOTAO) != 0);

		if (SOU_MESTRE && botao_anterior && !botao_atual) {
			k_msleep(20); /* Debounce simples */
			if (gpio_pin_get(port_a, PIN_BOTAO) == 0) {
				printk("\r\nAviso: botao pressionado.\r\n");
				idx = 0;
				k_sem_reset(&sem_ack);
				uart_poll_out(uart1, CMD_TROCAR);

				if (k_sem_take(&sem_ack, K_MSEC(500)) == 0) {
					modo_emissor = !modo_emissor;
					mostrar_status();
				} else {
					printk("[MESTRE] Sem resposta do Escravo!\r\n");
				}
			}
		}
		botao_anterior = botao_atual;

		/* 3. ESCRAVO: Apenas exibe o novo status quando o Mestre mandar trocar */
		if (!SOU_MESTRE && k_sem_take(&sem_troca_escravo, K_NO_WAIT) == 0) {
			mostrar_status();
		}
	}
}
