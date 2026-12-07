#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <stdbool.h>
#include "pwm_z42.h"

#if !defined(PLACA1) && !defined(PLACA2)
#error "Defina PLACA1 ou PLACA2 antes de compilar!"
#endif

/* =========================================================================
 * 1. CONFIGURAÇÕES GERAIS E PARÂMETROS DE COLISÃO (CSMA/CA + CD)
 * ========================================================================= */
#if defined(PLACA1)
	#define SOU_MESTRE      true
	#define DEVICE_ID       0x01  /* Endereço da Placa 1 */
#elif defined(PLACA2)
	#define SOU_MESTRE      false /* true = Placa 1 (Mestre) | false = Placa 2 (Escravo) */
	#define DEVICE_ID       0x02  /* Endereço da Placa 2 */
#endif

#define PACKET_SIZE         6     /* Tamanho fixo do pacote: [ID, R, G, B, AÇÃO, CRC] */
#define RX_TIMEOUT_MS       50    /* Tempo máximo para completar os 6 bytes */
#define GUARD_TIME_MS       4     /* Silêncio mínimo no barramento antes de transmitir */
#define CSMA_MAX_WAIT_MS    200   /* Tempo máximo aguardando o barramento desocupar */
#define TX_MAX_RETRIES      3     /* Tentativas em caso de colisão simultânea */

/* Ações aceitas no byte 4 do pacote */
#define ACT_LIGAR           0x01
#define ACT_DESLIGAR        0x02
#define ACT_TOGGLE          0x03
#define ACT_PISCA_1S        0x04
#define ACT_PISCA_2S        0x05

/* Comandos internos de sincronia entre as placas (UART1) */
#define CMD_TROCAR          0xFE  /* Mestre avisa: "Vamos trocar de papel" */
#define CMD_ACK             0xFF  /* Escravo responde: "Ok, já troquei" */

/* =========================================================================
 * 2. HARDWARE E VARIÁVEIS DE ESTADO
 * ========================================================================= */
static const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0)); /* PC */
static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1)); /* Barramento Single-Wire */

/* Papel atual: Mestre começa enviando (true), Escravo começa recebendo (false) */
static volatile bool modo_emissor = SOU_MESTRE;

/* Buffers separados para evitar conflito entre PC (UART0) e Barramento (UART1) */
static uint8_t buf_pc[PACKET_SIZE];
static uint8_t idx_pc = 0;

static uint8_t buf_bus[PACKET_SIZE];
static volatile uint8_t idx_bus = 0;

/* Controle temporal e estatística do detector de colisões */
static volatile int64_t ultimo_rx_ms = 0;
static volatile uint32_t colisoes_detectadas = 0;

/* Filas de pacotes: recepção do barramento e transmissão vinda do PC */
K_MSGQ_DEFINE(fila_pacotes, PACKET_SIZE, 8, 1);
K_MSGQ_DEFINE(fila_tx_bus, PACKET_SIZE, 4, 1);

/* Semáforos para sincronismo de troca de papel */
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

static void tarefa_pisca(struct k_work *work)
{
	if (tempo_pisca_ms > 0) {
		atualizar_leds(!led_aceso);
		k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(tempo_pisca_ms));
	}
}
K_WORK_DELAYABLE_DEFINE(work_pisca, tarefa_pisca);

/* =========================================================================
 * 4. VALIDAÇÃO (CRC-8) E TIMEOUTS DE RECEPÇÃO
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

static void timeout_bus_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	idx_bus = 0;
}
K_TIMER_DEFINE(timer_rx_bus, timeout_bus_cb, NULL);

static void timeout_pc_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	idx_pc = 0;
}
K_TIMER_DEFINE(timer_rx_pc, timeout_pc_cb, NULL);

/* =========================================================================
 * 5. DETECTOR DE COLISÕES (CSMA/CA + CD) E TRANSMISSÃO SINGLE-WIRE
 * ========================================================================= */

/* Retorna true se a placa estiver recebendo dados ou dentro da janela de guarda */
static inline bool barramento_ocupado(void)
{
	/* 1. Pacote multi-byte da outra placa em andamento */
	if (idx_bus > 0) {
		return true;
	}

	/* 2. Start bit detectado ou byte sendo deslocado no receptor neste momento */
	if (UART1->S2 & UART_S2_RAF_MASK) {
		return true;
	}

	/* 3. Byte recém-chegado aguardando leitura na UART1 */
	if (UART1->S1 & UART_S1_RDRF_MASK) {
		return true;
	}

	/* 4. Janela de guarda após o último byte recebido */
	if ((k_uptime_get() - ultimo_rx_ms) < GUARD_TIME_MS) {
		return true;
	}

	return false;
}

/* Backoff assimétrico por ID da placa + jitter de hardware */
static void aplicar_backoff(uint8_t tentativa)
{
	uint32_t jitter = k_cycle_get_32() & 0x03; /* 0 a 3 ms */
	uint32_t atraso_ms = (DEVICE_ID * 3U) + (tentativa * 4U) + jitter;
	k_msleep(atraso_ms);
}

/* Envia bytes somente após confirmar que nenhuma mensagem está sendo recebida */
static bool uart1_enviar_seguro(const uint8_t *dados, size_t len, uint8_t max_tentativas)
{
	for (uint8_t tentativa = 0; tentativa < max_tentativas; tentativa++) {
		int64_t inicio_espera = k_uptime_get();
		bool houve_contencao = false;

		/* FASE 1: Escuta o barramento antes de transmitir (Listen-Before-Talk) */
		while (barramento_ocupado()) {
			if (!houve_contencao) {
				houve_contencao = true;
				colisoes_detectadas++;
				printk("[COLISAO #%u] Recebendo mensagem no barramento; aguardando linha livre...\r\n",
				       colisoes_detectadas);
			}

			if ((k_uptime_get() - inicio_espera) >= CSMA_MAX_WAIT_MS) {
				printk("[COLISAO] Timeout: barramento ocupado por mais de %d ms.\r\n",
				       CSMA_MAX_WAIT_MS);
				return false;
			}
			k_msleep(1);
		}

		/* Se aguardou uma recepção terminar, aplica backoff antes de disputar o fio */
		if (houve_contencao) {
			aplicar_backoff(tentativa);
			if (barramento_ocupado()) {
				continue; /* Outra placa assumiu antes; tenta novamente */
			}
		}

		/* FASE 2: Checagem atômica final e tomada do barramento */
		unsigned int key = irq_lock();
		if (barramento_ocupado()) {
			irq_unlock(key);
			colisoes_detectadas++;
			aplicar_backoff(tentativa);
			continue;
		}

		/* Desabilita RX durante o envio próprio e coloca TX como saída */
		UART1->C2 &= ~(UART_C2_RIE_MASK | UART_C2_RE_MASK);
		UART1->C3 |= UART_C3_TXDIR_MASK;
		irq_unlock(key);

		/* FASE 3: Transmissão física dos bytes */
		for (size_t i = 0; i < len; i++) {
			uart_poll_out(uart1, dados[i]);
		}

		/* Aguarda o último stop bit sair antes de soltar a linha */
		while (!(UART1->S1 & UART_S1_TC_MASK)) {
		}

		/* Libera o barramento (volta TX para alta impedância Hi-Z) */
		UART1->C3 &= ~UART_C3_TXDIR_MASK;

		/* FASE 4: Verifica se houve colisão elétrica (Framing/Noise Error) */
		uint8_t s1_pos = UART1->S1;
		bool colisao_eletrica = (s1_pos & (UART_S1_FE_MASK | UART_S1_NF_MASK)) != 0;

		/* Limpa registradores residuais e reabilita a escuta */
		while (UART1->S1 & (UART_S1_RDRF_MASK | UART_S1_OR_MASK | UART_S1_FE_MASK | UART_S1_NF_MASK)) {
			(void)UART1->D;
		}
		UART1->C2 |= (UART_C2_RE_MASK | UART_C2_RIE_MASK);

		if (colisao_eletrica) {
			colisoes_detectadas++;
			printk("[COLISAO #%u] Colisao simultanea detectada! Reenviando...\r\n",
			       colisoes_detectadas);
			aplicar_backoff(tentativa + 1);
			continue;
		}

		return true; /* Envio concluído sem colisão */
	}

	return false;
}

/* =========================================================================
 * 6. INTERRUPÇÕES DAS UARTS
 * ========================================================================= */

/* UART0 (PC -> Placa): Lê 6 bytes do PC e enfileira para envio seguro no barramento */
static void uart0_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t byte;

	if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
		return;
	}

	while (uart_fifo_read(dev, &byte, 1) == 1) {
		if (!modo_emissor) {
			idx_pc = 0;
			continue; /* Ignora entrada do PC quando estiver como Receptor */
		}

		buf_pc[idx_pc++] = byte;

		if (idx_pc == PACKET_SIZE) {
			k_timer_stop(&timer_rx_pc);
			idx_pc = 0;
			k_msgq_put(&fila_tx_bus, buf_pc, K_NO_WAIT);
		} else {
			k_timer_start(&timer_rx_pc, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
		}
	}
}

/* UART1 (Barramento Single-Wire): Trata sincronismo e recebe pacotes RGB */
static void uart1_isr(const void *arg)
{
	ARG_UNUSED(arg);
	uint8_t s1 = UART1->S1;

	/* Limpa flags de erro (Overrun/Framing/Noise) para não travar a UART1 */
	if (s1 & (UART_S1_OR_MASK | UART_S1_FE_MASK | UART_S1_NF_MASK)) {
		(void)UART1->D;
		idx_bus = 0;
		ultimo_rx_ms = k_uptime_get();
		return;
	}

	if (!(s1 & UART_S1_RDRF_MASK)) {
		return;
	}

	uint8_t byte = UART1->D;
	ultimo_rx_ms = k_uptime_get();

	/* A) Escravo recebeu ordem de troca do Mestre */
	if (!SOU_MESTRE && idx_bus == 0 && byte == CMD_TROCAR) {
		k_timer_stop(&timer_rx_bus);
		modo_emissor = !modo_emissor;
		k_sem_give(&sem_troca_escravo); /* main() enviará CMD_ACK com detecção de colisão */
		return;
	}

	/* B) Mestre recebeu confirmação (ACK) do Escravo */
	if (SOU_MESTRE && idx_bus == 0 && byte == CMD_ACK) {
		k_sem_give(&sem_ack);
		return;
	}

	/* C) Recepção de pacote RGB */
	buf_bus[idx_bus++] = byte;

	if (idx_bus == PACKET_SIZE) {
		k_timer_stop(&timer_rx_bus);
		idx_bus = 0;
		k_msgq_put(&fila_pacotes, buf_bus, K_NO_WAIT);
	} else {
		k_timer_start(&timer_rx_bus, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
	}
}

/* =========================================================================
 * 7. PROCESSAMENTO DO PACOTE E LOOP PRINCIPAL
 * ========================================================================= */
static void executar_pacote(const uint8_t pkt[PACKET_SIZE])
{
	if (pkt[0] != DEVICE_ID) {
		printk("Ignorado: ID 0x%02X (esta placa aceita apenas 0x%02X)\r\n",
		       pkt[0], DEVICE_ID);
		return;
	}
	if (pkt[5] != calcular_crc8(pkt, 5)) {
		printk("Erro: CRC-8 incorreto (esperado 0x%02X)\r\n", calcular_crc8(pkt, 5));
		return;
	}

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
	printk("\r\n[%s | ID 0x%02X] MODO: %s | Colisoes evitadas: %u\r\n",
	       SOU_MESTRE ? "MESTRE" : "ESCRAVO",
	       DEVICE_ID,
	       modo_emissor ? "EMISSOR (Envie 6 bytes)" : "RECEPTOR (Aguardando...)",
	       colisoes_detectadas);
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

	/* Configura UART1 em modo Single-Wire nativo (LOOPS + RSRC) com TX em Hi-Z */
	IRQ_CONNECT(UART1_IRQn, 0, uart1_isr, NULL, 0);
	irq_enable(UART1_IRQn);
	UART1->C1 |= (UART_C1_LOOPS_MASK | UART_C1_RSRC_MASK);
	UART1->C3 &= ~UART_C3_TXDIR_MASK;
	UART1->C2 |= (UART_C2_TE_MASK | UART_C2_RE_MASK | UART_C2_RIE_MASK);

	mostrar_status();

	uint8_t pacote_rx[PACKET_SIZE];
	uint8_t pacote_tx[PACKET_SIZE];
	int64_t proxima_troca = k_uptime_get() + 5000;

	while (1) {
		/* 1. Processa pacotes recebidos pelo barramento */
		if (k_msgq_get(&fila_pacotes, pacote_rx, K_MSEC(10)) == 0) {
			executar_pacote(pacote_rx);
		}

		/* 2. Envia pacotes vindos do PC somente após verificar se o barramento está livre */
		if (k_msgq_get(&fila_tx_bus, pacote_tx, K_NO_WAIT) == 0) {
			if (!modo_emissor) {
				printk("[COLISAO/TROCA] Envio cancelado: placa mudou para RECEPTOR.\r\n");
			} else if (!uart1_enviar_seguro(pacote_tx, PACKET_SIZE, TX_MAX_RETRIES)) {
				printk("[ERRO] Falha ao enviar pacote apos %d tentativas.\r\n", TX_MAX_RETRIES);
			}
		}

		/* 3. ESCRAVO: Responde ACK com detecção de colisão após receber CMD_TROCAR */
		if (!SOU_MESTRE && k_sem_take(&sem_troca_escravo, K_NO_WAIT) == 0) {
			uint8_t ack = CMD_ACK;
			if (uart1_enviar_seguro(&ack, 1, TX_MAX_RETRIES)) {
				mostrar_status();
			} else {
				printk("[ESCRAVO] Falha ao enviar ACK no barramento ocupado!\r\n");
			}
		}

		/* 4. MESTRE: A cada 5 segundos pede troca ao Escravo verificando colisão */
		if (SOU_MESTRE && k_uptime_get() >= proxima_troca) {
			k_sem_reset(&sem_ack);
			uint8_t cmd = CMD_TROCAR;

			if (uart1_enviar_seguro(&cmd, 1, TX_MAX_RETRIES)) {
				if (k_sem_take(&sem_ack, K_MSEC(500)) == 0) {
					modo_emissor = !modo_emissor;
					mostrar_status();
				} else {
					printk("[MESTRE] Sem resposta do Escravo!\r\n");
				}
			} else {
				printk("[MESTRE] Troca adiada devido a colisao no barramento.\r\n");
			}
			proxima_troca = k_uptime_get() + 5000;
		}
	}
}