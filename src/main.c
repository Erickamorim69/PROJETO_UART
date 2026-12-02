#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <soc.h>
#include <string.h>
#include <errno.h>

#if defined(PLACA1) && defined(PLACA2)
#error "Defina apenas PLACA1 ou PLACA2, nao ambos!"
#elif !defined(PLACA1) && !defined(PLACA2)
#error "Defina PLACA1 ou PLACA2 antes de compilar!"
#endif

/* Dispositivos UART */
const struct device *const uart0 = DEVICE_DT_GET(DT_NODELABEL(uart0));
const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));

/* LED RGB */
static const struct gpio_dt_spec led_r = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static const struct gpio_dt_spec led_g = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led_b = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

/* Mesmo ID nas duas placas para que ambas executem o mesmo pacote */
#define DEVICE_ID       0x01
#define PACKET_SIZE     6
#define RX_TIMEOUT_MS   50

#define ACT_LIGAR       0x01
#define ACT_DESLIGAR    0x02
#define ACT_TOGGLE      0x03
#define ACT_PISCA_1S    0x04
#define ACT_PISCA_2S    0x05

/* Identifica de qual interface o pacote chegou */
enum pkt_source {
    SRC_UART0, /* Vindo do PC */
    SRC_UART1, /* Vindo da outra placa */
};

struct rx_packet {
    enum pkt_source src;
    uint8_t data[PACKET_SIZE];
};

struct uart_rx_ctx {
    uint8_t buf[PACKET_SIZE];
    uint8_t idx;
    enum pkt_source src;
    struct k_timer timer;
};

#ifdef PLACA1
static struct uart_rx_ctx uart0_rx = { .src = SRC_UART0 };
#endif
static struct uart_rx_ctx uart1_rx = { .src = SRC_UART1 };

K_MSGQ_DEFINE(pkt_queue, sizeof(struct rx_packet), 8, 4);

/* Estado atual do LED RGB */
static bool cor_r = false;
static bool cor_g = false;
static bool cor_b = false;
static bool led_ligado = false;
static uint32_t intervalo_pisca_ms = 0;

static void uart_send_packet(const struct device *dev, const uint8_t pkt[PACKET_SIZE])
{
    for (int i = 0; i < PACKET_SIZE; i++) {
        uart_poll_out(dev, pkt[i]);
    }
}

static void atualizar_leds(bool ligar)
{
    led_ligado = ligar;
    gpio_pin_set_dt(&led_r, (ligar && cor_r) ? 1 : 0);
    gpio_pin_set_dt(&led_g, (ligar && cor_g) ? 1 : 0);
    gpio_pin_set_dt(&led_b, (ligar && cor_b) ? 1 : 0);
}

static void blink_work_cb(struct k_work *work)
{
    if (intervalo_pisca_ms > 0) {
        atualizar_leds(!led_ligado);
        k_work_reschedule(k_work_delayable_from_work(work),
                          K_MSEC(intervalo_pisca_ms));
    }
}

K_WORK_DELAYABLE_DEFINE(blink_work, blink_work_cb);

static void rx_timeout_cb(struct k_timer *timer)
{
    struct uart_rx_ctx *ctx = CONTAINER_OF(timer, struct uart_rx_ctx, timer);

    unsigned int key = irq_lock();
    ctx->idx = 0; /* Descarta pacote incompleto */
    irq_unlock(key);
}

static void uart_rx_process(const struct device *dev, struct uart_rx_ctx *ctx)
{
    uint8_t c;

    if (!uart_irq_update(dev)) {
        return;
    }

    uart_err_check(dev);

    if (uart_irq_rx_ready(dev)) {
        while (uart_fifo_read(dev, &c, 1) == 1) {
            struct rx_packet msg;
            bool packet_ready = false;

            unsigned int key = irq_lock();

            if (ctx->idx < PACKET_SIZE) {
                ctx->buf[ctx->idx++] = c;
            }

            if (ctx->idx >= PACKET_SIZE) {
                msg.src = ctx->src;
                memcpy(msg.data, ctx->buf, PACKET_SIZE);
                ctx->idx = 0;
                k_timer_stop(&ctx->timer);
                packet_ready = true;
            } else {
                k_timer_start(&ctx->timer, K_MSEC(RX_TIMEOUT_MS), K_NO_WAIT);
            }

            irq_unlock(key);

            if (packet_ready) {
                k_msgq_put(&pkt_queue, &msg, K_NO_WAIT);
            }
        }
    }
}

#ifdef PLACA1
static void uart0_cb(const struct device *dev, void *user_data)
{
    struct uart_rx_ctx *ctx = (struct uart_rx_ctx *)user_data;
    uart_rx_process(dev, ctx);
}
#endif

static void uart1_isr_wrapper(const void *arg)
{
    ARG_UNUSED(arg);
    uart_rx_process(uart1, &uart1_rx);
}

static bool validar_pacote(const uint8_t pkt[PACKET_SIZE])
{
    uint8_t id    = pkt[0];
    uint8_t r     = pkt[1];
    uint8_t g     = pkt[2];
    uint8_t b     = pkt[3];
    uint8_t acao  = pkt[4];
    uint8_t check = pkt[5];

    if (id != DEVICE_ID) {
        printk("Erro: ID invalido (0x%02X)\n", id);
        return false;
    }

    uint8_t xor_esperado = id ^ r ^ g ^ b ^ acao;
    if (check != xor_esperado) {
        printk("Erro: CHECK incorreto (recebido 0x%02X, esperado 0x%02X)\n",
               check, xor_esperado);
        return false;
    }

    return true;
}

static bool processar_pacote(const uint8_t pkt[PACKET_SIZE])
{
    if (!validar_pacote(pkt)) {
        return false;
    }

    uint8_t r    = pkt[1];
    uint8_t g    = pkt[2];
    uint8_t b    = pkt[3];
    uint8_t acao = pkt[4];

    /* Cancela o pisca de forma síncrona antes de aplicar o novo comando */
    struct k_work_sync sync;
    intervalo_pisca_ms = 0;
    k_work_cancel_delayable_sync(&blink_work, &sync);

    switch (acao) {
    case ACT_LIGAR:
        cor_r = (r > 0);
        cor_g = (g > 0);
        cor_b = (b > 0);
        atualizar_leds(true);
        printk("OK: LIGAR (R=%d G=%d B=%d)\n", cor_r, cor_g, cor_b);
        return true;

    case ACT_DESLIGAR:
        atualizar_leds(false);
        printk("OK: DESLIGAR\n");
        return true;

    case ACT_TOGGLE:
        if (r > 0 || g > 0 || b > 0) {
            cor_r = (r > 0);
            cor_g = (g > 0);
            cor_b = (b > 0);
        } else if (!cor_r && !cor_g && !cor_b) {
            cor_r = cor_g = cor_b = true;
        }
        atualizar_leds(!led_ligado);
        printk("OK: TOGGLE -> %s\n", led_ligado ? "LIGADO" : "DESLIGADO");
        return true;

    case ACT_PISCA_1S:
        cor_r = (r > 0);
        cor_g = (g > 0);
        cor_b = (b > 0);
        intervalo_pisca_ms = 1000;
        atualizar_leds(true);
        k_work_reschedule(&blink_work, K_MSEC(intervalo_pisca_ms));
        printk("OK: PISCA 1s\n");
        return true;

    case ACT_PISCA_2S:
        cor_r = (r > 0);
        cor_g = (g > 0);
        cor_b = (b > 0);
        intervalo_pisca_ms = 2000;
        atualizar_leds(true);
        k_work_reschedule(&blink_work, K_MSEC(intervalo_pisca_ms));
        printk("OK: PISCA 2s\n");
        return true;

    default:
        printk("Erro: Acao desconhecida (0x%02X)\n", acao);
        return false;
    }
}

int main(void)
{
    if (!device_is_ready(uart0) || !device_is_ready(uart1)) {
        return -ENODEV;
    }

    if (!gpio_is_ready_dt(&led_r) ||
        !gpio_is_ready_dt(&led_g) ||
        !gpio_is_ready_dt(&led_b)) {
        return -ENODEV;
    }

    gpio_pin_configure_dt(&led_r, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&led_g, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&led_b, GPIO_OUTPUT_INACTIVE);

    k_timer_init(&uart1_rx.timer, rx_timeout_cb, NULL);

    const struct uart_config uart_cfg = {
        .baudrate  = 115200,
        .parity    = UART_CFG_PARITY_NONE,
        .stop_bits = UART_CFG_STOP_BITS_1,
        .data_bits = UART_CFG_DATA_BITS_8,
        .flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
    };

    uart_configure(uart0, &uart_cfg);
    uart_configure(uart1, &uart_cfg);

#ifdef PLACA1
    k_timer_init(&uart0_rx.timer, rx_timeout_cb, NULL);
    uart_irq_callback_user_data_set(uart0, uart0_cb, &uart0_rx);
    uart_irq_rx_enable(uart0);
#endif

    /* Habilita interrupção de recepção e RX/TX da UART1 no MKL25Z4 */
    IRQ_CONNECT(UART1_IRQn, 0, uart1_isr_wrapper, NULL, 0);
    irq_enable(UART1_IRQn);
    UART1->C2 |= (UART_C2_RIE_MASK | UART_C2_RE_MASK | UART_C2_TE_MASK);

#ifdef PLACA1
    printk("PLACA1 iniciada (PC <-> UART0 | UART1 <-> PLACA2)\n");
#else
    printk("PLACA2 iniciada (aguardando pacotes na UART1)\n");
#endif

    struct rx_packet rx;
    while (1) {
        k_msgq_get(&pkt_queue, &rx, K_FOREVER);

#ifdef PLACA1
        if (rx.src == SRC_UART0) {
            /* 1. Chegou do PC: executa na PLACA1 e envia para PLACA2 */
            if (processar_pacote(rx.data)) {
                uart_send_packet(uart1, rx.data);
                printk("PLACA1 -> PLACA2: pacote encaminhado\n");
            }
        } else if (rx.src == SRC_UART1) {
            /* 2. Retorno da PLACA2: envia de volta para o PC sem reexecutar */
            if (validar_pacote(rx.data)) {
                printk("Retorno da PLACA2: %02X %02X %02X %02X %02X %02X\n",
                       rx.data[0], rx.data[1], rx.data[2],
                       rx.data[3], rx.data[4], rx.data[5]);

                /* Descomente a linha abaixo se o programa no PC esperar os 6 bytes brutos: */
                // uart_send_packet(uart0, rx.data);
            }
        }
#else /* PLACA2 */
        if (rx.src == SRC_UART1) {
            /* Chegou da PLACA1: executa na PLACA2 e devolve via UART1 */
            if (processar_pacote(rx.data)) {
                uart_send_packet(uart1, rx.data);
                printk("PLACA2 -> PLACA1: pacote devolvido\n");
            }
        }
#endif
    }

    return 0;
}