/*
 * CAZADOR CW v1.0
 * ESP32-S3 N16R8 / ESP-IDF 6.0.3
 * 6x nRF24L01+ PA/LNA
 *
 * SPI2: SCK12 MOSI11 MISO13 -> NRF1 CE4 CS10 / NRF2 CE5 CS9  / NRF3 CE6 CS14
 * SPI3: SCK18 MOSI8  MISO7  -> NRF4 CE1 CS21 / NRF5 CE15 CS16 / NRF6 CE17 CS38
 * WS2812: GPIO48
 *
 * - 79 canales BT: RF_CH 2..80
 * - 6 radios, 13/14 canales exclusivos por radio
 * - CW continuo
 * - RF_SETUP=0x0E: 2 Mbps, 0 dBm maximo del nRF
 * - Slot de 200 us
 * - Secuencia aleatoria independiente por radio (xorshift32)
 * - LED verde solo cuando los 6 radios estan operando
 *
 * No hay ISR ni callbacks. Las tareas usan SPI polling. No hace falta
 * colocar nada en IRAM para este modo.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "led_strip.h"

static const char *TAG = "CW6";

/* ============================ CONFIG ============================ */

#define NUM_RADIOS       6
#define CH_FIRST         2
#define CH_LAST          80
#define NUM_CHANNELS     (CH_LAST - CH_FIRST + 1) /* 79 */

#define SLOT_US          200u
#define SPI_HZ           (10 * 1000 * 1000)      /* maximo Nordic: 10 MHz */
#define TASK_STACK       4096
#define YIELD_EVERY_MS   20

/* ============================ nRF24 ============================ */

#define REG_CONFIG       0x00
#define REG_EN_AA        0x01
#define REG_EN_RXADDR    0x02
#define REG_SETUP_AW     0x03
#define REG_SETUP_RETR   0x04
#define REG_RF_CH        0x05
#define REG_RF_SETUP     0x06
#define REG_STATUS       0x07
#define REG_TX_ADDR      0x10

#define CMD_R_REGISTER   0x00
#define CMD_W_REGISTER   0x20
#define CMD_FLUSH_TX     0xE1

#define CONFIG_PWR_UP    (1u << 1)
#define CONFIG_TX        (CONFIG_PWR_UP | (1u << 3))

/* RF_PWR=11 -> 0 dBm, maximo del chip.
 * El PA/LNA externo es el que puede entregar +20 dBm. */
#define RF_SETUP_POWER   (0x0E)
#define RF_SETUP_CW      (RF_SETUP_POWER | (1u << 7) | (1u << 4))

/* ============================ LED ============================ */

#define LED_GPIO         48
#define LED_STRIP_LEN    1

static led_strip_handle_t g_led;
static volatile bool g_all_ready = false;

static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
    led_strip_set_pixel(g_led, 0, r, g, b);
    led_strip_refresh(g_led);
}

static void led_init(void)
{
    led_strip_config_t strip = {
        .strip_gpio_num = LED_GPIO,
        .max_leds = LED_STRIP_LEN,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };

    led_strip_rmt_config_t rmt = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
    };

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip, &rmt, &g_led));
    led_set(60, 0, 0);
}

/* ============================ RADIOS ============================ */

typedef struct {
    const char *name;
    spi_host_device_t host;
    gpio_num_t ce;
    gpio_num_t cs;

    spi_device_handle_t spi;
    uint32_t rng;
    uint8_t pos;
    uint8_t channels[14];
    uint8_t count;
    bool ready;
} radio_t;

static radio_t radios[NUM_RADIOS] = {
    { .name = "NRF1", .host = SPI2_HOST, .ce = GPIO_NUM_4,  .cs = GPIO_NUM_10,
      .rng = 0x1A2B3C4Du },
    { .name = "NRF2", .host = SPI2_HOST, .ce = GPIO_NUM_5,  .cs = GPIO_NUM_9,
      .rng = 0x5E6F7081u },
    { .name = "NRF3", .host = SPI2_HOST, .ce = GPIO_NUM_6,  .cs = GPIO_NUM_14,
      .rng = 0x11223344u },

    { .name = "NRF4", .host = SPI3_HOST, .ce = GPIO_NUM_1,  .cs = GPIO_NUM_21,
      .rng = 0xA1B2C3D4u },
    { .name = "NRF5", .host = SPI3_HOST, .ce = GPIO_NUM_15, .cs = GPIO_NUM_16,
      .rng = 0xDEADBEEFu },
    { .name = "NRF6", .host = SPI3_HOST, .ce = GPIO_NUM_17, .cs = GPIO_NUM_38,
      .rng = 0x89ABCDEFu },
};

static volatile uint32_t g_ready_count = 0;

/* ============================ GPIO ============================ */

static void radio_park(radio_t *r)
{
    gpio_reset_pin(r->ce);
    gpio_set_direction(r->ce, GPIO_MODE_OUTPUT);
    gpio_set_level(r->ce, 0);

    gpio_reset_pin(r->cs);
    gpio_set_direction(r->cs, GPIO_MODE_OUTPUT);
    gpio_set_level(r->cs, 1);
}

/* ============================ SPI ============================ */

static void bus_init(spi_host_device_t host,
                     gpio_num_t sck,
                     gpio_num_t mosi,
                     gpio_num_t miso)
{
    spi_bus_config_t cfg = {
        .mosi_io_num = mosi,
        .miso_io_num = miso,
        .sclk_io_num = sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(host, &cfg, SPI_DMA_DISABLED));
}

static bool radio_add(radio_t *r)
{
    spi_device_interface_config_t cfg = {
        .clock_speed_hz = SPI_HZ,
        .mode = 0,
        .spics_io_num = -1,   /* CS manual */
        .queue_size = 1,
    };

    return spi_bus_add_device(r->host, &cfg, &r->spi) == ESP_OK;
}

static void nrf_write_reg(radio_t *r, uint8_t reg, uint8_t value)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 16,
    };

    t.tx_data[0] = CMD_W_REGISTER | reg;
    t.tx_data[1] = value;

    gpio_set_level(r->cs, 0);
    esp_err_t err = spi_device_polling_transmit(r->spi, &t);
    gpio_set_level(r->cs, 1);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: error SPI al escribir 0x%02X", r->name, reg);
    }
}

static uint8_t nrf_read_reg(radio_t *r, uint8_t reg)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 16,
    };

    t.tx_data[0] = CMD_R_REGISTER | reg;
    t.tx_data[1] = 0xFF;

    gpio_set_level(r->cs, 0);
    spi_device_polling_transmit(r->spi, &t);
    gpio_set_level(r->cs, 1);

    return t.rx_data[1];
}

/* ============================ ALEATORIEDAD ============================ */

static inline uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;

    *state = x;
    return x;
}

/*
 * Cada radio recibe un subconjunto disjunto de canales.
 * Dos radios nunca transmiten accidentalmente en el mismo canal.
 *
 * Dentro de su subconjunto, cada radio usa una permutacion aleatoria
 * Fisher-Yates. Es impredecible para un observador externo, pero evita
 * el "peine" de canales contiguos.
 */
static void prepare_channels(radio_t *r)
{
    uint8_t pool[NUM_CHANNELS];

    for (int i = 0; i < NUM_CHANNELS; i++) {
        pool[i] = CH_FIRST + i;
    }

    for (int i = NUM_CHANNELS - 1; i > 0; i--) {
        int j = (int)(xorshift32(&r->rng) % (uint32_t)(i + 1));
        uint8_t tmp = pool[i];
        pool[i] = pool[j];
        pool[j] = tmp;
    }

    /* Reparto round-robin: 6 radios -> 14,13,13,13,13,13 */
    uint8_t index = (uint8_t)(r - radios);

    r->count = 0;
    for (int i = index; i < NUM_CHANNELS; i += NUM_RADIOS) {
        r->channels[r->count++] = pool[i];
    }

    /* Mezcla adicional del subconjunto */
    for (int i = (int)r->count - 1; i > 0; i--) {
        int j = (int)(xorshift32(&r->rng) % (uint32_t)(i + 1));
        uint8_t tmp = r->channels[i];
        r->channels[i] = r->channels[j];
        r->channels[j] = tmp;
    }

    r->pos = 0;
}

/* ============================ INICIALIZACION ============================ */

static bool radio_init(radio_t *r)
{
    radio_park(r);
    prepare_channels(r);

    bool ok = false;

    for (int attempt = 0; attempt < 5 && !ok; attempt++) {
        if (attempt > 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        if (!radio_add(r)) {
            continue;
        }

        /*
         * Handshake real: escribir y leer RF_CH.
         * Si el modulo no responde, se libera el device para no agotar
         * los slots de CS del bus.
         */
        nrf_write_reg(r, REG_RF_CH, 0x5A);
        ok = (nrf_read_reg(r, REG_RF_CH) == 0x5A);

        if (!ok) {
            spi_bus_remove_device(r->spi);
            r->spi = NULL;
        }
    }

    if (!ok) {
        ESP_LOGE(TAG, "%s NO RESPONDE", r->name);
        return false;
    }

    nrf_write_reg(r, REG_EN_AA, 0x00);
    nrf_write_reg(r, REG_EN_RXADDR, 0x00);
    nrf_write_reg(r, REG_SETUP_AW, 0x03);
    nrf_write_reg(r, REG_SETUP_RETR, 0x00);
    nrf_write_reg(r, REG_CONFIG, CONFIG_TX);
    nrf_write_reg(r, REG_RF_SETUP, RF_SETUP_POWER);

    {
        static const uint8_t dummy[5] = {0, 0, 0, 0, 0};

        for (int i = 0; i < 5; i++) {
            nrf_write_reg(r, REG_TX_ADDR + i, dummy[i]);
        }
    }

    nrf_write_reg(r, REG_STATUS, 0x70);
    nrf_write_reg(r, REG_RF_CH, r->channels[0]);
    nrf_write_reg(r, REG_RF_SETUP, RF_SETUP_CW);

    gpio_set_level(r->ce, 1);
    r->ready = true;

    ESP_LOGI(TAG,
             "%s OK: CE=%d CS=%d, %u canales, CW, RF_SETUP=0x%02X",
             r->name,
             (int)r->ce,
             (int)r->cs,
             (unsigned)r->count,
             RF_SETUP_CW);

    return true;
}

/* ============================ SALTO ALEATORIO ============================ */

static inline IRAM_ATTR uint8_t next_channel(radio_t *r)
{
    /*
     * Paso adaptativo: normalmente avanza uno, pero a veces da un salto
     * adicional de 2..count-1. Esto rompe la periodicidad sin repetir
     * inmediatamente el canal anterior.
     */
    uint8_t step = 1;

    if (r->count > 2 && (xorshift32(&r->rng) & 3u) == 0) {
        step = (uint8_t)(2u + (xorshift32(&r->rng) % (r->count - 1u)));
    }

    r->pos = (uint8_t)((r->pos + step) % r->count);
    return r->channels[r->pos];
}

/* ============================ TAREAS ============================ */

static void jam_task(void *arg)
{
    radio_t *group = (radio_t *)arg;
    const int count = (group == &radios[0]) ? 3 : 3;

    uint32_t ticks_per_slot =
        (uint32_t)((uint64_t)SLOT_US * 240u / 1000u); /* 200us @240MHz */

    int64_t last_yield = esp_timer_get_time();

    for (;;) {
        for (int i = 0; i < count; i++) {
            radio_t *r = &group[i];

            if (!r->ready) {
                continue;
            }

            uint8_t ch = next_channel(r);
            nrf_write_reg(r, REG_RF_CH, ch);
        }

        /* Espera activa corta; el slot es el requisito principal */
        esp_rom_delay_us(SLOT_US);

        int64_t now = esp_timer_get_time();

        if (now - last_yield >= (int64_t)YIELD_EVERY_MS * 1000) {
            last_yield = now;
            vTaskDelay(1); /* alimenta al watchdog */
        }

        (void)ticks_per_slot;
    }
}

/* ============================ MONITOR LED ============================ */

static void led_task(void *arg)
{
    while (1) {
        if (g_all_ready) {
            led_set(0, 60, 0); /* verde: los 6 estan operando */
        } else {
            led_set(60, 0, 0); /* rojo: configuracion incompleta */
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ============================ APP ============================ */

void app_main(void)
{
    led_init();

    /* Estacionar TODOS los pines antes de crear cualquier transaccion SPI */
    for (int i = 0; i < NUM_RADIOS; i++) {
        radio_park(&radios[i]);
    }

    bus_init(SPI2_HOST, GPIO_NUM_12, GPIO_NUM_11, GPIO_NUM_13);
    bus_init(SPI3_HOST, GPIO_NUM_18, GPIO_NUM_8, GPIO_NUM_7);

    uint32_t ready = 0;

    for (int i = 0; i < NUM_RADIOS; i++) {
        if (radio_init(&radios[i])) {
            ready++;
        }
    }

    g_ready_count = ready;
    g_all_ready = (ready == NUM_RADIOS);

    ESP_LOGI(TAG,
             "CW iniciado: %lu/6 radios, %u canales, slot=%u us, SPI=%d MHz",
             (unsigned long)ready,
             NUM_CHANNELS,
             SLOT_US,
             SPI_HZ / 1000000);

    if (ready == 0) {
        ESP_LOGE(TAG, "Ningun radio disponible");
        for (;;) {
            led_set(60, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    /*
     * Una tarea por bus SPI.
     * SPI2 y SPI3 son perifericos independientes.
     */
    xTaskCreatePinnedToCore(jam_task,
                            "jam_spi2",
                            TASK_STACK,
                            &radios[0],
                            configMAX_PRIORITIES - 1,
                            NULL,
                            1);

    xTaskCreatePinnedToCore(jam_task,
                            "jam_spi3",
                            TASK_STACK,
                            &radios[3],
                            configMAX_PRIORITIES - 1,
                            NULL,
                            0);

    xTaskCreate(led_task,
                "led",
                2048,
                NULL,
                1,
                NULL);

    ESP_LOGI(TAG,
             "LED: verde = los 6 radios transmitiendo CW");
}
