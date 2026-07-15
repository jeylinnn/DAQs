/**
 * PIO logic analyser with ADC clock (sideset) + SPI transfer to central DAQ
 * - Clock output on GPIO9 (ADC_CLK_PIN)
 * - 8-bit sample bus on GPIO 0..7
 */

 #include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"

#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/clocks.h"
#include "hardware/spi.h"

#include "spi_slave_config.h"
#include "neopixel.h"
#include "capture.h"

// ---------- Config ----------
const uint TRIGGER_PIN   = 11;
const uint ARM_PIN       = SPI_RX_PIN;
const bool TRIGGER_LEVEL = true;

// ---------- Handshake / sample-rate config protocol (mirrors central.c) ----------
#define HANDSHAKE_OK_BYTE   0xA5u
#define SAMPLE_HZ_MIN       1000u

static uint32_t g_capture_index    = 0;
static uint32_t g_target_sample_hz = DEFAULT_SAMPLE_HZ;

// Reverse all 8 bits in a byte: b7..b0 -> b0..b7
static inline uint8_t reverse_byte(uint8_t x) {
    x = (x >> 4) | (x << 4);
    x = ((x & 0xCC) >> 2) | ((x & 0x33) << 2);
    x = ((x & 0xAA) >> 1) | ((x & 0x55) << 1);
    return x;
}

// ---------- SPI transfer (CS-triggered protocol) ----------

static void test_gpio_init(void) {
    gpio_init(SPI_RX_PIN);
    gpio_set_dir(SPI_RX_PIN, GPIO_IN);
    gpio_put(SPI_RX_PIN, 0);
    gpio_init(SPI_CS_PIN);
    gpio_set_dir(SPI_CS_PIN, GPIO_IN);
    gpio_put(SPI_CS_PIN, 0);
    gpio_init(SPI_TX_PIN);
    gpio_set_dir(SPI_TX_PIN, GPIO_IN);
    gpio_put(SPI_TX_PIN, 0);
    gpio_init(SPI_SCK_PIN);
    gpio_set_dir(SPI_SCK_PIN, GPIO_IN);
    gpio_put(SPI_SCK_PIN, 0);
}

static void arm_and_trigger_init(void) {
    gpio_init(ARM_PIN);
    gpio_set_dir(ARM_PIN, GPIO_IN);
    gpio_pull_down(ARM_PIN);
    gpio_init(TRIGGER_PIN);
    gpio_set_dir(TRIGGER_PIN, GPIO_IN);
    gpio_pull_down(TRIGGER_PIN);
}

// Recompute the PIO capture state machine's clock divider for a new target
// sample rate and reinit it in place (safe: only called while the SM is
// disabled, before capture starts). Returns the actual applied Hz, or 0 if
// hz is out of range (SM left at its previous configuration).
static uint32_t reconfigure_sample_rate(PIO pio, uint sm, uint offset, uint32_t hz) {
    uint32_t f_sys = clock_get_hz(clk_sys);
    if (hz < SAMPLE_HZ_MIN || hz > f_sys / 2) {
        return 0;
    }
    float clkdiv = (float)f_sys / (2.0f * (float)hz);
    clk_sample_sm_init(pio, sm, offset, ADC_CLK_PIN, CAPTURE_PIN_BASE, clkdiv);
    return (uint32_t)((float)f_sys / (2.0f * clkdiv) + 0.5f);
}

// ---------- Main ----------
int main(void) {

    stdio_init_all();
    for (int i = 3; i > 0; i--) {
        sleep_ms(1000);
        if (stdio_usb_connected())
            printf("USB connected, starting in %d...\n", i);
    }
    printf("\n=== PIO Logic Analyser (peripheral) ===\n");
    printf("sys_clk = %u Hz\n", clock_get_hz(clk_sys));

    gpio_init(ACK_PIN);
    gpio_set_dir(ACK_PIN, GPIO_IN);
    gpio_pull_down(ACK_PIN);


    // ---------- CAPTURE LOOP ----------

    printf("PIO DAQ: Initialising\n");
    set_sys_clock_khz(200000, true);
    neopixel_init();
    printf("Config: SAMPLE_HZ=%u\n", g_target_sample_hz);

    uint32_t buf_size_words = words_for_samples(CAPTURE_N_SAMPLES, CAPTURE_PIN_COUNT);
    uint32_t *capture_buf   = (uint32_t *)malloc(buf_size_words * sizeof(uint32_t));
    hard_assert(capture_buf);

    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS |
                            BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    PIO  pio = pio0;
    uint sm  = 0;

    uint32_t f_sys  = clock_get_hz(clk_sys);
    float clkdiv    = (float)f_sys / (2.0f * (float)g_target_sample_hz);

    uint prog_off = clk_sample_program_load(pio);
    clk_sample_sm_init(pio, sm, prog_off, ADC_CLK_PIN, CAPTURE_PIN_BASE, clkdiv);

    uint dma_chan = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(dma_chan);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_dreq(&c, pio_get_dreq(pio, sm, false));

    uint32_t sample_hz = (uint32_t)((float)f_sys / (2.0f * clkdiv) + 0.5f);
    printf("Configured sample rate ~%u Hz (clkdiv=%.3f)\n", sample_hz, clkdiv);

    // ---------- One-time handshake: receive sample rate from central ----------
    gpio_init(SPI_CS_PIN);
    gpio_set_dir(SPI_CS_PIN, GPIO_IN);
    gpio_pull_down(SPI_CS_PIN);

    clock_configure( //very necessary
        clk_peri,
        0, // glitchless mux not used for clk_peri
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        125000000, // input Hz
        125000000  // output Hz (after divider)
    ); // else the transfer defaults to some bullshit where each byte is frameshifted down and the most significant bit is the same

    // Phase 1: receive the 4-byte little-endian sample rate from central.
    printf("Waiting for handshake (CS low) from central...\n");
    while (gpio_get(SPI_CS_PIN)) tight_loop_contents();
    spi_slave_init();
    uint8_t cfg_rx[4] = {0};
    spi_read_blocking(SPI_SLAVE_INST, 0, cfg_rx, sizeof(cfg_rx));
    spi_slave_deinit();

    uint32_t requested_hz = (uint32_t)cfg_rx[0]
                           | ((uint32_t)cfg_rx[1] << 8)
                           | ((uint32_t)cfg_rx[2] << 16)
                           | ((uint32_t)cfg_rx[3] << 24);

    uint32_t applied_hz = reconfigure_sample_rate(pio, sm, prog_off, requested_hz);
    uint8_t status = (applied_hz != 0) ? HANDSHAKE_OK_BYTE : 0x00;
    if (applied_hz != 0) {
        sample_hz = applied_hz;
        printf("Handshake: applied sample rate %u Hz\n", sample_hz);
    } else {
        printf("Handshake: rejected requested rate %lu Hz; keeping %u Hz\n",
               (unsigned long)requested_hz, sample_hz);
    }

    // Phase 2: report status back to central.
    gpio_init(SPI_CS_PIN);
    gpio_set_dir(SPI_CS_PIN, GPIO_IN);
    gpio_pull_down(SPI_CS_PIN);
    while (gpio_get(SPI_CS_PIN)) tight_loop_contents();
    spi_slave_init();
    spi_write_blocking(SPI_SLAVE_INST, &status, 1);
    spi_slave_deinit();

    // set_sys_clock_khz(124, true);
    // ---------- Capture loop ----------
    while (true) {
        //initialize ARM and TRIGGER pins
        arm_and_trigger_init();
        neopixel_init();

        //initialize ACK (CS) pin
        gpio_init(SPI_CS_PIN);
        gpio_set_dir(SPI_CS_PIN, GPIO_IN);
        gpio_pull_down(SPI_CS_PIN);

        clock_configure( //very necessary
            clk_peri,
            0, // glitchless mux not used for clk_peri
            CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
            125000000, // input Hz
            125000000  // output Hz (after divider)
        ); // else the transfer defaults to some bullshit where each byte is frameshifted down and the most significant bit is the same


        dma_channel_configure(dma_chan, &c,
            capture_buf,
            &pio->rxf[sm],
            buf_size_words,
            false
        );

        pio_sm_set_enabled(pio, sm, false);
        pio_sm_clear_fifos(pio, sm);
        pio_sm_restart(pio, sm);
        pio_sm_exec(pio, sm, pio_encode_wait_gpio(TRIGGER_LEVEL, TRIGGER_PIN));

        printf("Waiting for ARM pin to go high...\n");
        // neopixel_set_rgb(0, 0, 100); // blue = waiting for ARM
        while (!gpio_get(ARM_PIN)) tight_loop_contents();
        neopixel_blink_once(50, 50, 50, 500); // grey = armed
        neopixel_deinit();

        printf("Arming trigger for capture %lu...\n", (unsigned long)g_capture_index);
        g_capture_index++;

        dma_channel_start(dma_chan);
        pio_sm_set_enabled(pio, sm, true);
        dma_channel_wait_for_finish_blocking(dma_chan);
        pio_sm_set_enabled(pio, sm, false);
        printf("Capture complete.\n");
        // neopixel_blink_once(50, 50, 50, 500); // grey = triggered + capture complete

        uint8_t *bytes  = (uint8_t *)capture_buf; // recast as uint8_t rather than uint32_t
        // Bit-reverse every captured byte in place (treats capture_buf as a byte stream).
        {
            uint32_t  total_bytes = buf_size_words * sizeof(uint32_t);
            for (uint32_t i = 0; i < total_bytes; i++) {
                bytes[i] = reverse_byte(bytes[i]);
            }
        }


        printf("Capture complete.\n");
         // print # samples recorded in capture_buf
        printf("Number of samples recorded: %lu\n", (unsigned long)buf_size_words);

        printf("Waiting for CS low from central...\n");
        printf("System clock: %u Hz\n", clock_get_hz(clk_sys));


        while (gpio_get(SPI_CS_PIN)) tight_loop_contents();
        spi_slave_init();
        // if (!spi_central_ready()) {
        //     printf("ERROR: SPI not ready. Halting.\n");
        //     while (true) {
        //         neopixel_set_rgb(100, 0, 0); //red = SPI not ready
        //         //flash procedure here
        //         tight_loop_contents();
        //     }
        // }
        spi_write_blocking(SPI_SLAVE_INST, bytes, 131072u);
        spi_slave_deinit();
        printf("Transfer to central complete.\n");
        // neopixel_blink_once(0, 100, 0, 1000); // green = sent

    }
}
