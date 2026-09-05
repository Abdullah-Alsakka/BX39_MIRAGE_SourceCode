#include "Settings.h"
#include "led_strip.h"
#include "led_strip_rmt.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/spi_master.h"
#include "Multiplexer.h"
#include "Initialize.h"
#include "read_sensors.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include <stdio.h>

static bool recover_i2c_bus()
{
    gpio_config_t config = {};
    config.pin_bit_mask = (1ULL << I2C_SDA) | (1ULL << I2C_SCL);
    config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&config) != ESP_OK)
    {
        ESP_LOGE("Init", "Unable to configure I2C pins for bus recovery");
        return false;
    }

    // Open-drain high releases each line so an external pull-up can restore
    // the idle state. If SDA was left low by an interrupted transfer, clock
    // it up to nine times and emit a STOP condition.
    gpio_set_level(I2C_SDA, 1);
    gpio_set_level(I2C_SCL, 1);
    esp_rom_delay_us(10);

    int sda = gpio_get_level(I2C_SDA);
    int scl = gpio_get_level(I2C_SCL);
    ESP_LOGI("Init", "I2C idle lines before recovery: SDA=%d SCL=%d", sda, scl);

    if (scl && !sda)
    {
        for (int pulse = 0; pulse < 9 && !gpio_get_level(I2C_SDA); ++pulse)
        {
            gpio_set_level(I2C_SCL, 0);
            esp_rom_delay_us(10);
            gpio_set_level(I2C_SCL, 1);
            esp_rom_delay_us(10);
        }
    }

    if (gpio_get_level(I2C_SCL))
    {
        gpio_set_level(I2C_SDA, 0);
        esp_rom_delay_us(10);
        gpio_set_level(I2C_SCL, 1);
        esp_rom_delay_us(10);
        gpio_set_level(I2C_SDA, 1);
        esp_rom_delay_us(10);
    }

    sda = gpio_get_level(I2C_SDA);
    scl = gpio_get_level(I2C_SCL);
    ESP_LOGI("Init", "I2C idle lines after recovery: SDA=%d SCL=%d", sda, scl);
    return sda && scl;
}

// Initialize pins
void init_gpio_pins()
{
    gpio_config_t io_conf;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask =
        (1ULL << Watchdog_PIN) |
        (1ULL << Thermal_reset_PIN) |
        (1ULL << Preassure_reset_PIN) |
        (1ULL << K96_EN_PIN) |
        (1ULL << Reset_WIZ_PIN) |
        (1ULL << CS_SD_PIN) |
        (1ULL << CS_WIZ_PIN);

    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;

    gpio_config(&io_conf);

    // Safe startup states
    gpio_set_level(Watchdog_PIN, 0); // Pulse to start

    gpio_set_level(Thermal_reset_PIN, 1);   // High for normal operations
    gpio_set_level(Preassure_reset_PIN, 1); // High for normal operations
    gpio_set_level(Reset_WIZ_PIN, 1);       // High for normal operations

    gpio_set_level(K96_EN_PIN, 0); // Starts as passive, set to 1 to activate

    gpio_set_level(CS_SD_PIN, 1);  // Low to listen/respond, High to ignore
    gpio_set_level(CS_WIZ_PIN, 1); // Low to listen/respond, High to ignore
}

// Initialize SPI
spi_device_handle_t SD_handle;
spi_device_handle_t WIZ_handle;

void init_spi()
{
    // configure bus
    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = SPI_MOSI_PIN;
    buscfg.miso_io_num = SPI_MISO_PIN;
    buscfg.sclk_io_num = SPI_clk_PIN;
    buscfg.quadwp_io_num = -1; // Disabling quadpins
    buscfg.quadhd_io_num = -1; // Disabling quadpins

    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);

    // Add SD-card
    spi_device_interface_config_t SD_cfg = {};
    SD_cfg.clock_speed_hz = SD_clk_spd_hz;
    SD_cfg.mode = 0;                 // SPI mode 0
    SD_cfg.spics_io_num = CS_SD_PIN; // CS pin for SD card
    SD_cfg.queue_size = SD_queue_size;

    spi_bus_add_device(SPI2_HOST, &SD_cfg, &SD_handle);

    // Add Ethernet
    spi_device_interface_config_t WIZ_cfg = {};
    WIZ_cfg.clock_speed_hz = WIZ_clk_spd_hz;
    WIZ_cfg.mode = 0;                  // SPI mode 0
    WIZ_cfg.spics_io_num = CS_WIZ_PIN; // CS pin for Ethernet
    WIZ_cfg.queue_size = ethernet_queue_size;

    spi_bus_add_device(SPI2_HOST, &WIZ_cfg, &WIZ_handle);
}

// initialize I2c
void init_i2c()
{
    recover_i2c_bus();

    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = I2C_SDA;
    conf.scl_io_num = I2C_SCL;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = I2C_FREQ_HZ;

    esp_err_t err = i2c_param_config(I2C_master, &conf);
    if (err != ESP_OK)
    {
        ESP_LOGE("Init", "i2c_param_config failed: %s", esp_err_to_name(err));
        return;
    }

    err = i2c_driver_install(I2C_master, conf.mode, 0, 0, 0);
    if (err != ESP_OK)
    {
        ESP_LOGE("Init", "i2c_driver_install failed: %s", esp_err_to_name(err));
    }
}

// Uart initialize
void init_uart()
{
    uart_config_t uart_config = {};

    uart_config.baud_rate = 115200;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_2;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    // Apply UART configuration
    uart_param_config(UART_PORT, &uart_config);

    // Set UART pins
    uart_set_pin(
        UART_PORT,
        K96_TX_PIN,
        K96_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE);

    // Install UART driver
    uart_driver_install(
        UART_PORT,
        1024, // RX buffer
        0,    // TX buffer
        0,    // Event queue size
        NULL,
        0);
}

// Starting sensors that needs to be initialized
static void init_sht45_sensor(uint8_t channel)
{
    select_mux_channel(channel);

    uint8_t cmd[2] = {0x27, 0x37};

    i2c_master_write_to_device(
        I2C_master,
        SHT45_addr,
        cmd,
        2,
        100 / portTICK_PERIOD_MS);
}

// initioalize MS5803 sensors
static void init_ms5803(uint8_t channel, MS5803_Calibration *cal)
{
    select_mux_channel(channel);

    uint8_t data[2];

    for (uint8_t i = 0; i < 6; i++)
    {
        uint8_t cmd = 0xA2 + (i * 2);

        i2c_master_write_read_device(
            I2C_master,
            MS5803_addr,
            &cmd,
            1,
            data,
            2,
            100 / portTICK_PERIOD_MS);

        cal->C[i + 1] =
            (data[0] << 8) | data[1];
    }
}

void init_sensors()
{
    init_sht45_sensor(multiplex_Ambient);
    init_sht45_sensor(multiplex_Tp4_Pp1_Tp5_Pp2);
    init_sht45_sensor(multiplex_Outlet_SD);
    init_sht45_sensor(multiplex_Tt3_devP);
    init_ms5803(multiplex_Ambient, &pa1_cal);
    init_ms5803(multiplex_Tp4_Pp1_Tp5_Pp2, &pp2_cal);
}

// Initialize neopixel
led_strip_handle_t s_strip = NULL;
void init_neopixel()
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = Neo_PIN,
        .max_leds = NEOPIXEL_COUNT,
        .led_model = LED_MODEL_WS2812,
        .color_component_format =
            LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false}};

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 64,
        .flags = {
            .with_dma = false}};

    esp_err_t err =
        led_strip_new_rmt_device(
            &strip_config,
            &rmt_config,
            &s_strip);

    if (err != ESP_OK)
    {
        ESP_LOGE(
            "NeoPixel",
            "Initialization failed: %s",
            esp_err_to_name(err));

        return;
    }

    led_strip_clear(s_strip);

    ESP_LOGI(
        "NeoPixel",
        "NeoPixel initialized");
}
