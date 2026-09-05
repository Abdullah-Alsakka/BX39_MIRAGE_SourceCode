#ifdef MIRAGE_SENSOR_TEST

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Initialize.h"
#include "Settings.h"

static const char *TAG = "sensor_test";

static constexpr uint8_t MUX_ADDR = multiplex_addr;
static constexpr int EXPECTED_SHT45 = 2;
static constexpr int EXPECTED_TMP1075 = 2;
static constexpr int EXPECTED_ABP2 = 1;
static constexpr int EXPECTED_MS5803 = 2;
static constexpr uint8_t THERMAL_MCU_ADDR = 0x10;
static constexpr uint8_t THERMAL_STOP_ALL = 0x15;

struct TestStats
{
    int sht45_ok;
    int tmp1075_ok;
    int abp2_ok;
    int ms5803_ok;
};

struct MuxChannel
{
    uint8_t index;
    uint8_t mask;
    const char *name;
};

static const MuxChannel CHANNELS[] = {
    {0, multiplex_Tp1_devT, "Tp1/devT"},
    {1, multiplex_RTC_Tp2, "RTC/Tp2"},
    {2, multiplex_Ambient, "Ambient"},
    {3, multiplex_Tp4_Pp1_Tp5_Pp2, "Tp4/Pp1/Tp5/Pp2"},
    {4, multiplex_Tp3, "Tp3"},
    {5, multiplex_Outlet_SD, "Outlet/SD"},
    {6, multiplex_Tp6_Pp3, "Tp6/Pp3"},
    {7, multiplex_Tt3_devP, "Tt3/devP"},
};

static esp_err_t i2c_probe(uint8_t address)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == nullptr)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = i2c_master_start(cmd);
    if (err == ESP_OK)
    {
        err = i2c_master_write_byte(
            cmd,
            static_cast<uint8_t>((address << 1) | I2C_MASTER_WRITE),
            true);
    }
    if (err == ESP_OK)
    {
        err = i2c_master_stop(cmd);
    }
    if (err == ESP_OK)
    {
        err = i2c_master_cmd_begin(I2C_master, cmd, pdMS_TO_TICKS(50));
    }

    i2c_cmd_link_delete(cmd);
    return err;
}

static esp_err_t i2c_write(uint8_t address, const uint8_t *data, size_t len)
{
    return i2c_master_write_to_device(
        I2C_master,
        address,
        data,
        len,
        pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read(uint8_t address, uint8_t *data, size_t len)
{
    return i2c_master_read_from_device(
        I2C_master,
        address,
        data,
        len,
        pdMS_TO_TICKS(100));
}

static esp_err_t i2c_write_read(
    uint8_t address,
    const uint8_t *write_data,
    size_t write_len,
    uint8_t *read_data,
    size_t read_len)
{
    return i2c_master_write_read_device(
        I2C_master,
        address,
        write_data,
        write_len,
        read_data,
        read_len,
        pdMS_TO_TICKS(100));
}

static esp_err_t select_mux(uint8_t mask)
{
    return i2c_write(MUX_ADDR, &mask, 1);
}

// The thermal MCU uses the new ESP-IDF I2C slave driver, while this
// diagnostic deliberately uses the legacy master driver. Stop all thermal
// outputs before asking for its 8-byte status frame, so a communication test
// cannot leave a heater enabled.
static uint8_t thermal_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t index = 0; index < len; ++index)
    {
        crc ^= data[index];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

static bool test_thermal_mcu()
{
    // The thermal MCU shares mux channel 0 with the Tp1 temperature sensor.
    // Channel 7 is the pressure-MCU branch.
    esp_err_t err = select_mux(multiplex_Tp1_devT);
    if (err != ESP_OK)
    {
        printf("THERMAL mux select failed: %s\n", esp_err_to_name(err));
        return false;
    }

    err = i2c_write(THERMAL_MCU_ADDR, &THERMAL_STOP_ALL, 1);
    if (err != ESP_OK)
    {
        printf("THERMAL write/stop failed: %s\n", esp_err_to_name(err));
        return false;
    }

    // The slave sends its reply from a control task after receiving the
    // command, rather than during the write transaction's ISR callback.
    vTaskDelay(pdMS_TO_TICKS(25));

    uint8_t frame[8] = {};
    err = i2c_read(THERMAL_MCU_ADDR, frame, sizeof(frame));
    if (err != ESP_OK)
    {
        printf("THERMAL read failed: %s\n", esp_err_to_name(err));
        return false;
    }

    const bool crc_ok = thermal_crc8(frame, sizeof(frame) - 1) == frame[7];
    const int16_t target = static_cast<int16_t>(
        (static_cast<uint16_t>(frame[3]) << 8) | frame[4]);

    printf("THERMAL frame: ch=%u mode=%u power=%u target=%d status=%u global=0x%02X CRC=%s\n",
           frame[0], frame[1], frame[2], target, frame[5], frame[6],
           crc_ok ? "OK" : "FAIL");
    return crc_ok;
}

static uint8_t sht4x_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFF;

    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31)
                               : static_cast<uint8_t>(crc << 1);
        }
    }

    return crc;
}

static bool read_sht45(uint8_t channel, uint8_t address)
{
    uint8_t cmd = 0xFD; // high precision single shot
    esp_err_t err = i2c_write(address, &cmd, 1);
    if (err != ESP_OK)
    {
        printf("  SHT45  ch%u addr 0x%02X: write failed: %s\n",
               channel,
               address,
               esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(15));

    uint8_t data[6] = {};
    err = i2c_read(address, data, sizeof(data));
    if (err != ESP_OK)
    {
        printf("  SHT45  ch%u addr 0x%02X: read failed: %s\n",
               channel,
               address,
               esp_err_to_name(err));
        return false;
    }

    bool temp_crc_ok = sht4x_crc8(&data[0], 2) == data[2];
    bool hum_crc_ok = sht4x_crc8(&data[3], 2) == data[5];
    uint16_t raw_temp = (static_cast<uint16_t>(data[0]) << 8) | data[1];
    uint16_t raw_humidity = (static_cast<uint16_t>(data[3]) << 8) | data[4];
    float temperature = -45.0f + 175.0f * (static_cast<float>(raw_temp) / 65535.0f);
    float humidity = -6.0f + 125.0f * (static_cast<float>(raw_humidity) / 65535.0f);

    printf("  SHT45  ch%u addr 0x%02X: T=%.2f C RH=%.2f %% CRC=%s\n",
           channel,
           address,
           temperature,
           humidity,
           (temp_crc_ok && hum_crc_ok) ? "OK" : "FAIL");

    return temp_crc_ok && hum_crc_ok;
}

static bool read_tmp1075(uint8_t channel, uint8_t address)
{
    uint8_t reg = 0x00;
    uint8_t data[2] = {};
    esp_err_t err = i2c_write_read(address, &reg, 1, data, sizeof(data));
    if (err != ESP_OK)
    {
        printf("  TMP1075 ch%u addr 0x%02X: read failed: %s\n",
               channel,
               address,
               esp_err_to_name(err));
        return false;
    }

    int16_t raw = static_cast<int16_t>((data[0] << 8) | data[1]);
    raw >>= 4;
    float temperature = static_cast<float>(raw) * 0.0625f;
    bool plausible = temperature > -80.0f && temperature < 160.0f;

    printf("  TMP1075 ch%u addr 0x%02X: T=%.2f C raw=0x%02X%02X %s\n",
           channel,
           address,
           temperature,
           data[0],
           data[1],
           plausible ? "OK" : "WARN_RANGE");

    return plausible;
}

static bool read_abp2(uint8_t channel, uint8_t address)
{
    bool ok = false;
    uint8_t cmd[3] = {0xAA, 0x00, 0x00};
    esp_err_t err = i2c_write(address, cmd, sizeof(cmd));
    if (err == ESP_OK)
    {
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t data[7] = {};
        err = i2c_read(address, data, sizeof(data));
        if (err == ESP_OK)
        {
            uint8_t status = data[0];
            uint32_t raw_pressure =
                (static_cast<uint32_t>(data[1]) << 16) |
                (static_cast<uint32_t>(data[2]) << 8) |
                data[3];
            uint32_t raw_temperature =
                (static_cast<uint32_t>(data[4]) << 16) |
                (static_cast<uint32_t>(data[5]) << 8) |
                data[6];
            float temperature =
                (static_cast<float>(raw_temperature) * 200.0f / 16777215.0f) -
                50.0f;

            ok = ((status & 0x20) == 0) &&
                 raw_pressure != 0 &&
                 raw_pressure != 0xFFFFFF;

            printf("  ABP2   ch%u addr 0x%02X: 7-byte status=0x%02X rawP=%" PRIu32 " T=%.2f C %s\n",
                   channel,
                   address,
                   status,
                   raw_pressure,
                   temperature,
                   ok ? "OK" : "WARN");
        }
    }

    uint8_t legacy[4] = {};
    esp_err_t legacy_err = i2c_read(address, legacy, sizeof(legacy));
    if (legacy_err == ESP_OK)
    {
        uint16_t raw_pressure =
            (static_cast<uint16_t>(legacy[0] & 0x3F) << 8) | legacy[1];
        uint16_t raw_temperature =
            (static_cast<uint16_t>(legacy[2]) << 3) |
            ((legacy[3] & 0xE0) >> 5);
        float pressure_pct =
            (static_cast<float>(raw_pressure - 1638) * 100.0f) /
            (14745.0f - 1638.0f);
        float temperature =
            (static_cast<float>(raw_temperature) * 200.0f / 2047.0f) -
            50.0f;

        bool legacy_ok = raw_pressure != 0 && raw_pressure != 0x3FFF;
        printf("  ABP2   ch%u addr 0x%02X: 4-byte rawP=%u Pspan=%.2f %% T=%.2f C %s\n",
               channel,
               address,
               raw_pressure,
               pressure_pct,
               temperature,
               legacy_ok ? "OK" : "WARN");
        ok = ok || legacy_ok;
    }
    else if (err != ESP_OK)
    {
        printf("  ABP2   ch%u addr 0x%02X: command/read failed: %s / %s\n",
               channel,
               address,
               esp_err_to_name(err),
               esp_err_to_name(legacy_err));
    }

    return ok;
}

static esp_err_t ms5803_read_word(uint8_t address, uint8_t command, uint16_t *word)
{
    uint8_t data[2] = {};
    esp_err_t err = i2c_write_read(address, &command, 1, data, sizeof(data));
    if (err == ESP_OK)
    {
        *word = (static_cast<uint16_t>(data[0]) << 8) | data[1];
    }
    return err;
}

static esp_err_t ms5803_adc(uint8_t address, uint8_t command, uint32_t *value)
{
    esp_err_t err = i2c_write(address, &command, 1);
    if (err != ESP_OK)
    {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t read_cmd = 0x00;
    uint8_t data[3] = {};
    err = i2c_write_read(address, &read_cmd, 1, data, sizeof(data));
    if (err == ESP_OK)
    {
        *value =
            (static_cast<uint32_t>(data[0]) << 16) |
            (static_cast<uint32_t>(data[1]) << 8) |
            data[2];
    }
    return err;
}

static bool read_ms5803(uint8_t channel, uint8_t address)
{
    uint8_t reset = 0x1E;
    esp_err_t err = i2c_write(address, &reset, 1);
    if (err != ESP_OK)
    {
        printf("  MS5803 ch%u addr 0x%02X: reset failed: %s\n",
               channel,
               address,
               esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(5));

    uint16_t c[7] = {};
    bool prom_ok = true;
    for (uint8_t i = 1; i <= 6; ++i)
    {
        err = ms5803_read_word(address, static_cast<uint8_t>(0xA0 + (2 * i)), &c[i]);
        if (err != ESP_OK || c[i] == 0 || c[i] == 0xFFFF)
        {
            prom_ok = false;
        }
    }

    uint32_t d1 = 0;
    uint32_t d2 = 0;
    esp_err_t d1_err = ms5803_adc(address, 0x48, &d1);
    esp_err_t d2_err = ms5803_adc(address, 0x58, &d2);

    int32_t dT = static_cast<int32_t>(d2 - (static_cast<uint32_t>(c[5]) << 8));
    int64_t off = (static_cast<int64_t>(c[2]) << 16) +
                  ((static_cast<int64_t>(c[4]) * dT) >> 7);
    int64_t sens = (static_cast<int64_t>(c[1]) << 15) +
                   ((static_cast<int64_t>(c[3]) * dT) >> 8);
    int32_t temp_centi_c =
        2000 + static_cast<int32_t>((static_cast<int64_t>(dT) * c[6]) >> 23);
    int32_t pressure_raw =
        static_cast<int32_t>((((static_cast<int64_t>(d1) * sens) >> 21) - off) >> 15);

    bool adc_ok = d1_err == ESP_OK && d2_err == ESP_OK &&
                  d1 != 0 && d2 != 0 &&
                  d1 != 0xFFFFFF && d2 != 0xFFFFFF;

    printf("  MS5803 ch%u addr 0x%02X: PROM=%s D1=%" PRIu32 " D2=%" PRIu32
           " T=%.2f C Praw=%" PRId32 " %s\n",
           channel,
           address,
           prom_ok ? "OK" : "FAIL",
           d1,
           d2,
           static_cast<float>(temp_centi_c) / 100.0f,
           pressure_raw,
           (prom_ok && adc_ok) ? "OK" : "FAIL");

    return prom_ok && adc_ok;
}

static void scan_selected_channel(uint8_t channel)
{
    printf("  I2C ACKs:");
    bool any = false;
    for (uint8_t address = 0x03; address <= 0x77; ++address)
    {
        if (address == MUX_ADDR)
        {
            continue;
        }

        if (i2c_probe(address) == ESP_OK)
        {
            printf(" 0x%02X", address);
            any = true;
        }
    }

    if (!any)
    {
        printf(" none");
    }
    printf("\n");
}

static void test_channel(const MuxChannel &channel, TestStats *stats)
{
    esp_err_t err = select_mux(channel.mask);
    if (err != ESP_OK)
    {
        printf("CH%u %-18s mux select 0x%02X failed: %s\n",
               channel.index,
               channel.name,
               channel.mask,
               esp_err_to_name(err));
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(2));

    printf("CH%u %-18s mask=0x%02X\n", channel.index, channel.name, channel.mask);
    scan_selected_channel(channel.index);

    for (uint8_t address = 0x44; address <= 0x45; ++address)
    {
        if (i2c_probe(address) == ESP_OK && read_sht45(channel.index, address))
        {
            stats->sht45_ok++;
        }
    }

    for (uint8_t address = 0x48; address <= 0x4F; ++address)
    {
        if (i2c_probe(address) == ESP_OK && read_tmp1075(channel.index, address))
        {
            stats->tmp1075_ok++;
        }
    }

    if (i2c_probe(ABP2_addr) == ESP_OK && read_abp2(channel.index, ABP2_addr))
    {
        stats->abp2_ok++;
    }

    const uint8_t ms5803_addresses[] = {0x76, MS5803_addr};
    for (uint8_t address : ms5803_addresses)
    {
        if (i2c_probe(address) == ESP_OK && read_ms5803(channel.index, address))
        {
            stats->ms5803_ok++;
        }
    }
}

static void run_sensor_test_pass(uint32_t pass)
{
    TestStats stats = {};

    printf("\n========== MIRAGE MCU SENSOR BRING-UP PASS %" PRIu32 " ==========\n", pass);

    esp_err_t mux_err = i2c_probe(MUX_ADDR);
    printf("I2C mux 0x%02X: %s\n", MUX_ADDR, esp_err_to_name(mux_err));
    if (mux_err != ESP_OK)
    {
        printf("Cannot continue channel test without the I2C mux.\n");
        return;
    }

    for (const MuxChannel &channel : CHANNELS)
    {
        test_channel(channel, &stats);
    }

    const bool thermal_ok = test_thermal_mcu();

    uint8_t mux_off = 0x00;
    i2c_write(MUX_ADDR, &mux_off, 1);

    bool pass_ok =
        stats.sht45_ok >= EXPECTED_SHT45 &&
        stats.tmp1075_ok >= EXPECTED_TMP1075 &&
        stats.abp2_ok >= EXPECTED_ABP2 &&
        stats.ms5803_ok >= EXPECTED_MS5803;

    printf("SUMMARY found: SHT45=%d/%d TMP1075-like=%d/%d ABP2=%d/%d MS5803=%d/%d\n",
           stats.sht45_ok,
           EXPECTED_SHT45,
           stats.tmp1075_ok,
           EXPECTED_TMP1075,
           stats.abp2_ok,
           EXPECTED_ABP2,
           stats.ms5803_ok,
           EXPECTED_MS5803);
    printf("THERMAL MCU: %s\n", thermal_ok ? "PASS" : "FAIL");
    printf("RESULT: %s\n", (pass_ok && thermal_ok) ? "PASS" : "FAIL");
    printf("===============================================================\n");
}

extern "C" void app_main(void)
{
    setvbuf(stdout, nullptr, _IONBF, 0);

    printf("\nMIRAGE MCU sensor bring-up firmware\n");
    printf("Expected connected sensors: 2x SHT45, 2x TMP1075DGKR, 1x ABP2, 2x MS5803\n");
    printf("I2C: SDA GPIO%d, SCL GPIO%d, mux 0x%02X, bus %d\n",
           I2C_SDA,
           I2C_SCL,
           MUX_ADDR,
           I2C_master);

    init_i2c();

    ESP_LOGI(TAG, "Sensor diagnostic app started");

    uint32_t pass = 1;
    while (true)
    {
        run_sensor_test_pass(pass++);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

#endif // MIRAGE_SENSOR_TEST
