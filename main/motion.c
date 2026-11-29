#include "motion.h"

#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "power.h"
#include "sdkconfig.h"

#if CONFIG_ACCEL_INT_GPIO >= 0

static const char *TAG = "motion";

// Supports two ST accelerometers; both have WHO_AM_I at 0x0F.
//   LIS3DH  : address 0x18/0x19, WHO_AM_I 0x33
//   LIS3DSH : address 0x1E/0x1D, WHO_AM_I 0x3F (chip marked "DSH")
#define WHO_AM_I        0x0F

// LIS3DH registers
#define DH_CTRL_REG1    0x20
#define DH_CTRL_REG2    0x21
#define DH_CTRL_REG3    0x22
#define DH_CTRL_REG4    0x23
#define DH_CTRL_REG5    0x24
#define DH_CTRL_REG6    0x25
#define DH_REFERENCE    0x26
#define DH_INT1_CFG     0x30
#define DH_INT1_SRC     0x31
#define DH_INT1_THS     0x32
#define DH_INT1_DUR     0x33

// LIS3DSH registers
#define DSH_CTRL_REG4   0x20   // ODR + axis enable
#define DSH_CTRL_REG1   0x21   // state machine 1 control
#define DSH_CTRL_REG3   0x23   // interrupt pin config
#define DSH_CTRL_REG5   0x24   // full scale
#define DSH_CTRL_REG6   0x25
#define DSH_ST1_1       0x40   // state machine 1 program
#define DSH_THRS1_1     0x57
#define DSH_MASK1_B     0x59
#define DSH_MASK1_A     0x5A
#define DSH_SETT1       0x5B
#define DSH_OUTS1       0x5F   // reading it clears the latched interrupt
#define DSH_OUT_X_L     0x28   // X/Y/Z, 16-bit little-endian, 0.06 mg per LSB at +-2 g
#define DSH_STATUS      0x27   // bit 3 ZYXDA: new X/Y/Z sample ready

typedef enum { CHIP_NONE, CHIP_LIS3DH, CHIP_LIS3DSH } chip_t;

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static chip_t                  s_chip;
static volatile int64_t        s_last_us;
static volatile bool           s_sensor_ok = true;  // last plausibility check passed
static char                    s_diag[200];         // why the last search failed, for the web log
static int                     s_searches;          // how many times we've looked for the chip
static char                    s_found[64];         // "LIS3DSH at 0x1d", once found

// I2C with a few retries: a single glitch on the breadboard/perfboard wiring
// must not leave the sensor half-configured.
static esp_err_t wr(uint8_t reg, uint8_t val)
{
    const uint8_t b[2] = { reg, val };
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) err = i2c_master_transmit(s_dev, b, 2, 50);
    return err;
}

static esp_err_t rd(uint8_t reg, uint8_t *val)
{
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, 50);
    }
    return err;
}

// Reads X/Y/Z in mg (LIS3DSH only).
static bool read_xyz_mg(int *xyz)
{
    uint8_t reg = DSH_OUT_X_L, b[6];
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = i2c_master_transmit_receive(s_dev, &reg, 1, b, 6, 50);
    }
    if (err != ESP_OK) return false;
    for (int i = 0; i < 3; i++) {
        int16_t raw = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
        xyz[i] = raw * 6 / 100;
    }
    return true;
}

// A still board must read about 1 g in total (gravity), whatever way up it is,
// and the chip must be producing new samples. Averages a few fresh samples into xyz.
// Returns REST_OK, REST_MOVING (readings changing) or REST_BAD (no data / not plausible).
enum { REST_BAD = -1, REST_MOVING = 0, REST_OK = 1 };
static int read_rest_mg(int *xyz)
{
    int sum[3] = { 0 }, first[3] = { 0 };
    const int n = 4;
    for (int k = 0; k < n; k++) {
        uint8_t st = 0;
        bool fresh = false;
        for (int w = 0; w < 10 && !fresh; w++) {   // 25 Hz: a new sample every 40 ms
            vTaskDelay(pdMS_TO_TICKS(20));
            fresh = rd(DSH_STATUS, &st) == ESP_OK && (st & 0x08);
        }
        int v[3];
        if (!fresh || !read_xyz_mg(v)) {
            ESP_LOGW(TAG, "accelerometer: no new samples (status 0x%02x)", st);
            return REST_BAD;
        }
        for (int i = 0; i < 3; i++) {
            if (k == 0) first[i] = v[i];
            else if (abs(v[i] - first[i]) > 150) return REST_MOVING;
            sum[i] += v[i];
        }
    }
    long mag2 = 0;
    for (int i = 0; i < 3; i++) {
        xyz[i] = sum[i] / n;
        mag2 += (long)xyz[i] * xyz[i];
    }
    if (mag2 < 700L * 700 || mag2 > 1300L * 1300) {
        ESP_LOGW(TAG, "accelerometer reading not plausible: x %d y %d z %d mg "
                      "(should total about 1000 mg)", xyz[0], xyz[1], xyz[2]);
        return REST_BAD;
    }
    return REST_OK;
}

// Clears the latched movement interrupt. Returns true if movement had been latched.
static bool clear_latch(void)
{
    uint8_t v = 0;
    if (s_chip == CHIP_LIS3DH) {
        return rd(DH_INT1_SRC, &v) == ESP_OK && (v & 0x40);
    }
    bool was_high = gpio_get_level(CONFIG_ACCEL_INT_GPIO) == 1;
    rd(DSH_OUTS1, &v);
    return was_high || v != 0;
}

// Levels of the SDA/SCL lines right now (1 = high = idle). A line stuck low means
// something is holding the bus: a chip stuck mid-transfer, a short, or no pull-up power.
static void line_levels(int *sda, int *scl)
{
    *sda = gpio_get_level(CONFIG_ACCEL_SDA_GPIO);
    *scl = gpio_get_level(CONFIG_ACCEL_SCL_GPIO);
}

static void battery_text(char *buf, size_t len);

static void motion_task(void *arg)
{
    int prev[3] = { 0 };
    bool have_prev = false;
    int fails = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(250));
        if (s_chip == CHIP_LIS3DH) {
            if (clear_latch()) s_last_us = esp_timer_get_time();
            continue;
        }
        // LIS3DSH has no high-pass filter, so while awake compare each reading with
        // the last one: gravity is the same every time and cancels out.
        int xyz[3];
        if (!read_xyz_mg(xyz)) {
            if (++fails == 4) {   // about 1 s of silence
                int sda, scl;
                line_levels(&sda, &scl);
                char volt[32];
                battery_text(volt, sizeof(volt));
                power_event("accelerometer stopped answering at +%llds (SDA %s, SCL %s%s), "
                            "resetting I2C bus",
                            (long long)(esp_timer_get_time() / 1000000),
                            sda ? "high" : "LOW", scl ? "high" : "LOW", volt);
                i2c_master_bus_reset(s_bus);
            } else if (fails % 40 == 0) {
                i2c_master_bus_reset(s_bus);   // keep trying every 10 s
            }
            have_prev = false;
            continue;
        }
        if (fails >= 4) power_event("accelerometer answering again after about %d s", fails / 4);
        fails = 0;
        if (have_prev) {
            for (int i = 0; i < 3; i++) {
                if (abs(xyz[i] - prev[i]) > CONFIG_ACCEL_WAKE_THRESHOLD_MG) {
                    s_last_us = esp_timer_get_time();
                    break;
                }
            }
        }
        memcpy(prev, xyz, sizeof(prev));
        have_prev = true;
    }
}

// Logs every address that answers; returns how many did.
static int scan_bus(i2c_master_bus_handle_t bus, const char *label)
{
    int n = 0;
    for (uint16_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(bus, a, 20) == ESP_OK) {
            ESP_LOGI(TAG, "I2C scan %s: device at 0x%02x", label, a);
            n++;
        }
    }
    if (!n) ESP_LOGI(TAG, "I2C scan %s: nothing answered", label);
    return n;
}

static void setup_lis3dh(void)
{
    // 10 Hz low-power mode, X/Y/Z on: about 4 uA, keeps running while the S3 sleeps
    wr(DH_CTRL_REG1, 0x2F);
    wr(DH_CTRL_REG2, 0x01);   // high-pass filter on interrupt 1, so gravity/tilt is ignored
    wr(DH_CTRL_REG3, 0x40);   // interrupt 1 activity -> INT1 pin
    wr(DH_CTRL_REG4, 0x00);   // +-2 g
    wr(DH_CTRL_REG5, 0x08);   // latch INT1 until INT1_SRC is read
    wr(DH_CTRL_REG6, 0x00);   // INT pins active high
    wr(DH_INT1_THS, CONFIG_ACCEL_WAKE_THRESHOLD_MG / 16);  // 16 mg per step
    wr(DH_INT1_DUR, 0);
    uint8_t dummy;
    rd(DH_REFERENCE, &dummy); // resets the high-pass filter to the current position
    wr(DH_INT1_CFG, 0x2A);    // any of X, Y or Z above threshold
    rd(DH_INT1_SRC, &dummy);
}

// Configures the LIS3DSH and reads the settings back. Returns false if it didn't take.
static bool setup_lis3dsh(void)
{
    for (int attempt = 1; attempt <= 3; attempt++) {
        wr(DSH_CTRL_REG6, 0x80);  // reboot memory content
        vTaskDelay(pdMS_TO_TICKS(20));
        wr(DSH_CTRL_REG6, 0x10);  // auto-increment address on multi-byte reads
        wr(DSH_CTRL_REG4, 0x47);  // 25 Hz, X/Y/Z on
        wr(DSH_CTRL_REG5, 0x00);  // +-2 g
        wr(DSH_CTRL_REG1, 0x00);  // wake state machine off while awake (armed before sleep)
        wr(DSH_CTRL_REG3, 0x00);
        vTaskDelay(pdMS_TO_TICKS(100));  // first samples
        uint8_t r4 = 0, r5 = 0xFF, r6 = 0;
        rd(DSH_CTRL_REG4, &r4);
        rd(DSH_CTRL_REG5, &r5);
        rd(DSH_CTRL_REG6, &r6);
        if (r4 == 0x47 && r5 == 0x00 && r6 == 0x10) return true;
        ESP_LOGW(TAG, "LIS3DSH setup didn't take (try %d): CTRL4 0x%02x CTRL5 0x%02x CTRL6 0x%02x",
                 attempt, r4, r5, r6);
    }
    return false;
}

// Before deep sleep: set the wake trigger just above how the board is lying now.
// The chip can only compare |each axis| with one threshold, so it is set above the
// axis that carries gravity, plus the wake margin.
static bool arm_lis3dsh(void)
{
    int xyz[3];
    int r = read_rest_mg(xyz);
    if (r == REST_MOVING) return false;
    if (r == REST_BAD) {
        // Bad or frozen readings: set the chip up again from scratch and retry once.
        ESP_LOGW(TAG, "re-initialising accelerometer");
        power_event("accelerometer gave bad readings, re-initialising it");
        r = setup_lis3dsh() ? read_rest_mg(xyz) : REST_BAD;
        if (r == REST_MOVING) return false;
    }
    s_sensor_ok = (r == REST_OK);
    if (!s_sensor_ok) {
        power_event("accelerometer still not reading properly");
        return false;
    }
    int peak = 0;
    for (int i = 0; i < 3; i++) if (abs(xyz[i]) > peak) peak = abs(xyz[i]);
    int ths = (peak + CONFIG_ACCEL_WAKE_THRESHOLD_MG) * 128 / 2000 + 1;  // 15.6 mg per step
    if (ths > 127) ths = 127;
    ESP_LOGI(TAG, "resting at x %d y %d z %d mg, wake above %d mg",
             xyz[0], xyz[1], xyz[2], ths * 2000 / 128);

    wr(DSH_CTRL_REG1, 0x00);
    wr(DSH_THRS1_1, (uint8_t)ths);
    wr(DSH_ST1_1 + 0, 0x05);  // state 1: wait until |any axis| > THRS1
    wr(DSH_ST1_1 + 1, 0x11);  // state 2: CONT = raise interrupt and start again
    wr(DSH_MASK1_B, 0xFC);    // +X -X +Y -Y +Z -Z
    wr(DSH_MASK1_A, 0xFC);
    wr(DSH_SETT1, 0x01);      // SITR: CONT raises the interrupt
    wr(DSH_CTRL_REG3, 0x48);  // INT1 on, active high, latched
    wr(DSH_CTRL_REG1, 0x01);  // state machine 1 on, routed to INT1
    return true;
}

// Frees a bus held by a chip stuck mid-byte (SDA low): clock SCL until it lets go,
// then send a STOP. Done by hand so it works before the I2C driver exists.
static void bus_recover(void)
{
    const int sda = CONFIG_ACCEL_SDA_GPIO, scl = CONFIG_ACCEL_SCL_GPIO;
    gpio_set_direction(scl, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(sda, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(10);
    for (int i = 0; i < 9 && !gpio_get_level(sda); i++) {
        gpio_set_level(scl, 0);
        esp_rom_delay_us(10);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(10);
    }
    gpio_set_level(scl, 0);   // STOP: SDA rises while SCL is high
    esp_rom_delay_us(10);
    gpio_set_level(sda, 0);
    esp_rom_delay_us(10);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(10);
    gpio_set_level(sda, 1);
    esp_rom_delay_us(10);
}

// Reads the idle levels of SDA/SCL with the S3's pull-ups on, before the driver uses them.
static void idle_levels(int *sda, int *scl)
{
    const gpio_config_t in = {
        .pin_bit_mask = (1ULL << CONFIG_ACCEL_SDA_GPIO) | (1ULL << CONFIG_ACCEL_SCL_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&in);
    esp_rom_delay_us(100);
    line_levels(sda, scl);
}

static const char *err_text(esp_err_t e)
{
    if (e == ESP_ERR_NOT_FOUND) return "no reply (NACK)";
    if (e == ESP_ERR_TIMEOUT)   return "bus timeout";
    return esp_err_to_name(e);
}

static void battery_text(char *buf, size_t len)
{
    int mv = power_supply_mv();
    if (mv > 0) snprintf(buf, len, ", battery %d.%02d V", mv / 1000, (mv % 1000) / 10);
    else buf[0] = '\0';
}

// One full look for the chip: check the lines, free the bus if needed, probe each
// address a few times. Returns the address that answered, or 0 and fills s_diag.
static uint16_t search(void)
{
    s_searches++;
    if (s_bus) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
    }
    int sda, scl;
    idle_levels(&sda, &scl);
    bool recovered = false;
    int sda2 = sda, scl2 = scl;
    if (!sda || !scl) {
        bus_recover();
        recovered = true;
        idle_levels(&sda2, &scl2);
    }
    const i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_ACCEL_SDA_GPIO,
        .scl_io_num = CONFIG_ACCEL_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,  // the breakout normally has its own too
    };
    if (i2c_new_master_bus(&bc, &s_bus) != ESP_OK) {
        s_bus = NULL;
        snprintf(s_diag, sizeof(s_diag), "I2C driver failed to start");
        return 0;
    }

    static const uint16_t addrs[] = { 0x1D, 0x1E, 0x19, 0x18 };
    esp_err_t first_err = ESP_OK;
    for (int round = 0; round < 3; round++) {
        for (int i = 0; i < 4; i++) {
            esp_err_t e = i2c_master_probe(s_bus, addrs[i], 50);
            if (e == ESP_OK) {
                if (round || recovered) {
                    ESP_LOGW(TAG, "accelerometer answered on try %d (lines were SDA %d SCL %d)",
                             round + 1, sda, scl);
                }
                return addrs[i];
            }
            if (i == 0 && round == 0) first_err = e;
        }
        i2c_master_bus_reset(s_bus);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    char volt[32];
    battery_text(volt, sizeof(volt));
    snprintf(s_diag, sizeof(s_diag), "SDA %s, SCL %s%s; 0x1D gave %s%s",
             sda ? "high" : "LOW", scl ? "high" : "LOW",
             recovered ? (sda2 && scl2 ? " (bus freed)" : " (STILL LOW after bus recovery)") : "",
             err_text(first_err), volt);
    ESP_LOGW(TAG, "no accelerometer: %s", s_diag);
    return 0;
}

// Sets up the chip once it has answered. Returns false if it isn't a known one.
static bool attach(uint16_t addr)
{
    const i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t dev;
    if (i2c_master_bus_add_device(s_bus, &dc, &dev) != ESP_OK) return false;
    s_dev = dev;

    uint8_t who = 0;
    esp_err_t e = rd(WHO_AM_I, &who);
    const char *name;
    if (who == 0x33) {
        s_chip = CHIP_LIS3DH;
        name = "LIS3DH";
    } else if (who == 0x3F) {
        s_chip = CHIP_LIS3DSH;
        name = "LIS3DSH";
    } else {
        snprintf(s_diag, sizeof(s_diag), "chip at 0x%02x answered but WHO_AM_I is 0x%02x (%s), "
                 "expected 0x3F", addr, who, e == ESP_OK ? "read OK" : err_text(e));
        ESP_LOGW(TAG, "%s", s_diag);
        i2c_master_bus_rm_device(dev);
        s_dev = NULL;
        return false;
    }

    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_ACCEL_INT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,  // stays low if the wire comes off
    };
    gpio_config(&io);

    if (s_chip == CHIP_LIS3DH) {
        setup_lis3dh();
    } else if (!setup_lis3dsh()) {
        ESP_LOGW(TAG, "LIS3DSH didn't accept its settings; will retry before sleeping");
    }

    s_last_us = esp_timer_get_time();
    s_sensor_ok = true;
    xTaskCreate(motion_task, "motion", 3072, NULL, 3, NULL);
    snprintf(s_found, sizeof(s_found), "%s at 0x%02x", name, addr);
    ESP_LOGI(TAG, "%s found at 0x%02x, wake threshold %d mg", name, addr,
             CONFIG_ACCEL_WAKE_THRESHOLD_MG);
    return true;
}

bool motion_init(void)
{
    uint16_t addr = search();
    if (addr) return attach(addr);

    // wiring check (serial log only): try again with SDA and SCL swapped
    i2c_del_master_bus(s_bus);
    s_bus = NULL;
    i2c_master_bus_handle_t bus;
    const i2c_master_bus_config_t sw = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_ACCEL_SCL_GPIO,
        .scl_io_num = CONFIG_ACCEL_SDA_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&sw, &bus) == ESP_OK) {
        if (scan_bus(bus, "with SDA/SCL swapped")) {
            ESP_LOGW(TAG, "-> the SDA and SCL wires are swapped, swap them over");
        }
        i2c_del_master_bus(bus);
    }
    return false;
}

bool motion_retry(void)
{
    if (s_dev) return true;
    uint16_t addr = search();
    return addr && attach(addr);
}

const char *motion_found(void)
{
    return s_found;
}

const char *motion_diag(void)
{
    return s_diag;
}

int motion_searches(void)
{
    return s_searches;
}

bool motion_present(void)
{
    return s_dev != NULL;
}

int64_t motion_last_us(void)
{
    return s_last_us;
}

bool motion_sensor_ok(void)
{
    return s_dev && s_sensor_ok;
}

bool motion_arm_for_sleep(void)
{
    if (!s_dev) return false;
    if (s_chip == CHIP_LIS3DSH && !arm_lis3dsh()) return false;
    clear_latch();
    vTaskDelay(pdMS_TO_TICKS(150));  // give it a few more samples
    return gpio_get_level(CONFIG_ACCEL_INT_GPIO) == 0;
}

#else  // no accelerometer: never sleeps

bool motion_init(void) { return false; }
bool motion_present(void) { return false; }
int64_t motion_last_us(void) { return 0; }
bool motion_arm_for_sleep(void) { return false; }
bool motion_sensor_ok(void) { return false; }
bool motion_retry(void) { return false; }
const char *motion_diag(void) { return ""; }
const char *motion_found(void) { return ""; }
int motion_searches(void) { return 0; }

#endif
