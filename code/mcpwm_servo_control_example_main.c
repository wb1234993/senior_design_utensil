/*
 * Self-levelling spoon: ESP32 (WROOM-32 DevKit) + ADXL343 accelerometer
 *                       + DYNAMIXEL XL330-M077-T smart servo
 * ESP-IDF v5.2 or newer.
 *
 * main/CMakeLists.txt needs:
 *   PRIV_REQUIRES esp_driver_uart esp_driver_i2c
 *
 * The accelerometer sits on the HANDLE. When the handle rolls, the servo
 * turns the spoon head the opposite way so the head stays level.
 *
 * ---------------- Calibration at startup ----------------
 * The accelerometer can be mounted any way round. At every power-up:
 *   Step 1: hold the spoon LEVEL and still for 5 s  -> sets "level" (zero)
 *   Step 2: roll the handle to ONE side (~30 deg) and hold it for 1 s
 *           -> finds the handle's roll axis. That side counts as positive tilt.
 * If the spoon then turns WITH the handle instead of against it, flip SERVO_DIRECTION.
 *
 * ---------------- Wiring ----------------
 * ADXL343:
 *   VIN -> 3V3     GND -> GND
 *   SDA -> D23     SCL -> D22
 *
 * XL330 (3-pin connector: pin 1 GND, pin 2 VDD, pin 3 DATA):
 *   pin 1 GND  -> GND (ESP32 GND and the servo supply's -)
 *   pin 2 VDD  -> 5 V (ESP32 VIN, or better, its own 5 V supply)
 *   pin 3 DATA -> the half-duplex circuit below
 *
 * Half-duplex data circuit (one 1k resistor):
 *
 *   GPIO16 (RX2) ----------------------+
 *                                      |
 *   GPIO17 (TX2) ----[1k resistor]-----+------ XL330 DATA
 *
 *   (optional: 4.7k from DATA to 3V3 keeps the line steady during boot)
 *
 * The XL330 talks and listens on one DATA wire. The resistor stops TX from
 * fighting the servo when the servo replies, and RX listens to everything on
 * the line (including our own bytes, which the code throws away: DXL_ECHO).
 *
 * The XL330 must be on its factory settings: ID 1, 57600 baud. If it has been
 * changed, set DXL_ID / DXL_BAUD below (or reset it with DYNAMIXEL Wizard 2.0).
 *
 * ---------------- Current failsafes ----------------
 * 1. Current cap (USE_CURRENT_LIMIT): the servo runs in current-based position
 *    mode, so the servo itself never uses more than GOAL_CURRENT_MA.
 *    No speed limit is set: profile velocity and acceleration are 0 (= max).
 * 2. Stall cut-out: the code reads the servo's real current. If it stays at or
 *    above STALL_CURRENT_MA for STALL_TIME_MS, torque is switched off (limp)
 *    for STALL_REST_MS, then switched back on.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"

static const char *TAG = "spoon";

/* ---------------- Spoon settings ---------------- */
#define SERVO_MIN_DEGREE             -90.0f
#define SERVO_MAX_DEGREE             90.0f

/* If the spoon tilts WITH the handle instead of against it, change -1 to 1 */
#define SERVO_DIRECTION              -1.0f

/* 0.0-1.0: lower = smoother but slower, higher = faster but jittery */
#define SMOOTHING                    0.1f

#define LOOP_DELAY_MS                10

/* ---------------- Calibration settings ---------------- */
#define CAL_GET_READY_MS             2000     // pause before step 1 starts
#define CAL_LEVEL_MS                 5000     // step 1: hold level and still this long
#define CAL_STILL_DEG                3.0f     // moving more than this during a hold restarts it
#define CAL_TILT_MIN_DEG             15.0f    // step 2: roll at least this far to one side
#define CAL_TILT_HOLD_MS             1000     // ...and hold it there this long
#define CAL_TILT_TIMEOUT_MS          30000    // no step 2 after this -> guess the axis
#define CAL_SAMPLE_MS                10

/* ---------------- XL330 settings ---------------- */
#define DXL_UART_PORT                UART_NUM_2
#define DXL_TX_GPIO                  17       // DevKit pin "TX2"
#define DXL_RX_GPIO                  16       // DevKit pin "RX2"
#define DXL_BAUD                     57600    // XL330 factory default
#define DXL_ID                       1        // XL330 factory default
#define DXL_ECHO                     1        // 1 = RX hears our own bytes (resistor circuit). 0 if using a buffer chip.

/* XL330 position scale: 0-4095 = 0-360 deg. 2048 = middle of the range.
 * Mount the spoon head so it is level at this position (or change it). */
#define DXL_CENTER_POS               2048
#define DXL_POS_PER_DEG              (4096.0f / 360.0f)

/* ---------------- Current failsafe settings ---------------- */
/* 1 = the servo caps its own motor current at GOAL_CURRENT_MA (current-based position mode).
 * 0 = normal position mode, no cap (full torque, more current). */
#define USE_CURRENT_LIMIT            1
#define GOAL_CURRENT_MA              500      // XL330 allows up to 1750 mA. Raise for more torque.

/* Stall cut-out: straining at or above this current for this long -> go limp for a while */
#define STALL_CURRENT_MA             450
#define STALL_TIME_MS                1000
#define STALL_REST_MS                2000

#define CURRENT_CHECK_LOOPS          5        // read the current every 5 loops

/* Approximate: each loop also spends a few ms talking to the servo */
#define STALL_CHECKS                 (STALL_TIME_MS / (CURRENT_CHECK_LOOPS * LOOP_DELAY_MS))
#define STALL_REST_LOOPS             (STALL_REST_MS / LOOP_DELAY_MS)

/* ---------------- XL330 control table (Protocol 2.0) ---------------- */
#define ADDR_MODEL_NUMBER            0    // 2 bytes
#define ADDR_OPERATING_MODE          11   // 1 byte, EEPROM (torque must be off to change)
#define ADDR_TORQUE_ENABLE           64   // 1 byte
#define ADDR_STATUS_RETURN_LEVEL     68   // 1 byte
#define ADDR_GOAL_CURRENT            102  // 2 bytes, mA
#define ADDR_PROFILE_ACCELERATION    108  // 4 bytes, 0 = max
#define ADDR_PROFILE_VELOCITY        112  // 4 bytes, 0 = max
#define ADDR_GOAL_POSITION           116  // 4 bytes
#define ADDR_PRESENT_CURRENT         126  // 2 bytes, signed, mA

#define MODE_POSITION                3
#define MODE_CURRENT_BASED_POSITION  5

#define INST_PING                    0x01
#define INST_READ                    0x02
#define INST_WRITE                   0x03
#define INST_STATUS                  0x55
#define DXL_BROADCAST_ID             0xFE

/* ---------------- ADXL343 settings ---------------- */
#define I2C_SDA_GPIO                 23
#define I2C_SCL_GPIO                 22
#define I2C_FREQ_HZ                  400000

#define ADXL343_ADDR_DEFAULT         0x53  // Adafruit breakout default (SDO low)
#define ADXL343_ADDR_ALT             0x1D  // if SDO is pulled high

#define ADXL343_REG_DEVID            0x00
#define ADXL343_REG_BW_RATE          0x2C
#define ADXL343_REG_POWER_CTL        0x2D
#define ADXL343_REG_DATA_FORMAT      0x31
#define ADXL343_REG_DATAX0           0x32
#define ADXL343_DEVID_VALUE          0xE5

static i2c_master_dev_handle_t adxl_dev;
static bool dxl_alert = false;   // set when the XL330 reports a hardware error

/* ================= ADXL343 ================= */

static esp_err_t adxl_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return i2c_master_transmit(adxl_dev, buf, sizeof(buf), 100);
}

static esp_err_t adxl_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(adxl_dev, &reg, 1, data, len, 100);
}

static void adxl_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    // Find the sensor on either possible address
    uint8_t addr;
    if (i2c_master_probe(bus, ADXL343_ADDR_DEFAULT, 100) == ESP_OK) {
        addr = ADXL343_ADDR_DEFAULT;
    } else if (i2c_master_probe(bus, ADXL343_ADDR_ALT, 100) == ESP_OK) {
        addr = ADXL343_ADDR_ALT;
    } else {
        ESP_LOGE(TAG, "Could not find ADXL343 accelerometer. Check connections!");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &adxl_dev));

    uint8_t devid = 0;
    ESP_ERROR_CHECK(adxl_read_regs(ADXL343_REG_DEVID, &devid, 1));
    if (devid != ADXL343_DEVID_VALUE) {
        ESP_LOGW(TAG, "Unexpected DEVID 0x%02X (expected 0xE5)", devid);
    }

    // Configure: 200 Hz output rate, full resolution +/-2g, then start measuring
    ESP_ERROR_CHECK(adxl_write_reg(ADXL343_REG_POWER_CTL, 0x00));   // standby while configuring
    ESP_ERROR_CHECK(adxl_write_reg(ADXL343_REG_BW_RATE, 0x0B));     // 200 Hz
    ESP_ERROR_CHECK(adxl_write_reg(ADXL343_REG_DATA_FORMAT, 0x08)); // FULL_RES, +/-2g
    ESP_ERROR_CHECK(adxl_write_reg(ADXL343_REG_POWER_CTL, 0x08));   // measure mode

    ESP_LOGI(TAG, "ADXL343 found at 0x%02X", addr);
}

/* Reads raw X, Y, Z values (little-endian, signed). Returns ESP_OK on success. */
static esp_err_t adxl_read(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t d[6];
    esp_err_t err = adxl_read_regs(ADXL343_REG_DATAX0, d, sizeof(d));
    if (err != ESP_OK) {
        return err;
    }
    *x = (int16_t)((d[1] << 8) | d[0]);
    *y = (int16_t)((d[3] << 8) | d[2]);
    *z = (int16_t)((d[5] << 8) | d[4]);
    return ESP_OK;
}

/* ================= Orientation-free tilt ================= */

typedef struct { float x, y, z; } vec3;

static vec3  v_make(float x, float y, float z) { vec3 v = { x, y, z }; return v; }
static vec3  v_add(vec3 a, vec3 b)    { return v_make(a.x + b.x, a.y + b.y, a.z + b.z); }
static vec3  v_scale(vec3 a, float k) { return v_make(a.x * k, a.y * k, a.z * k); }
static float v_dot(vec3 a, vec3 b)    { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec3  v_cross(vec3 a, vec3 b)
{
    return v_make(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static float v_len(vec3 a)            { return sqrtf(v_dot(a, a)); }
static vec3  v_norm(vec3 a)
{
    float l = v_len(a);
    return (l > 1e-6f) ? v_scale(a, 1.0f / l) : a;
}
/* Angle between two directions, in degrees */
static float v_angle_deg(vec3 a, vec3 b)
{
    return atan2f(v_len(v_cross(a, b)), v_dot(a, b)) * 180.0f / (float)M_PI;
}

static vec3 cal_ref;    // gravity direction when level (sensor coordinates, unit length)
static vec3 cal_axis;   // handle roll axis (sensor coordinates, unit length)

/* Gravity direction from the accelerometer (unit length, any mounting) */
static esp_err_t read_gravity(vec3 *g)
{
    int16_t x, y, z;
    esp_err_t err = adxl_read(&x, &y, &z);
    if (err == ESP_OK) {
        *g = v_norm(v_make((float)x, (float)y, (float)z));
    }
    return err;
}

/* How far the handle has rolled from level, in degrees, about the calibrated axis.
 * Pitching the handle up or down doesn't change it. */
static float tilt_from_level(vec3 g)
{
    vec3 gp = v_add(g, v_scale(cal_axis, -v_dot(g, cal_axis)));   // drop the part along the axis
    return atan2f(v_dot(cal_axis, v_cross(cal_ref, gp)), v_dot(cal_ref, gp)) * 180.0f / (float)M_PI;
}

static vec3 cal_samples[CAL_LEVEL_MS / CAL_SAMPLE_MS];

/* Step 1: average gravity while held level and still. Restarts if the spoon moves. */
static vec3 calibrate_level(void)
{
    const int count = CAL_LEVEL_MS / CAL_SAMPLE_MS;
    while (1) {
        ESP_LOGI(TAG, "CALIBRATION step 1: hold the spoon LEVEL and STILL...");
        vTaskDelay(pdMS_TO_TICKS(CAL_GET_READY_MS));
        ESP_LOGI(TAG, "  measuring for %d s, don't move", CAL_LEVEL_MS / 1000);

        vec3 sum = v_make(0, 0, 0);
        int n = 0;
        for (int i = 0; i < count; i++) {
            vec3 g;
            if (read_gravity(&g) == ESP_OK) {
                cal_samples[n++] = g;
                sum = v_add(sum, g);
            }
            vTaskDelay(pdMS_TO_TICKS(CAL_SAMPLE_MS));
        }
        if (n < count / 2) {
            ESP_LOGE(TAG, "  too many accelerometer read failures, trying again");
            continue;
        }

        vec3 mean = v_norm(sum);
        float worst = 0;
        for (int i = 0; i < n; i++) {
            float d = v_angle_deg(cal_samples[i], mean);
            if (d > worst) worst = d;
        }
        if (worst > CAL_STILL_DEG) {
            ESP_LOGW(TAG, "  moved %.1f deg during the hold (limit %.1f), starting again", worst, CAL_STILL_DEG);
            continue;
        }
        ESP_LOGI(TAG, "  level captured (moved at most %.1f deg)", worst);
        return mean;
    }
}

/* Step 2: wait for a steady roll to one side. Returns true and that gravity direction. */
static bool calibrate_tilt(vec3 level, vec3 *tilted)
{
    ESP_LOGI(TAG, "CALIBRATION step 2: roll the handle to ONE side (about 30 deg) and hold it there...");

    vec3 filt = level;
    vec3 anchor = level;
    int held_ms = 0;
    int print_ms = 0;

    for (int t = 0; t < CAL_TILT_TIMEOUT_MS; t += CAL_SAMPLE_MS) {
        vec3 g;
        if (read_gravity(&g) == ESP_OK) {
            filt = v_norm(v_add(v_scale(filt, 0.9f), v_scale(g, 0.1f)));   // light smoothing
        }
        float off = v_angle_deg(filt, level);

        if (off >= CAL_TILT_MIN_DEG) {
            if (held_ms == 0) {
                anchor = filt;
            }
            if (v_angle_deg(filt, anchor) < CAL_STILL_DEG) {
                held_ms += CAL_SAMPLE_MS;
                if (held_ms >= CAL_TILT_HOLD_MS) {
                    ESP_LOGI(TAG, "  tilt captured at %.0f deg", off);
                    *tilted = filt;
                    return true;
                }
            } else {
                held_ms = 0;
            }
        } else {
            held_ms = 0;
        }

        print_ms += CAL_SAMPLE_MS;
        if (print_ms >= 1000) {
            print_ms = 0;
            ESP_LOGI(TAG, "  tilted %.0f deg (need %.0f, then hold still)", off, CAL_TILT_MIN_DEG);
        }
        vTaskDelay(pdMS_TO_TICKS(CAL_SAMPLE_MS));
    }
    return false;
}

static void calibrate(void)
{
    vec3 level = calibrate_level();
    vec3 tilted;
    vec3 axis;

    if (calibrate_tilt(level, &tilted)) {
        axis = v_norm(v_cross(level, tilted));
    } else {
        // No step 2: guess the handle runs along the sensor X axis (made level)
        ESP_LOGW(TAG, "  no tilt seen in %d s: guessing the handle runs along the sensor's X axis",
                 CAL_TILT_TIMEOUT_MS / 1000);
        vec3 guess = v_make(1, 0, 0);
        if (fabsf(v_dot(guess, level)) > 0.9f) {
            guess = v_make(0, 1, 0);          // X points up or down, use Y instead
        }
        axis = v_norm(v_add(guess, v_scale(level, -v_dot(guess, level))));
    }

    cal_axis = axis;
    cal_ref = v_norm(v_add(level, v_scale(axis, -v_dot(level, axis))));

    ESP_LOGI(TAG, "Calibration done. Handle axis in sensor coordinates: (%.2f, %.2f, %.2f)",
             cal_axis.x, cal_axis.y, cal_axis.z);
    ESP_LOGI(TAG, "Rolling the way you did in step 2 counts as positive tilt. "
                  "If the spoon turns the wrong way, flip SERVO_DIRECTION.");
}

/* ================= DYNAMIXEL Protocol 2.0 ================= */

/* CRC-16 used by DYNAMIXEL Protocol 2.0 (polynomial 0x8005) */
static uint16_t dxl_crc(const uint8_t *data, size_t len)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* Builds an instruction packet into out (with byte stuffing). Returns its length. */
static size_t dxl_build(uint8_t *out, uint8_t id, uint8_t inst, const uint8_t *params, size_t plen)
{
    size_t n = 0;
    out[n++] = 0xFF;
    out[n++] = 0xFF;
    out[n++] = 0xFD;
    out[n++] = 0x00;
    out[n++] = id;
    n += 2;                                   // length, filled in below
    out[n++] = inst;

    size_t start = n;
    for (size_t i = 0; i < plen; i++) {
        out[n++] = params[i];
        // Byte stuffing: FF FF FD inside the data gets an extra FD
        if (n - start >= 3 && out[n - 3] == 0xFF && out[n - 2] == 0xFF && out[n - 1] == 0xFD) {
            out[n++] = 0xFD;
        }
    }

    uint16_t len = (uint16_t)(n - 7 + 2);     // instruction + params + CRC
    out[5] = len & 0xFF;
    out[6] = len >> 8;

    uint16_t crc = dxl_crc(out, n);
    out[n++] = crc & 0xFF;
    out[n++] = crc >> 8;
    return n;
}

/* Sends a packet and waits until it has left. Throws away our own echo. */
static esp_err_t dxl_send(const uint8_t *pkt, size_t len)
{
    uart_flush_input(DXL_UART_PORT);
    if (uart_write_bytes(DXL_UART_PORT, pkt, len) != (int)len) {
        return ESP_FAIL;
    }
    esp_err_t err = uart_wait_tx_done(DXL_UART_PORT, pdMS_TO_TICKS(50));
    if (err != ESP_OK) {
        return err;
    }
#if DXL_ECHO
    uint8_t echo[64];
    int got = uart_read_bytes(DXL_UART_PORT, echo, len, pdMS_TO_TICKS(20));
    if (got != (int)len) {
        return ESP_ERR_INVALID_STATE;         // no echo: RX2 isn't hearing the DATA line
    }
#endif
    return ESP_OK;
}

#define DXL_RX_SILENT   -1    // nothing came back at all
#define DXL_RX_GARBLED  -2    // something came back, but not a valid packet
#define DXL_RX_REJECTED -3    // valid reply, but the servo flagged an error

/* Receives one status packet from want_id (or any ID if want_id is DXL_BROADCAST_ID).
 * Copies its data into params and its ID into got_id (if not NULL).
 * Returns the data length, or one of the DXL_RX_ codes above. */
static int dxl_receive(uint8_t want_id, uint8_t *got_id, uint8_t *params, size_t cap)
{
    uint8_t buf[64];

    int got = uart_read_bytes(DXL_UART_PORT, buf, 7, pdMS_TO_TICKS(30));
    if (got <= 0) {
        return DXL_RX_SILENT;
    }
    if (got != 7) {
        return DXL_RX_GARBLED;
    }
    if (buf[0] != 0xFF || buf[1] != 0xFF || buf[2] != 0xFD || buf[3] != 0x00) {
        return DXL_RX_GARBLED;
    }
    if (want_id != DXL_BROADCAST_ID && buf[4] != want_id) {
        return DXL_RX_GARBLED;
    }
    uint16_t len = (uint16_t)(buf[5] | (buf[6] << 8));
    if (len < 4 || (size_t)(7 + len) > sizeof(buf)) {
        return DXL_RX_GARBLED;
    }
    if (uart_read_bytes(DXL_UART_PORT, buf + 7, len, pdMS_TO_TICKS(30)) != len) {
        return DXL_RX_GARBLED;
    }

    size_t total = 7 + len;
    uint16_t crc = (uint16_t)(buf[total - 2] | (buf[total - 1] << 8));
    if (dxl_crc(buf, total - 2) != crc) {
        return DXL_RX_GARBLED;
    }
    if (buf[7] != INST_STATUS) {
        return DXL_RX_GARBLED;
    }
    if (got_id) {
        *got_id = buf[4];
    }
    if (buf[8] & 0x80) {
        dxl_alert = true;                     // hardware error flag (overload, overheating, voltage)
    }
    if (buf[8] & 0x7F) {
        return DXL_RX_REJECTED;               // the servo rejected the instruction
    }

    // Copy the data, undoing byte stuffing (FF FF FD FD -> FF FF FD)
    size_t n = 0;
    for (size_t i = 9; i < total - 2; i++) {
        if (i >= 12 && buf[i] == 0xFD && buf[i - 1] == 0xFD && buf[i - 2] == 0xFF && buf[i - 3] == 0xFF) {
            continue;
        }
        if (n >= cap) {
            return -1;
        }
        params[n++] = buf[i];
    }
    return (int)n;
}

static esp_err_t dxl_read(uint16_t addr, uint16_t size, uint8_t *data)
{
    uint8_t p[4] = { addr & 0xFF, addr >> 8, size & 0xFF, size >> 8 };
    uint8_t pkt[32];
    size_t len = dxl_build(pkt, DXL_ID, INST_READ, p, sizeof(p));

    esp_err_t err = dxl_send(pkt, len);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t params[16];
    int n = dxl_receive(DXL_ID, NULL, params, sizeof(params));
    if (n == DXL_RX_SILENT) {
        return ESP_ERR_TIMEOUT;
    }
    if (n == DXL_RX_GARBLED) {
        return ESP_ERR_INVALID_CRC;
    }
    if (n != size) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    memcpy(data, params, size);
    return ESP_OK;
}

/* Pings every servo on the bus. Returns ESP_OK and the first ID that answers. */
static esp_err_t dxl_ping_any(uint8_t *found_id)
{
    uint8_t pkt[16];
    size_t len = dxl_build(pkt, DXL_BROADCAST_ID, INST_PING, NULL, 0);
    esp_err_t err = dxl_send(pkt, len);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t params[8];
    int n = dxl_receive(DXL_BROADCAST_ID, found_id, params, sizeof(params));
    if (n == DXL_RX_SILENT) {
        return ESP_ERR_TIMEOUT;
    }
    return (n >= 0) ? ESP_OK : ESP_ERR_INVALID_CRC;
}

/* Explains a failed first contact in plain words. */
static void dxl_explain(esp_err_t err)
{
    switch (err) {
    case ESP_ERR_INVALID_STATE:
        ESP_LOGE(TAG, "  -> The ESP32 can't hear its own bytes. D16 (RX2) must be on the same row as "
                      "the resistor's DATA end, and D17 (TX2) must go through the 1k resistor to that row.");
        break;
    case ESP_ERR_TIMEOUT:
        ESP_LOGE(TAG, "  -> The ESP32 sent fine, but the servo said nothing. Check servo power (pin 2 to VIN, "
                      "LED blinks once at power-up), pin 1 to GND, and pin 3 on the DATA row.");
        break;
    case ESP_ERR_INVALID_CRC:
        ESP_LOGE(TAG, "  -> Something answered but it was garbled. Check for a loose wire or a missing GND, "
                      "or the servo may be on a different baud rate.");
        break;
    default:
        ESP_LOGE(TAG, "  -> %s", esp_err_to_name(err));
        break;
    }
}

/* Tries every XL330 baud rate with a broadcast ping, in case the servo's settings were changed. */
static void dxl_scan(void)
{
    static const int bauds[] = { 57600, 1000000, 115200, 9600, 2000000, 3000000, 4000000 };
    ESP_LOGW(TAG, "Searching for the servo on every baud rate and ID...");
    for (size_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
        uart_set_baudrate(DXL_UART_PORT, bauds[i]);
        vTaskDelay(pdMS_TO_TICKS(20));
        uint8_t id = 0;
        if (dxl_ping_any(&id) == ESP_OK) {
            ESP_LOGW(TAG, "Found a servo with ID %u at %d baud. Set DXL_ID to %u and DXL_BAUD to %d, "
                          "or reset it to factory settings in DYNAMIXEL Wizard.", id, bauds[i], id, bauds[i]);
            uart_set_baudrate(DXL_UART_PORT, DXL_BAUD);
            return;
        }
    }
    ESP_LOGW(TAG, "No servo answered on any baud rate, so this is a wiring or power problem, not a settings one.");
    uart_set_baudrate(DXL_UART_PORT, DXL_BAUD);
}

/* Writes 1, 2 or 4 bytes (little-endian). The XL330 sends no reply once
 * Status Return Level is 1, which dxl_init sets. */
static esp_err_t dxl_write(uint16_t addr, uint32_t value, uint16_t size)
{
    uint8_t p[6] = { addr & 0xFF, addr >> 8 };
    for (int i = 0; i < size; i++) {
        p[2 + i] = (value >> (8 * i)) & 0xFF;
    }
    uint8_t pkt[32];
    size_t len = dxl_build(pkt, DXL_ID, INST_WRITE, p, 2 + size);
    return dxl_send(pkt, len);
}

/* Write used during setup, when the XL330 may still send a reply: wait for it to pass. */
static void dxl_setup_write(uint16_t addr, uint32_t value, uint16_t size)
{
    if (dxl_write(addr, value, size) != ESP_OK) {
        ESP_LOGW(TAG, "XL330 write to address %u failed", addr);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void dxl_init(void)
{
    uart_config_t cfg = {
        .baud_rate = DXL_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(DXL_UART_PORT, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(DXL_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(DXL_UART_PORT, DXL_TX_GPIO, DXL_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Find the servo by reading its model number
    uint8_t d[2];
    esp_err_t err;
    bool scanned = false;
    while ((err = dxl_read(ADDR_MODEL_NUMBER, 2, d)) != ESP_OK) {
        ESP_LOGE(TAG, "No reply from XL330 (ID %d, %d baud): %s", DXL_ID, DXL_BAUD, esp_err_to_name(err));
        dxl_explain(err);
        // If the ESP32 side works but the servo is silent, check whether its ID or baud was changed (once)
        if (!scanned && err != ESP_ERR_INVALID_STATE) {
            dxl_scan();
            scanned = true;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "XL330 found, model number %u", (unsigned)(d[0] | (d[1] << 8)));

    // Torque off so the operating mode (EEPROM) can be changed
    dxl_setup_write(ADDR_TORQUE_ENABLE, 0, 1);

    // Only write the mode if it is different, to save wear on the servo's EEPROM
    uint8_t want_mode = USE_CURRENT_LIMIT ? MODE_CURRENT_BASED_POSITION : MODE_POSITION;
    uint8_t mode = 0;
    if (dxl_read(ADDR_OPERATING_MODE, 1, &mode) == ESP_OK && mode != want_mode) {
        ESP_LOGI(TAG, "Changing XL330 operating mode %u -> %u", mode, want_mode);
        dxl_setup_write(ADDR_OPERATING_MODE, want_mode, 1);
    }

    // Only reply to reads, so position writes don't wait for a reply
    dxl_setup_write(ADDR_STATUS_RETURN_LEVEL, 1, 1);

    // No speed or acceleration limit: 0 = as fast as the servo can go
    dxl_setup_write(ADDR_PROFILE_ACCELERATION, 0, 4);
    dxl_setup_write(ADDR_PROFILE_VELOCITY, 0, 4);

#if USE_CURRENT_LIMIT
    dxl_setup_write(ADDR_GOAL_CURRENT, GOAL_CURRENT_MA, 2);
#endif

    dxl_setup_write(ADDR_GOAL_POSITION, DXL_CENTER_POS, 4);
    dxl_setup_write(ADDR_TORQUE_ENABLE, 1, 1);
}

/* Spoon angle in degrees (-90..90, 0 = level) -> XL330 goal position */
static esp_err_t servo_set_angle(float angle)
{
    if (angle < SERVO_MIN_DEGREE) angle = SERVO_MIN_DEGREE;
    if (angle > SERVO_MAX_DEGREE) angle = SERVO_MAX_DEGREE;

    int32_t pos = DXL_CENTER_POS + (int32_t)lroundf(angle * DXL_POS_PER_DEG);
    if (pos < 0) pos = 0;
    if (pos > 4095) pos = 4095;
    return dxl_write(ADDR_GOAL_POSITION, (uint32_t)pos, 4);
}

static esp_err_t servo_torque(bool on)
{
    return dxl_write(ADDR_TORQUE_ENABLE, on ? 1 : 0, 1);
}

static esp_err_t servo_read_current(int16_t *ma)
{
    uint8_t d[2];
    esp_err_t err = dxl_read(ADDR_PRESENT_CURRENT, 2, d);
    if (err == ESP_OK) {
        *ma = (int16_t)(d[0] | (d[1] << 8));
    }
    return err;
}

/* ================= Main ================= */

void app_main(void)
{
    // If the supply dipped too low last time, the ESP32 resets itself with "brownout".
    if (esp_reset_reason() == ESP_RST_BROWNOUT) {
        ESP_LOGW(TAG, "Last reset was a BROWNOUT: the supply voltage dropped. "
                      "The servo is probably drawing too much current. Give it its own supply.");
    }

    dxl_init();          // also centres the spoon head
    adxl_init();

    // Works out "level" and the handle's roll axis, whichever way the accelerometer is mounted
    calibrate();

    float angle = 0;         // smoothed servo angle
    int16_t current_ma = 0;  // last current reading from the servo
    int check_counter = 0;
    int stall_checks = 0;    // current readings in a row at or above STALL_CURRENT_MA
    bool limp = false;       // true while the stall cut-out has torque switched off
    int limp_loops = 0;
    int log_counter = 0;
    int comm_errors = 0;

    while (1) {
        vec3 g;
        if (read_gravity(&g) != ESP_OK) {
            ESP_LOGW(TAG, "Accelerometer read failed");
            vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
            continue;
        }

        // How far the handle has rolled from level (about the calibrated axis)
        float tilt = tilt_from_level(g);

        // Turn the spoon head the opposite way to cancel the tilt
        float target = SERVO_DIRECTION * tilt;

        // Smoothing filter, same as the Arduino version (0.9 / 0.1)
        angle = (1.0f - SMOOTHING) * angle + SMOOTHING * target;

        if (!limp) {
            if (servo_set_angle(angle) != ESP_OK) {
                comm_errors++;
            }
        }

        // Stall cut-out: check the servo's real current every few loops
        if (++check_counter >= CURRENT_CHECK_LOOPS) {
            check_counter = 0;
            if (servo_read_current(&current_ma) == ESP_OK) {
                if (!limp) {
                    if (abs(current_ma) >= STALL_CURRENT_MA) {
                        if (++stall_checks >= STALL_CHECKS) {
                            ESP_LOGW(TAG, "Servo straining at %d mA for %d ms, torque off for %d ms",
                                     current_ma, STALL_TIME_MS, STALL_REST_MS);
                            servo_torque(false);
                            limp = true;
                            limp_loops = 0;
                        }
                    } else {
                        stall_checks = 0;
                    }
                }
            } else {
                comm_errors++;
            }
        }

        // After resting, switch torque back on at the current target
        if (limp && ++limp_loops >= STALL_REST_LOOPS) {
            servo_set_angle(angle);
            servo_torque(true);
            limp = false;
            stall_checks = 0;
            ESP_LOGI(TAG, "Servo torque back on");
        }

        // Print about 10 times a second so the log doesn't slow the loop down
        if (++log_counter >= 10) {
            log_counter = 0;
            ESP_LOGI(TAG, "Tilt: %.1f | Servo angle: %.1f | Current: %d mA%s",
                     tilt, angle, current_ma, limp ? " (LIMP)" : "");
            if (comm_errors > 0) {
                ESP_LOGW(TAG, "%d XL330 communication errors", comm_errors);
                comm_errors = 0;
            }
            if (dxl_alert) {
                ESP_LOGE(TAG, "XL330 reports a hardware error (overload, heat or voltage). "
                              "It may have switched itself off: power-cycle the servo.");
                dxl_alert = false;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }
}