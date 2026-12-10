/* ToF VL53L1X / VL53L0X (placa VL53L0/1XV2).
 *
 * La secuencia del VL53L1X es la de la libreria VL53L1X de Pololu, basada en la API de ST
 * (STSW-IMG007). BSD 3-clausulas, (c) 2017 STMicroelectronics, (c) 2018-2022 Pololu Corporation.
 *
 * El VL53L0X va en modo basico: ranging continuo con los ajustes de fabrica del chip, sin la
 * tabla de ajuste ni la calibracion de SPAD de ST (menos alcance y precision). */
#include "hw_tof.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hw_imu.h"
#include "wro_config.h"

static const char *TAG = "tof";

#define ADDR_FACTORY      0x29
#define XFER_TIMEOUT_MS   20
#define BOOT_TIMEOUT_US   100000
#define POLL_PERIOD_US    10000
#define FRESH_US          300000
#define STALE_US          500000
#define RETRY_US          2000000

/* VL53L1X: indices de registro de 16 bits. */
#define L1_SOFT_RESET                 0x0000
#define L1_I2C_ADDRESS                0x0001
#define L1_OSC_FAST_FREQUENCY         0x0006
#define L1_VHV_TIMEOUT_LOOP_BOUND     0x0008
#define L1_VHV_INIT                   0x000B
#define L1_PART_TO_PART_OFFSET_MM     0x001E
#define L1_MM_OUTER_OFFSET_MM         0x0022
#define L1_DSS_TARGET_RATE            0x0024
#define L1_PAD_I2C_HV_EXTSUP          0x002E
#define L1_GPIO_TIO_HV_STATUS         0x0031
#define L1_CAL_VCSEL_START            0x0047
#define L1_PHASECAL_TIMEOUT           0x004B
#define L1_PHASECAL_OVERRIDE          0x004D
#define L1_DSS_MANUAL_SPADS           0x0054
#define L1_MM_TIMEOUT_A               0x005A
#define L1_MM_TIMEOUT_B               0x005C
#define L1_RANGE_TIMEOUT_A            0x005E
#define L1_VCSEL_PERIOD_A             0x0060
#define L1_RANGE_TIMEOUT_B            0x0061
#define L1_VCSEL_PERIOD_B             0x0063
#define L1_INTERMEASUREMENT_PERIOD    0x006C
#define L1_INTERRUPT_CLEAR            0x0086
#define L1_MODE_START                 0x0087
#define L1_RESULT_RANGE_STATUS        0x0089
#define L1_PHASECAL_RESULT_VCSEL      0x00D8
#define L1_RESULT_OSC_CALIBRATE       0x00DE
#define L1_FIRMWARE_STATUS            0x00E5
#define L1_MODEL_ID                   0x010F
#define L1_MODEL_ID_VALUE             0xEACC
#define L1_TIMING_GUARD_US            4528u
#define L1_TARGET_RATE                0x0A00u
#define L1_BUDGET_US                  50000u
#define L1_PERIOD_MS                  50u

/* VL53L0X: indices de registro de 8 bits. */
#define L0_SYSRANGE_START             0x00
#define L0_INTERRUPT_CONFIG           0x0A
#define L0_INTERRUPT_CLEAR            0x0B
#define L0_RESULT_INTERRUPT           0x13
#define L0_RESULT_RANGE_MM            0x1E
#define L0_VHV_PAD_EXTSUP             0x89
#define L0_I2C_ADDRESS                0x8A
#define L0_MODEL_ID                   0xC0
#define L0_MODEL_ID_VALUE             0xEE

#define CHK(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

typedef enum { TOF_NONE, TOF_L0X, TOF_L1X } tof_chip_t;

static i2c_master_dev_handle_t s_dev;      /* en la direccion en uso */
static tof_chip_t s_chip;
static bool s_running;
static uint16_t s_mm;
static uint64_t s_mm_us, s_sample_us, s_next_poll_us, s_next_retry_us;
static uint32_t s_seq;          /* muestras leidas (con eco o sin el) */
static bool s_last_valid;       /* la ultima muestra tenia eco */

static uint16_t s_fast_osc, s_osc_cal;
static bool s_calibrated;

/* ---- Acceso a registros ---------------------------------------------------- */

static esp_err_t wr(const uint8_t *buf, size_t n)
{
    return i2c_master_transmit(s_dev, buf, n, XFER_TIMEOUT_MS);
}

static esp_err_t rd(const uint8_t *reg, size_t reg_n, uint8_t *out, size_t n)
{
    return i2c_master_transmit_receive(s_dev, reg, reg_n, out, n, XFER_TIMEOUT_MS);
}

static esp_err_t l0_write(uint8_t reg, uint8_t v) { return wr((const uint8_t[]){reg, v}, 2); }
static esp_err_t l0_read(uint8_t reg, uint8_t *out, size_t n) { return rd(&reg, 1, out, n); }

static esp_err_t l1_write(uint16_t reg, uint8_t v)
{
    return wr((const uint8_t[]){reg >> 8, reg & 0xFF, v}, 3);
}

static esp_err_t l1_write16(uint16_t reg, uint16_t v)
{
    return wr((const uint8_t[]){reg >> 8, reg & 0xFF, v >> 8, v & 0xFF}, 4);
}

static esp_err_t l1_write32(uint16_t reg, uint32_t v)
{
    return wr((const uint8_t[]){reg >> 8, reg & 0xFF, v >> 24, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF}, 6);
}

static esp_err_t l1_read(uint16_t reg, uint8_t *out, size_t n)
{
    return rd((const uint8_t[]){reg >> 8, reg & 0xFF}, 2, out, n);
}

static esp_err_t l1_read16(uint16_t reg, uint16_t *out)
{
    uint8_t b[2];
    CHK(l1_read(reg, b, 2));
    *out = (uint16_t)((b[0] << 8) | b[1]);
    return ESP_OK;
}

/* ---- VL53L1X ---------------------------------------------------------------- */

static uint32_t l1_macro_period_us(uint8_t vcsel_period)
{
    const uint32_t pll_period_us = ((uint32_t)1 << 30) / s_fast_osc;
    uint32_t t = (2304u * pll_period_us) >> 6;
    t *= (uint8_t)((vcsel_period + 1) << 1);
    return t >> 6;
}

static uint32_t l1_us_to_mclks(uint32_t us, uint32_t macro_us)
{
    return ((us << 12) + (macro_us >> 1)) / macro_us;
}

/* Formato del registro: (LSByte * 2^MSByte) + 1 */
static uint16_t l1_encode_timeout(uint32_t mclks)
{
    if (!mclks) return 0;
    uint32_t ls = mclks - 1;
    uint16_t ms = 0;
    while (ls & 0xFFFFFF00u) { ls >>= 1; ++ms; }
    return (uint16_t)((ms << 8) | (ls & 0xFF));
}

static esp_err_t l1_set_timing_budget(uint32_t budget_us)
{
    const uint32_t range_us = (budget_us - L1_TIMING_GUARD_US) / 2;
    uint8_t vcsel;
    CHK(l1_read(L1_VCSEL_PERIOD_A, &vcsel, 1));
    uint32_t macro = l1_macro_period_us(vcsel);
    uint32_t phasecal = l1_us_to_mclks(1000, macro);
    if (phasecal > 0xFF) phasecal = 0xFF;
    CHK(l1_write(L1_PHASECAL_TIMEOUT, (uint8_t)phasecal));
    CHK(l1_write16(L1_MM_TIMEOUT_A, l1_encode_timeout(l1_us_to_mclks(1, macro))));
    CHK(l1_write16(L1_RANGE_TIMEOUT_A, l1_encode_timeout(l1_us_to_mclks(range_us, macro))));
    CHK(l1_read(L1_VCSEL_PERIOD_B, &vcsel, 1));
    macro = l1_macro_period_us(vcsel);
    CHK(l1_write16(L1_MM_TIMEOUT_B, l1_encode_timeout(l1_us_to_mclks(1, macro))));
    CHK(l1_write16(L1_RANGE_TIMEOUT_B, l1_encode_timeout(l1_us_to_mclks(range_us, macro))));
    return ESP_OK;
}

static esp_err_t l1_start(void)
{
    CHK(l1_write(L1_SOFT_RESET, 0x00));
    esp_rom_delay_us(100);
    CHK(l1_write(L1_SOFT_RESET, 0x01));
    vTaskDelay(pdMS_TO_TICKS(2));

    const int64_t t0 = esp_timer_get_time();
    for (;;) {
        uint8_t st = 0;
        if (l1_read(L1_FIRMWARE_STATUS, &st, 1) == ESP_OK && (st & 0x01)) break;
        if (esp_timer_get_time() - t0 > BOOT_TIMEOUT_US) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    uint8_t extsup;                                   /* E/S a 2V8 (de fabrica 1V8) */
    CHK(l1_read(L1_PAD_I2C_HV_EXTSUP, &extsup, 1));
    CHK(l1_write(L1_PAD_I2C_HV_EXTSUP, extsup | 0x01));
    CHK(l1_read16(L1_OSC_FAST_FREQUENCY, &s_fast_osc));
    CHK(l1_read16(L1_RESULT_OSC_CALIBRATE, &s_osc_cal));
    if (!s_fast_osc) return ESP_ERR_INVALID_RESPONSE;

    /* Ajustes "tuning parm default" de la API de ST: registro, valor. */
    static const struct { uint16_t reg; uint8_t val; } cfg[] = {
        {0x0031, 0x02},             /* GPIO__TIO_HV_STATUS */
        {0x0036, 8}, {0x0037, 16},  /* ancho de pulso y de ambiente del estimador sigma */
        {0x0039, 0x01}, {0x003E, 0xFF}, {0x003F, 0}, {0x0040, 2},
        {0x0057, 0x38},             /* atenuacion de apertura */
        {0x0071, 0x01}, {0x007C, 0x01}, {0x007E, 2},
        {0x0082, 0x00}, {0x0077, 1},
        {0x0081, 0x8B},             /* secuencia: VHV, PHASECAL, DSS1, RANGE */
        {0x004F, 2},                /* DSS: SPADs efectivos pedidos */
        /* modo de distancia largo */
        {0x0060, 0x0F}, {0x0063, 0x0D}, {0x0069, 0xB8},
        {0x0078, 0x0F}, {0x0079, 0x0D}, {0x007A, 14}, {0x007B, 14},
    };
    for (size_t i = 0; i < sizeof(cfg) / sizeof(cfg[0]); ++i) CHK(l1_write(cfg[i].reg, cfg[i].val));
    CHK(l1_write16(L1_DSS_TARGET_RATE, L1_TARGET_RATE));
    CHK(l1_write16(0x0050, 0));                       /* umbrales de tasa alto y bajo */
    CHK(l1_write16(0x0052, 0));
    CHK(l1_write16(0x0064, 360));                     /* umbral sigma */
    CHK(l1_write16(0x0066, 192));                     /* tasa minima de retorno */
    CHK(l1_write16(L1_DSS_MANUAL_SPADS, 200 << 8));
    CHK(l1_set_timing_budget(L1_BUDGET_US));

    uint16_t outer;
    CHK(l1_read16(L1_MM_OUTER_OFFSET_MM, &outer));
    CHK(l1_write16(L1_PART_TO_PART_OFFSET_MM, outer * 4));

    s_calibrated = false;
    CHK(l1_write32(L1_INTERMEASUREMENT_PERIOD, L1_PERIOD_MS * s_osc_cal));
    CHK(l1_write(L1_INTERRUPT_CLEAR, 0x01));
    return l1_write(L1_MODE_START, 0x40);             /* ranging temporizado continuo */
}

/* Tras la primera medida la API fija la calibracion VHV y de fase. */
static esp_err_t l1_manual_calibration(void)
{
    uint8_t init, timeout, vcsel;
    CHK(l1_read(L1_VHV_INIT, &init, 1));
    CHK(l1_read(L1_VHV_TIMEOUT_LOOP_BOUND, &timeout, 1));
    CHK(l1_write(L1_VHV_INIT, init & 0x7F));
    CHK(l1_write(L1_VHV_TIMEOUT_LOOP_BOUND, (uint8_t)((timeout & 0x03) + (3 << 2))));
    CHK(l1_write(L1_PHASECAL_OVERRIDE, 0x01));
    CHK(l1_read(L1_PHASECAL_RESULT_VCSEL, &vcsel, 1));
    return l1_write(L1_CAL_VCSEL_START, vcsel);
}

/* Seleccion dinamica de SPADs segun la senal recibida. */
static esp_err_t l1_update_dss(uint16_t spads, uint16_t ambient, uint16_t signal)
{
    if (spads) {
        uint32_t rate = (uint32_t)signal + ambient;
        if (rate > 0xFFFF) rate = 0xFFFF;
        rate = (rate << 16) / spads;
        if (rate) {
            uint32_t need = ((uint32_t)L1_TARGET_RATE << 16) / rate;
            if (need > 0xFFFF) need = 0xFFFF;
            return l1_write16(L1_DSS_MANUAL_SPADS, (uint16_t)need);
        }
    }
    return l1_write16(L1_DSS_MANUAL_SPADS, 0x8000);
}

/* ESP_ERR_NOT_FINISHED si no hay muestra nueva. */
static esp_err_t l1_sample(uint16_t *mm, bool *valid)
{
    uint8_t tio;
    CHK(l1_read(L1_GPIO_TIO_HV_STATUS, &tio, 1));
    if (tio & 0x01) return ESP_ERR_NOT_FINISHED;      /* interrupcion activa en bajo */

    uint8_t r[17];
    CHK(l1_read(L1_RESULT_RANGE_STATUS, r, sizeof(r)));
    if (!s_calibrated) {
        CHK(l1_manual_calibration());
        s_calibrated = true;
    }
    CHK(l1_update_dss((r[3] << 8) | r[4], (r[7] << 8) | r[8], (r[15] << 8) | r[16]));
    CHK(l1_write(L1_INTERRUPT_CLEAR, 0x01));

    *mm = (uint16_t)((((uint32_t)((r[13] << 8) | r[14])) * 2011 + 0x0400) / 0x0800);
    *valid = (r[0] & 0x1F) == 9 && r[2] != 0;          /* 9 = rango completo */
    return ESP_OK;
}

/* ---- VL53L0X (modo basico) -------------------------------------------------- */

static esp_err_t l0_start(void)
{
    uint8_t pad;
    CHK(l0_read(L0_VHV_PAD_EXTSUP, &pad, 1));
    CHK(l0_write(L0_VHV_PAD_EXTSUP, pad | 0x01));     /* E/S a 2V8 */
    CHK(l0_write(L0_INTERRUPT_CONFIG, 0x04));         /* aviso de muestra nueva */
    CHK(l0_write(L0_INTERRUPT_CLEAR, 0x01));
    return l0_write(L0_SYSRANGE_START, 0x02);         /* continuo, sin pausa */
}

static esp_err_t l0_sample(uint16_t *mm, bool *valid)
{
    uint8_t st;
    CHK(l0_read(L0_RESULT_INTERRUPT, &st, 1));
    if (!(st & 0x07)) return ESP_ERR_NOT_FINISHED;
    uint8_t r[2];
    CHK(l0_read(L0_RESULT_RANGE_MM, r, 2));
    CHK(l0_write(L0_INTERRUPT_CLEAR, 0x01));
    *mm = (uint16_t)((r[0] << 8) | r[1]);
    *valid = *mm > 20 && *mm < 2000;                  /* sin objeto da ~8190 */
    return ESP_OK;
}

/* ---- Bus -------------------------------------------------------------------- */

/* Bus propio en I2C_NUM_1 (el del IMU es I2C_NUM_0); sin pines propios, comparte el del IMU. */
static i2c_master_bus_handle_t tof_bus(void)
{
    if (CONFIG_WRO_TOF_SDA_GPIO < 0 || CONFIG_WRO_TOF_SCL_GPIO < 0) return hw_imu_i2c_bus();
    static i2c_master_bus_handle_t bus;
    if (bus) return bus;
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = CONFIG_WRO_TOF_SDA_GPIO,
        .scl_io_num = CONFIG_WRO_TOF_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&cfg, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "bus I2C del ToF no disponible");
        bus = NULL;
    }
    return bus;
}

/* ---- Arranque y direccion --------------------------------------------------- */

static void drop_device(void)
{
    if (s_dev) i2c_master_bus_rm_device(s_dev);
    s_dev = NULL;
}

static bool open_device(i2c_master_bus_handle_t bus, uint8_t addr)
{
    drop_device();
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
        .scl_wait_us = 20000,
    };
    if (i2c_master_bus_add_device(bus, &cfg, &s_dev) != ESP_OK) s_dev = NULL;
    return s_dev != NULL;
}

/* El L0X se mira primero: preguntar con indice de 16 bits a un L0X le escribiria un registro. */
static tof_chip_t identify(void)
{
    uint8_t id8 = 0;
    if (l0_read(L0_MODEL_ID, &id8, 1) == ESP_OK && id8 == L0_MODEL_ID_VALUE) return TOF_L0X;
    uint16_t id16 = 0;
    if (l1_read16(L1_MODEL_ID, &id16) == ESP_OK && id16 == L1_MODEL_ID_VALUE) return TOF_L1X;
    return TOF_NONE;
}

static esp_err_t set_address(tof_chip_t chip, uint8_t addr)
{
    return chip == TOF_L0X ? l0_write(L0_I2C_ADDRESS, addr) : l1_write(L1_I2C_ADDRESS, addr);
}

static bool start_sensor(bool verbose)
{
    i2c_master_bus_handle_t bus = tof_bus();
    if (!bus) return false;
    const uint8_t want = CONFIG_WRO_TOF_ADDR;

    /* Si solo se reinicio el P4, el sensor sigue en la direccion asignada: se devuelve a 0x29,
     * porque el reinicio por software del chip se hace siempre desde la de fabrica. */
    if (want != ADDR_FACTORY && i2c_master_probe(bus, want, XFER_TIMEOUT_MS) == ESP_OK && open_device(bus, want)) {
        const tof_chip_t c = identify();
        if (c != TOF_NONE && set_address(c, ADDR_FACTORY) == ESP_OK) vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (i2c_master_probe(bus, ADDR_FACTORY, XFER_TIMEOUT_MS) != ESP_OK || !open_device(bus, ADDR_FACTORY)) {
        if (verbose) ESP_LOGE(TAG, "nada responde en 0x%02X: revisa SDA/SCL y alimentacion", ADDR_FACTORY);
        drop_device();
        return false;
    }
    s_chip = identify();
    if (s_chip == TOF_NONE) {
        if (verbose) ESP_LOGE(TAG, "el dispositivo de 0x%02X no es un VL53L0X ni un VL53L1X", ADDR_FACTORY);
        drop_device();
        return false;
    }
    const esp_err_t err = s_chip == TOF_L0X ? l0_start() : l1_start();
    if (err != ESP_OK) {
        if (verbose) ESP_LOGE(TAG, "fallo al configurar: %s", esp_err_to_name(err));
        drop_device();
        return false;
    }
    if (want != ADDR_FACTORY) {
        if (set_address(s_chip, want) != ESP_OK || !open_device(bus, want)) {
            ESP_LOGE(TAG, "no se pudo pasar a la direccion 0x%02X", want);
            drop_device();
            return false;
        }
    }
    s_sample_us = (uint64_t)esp_timer_get_time();
    ESP_LOGI(TAG, "VL53L%dX listo en 0x%02X (SDA %d, SCL %d)", s_chip == TOF_L0X ? 0 : 1, want,
             CONFIG_WRO_TOF_SDA_GPIO, CONFIG_WRO_TOF_SCL_GPIO);
    return true;
}

void hw_tof_init(void)
{
    if (CONFIG_WRO_TOF_ADDR == CONFIG_WRO_IMU_ADDR) {
        ESP_LOGE(TAG, "la direccion 0x%02X es la del IMU: cambia WRO_TOF_ADDR", CONFIG_WRO_TOF_ADDR);
        return;
    }
    i2c_master_bus_handle_t bus = tof_bus();
    for (uint8_t a = 0x08; bus && a < 0x78; ++a)   /* diagnostico: que hay en el bus del ToF */
        if (i2c_master_probe(bus, a, 20) == ESP_OK) ESP_LOGI(TAG, "I2C del ToF: responde 0x%02X", a);
    s_running = start_sensor(true);
    s_next_retry_us = (uint64_t)esp_timer_get_time() + RETRY_US;
}

void hw_tof_poll(void)
{
    if (CONFIG_WRO_TOF_ADDR == CONFIG_WRO_IMU_ADDR) return;
    const uint64_t now = (uint64_t)esp_timer_get_time();

    if (!s_running) {
        if (now < s_next_retry_us) return;
        s_next_retry_us = now + RETRY_US;
        s_running = start_sensor(false);
        return;
    }
    if (now < s_next_poll_us) return;
    s_next_poll_us = now + POLL_PERIOD_US;

    uint16_t mm = 0;
    bool valid = false;
    const esp_err_t err = s_chip == TOF_L0X ? l0_sample(&mm, &valid) : l1_sample(&mm, &valid);
    if (err == ESP_OK) {
        s_sample_us = now;
        ++s_seq;
        s_last_valid = valid;
        if (valid) {
            s_mm = mm;
            s_mm_us = now;
        } else {
            s_mm_us = 0;
        }
    } else if (now - s_sample_us > STALE_US) {
        /* Sin muestras: caida de alimentacion o bus trabado. Se libera el bus y se reintenta. */
        ESP_LOGW(TAG, "sin muestras (%s): reiniciando el sensor", esp_err_to_name(err));
        i2c_master_bus_reset(tof_bus());
        s_running = false;
        s_next_retry_us = now;
    }
}

static int s_offset_mm = CONFIG_WRO_TOF_OFFSET_MM;
void hw_tof_set_offset_mm(int mm) { s_offset_mm = mm; }
int hw_tof_offset_mm(void) { return s_offset_mm; }

bool hw_tof_take(uint16_t *mm, bool *valid, uint64_t *t_us)
{
    static uint32_t taken;
    if (!s_running || s_seq == taken) return false;
    taken = s_seq;
    const int corr = (int)s_mm + s_offset_mm;
    *mm = (uint16_t)(corr > 0 ? corr : 0);
    *valid = s_last_valid;
    *t_us = s_sample_us;
    return true;
}

bool hw_tof_distance_mm(uint16_t *mm)
{
    if (!s_running || !s_mm_us || (uint64_t)esp_timer_get_time() - s_mm_us > FRESH_US) return false;
    const int corr = (int)s_mm + s_offset_mm;
    *mm = (uint16_t)(corr > 0 ? corr : 0);
    return true;
}
