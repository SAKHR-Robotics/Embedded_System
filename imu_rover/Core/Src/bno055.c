#include "bno055.h"

#define REG_CHIP_ID      0x00
#define REG_PAGE_ID      0x07
#define REG_DATA_START   0x08   /* accel X LSB */
#define REG_UNIT_SEL     0x3B
#define REG_OPR_MODE     0x3D
#define REG_PWR_MODE     0x3E
#define REG_SYS_TRIGGER  0x3F

#define CHIP_ID_VALUE    0xA0
#define MODE_CONFIG      0x00
#define MODE_NDOF        0x0C   /* 9-axis fusion */
#define DATA_LEN         51     /* registers 0x08..0x3A */
#define I2C_TIMEOUT_MS   50

static HAL_StatusTypeDef wr(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c, (uint16_t)(addr << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef rd(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t reg,
                            uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(hi2c, (uint16_t)(addr << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS);
}

/* Little-endian signed 16-bit value */
static float s16(const uint8_t *p)
{
    return (float)(int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void vec3(volatile BNO055_Vec3 *v, const uint8_t *p, float lsb_per_unit)
{
    v->x = s16(p)     / lsb_per_unit;
    v->y = s16(p + 2) / lsb_per_unit;
    v->z = s16(p + 4) / lsb_per_unit;
}

/* Wait until the chip ID can be read at either address. */
static HAL_StatusTypeDef find_chip(I2C_HandleTypeDef *hi2c, volatile BNO055_Data *d,
                                   uint32_t timeout_ms)
{
    static const uint8_t addrs[2] = { 0x28, 0x29 };
    uint32_t start = HAL_GetTick();

    do {
        for (int i = 0; i < 2; i++) {
            uint8_t id = 0;
            if (rd(hi2c, addrs[i], REG_CHIP_ID, &id, 1) == HAL_OK) {
                d->chip_id = id;
                if (id == CHIP_ID_VALUE) {
                    d->address = addrs[i];
                    return HAL_OK;
                }
            }
        }
        HAL_Delay(10);
    } while (HAL_GetTick() - start < timeout_ms);

    return HAL_ERROR;
}

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c, volatile BNO055_Data *d)
{
    d->connected = 0;

    /* Restart the I2C peripheral, which clears a stuck BUSY flag */
    HAL_I2C_DeInit(hi2c);
    if (HAL_I2C_Init(hi2c) != HAL_OK) return HAL_ERROR;

    if (find_chip(hi2c, d, 1000) != HAL_OK) return HAL_ERROR;
    uint8_t a = d->address;

    if (wr(hi2c, a, REG_PAGE_ID, 0) != HAL_OK) return HAL_ERROR;
    if (wr(hi2c, a, REG_OPR_MODE, MODE_CONFIG) != HAL_OK) return HAL_ERROR;
    HAL_Delay(25);

    /* Software reset. The chip may drop off before acknowledging, so the
       result is ignored; it needs about 650 ms to boot again. */
    (void)wr(hi2c, a, REG_SYS_TRIGGER, 0x20);
    HAL_Delay(700);
    if (find_chip(hi2c, d, 1000) != HAL_OK) return HAL_ERROR;
    a = d->address;

    if (wr(hi2c, a, REG_PWR_MODE, 0x00) != HAL_OK) return HAL_ERROR;  /* normal power */
    HAL_Delay(10);
    if (wr(hi2c, a, REG_UNIT_SEL, 0x00) != HAL_OK) return HAL_ERROR;  /* m/s^2, dps, deg, C */
    if (wr(hi2c, a, REG_OPR_MODE, MODE_NDOF) != HAL_OK) return HAL_ERROR;
    HAL_Delay(25);

    d->connected = 1;
    return HAL_OK;
}

HAL_StatusTypeDef BNO055_Read(I2C_HandleTypeDef *hi2c, volatile BNO055_Data *d)
{
    uint8_t b[DATA_LEN];

    HAL_StatusTypeDef st = rd(hi2c, d->address, REG_DATA_START, b, DATA_LEN);
    if (st != HAL_OK) {
        d->error_count++;
        d->connected = 0;
        return st;
    }

    vec3(&d->accel, &b[0],  100.0f);
    vec3(&d->mag,   &b[6],  16.0f);
    vec3(&d->gyro,  &b[12], 16.0f);

    d->heading = s16(&b[18]) / 16.0f;
    d->roll    = s16(&b[20]) / 16.0f;
    d->pitch   = s16(&b[22]) / 16.0f;

    d->qw = s16(&b[24]) / 16384.0f;
    d->qx = s16(&b[26]) / 16384.0f;
    d->qy = s16(&b[28]) / 16384.0f;
    d->qz = s16(&b[30]) / 16384.0f;

    vec3(&d->linear,  &b[32], 100.0f);
    vec3(&d->gravity, &b[38], 100.0f);

    d->temperature = (int8_t)b[44];

    d->cal_sys   = (b[45] >> 6) & 3;
    d->cal_gyro  = (b[45] >> 4) & 3;
    d->cal_accel = (b[45] >> 2) & 3;
    d->cal_mag   =  b[45]       & 3;

    d->sys_status = b[49];   /* register 0x39 */
    d->sys_error  = b[50];   /* register 0x3A */

    d->connected = 1;
    d->read_count++;
    return HAL_OK;
}
