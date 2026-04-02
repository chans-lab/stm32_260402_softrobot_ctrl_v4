#include <string.h>
#include "sensors.h"
#include "common_defs.h"

/* ── Private variables ── */
static SensorData_t s_sensor;

static float   s_temp_buf[SENSOR_TEMP_CH][TEMP_FILTER_SIZE];
static uint8_t s_temp_idx[SENSOR_TEMP_CH];
static uint8_t s_temp_full[SENSOR_TEMP_CH];
static float   s_temp_last[SENSOR_TEMP_CH];

/* ── Private prototypes ── */
static inline uint16_t u16be(const uint8_t *p);
static inline int16_t  i16be(const uint8_t *p);
static float   raw_to_celsius(uint16_t adc_val);
static float   outlier_filter(uint8_t ch, float t);
static float   moving_avg(uint8_t ch, float t);
static void    parse_can1_wearable(const BSP_CAN_Frame_t *frame);

/* ========== Public ========== */

void Sensor_Init(void)
{
    memset(&s_sensor, 0, sizeof(s_sensor));
    memset(s_temp_buf,  0, sizeof(s_temp_buf));
    memset(s_temp_idx,  0, sizeof(s_temp_idx));
    memset(s_temp_full, 0, sizeof(s_temp_full));
    memset(s_temp_last, 0, sizeof(s_temp_last));

    s_sensor.can.timestamp = HAL_GetTick();
    s_sensor.adc.timestamp = HAL_GetTick();
}

int32_t Sensor_UpdateCAN(const BSP_CAN_Frame_t *frame)
{
    if (frame == NULL) { return -1; }

    /* CAN1: 웨어러블 통합 패킷 (64 bytes) */
    if (frame->id == CAN1_ID_WEARABLE) {
        if (frame->nbytes < 34U) { return -1; }  /* Bio_shoulder_right까지 최소 */
        parse_can1_wearable(frame);
        s_sensor.can.valid_flag |= CAN_VALID_WEARABLE;
        s_sensor.can.timestamp = HAL_GetTick();
        return 0;
    }

    /* CAN2: 변위센서 (0x100~0x104) — 2B Little-Endian */
    if (frame->id >= CAN2_ID_DISP_START && frame->id <= CAN2_ID_DISP_END) {
        if (frame->nbytes < 2U) { return -1; }
        uint8_t idx = (uint8_t)(frame->id - CAN2_ID_DISP_START);
        s_sensor.can.displacement[idx] = (uint16_t)frame->data[0]
                                       | ((uint16_t)frame->data[1] << 8U);
        s_sensor.can.valid_flag |= CAN_VALID_DISP;
        s_sensor.can.timestamp = HAL_GetTick();
        return 0;
    }

    /* CAN2: IMU LSM6DSV16X (0x700~0x704) — 24B, acc/gyr LE int16, rpy float */
    if (frame->id >= CAN2_ID_IMU_START && frame->id <= CAN2_ID_IMU_END) {
        if (frame->nbytes < 24U) { return -1; }
        uint8_t idx = (uint8_t)(frame->id - CAN2_ID_IMU_START);
        const uint8_t *d = frame->data;
        s_sensor.can.imu[idx].acc[0] = (int16_t)((uint16_t)d[0]  | ((uint16_t)d[1]  << 8U));
        s_sensor.can.imu[idx].acc[1] = (int16_t)((uint16_t)d[2]  | ((uint16_t)d[3]  << 8U));
        s_sensor.can.imu[idx].acc[2] = (int16_t)((uint16_t)d[4]  | ((uint16_t)d[5]  << 8U));
        s_sensor.can.imu[idx].gyr[0] = (int16_t)((uint16_t)d[6]  | ((uint16_t)d[7]  << 8U));
        s_sensor.can.imu[idx].gyr[1] = (int16_t)((uint16_t)d[8]  | ((uint16_t)d[9]  << 8U));
        s_sensor.can.imu[idx].gyr[2] = (int16_t)((uint16_t)d[10] | ((uint16_t)d[11] << 8U));
        memcpy(s_sensor.can.imu[idx].rpy, &d[12], 12U);
        s_sensor.can.valid_flag |= CAN_VALID_IMU;
        s_sensor.can.timestamp = HAL_GetTick();
        return 0;
    }

    return -1;
}

void Sensor_UpdateADC(const uint16_t *buf)
{
    if (buf == NULL) { return; }

    for (uint8_t i = 0U; i < SENSOR_TEMP_CH; i++) {
        s_sensor.adc.raw[i] = buf[i];

        float t = raw_to_celsius(buf[i]);
        t = outlier_filter(i, t);
        t = moving_avg(i, t);
        s_sensor.adc.temp_c[i] = t;

        s_sensor.adc.sensor_fault[i] =
            (t < TEMP_MIN_VALID || t > TEMP_MAX_VALID) ? 1U : 0U;
    }

    s_sensor.adc.timestamp = HAL_GetTick();
    s_sensor.adc.update_count++;
}

const SensorData_t *Sensor_GetData(void)
{
    return &s_sensor;
}

int32_t Sensor_GetTemperature(uint8_t ch, float *temp_c)
{
    if (ch >= SENSOR_TEMP_CH || temp_c == NULL) { return -1; }
    if (s_sensor.adc.sensor_fault[ch])           { return -1; }
    *temp_c = s_sensor.adc.temp_c[ch];
    return 0;
}

int32_t Sensor_GetForce(SensorForceIdx_t ch, uint16_t *force)
{
    if ((uint8_t)ch >= SENS_FORCE_CH || force == NULL) { return -1; }
    *force = s_sensor.can.wearable.force[ch];
    return 0;
}

uint8_t Sensor_IsCANDataValid(void)
{
    return (s_sensor.can.valid_flag & CAN_VALID_WEARABLE) ? 1U : 0U;
}

uint8_t Sensor_IsTempSensorFault(uint8_t ch)
{
    if (ch >= SENSOR_TEMP_CH) { return 1U; }
    return s_sensor.adc.sensor_fault[ch];
}

uint8_t Sensor_CheckTimeout(uint32_t timeout_ms)
{
    uint32_t now = HAL_GetTick();
    if ((now - s_sensor.can.timestamp) > timeout_ms) {
        s_sensor.can.valid_flag = 0U;
        return 1U;
    }
    if ((now - s_sensor.adc.timestamp) > timeout_ms) {
        return 1U;
    }
    return 0U;
}

/* ========== Private ========== */

static void parse_can1_wearable(const BSP_CAN_Frame_t *frame)
{
    const uint8_t *d = frame->data;
    WearableSensorData_t *w = &s_sensor.can.wearable;

    /* 웨어러블 힘센서 (0~23, Big-Endian) */
    w->biotorque[SENS_FOREARM_L] = (uint16_t)u16be(&d[0]);
    w->force[SENS_FOREARM_L]     = (uint16_t)u16be(&d[2]);
    w->biotorque[SENS_BICEPS_L]  = (uint16_t)u16be(&d[4]);
    w->force[SENS_BICEPS_L]      = (uint16_t)u16be(&d[6]);
    w->biotorque[SENS_FOREARM_R] = (uint16_t)u16be(&d[8]);
    w->force[SENS_FOREARM_R]     = (uint16_t)u16be(&d[10]);
    w->biotorque[SENS_BICEPS_R]  = (uint16_t)u16be(&d[12]);
    w->force[SENS_BICEPS_R]      = (uint16_t)u16be(&d[14]);
    w->cinput[SENS_FOREARM_L]    = (uint16_t)u16be(&d[16]);
    w->cinput[SENS_BICEPS_L]     = (uint16_t)u16be(&d[18]);
    w->cinput[SENS_FOREARM_R]    = (uint16_t)u16be(&d[20]);
    w->cinput[SENS_BICEPS_R]     = (uint16_t)u16be(&d[22]);

    /* 유연 생체 센서 (24~57) */
    if (frame->nbytes < 58U) { return; }
    w->bio_arm_left      = i16be(&d[24]);
    w->bio_shoulder_left = i16be(&d[26]);
    w->bio_waist         = i16be(&d[28]);
    w->bio_arm_right     = i16be(&d[30]);
    w->bio_shoulder_right = i16be(&d[32]);

    for (uint8_t i = 0U; i < 12U; i++) {
        w->cinput_fabric[i] = (uint16_t)u16be(&d[34U + i * 2U]);
    }
}

static inline uint16_t u16be(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | (uint16_t)p[1];
}

static inline int16_t i16be(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* AD8495 + K타입 열전대: V_out = 1.25V + T×5mV/°C, ADC 16-bit, Vref=3.3V */
static float raw_to_celsius(uint16_t adc_val)
{
    float v = ((float)adc_val / 65535.0f) * 3.3f;
    return (v - 1.25f) / 0.005f;
}

static float outlier_filter(uint8_t ch, float t)
{
    if (s_temp_last[ch] == 0.0f) {
        s_temp_last[ch] = t;
        return t;
    }
    float delta = t - s_temp_last[ch];
    if (delta < 0.0f) { delta = -delta; }
    if (delta > TEMP_OUTLIER_THRESHOLD) {
        return s_temp_last[ch];
    }
    s_temp_last[ch] = t;
    return t;
}

static float moving_avg(uint8_t ch, float t)
{
    s_temp_buf[ch][s_temp_idx[ch]] = t;
    s_temp_idx[ch]++;
    if (s_temp_idx[ch] >= TEMP_FILTER_SIZE) {
        s_temp_idx[ch] = 0U;
        s_temp_full[ch] = 1U;
    }

    uint8_t count = s_temp_full[ch] ? TEMP_FILTER_SIZE : s_temp_idx[ch];
    float sum = 0.0f;
    for (uint8_t i = 0U; i < count; i++) {
        sum += s_temp_buf[ch][i];
    }
    return (count > 0U) ? (sum / (float)count) : t;
}
