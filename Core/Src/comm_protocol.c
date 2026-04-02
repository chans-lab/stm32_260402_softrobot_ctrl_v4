#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "comm_protocol.h"
#include "sma_actuator.h"
#include "usart.h"   /* BSP_UART3_Transmit */

_Static_assert(sizeof(TelemetryLoad_t)  == TELEM_LOAD_SIZE,
               "TelemetryLoad_t size mismatch with TELEM_LOAD_SIZE");
_Static_assert(sizeof(TelemetryFrame_t) == TELEM_FRAME_SIZE,
               "TelemetryFrame_t size mismatch with TELEM_FRAME_SIZE");

/* ── Private: 텔레메트리 상태 ── */
static TelemMode_t s_telem_mode      = TELEM_OFF;
static uint16_t    s_telem_mask      = TELEM_PRESET_DEFAULT;
static uint32_t    s_telem_period_ms = TELEM_PERIOD_DEFAULT_MS;
static uint32_t    s_telem_last_ms   = 0U;

/* ── Private: 프레임 버퍼 ── */
static TelemetryFrame_t s_full_frame;
/* 프리셋 최대 크기: 헤더8 + 66 + 16 + 10 + 10 + 6 + 120 + 2 + 2(crc) = 240 */
static uint8_t s_preset_buf[240U];

/* ── Private: 명령 수신 ── */
static char             s_rx_buf[COMM_CMD_BUFFER_SIZE];
static uint8_t          s_rx_idx    = 0U;
static char             s_cmd_buf[COMM_CMD_BUFFER_SIZE];
static volatile uint8_t s_cmd_ready = 0U;  /* ISR에서 set, main loop에서 clear */

/* ── Private prototypes ── */
static uint16_t build_preset_frame(uint8_t *buf, uint16_t mask);
static int32_t  transmit(const uint8_t *data, uint16_t len);
static int32_t  send_full(void);
static int32_t  send_preset(void);

/* ========== Public ========== */

void Comm_Init(void)
{
    memset(&s_full_frame, 0, sizeof(s_full_frame));
    memset(s_rx_buf,  0, sizeof(s_rx_buf));
    memset(s_cmd_buf, 0, sizeof(s_cmd_buf));
    s_rx_idx    = 0U;
    s_cmd_ready = 0U;
    s_telem_mode      = TELEM_OFF;
    s_telem_mask      = TELEM_PRESET_DEFAULT;
    s_telem_period_ms = TELEM_PERIOD_DEFAULT_MS;
    s_telem_last_ms   = 0U;
}

/* main loop에서 매 루프 호출 — 주기 도달 시 자동 전송 */
void Comm_Tick(void)
{
    if (s_telem_mode == TELEM_OFF) { return; }

    uint32_t now = HAL_GetTick();
    if ((now - s_telem_last_ms) < s_telem_period_ms) { return; }
    s_telem_last_ms = now;

    Comm_SendTelemetry();
}

int32_t Comm_SendTelemetry(void)
{
    switch (s_telem_mode) {
        case TELEM_FULL:   return send_full();
        case TELEM_PRESET: return send_preset();
        default:           return -1;
    }
}

void Comm_ProcessCommands(void)
{
    if (!s_cmd_ready) { return; }
    s_cmd_ready = 0U;

    ParsedCommand_t cmd;
    if (Comm_ParseCommand(s_cmd_buf, &cmd) == 0) {
        if (Comm_ExecuteCommand(&cmd) == 0) {
            printf("OK\r\n");
        } else {
            printf("ERROR: execution failed\r\n");
        }
    } else {
        printf("ERROR: invalid command\r\n");
    }

    memset(s_cmd_buf, 0, sizeof(s_cmd_buf));
}

void Comm_RxByteCallback(uint8_t data)
{
    if (data == '\r' || data == '\n') {
        if (s_rx_idx > 0U) {
            memcpy(s_cmd_buf, s_rx_buf, s_rx_idx);
            s_cmd_buf[s_rx_idx] = '\0';
            s_cmd_ready = 1U;
            s_rx_idx = 0U;
            memset(s_rx_buf, 0, sizeof(s_rx_buf));
        }
        return;
    }
    /* 출력 불가 바이트 (binary frame echo 등) 무시 */
    if (data < 0x20U || data > 0x7EU) {
        return;
    }
    if (s_rx_idx >= (COMM_CMD_BUFFER_SIZE - 1U)) {
        s_rx_idx = 0U;
        memset(s_rx_buf, 0, sizeof(s_rx_buf));
        return;
    }
    s_rx_buf[s_rx_idx++] = (char)data;
}

int32_t Comm_ParseCommand(const char *cmd_str, ParsedCommand_t *result)
{
    if (cmd_str == NULL || result == NULL) { return -1; }

    memset(result, 0, sizeof(ParsedCommand_t));
    result->channel = 0xFFU;

    char name[16] = {0};
    char ch_str[8] = {0};

    if (sscanf(cmd_str, "%15s", name) != 1) { return -1; }

    /* ── TELEM ── */
    if (strcmp(name, "TELEM") == 0) {
        char sub[16] = {0};
        if (sscanf(cmd_str, "TELEM %15s", sub) != 1) { return -1; }
        result->cmd_id = CMD_TELEM;

        if (strcmp(sub, "STOP") == 0) {
            /* TELEM STOP */
            strncpy(result->str1, "STOP", sizeof(result->str1) - 1U);
            result->valid = 1U;
            return 0;
        }
        if (strcmp(sub, "START") == 0) {
            /* TELEM START <FULL|PRESET> [period_ms] */
            char mode_str[16] = {0};
            int  period = (int)TELEM_PERIOD_DEFAULT_MS;
            int  n = sscanf(cmd_str, "TELEM START %15s %d", mode_str, &period);
            if (n < 1) { return -1; }
            strncpy(result->str1, "START", sizeof(result->str1) - 1U);
            strncpy(result->str2, mode_str, sizeof(result->str2) - 1U);
            result->param1 = (float)period;
            result->valid  = 1U;
            return 0;
        }
        if (strcmp(sub, "FIELD") == 0) {
            /* TELEM FIELD <ACTUATOR|FORCE|BIO|FAN|IMU|STATUS> <0|1> */
            char field[16] = {0};
            int  onoff = 0;
            if (sscanf(cmd_str, "TELEM FIELD %15s %d", field, &onoff) != 2) { return -1; }
            strncpy(result->str1, "FIELD", sizeof(result->str1) - 1U);
            strncpy(result->str2, field,   sizeof(result->str2) - 1U);
            result->param1 = (float)onoff;
            result->valid  = 1U;
            return 0;
        }
        return -1;
    }

    /* ── MODE ── */
    if (strcmp(name, "MODE") == 0) {
        char mode_str[16] = {0};
        int  ch = 0;
        if (sscanf(cmd_str, "MODE %d %15s %f", &ch, mode_str, &result->param1) == 3) {
            result->cmd_id  = CMD_MODE;
            result->channel = (uint8_t)ch;
            if      (strcmp(mode_str, "DISABLED") == 0 || strcmp(mode_str, "0") == 0)
                result->param2 = (float)SMA_MODE_DISABLED;
            else if (strcmp(mode_str, "OPEN")     == 0 || strcmp(mode_str, "1") == 0)
                result->param2 = (float)SMA_MODE_OPEN_LOOP;
            else if (strcmp(mode_str, "TEMP")     == 0 || strcmp(mode_str, "2") == 0)
                result->param2 = (float)SMA_MODE_TEMP_CONTROL;
            else if (strcmp(mode_str, "FORCE")    == 0 || strcmp(mode_str, "3") == 0)
                result->param2 = (float)SMA_MODE_FORCE_CONTROL;
            else { return -1; }
            result->valid = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "PWM") == 0) {
        int ch = 0;
        if (sscanf(cmd_str, "PWM %d %f", &ch, &result->param1) == 2) {
            result->cmd_id  = CMD_PWM;
            result->channel = (uint8_t)ch;
            result->valid   = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "PID") == 0) {
        int ch = 0;
        if (sscanf(cmd_str, "PID %d %f %f %f",
                   &ch, &result->param1, &result->param2, &result->param3) == 4) {
            result->cmd_id  = CMD_PID;
            result->channel = (uint8_t)ch;
            result->valid   = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "STOP") == 0) {
        if (sscanf(cmd_str, "STOP %7s", ch_str) == 1) {
            result->cmd_id  = CMD_STOP;
            result->channel = (strcmp(ch_str, "ALL") == 0) ? 0xFFU
                                                            : (uint8_t)atoi(ch_str);
            result->valid   = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "FAN") == 0) {
        int ch = 0;
        if (sscanf(cmd_str, "FAN %d %f", &ch, &result->param1) == 2) {
            result->cmd_id  = CMD_FAN;
            result->channel = (uint8_t)ch;
            result->valid   = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "RESET") == 0) {
        if (sscanf(cmd_str, "RESET %7s", ch_str) == 1) {
            result->cmd_id  = CMD_RESET;
            result->channel = (strcmp(ch_str, "ALL") == 0) ? 0xFFU
                                                            : (uint8_t)atoi(ch_str);
            result->valid   = 1U;
            return 0;
        }
    }
    else if (strcmp(name, "STATUS") == 0) {
        result->cmd_id = CMD_STATUS;
        result->valid  = 1U;
        return 0;
    }

    return -1;
}

int32_t Comm_ExecuteCommand(const ParsedCommand_t *cmd)
{
    if (cmd == NULL || !cmd->valid) { return -1; }

    switch (cmd->cmd_id) {

        case CMD_TELEM:
            if (strcmp(cmd->str1, "STOP") == 0) {
                s_telem_mode = TELEM_OFF;
                printf("TELEM OFF\r\n");
            }
            else if (strcmp(cmd->str1, "START") == 0) {
                /* 모드 설정 */
                if (strcmp(cmd->str2, "FULL") == 0) {
                    s_telem_mode = TELEM_FULL;
                } else if (strcmp(cmd->str2, "PRESET") == 0) {
                    s_telem_mode = TELEM_PRESET;
                } else { return -1; }
                /* 주기 설정 */
                uint32_t p = (uint32_t)cmd->param1;
                s_telem_period_ms = (p > 0U) ? p : TELEM_PERIOD_DEFAULT_MS;
                s_telem_last_ms   = 0U;
                printf("TELEM %s %lums\r\n", cmd->str2, s_telem_period_ms);
            }
            else if (strcmp(cmd->str1, "FIELD") == 0) {
                /* 필드 마스크 ON/OFF */
                uint16_t bit = 0U;
                if      (strcmp(cmd->str2, "ACTUATOR") == 0) bit = TELEM_FIELD_ACTUATOR;
                else if (strcmp(cmd->str2, "FORCE")    == 0) bit = TELEM_FIELD_FORCE;
                else if (strcmp(cmd->str2, "BIO")      == 0) bit = TELEM_FIELD_BIO;
                else if (strcmp(cmd->str2, "DISP")     == 0) bit = TELEM_FIELD_DISP;
                else if (strcmp(cmd->str2, "FAN")      == 0) bit = TELEM_FIELD_FAN;
                else if (strcmp(cmd->str2, "IMU")      == 0) bit = TELEM_FIELD_IMU;
                else if (strcmp(cmd->str2, "STATUS")   == 0) bit = TELEM_FIELD_STATUS;
                else { return -1; }

                if ((uint8_t)cmd->param1) {
                    s_telem_mask |= bit;
                } else {
                    s_telem_mask &= (uint16_t)~bit;
                }
                printf("TELEM FIELD mask=0x%04X\r\n", s_telem_mask);
            }
            else { return -1; }
            break;

        case CMD_MODE:
            if (cmd->channel >= CTRL_CH) { return -1; }
            if (SMA_SetMode(cmd->channel, (SMA_Mode_t)(uint8_t)cmd->param2) != 0) { return -1; }
            if ((uint8_t)cmd->param2 == SMA_MODE_TEMP_CONTROL)
                SMA_SetTargetTemp(cmd->channel, cmd->param1);
            else if ((uint8_t)cmd->param2 == SMA_MODE_FORCE_CONTROL)
                SMA_SetTargetForce(cmd->channel, cmd->param1);
            break;

        case CMD_PWM:
            if (cmd->channel >= CTRL_CH) { return -1; }
            return SMA_SetPWM(cmd->channel, cmd->param1);

        case CMD_PID:
            if (cmd->channel >= CTRL_CH) { return -1; }
            return SMA_SetPIDGains(cmd->channel, cmd->param1, cmd->param2, cmd->param3);

        case CMD_STOP:
            if (cmd->channel == 0xFFU) {
                SMA_EmergencyStop();
            } else if (cmd->channel < CTRL_CH) {
                SMA_SetMode(cmd->channel, SMA_MODE_DISABLED);
            } else { return -1; }
            break;

        case CMD_FAN:
            if (cmd->channel >= CTRL_CH) { return -1; }
            SMA_SetFanAutoControl(cmd->channel, 0U);
            return SMA_SetFanDuty(cmd->channel, cmd->param1);

        case CMD_RESET:
            if (cmd->channel == 0xFFU) {
                for (uint8_t i = 0U; i < CTRL_CH; i++) {
                    SMA_SetMode(i, SMA_MODE_DISABLED);
                }
            } else if (cmd->channel < CTRL_CH) {
                SMA_SetMode(cmd->channel, SMA_MODE_DISABLED);
            } else { return -1; }
            break;

        case CMD_STATUS:
            Comm_SendTelemetry();
            break;

        default:
            return -1;
    }

    return 0;
}

uint16_t Comm_CalculateCRC16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0U; j < 8U; j++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

TelemMode_t Comm_GetTelemMode(void)      { return s_telem_mode; }
uint16_t    Comm_GetTelemFieldMask(void) { return s_telem_mask; }

void Comm_BuildFullFrame(TelemetryLoad_t *f)
{
    f->timestamp_ms = HAL_GetTick();

    for (uint8_t i = 0U; i < CTRL_CH; i++) {
        const SMA_Channel_t *ch = SMA_GetChannelState(i);
        if (ch != NULL) {
            f->actuator[i].current_temp = ch->current_temp;
            f->actuator[i].target_value = (ch->mode == SMA_MODE_TEMP_CONTROL)
                                          ? ch->target_temp : ch->target_force;
            f->actuator[i].pwm_duty     = (uint8_t)(ch->pwm_duty + 0.5f);
            f->actuator[i].control_mode = (uint8_t)ch->mode;
            f->actuator[i].fault_flag   = (ch->overtemp_flag & 0x01U)
                                        | (uint8_t)((ch->sensor_fault & 0x01U) << 1);
            f->fan_duty[i]              = (uint8_t)(ch->fan_duty + 0.5f);
        }
    }

    const SensorData_t *sd = Sensor_GetData();
    for (uint8_t i = 0U; i < 4U; i++) {
        f->force[i]    = sd->can.wearable.force[i];
        f->biotorque[i] = sd->can.wearable.biotorque[i];
    }
    f->bio[0] = sd->can.wearable.bio_arm_left;
    f->bio[1] = sd->can.wearable.bio_shoulder_left;
    f->bio[2] = sd->can.wearable.bio_waist;
    f->bio[3] = sd->can.wearable.bio_arm_right;
    f->bio[4] = sd->can.wearable.bio_shoulder_right;
    for (uint8_t i = 0U; i < SENSOR_DISP_CH; i++) {
        f->displacement[i] = sd->can.displacement[i];
    }
    for (uint8_t i = 0U; i < SENSOR_IMU_CH; i++) {
        f->imu[i] = sd->can.imu[i];
    }
    f->can_valid    = Sensor_IsCANDataValid();
    f->system_state = 0U;
}

/* ========== Private ========== */

/*
 * 프리셋 프레임 빌드 (가변 길이)
 * 포맷: [0xAA][0x55][MASK_LO][MASK_HI][timestamp(4B)][fields...][CRC(2B)]
 * 반환: 총 바이트 수
 */
static uint16_t build_preset_frame(uint8_t *buf, uint16_t mask)
{
    uint16_t idx = 0U;

    /* 헤더 */
    buf[idx++] = TELEM_HEADER_BYTE1;
    buf[idx++] = TELEM_HEADER_BYTE2;
    buf[idx++] = (uint8_t)(mask & 0xFFU);
    buf[idx++] = (uint8_t)(mask >> 8);
    uint32_t ts = HAL_GetTick();
    memcpy(&buf[idx], &ts, 4U);
    idx += 4U;

    const SensorData_t  *sd = Sensor_GetData();

    if (mask & TELEM_FIELD_ACTUATOR) {
        for (uint8_t i = 0U; i < CTRL_CH; i++) {
            const SMA_Channel_t *ch = SMA_GetChannelState(i);
            ActuatorStatus_t s = {0};
            if (ch != NULL) {
                s.current_temp  = ch->current_temp;
                s.target_value  = (ch->mode == SMA_MODE_TEMP_CONTROL)
                                  ? ch->target_temp : ch->target_force;
                s.pwm_duty      = (uint8_t)(ch->pwm_duty + 0.5f);
                s.control_mode  = (uint8_t)ch->mode;
                s.fault_flag    = (ch->overtemp_flag & 0x01U)
                                | (uint8_t)((ch->sensor_fault & 0x01U) << 1);
            }
            memcpy(&buf[idx], &s, sizeof(ActuatorStatus_t));
            idx += sizeof(ActuatorStatus_t);
        }
    }

    if (mask & TELEM_FIELD_FORCE) {
        memcpy(&buf[idx], sd->can.wearable.force,    8U);  idx += 8U;
        memcpy(&buf[idx], sd->can.wearable.biotorque, 8U); idx += 8U;
    }

    if (mask & TELEM_FIELD_BIO) {
        int16_t bio[5] = {
            sd->can.wearable.bio_arm_left,
            sd->can.wearable.bio_shoulder_left,
            sd->can.wearable.bio_waist,
            sd->can.wearable.bio_arm_right,
            sd->can.wearable.bio_shoulder_right,
        };
        memcpy(&buf[idx], bio, 10U);
        idx += 10U;
    }

    if (mask & TELEM_FIELD_DISP) {
        memcpy(&buf[idx], sd->can.displacement,
               sizeof(uint16_t) * SENSOR_DISP_CH);
        idx += (uint16_t)(sizeof(uint16_t) * SENSOR_DISP_CH);
    }

    if (mask & TELEM_FIELD_FAN) {
        for (uint8_t i = 0U; i < CTRL_CH; i++) {
            const SMA_Channel_t *ch = SMA_GetChannelState(i);
            buf[idx++] = (ch != NULL) ? (uint8_t)(ch->fan_duty + 0.5f) : 0U;
        }
    }

    if (mask & TELEM_FIELD_IMU) {
        memcpy(&buf[idx], sd->can.imu,
               sizeof(LSM6DSV16X_Can_Data_t) * SENSOR_IMU_CH);
        idx += (uint16_t)(sizeof(LSM6DSV16X_Can_Data_t) * SENSOR_IMU_CH);
    }

    if (mask & TELEM_FIELD_STATUS) {
        buf[idx++] = Sensor_IsCANDataValid();
        buf[idx++] = 0U;  /* system_state */
    }

    /* CRC (헤더 포함, CRC 자신 제외) */
    uint16_t crc = Comm_CalculateCRC16(buf, idx);
    buf[idx++] = (uint8_t)(crc & 0xFFU);
    buf[idx++] = (uint8_t)(crc >> 8);

    return idx;
}

static int32_t transmit(const uint8_t *data, uint16_t len)
{
    return (BSP_UART3_Transmit(data, len) == (int)len) ? 0 : -1;
}

static int32_t send_full(void)
{
    s_full_frame.header[0] = TELEM_HEADER_BYTE1;
    s_full_frame.header[1] = TELEM_HEADER_BYTE2;
    Comm_BuildFullFrame(&s_full_frame.load);
    s_full_frame.crc16 = Comm_CalculateCRC16((const uint8_t *)&s_full_frame,
                                              sizeof(TelemetryFrame_t) - 2U);
    return transmit((const uint8_t *)&s_full_frame, sizeof(TelemetryFrame_t));
}

static int32_t send_preset(void)
{
    uint16_t len = build_preset_frame(s_preset_buf, s_telem_mask);
    return transmit(s_preset_buf, len);
}
