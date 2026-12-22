#include "chassis_control.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>

#define PULSES_PER_REV      1600.0f
#define GEOM_K()            ((g_lx + g_ly) * 0.5f)
#define VY_SIGN()           ((g_wheel_type == 0U) ? -1.0f : 1.0f)

#define CAN_ID_BASE          0x200U
#define CAN_ID_FB            0x300U
#define CAN_ID_E_STOP        0x400U
#define CAN_ID_SYNC          0x401U
#define ID_VEL_CMD            1U
#define SCREW_MOTOR_ID       4U

#define MST_FAULT            4U

#define FLT_ESTOP            0x01U
#define FLT_DIAG             0x02U
#define FLT_ENC              0x04U
#define FLT_CAN              0x08U
#define FLT_LIMIT            0x10U

#define ERR_ESTOP            0x0021U
#define ERR_COMMLOST         0x0022U
#define ERR_ENCODER          0x0011U
#define ERR_DRVFAULT         0x0023U
#define ERR_LIMIT            0x0024U
#define ERR_NONE             0x0000U

#define STOP_DECEL           0U
#define STOP_ESTOP           1U
#define STOP_FREE            2U

#define ST_IDLE              0U
#define ST_RUN               1U
#define ST_FAULT             2U

#define FRAME_LEN            8U
#define NODE_TIMEOUT_MS      300U
#define FAULT_IGNORE_MS      300U
#define CMD_SLEW_PPS         6000.0f
#define RPM_LIMIT            300.0f
#define MAX_SPEED_MM_S       800.0f

#define WHEEL_R              48.5f
#define WHEEL_LX             273.73f
#define WHEEL_LY             195.0f
#define WHEEL_TYPE           1

static const float WHEEL_COEF[4][3] = {
    {  1.0f, -1.0f, -1.0f },
    {  1.0f,  1.0f, -1.0f },
    {  1.0f, -1.0f,  1.0f },
    {  1.0f,  1.0f,  1.0f }
};

typedef struct {
    int32_t  pos, vel_pps, cur_ma;
    uint8_t  state; uint16_t err; uint8_t fault_bits;
    uint32_t last_rx_ms; uint8_t ever_online;
    int32_t  cmd_pps, out_pps;
} NodeState;

static FDCAN_HandleTypeDef *g_fdcan;
static NodeState g_node[4];
static uint8_t  g_state = ST_IDLE;
static uint16_t g_fault_code = 0U; static int8_t g_fault_motor = -1;
static uint32_t g_fault_ignore_until = 0U;
static float    g_vx = 0.0f, g_vy = 0.0f, g_w = 0.0f;
static float    g_lx = WHEEL_LX, g_ly = WHEEL_LY, g_wheel_r = WHEEL_R;
static uint8_t  g_wheel_type = WHEEL_TYPE;
static float    g_rpm_limit = RPM_LIMIT, g_cmd_slew = CMD_SLEW_PPS;
static uint32_t g_next_sync, g_next_link;
static uint32_t g_can_tx, g_can_rx, g_can_crc_err, g_can_unknown, g_sync_count, g_link_count;

static volatile uint8_t  g_err_fb_flag = 0U;
static volatile uint8_t  g_err_fb_m = 0U;
static volatile uint16_t g_err_fb_code = 0U;
static volatile uint8_t  g_err_fb_bits = 0U;

/* 丝杆电机 (MOTOR_ID=4, 节点4): 位置反馈跟踪 */
static int32_t  g_screw_pos = 0;
static uint32_t g_screw_last_ms = 0U;
static uint8_t  g_screw_online = 0U;

extern void debug_printf(const char *fmt, ...);

static uint32_t due(uint32_t now, uint32_t next) {
    return ((int32_t)(now - next)) >= 0 ? 1U : 0U;
}

static uint32_t node_online_count(void) {
    uint32_t now = HAL_GetTick(), n = 0U;
    for (uint8_t m = 0U; m < 4U; m++)
        if (g_node[m].ever_online && ((now - g_node[m].last_rx_ms) < NODE_TIMEOUT_MS)) n++;
    return n;
}

static void send_can(uint32_t id, const uint8_t *d8) {
    FDCAN_TxHeaderTypeDef tx = {0};
    uint8_t d[FRAME_LEN]; memcpy(d, d8, FRAME_LEN);
    tx.Identifier = id; tx.IdType = FDCAN_STANDARD_ID; tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8; tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF; tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS; tx.MessageMarker = 0U;
    if (HAL_FDCAN_AddMessageToTxFifoQ(g_fdcan, &tx, d) == HAL_OK) g_can_tx++;
}

/* 扩展帧发送 (X28S 用): IdType=EXTENDED, DLC 可变 (1~8 字节) */
static void send_can_ext(uint32_t id, const uint8_t *d8, uint8_t len) {
    FDCAN_TxHeaderTypeDef tx = {0};
    uint8_t d[FRAME_LEN] = {0};
    if (len > FRAME_LEN) len = FRAME_LEN;
    memcpy(d, d8, len);
    tx.Identifier = id; tx.IdType = FDCAN_EXTENDED_ID; tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = len; tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF; tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS; tx.MessageMarker = 0U;
    if (HAL_FDCAN_AddMessageToTxFifoQ(g_fdcan, &tx, d) == HAL_OK) g_can_tx++;
}

static uint8_t crc8_calc(const uint8_t *data, uint32_t len) {
    /* N32 协议: 多项式 0x07, 输入字节 LSB 先行 (非标准, 勿改成常规 MSB 先行) */
    uint8_t crc = 0x00U;
    for (uint32_t i = 0U; i < len; i++) {
        uint8_t cur = data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (((crc >> 7) ^ (cur & 0x01U)) != 0U)
                  ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
            cur >>= 1;
        }
    }
    return crc;
}

static void frame_finalize(const uint8_t *payload, uint32_t len, uint8_t *out8) {
    for (uint32_t i = 0U; i < 7U; i++) out8[i] = (i < len) ? payload[i] : 0x00U;
    out8[7] = crc8_calc(out8, 7U);
}

static uint8_t frame_check(const uint8_t *d) { return crc8_calc(d, 7U) == d[7] ? 1U : 0U; }

static void put_i32(uint8_t *p, int32_t v)  { memcpy(p, &v, 4); }
static void put_i16(uint8_t *p, int16_t v)  { memcpy(p, &v, 2); }
static void put_u16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static int32_t  get_i32(const uint8_t *p) { int32_t v;  memcpy(&v, p, 4); return v; }
static int16_t  get_i16(const uint8_t *p) { int16_t v;  memcpy(&v, p, 2); return v; }
static uint16_t get_u16(const uint8_t *p) { uint16_t v;  memcpy(&v, p, 2); return v; }

/* ---- CAN send ---- */
static void send_vel_cmd(uint8_t m, int32_t pps) {
    uint8_t p[7]={0}, f[8]; put_i32(p,(int32_t)pps); put_u16(p+4,(uint16_t)(HAL_GetTick()&0xFFFFU));
    frame_finalize(p,7U,f); send_can(CAN_ID_BASE+(uint32_t)m*16U+ID_VEL_CMD,f);
}
static void send_stop(uint8_t m, uint8_t mode) {
    uint8_t p[7]={0}, f[8]; p[0]=mode; put_u16(p+1,(uint16_t)(HAL_GetTick()&0xFFFFU));
    frame_finalize(p,3U,f); send_can(CAN_ID_BASE+(uint32_t)m*16U+3U,f);
}
static void send_e_stop(uint8_t clear) {
    uint8_t p[7]={0}, f[8]; p[0]=(clear!=0U)?0x00U:0x01U; frame_finalize(p,1U,f); send_can(CAN_ID_E_STOP,f);
}
static void send_sync(void) {
    uint8_t p[7]={0}, f[8]; put_u32(p,HAL_GetTick()); put_u16(p+4,(uint16_t)SYNC_PERIOD_MS); frame_finalize(p,6U,f); send_can(CAN_ID_SYNC,f); g_sync_count++;
}
static void send_stop_all(uint8_t mode) { for(uint8_t m=0U;m<4U;m++)send_stop(m,mode); }

/* ---- Extended command frames (POS/TORQUE/LIN/PARAM per CAN protocol) ---- */
static void send_pos_cmd(uint8_t m, int32_t pos, uint16_t max_pps) {
    uint8_t p[7]={0}, f[8];
    put_i32(p,pos); put_u16(p+4,max_pps); p[6]=(uint8_t)(HAL_GetTick()&0xFFU);
    frame_finalize(p,7U,f); send_can(CAN_ID_BASE+(uint32_t)m*16U+0U,f);
}
static void send_torque_cmd(uint8_t m, int16_t torque_milli, uint16_t kp, uint16_t kd) {
    uint8_t p[7]={0}, f[8];
    put_i16(p,torque_milli); put_u16(p+2,kp); put_u16(p+4,kd); p[6]=(uint8_t)(HAL_GetTick()&0xFFU);
    frame_finalize(p,7U,f); send_can(CAN_ID_BASE+(uint32_t)m*16U+2U,f);
}
static void send_lin_cmd(uint8_t m, int16_t mm_s, uint16_t max_rpm) {
    uint8_t p[7]={0}, f[8];
    put_i16(p,mm_s); put_u16(p+2,(uint16_t)(HAL_GetTick()&0xFFFFU)); put_u16(p+4,max_rpm);
    frame_finalize(p,6U,f); send_can(CAN_ID_BASE+(uint32_t)m*16U+5U,f);
}
static void send_param(uint8_t m, uint8_t op, uint8_t idx, float value) {
    uint8_t p[7]={0}, f[8];
    p[0]=op; p[1]=idx; p[2]=((((uint8_t*)&value)[0])); p[3]=((((uint8_t*)&value)[1]));
    p[4]=((((uint8_t*)&value)[2])); p[5]=((((uint8_t*)&value)[3]));
    frame_finalize(p,6U,f); send_can(CAN_ID_BASE+0x300U+(uint32_t)m*16U,f);
}

/* ---- Extended Public API ---- */
void chassis_set_position(uint8_t m, int32_t pos, uint16_t max_pps) {
    if(m>=4U)return; if(g_state==ST_FAULT)return;
    if(g_state==ST_IDLE && node_online_count()>=1U) g_state=ST_RUN;
    send_pos_cmd(m,pos,max_pps);
}
void chassis_set_torque(uint8_t m, int16_t torque_milli, uint16_t kp, uint16_t kd) {
    if(m>=4U)return; if(g_state==ST_FAULT)return;
    send_torque_cmd(m,torque_milli,kp,kd);
}
void chassis_set_lin_speed(uint8_t m, int16_t mm_s, uint16_t max_rpm) {
    if(m>=4U)return; if(g_state==ST_FAULT)return;
    if(g_state==ST_IDLE && node_online_count()>=1U) g_state=ST_RUN;
    send_lin_cmd(m,mm_s,max_rpm);
}
void chassis_param_read(uint8_t m, uint8_t idx) {
    if(m>=4U) return; if(idx>13U) return;
    send_param(m,0U,idx,0.0f);
}
void chassis_param_write(uint8_t m, uint8_t idx, float value, int persist) {
    if(m>=4U) return; if(idx>13U) return;
    send_param(m,persist?2U:1U,idx,value);
}

/* ---- Mecanum ---- */
static float mm_s_to_pps(float mm_s) {
    if (g_wheel_r <= 0.0f) return 0.0f;
    return mm_s * PULSES_PER_REV / (6.283185307f * g_wheel_r);
}
static float pps_to_mm_s(float pps) {
    return pps * 6.283185307f * g_wheel_r / PULSES_PER_REV;
}
__attribute__((section(".itcm"))) static void mecanum_inverse_pps(float vx, float vy, float w, float rpm_limit, float *out) {
    float k = GEOM_K(), vy2 = VY_SIGN() * vy, base = PULSES_PER_REV / (6.283185307f * g_wheel_r);
    for (uint8_t m=0U;m<4U;m++)
        out[m] = (WHEEL_COEF[m][0]*vx + WHEEL_COEF[m][1]*vy2 + WHEEL_COEF[m][2]*k*w) * base;
    if (rpm_limit <= 0.0f) return;
    float lim = rpm_limit * PULSES_PER_REV / 60.0f, peak = 0.0f;
    for (uint8_t m=0U;m<4U;m++) { float a=fabsf(out[m]); if(a>peak)peak=a; }
    if (peak <= lim || peak <= 0.0f) return;
    float scale = lim / peak;
    for (uint8_t m=0U;m<4U;m++) out[m] *= scale;
}

/* ---- Safety ---- */
static void latch_fault(uint16_t err, int8_t motor) {
    if (g_state != ST_FAULT) {
        debug_printf("[FAULT] latch err=0x%04X M%d\r\n", (unsigned)err, (int)motor);
    }
    g_state = ST_FAULT; g_fault_code = err; g_fault_motor = motor;
    g_vx=0.0f; g_vy=0.0f; g_w=0.0f;
    for(uint8_t m=0U;m<4U;m++){g_node[m].cmd_pps=0;g_node[m].out_pps=0;}
}

static void node_check(void) {
    uint32_t now = HAL_GetTick();
    uint8_t ignore = (now < g_fault_ignore_until) ? 1U : 0U;
    for (uint8_t m=0U;m<4U;m++) {
        NodeState *n = &g_node[m];
        if (!n->ever_online) continue;
        if ((now - n->last_rx_ms) > NODE_TIMEOUT_MS) {
            if (g_state == ST_RUN) {
                debug_printf("[FAULT] M%u lost %ums\r\n", (unsigned)m, (unsigned)(now-n->last_rx_ms));
                latch_fault(ERR_COMMLOST, (int8_t)m); send_stop_all(STOP_FREE); return;
            }
            continue;
        }
        if (ignore) continue;
        if (n->err || n->fault_bits) {
            uint16_t e;
            if (n->err==ERR_ESTOP || (n->fault_bits&FLT_ESTOP)) { e=ERR_ESTOP; }
            else if (n->err==ERR_LIMIT || (n->fault_bits&FLT_LIMIT)) { e=ERR_LIMIT; }
            else if (n->err==ERR_ENCODER || (n->fault_bits&FLT_ENC)) { e=ERR_ENCODER; }
            else if (n->err==ERR_COMMLOST || (n->fault_bits&FLT_CAN)) { e=ERR_COMMLOST; }
            else { e=ERR_DRVFAULT; }
            debug_printf("[FAULT] M%u err=0x%04X\r\n", (unsigned)m, (unsigned)n->err);
            latch_fault(e, (int8_t)m); send_stop_all(STOP_FREE); return;
        }
    }
}

static void output_link(void) {
    if (g_state != ST_RUN || node_online_count() < 1U) return;
    float target[4]={0}; uint8_t runaway = (g_vx==0.0f&&g_vy==0.0f&&g_w==0.0f)?1U:0U;
    if (!runaway) mecanum_inverse_pps(g_vx,g_vy,g_w,g_rpm_limit,target);
    float dt = (float)20U / 1000.0f, step = g_cmd_slew * dt;
    for(uint8_t m=0U;m<4U;m++){
        NodeState *n=&g_node[m]; n->cmd_pps=(int32_t)target[m];
        float dv=(float)(n->cmd_pps-n->out_pps);
        n->out_pps+=(int32_t)(fabsf(dv)<=step?dv:(dv>0.0f?step:-step));
        send_vel_cmd(m,n->out_pps);
    }
    g_link_count++;
    if (runaway) { send_stop_all(STOP_DECEL); g_state=ST_IDLE; debug_printf("[SM] zero cmd -> IDLE\r\n"); }
}

/* ---- CAN receive callback ---- */
static void on_fb_frame(uint32_t id, const uint8_t *d) {
    uint32_t off = id - CAN_ID_FB; uint8_t m = (uint8_t)(off/16U), sub=(uint8_t)(off%16U);
    if (m>=4U){g_can_unknown++;return;} if(!frame_check(d)){g_can_crc_err++;return;}
    NodeState *n=&g_node[m]; uint32_t now=HAL_GetTick();
    n->last_rx_ms=now; n->ever_online=1U; uint8_t ign=(now<g_fault_ignore_until)?1U:0U;
    if(sub==0U){n->pos=get_i32(d);n->vel_pps=get_i16(d+4);}
    else if(sub==1U){n->state=d[0];n->err=get_u16(d+4);if(ign)n->err=0U;}
    else if(sub==2U){n->err=get_u16(d);n->fault_bits=d[6];if(ign){n->err=0U;n->fault_bits=0U;}
        else{g_err_fb_m=m;g_err_fb_code=n->err;g_err_fb_bits=n->fault_bits;g_err_fb_flag=1U;}}
    else{g_can_unknown++;}
}

void chassis_on_can_rx(uint32_t id, const uint8_t *d) {
    g_can_rx++;
    if(id>=CAN_ID_FB && id<(CAN_ID_FB+0x100U)) {
        uint32_t off = id - CAN_ID_FB;
        uint8_t m = (uint8_t)(off/16U), sub = (uint8_t)(off%16U);
        if (m == SCREW_MOTOR_ID && sub == 0U) {   /* 丝杆 POS_FB 0x340 */
            if (frame_check(d)) {
                g_screw_pos = get_i32(d);
                g_screw_last_ms = HAL_GetTick();
                g_screw_online = 1U;
            }
            return;
        }
        on_fb_frame(id, d);
    }
    else g_can_unknown++;
}

/* ---- Public API ---- */
void chassis_set_velocity(float vx, float vy, float w) {
    if(g_state==ST_FAULT)return;
    if(vx> MAX_SPEED_MM_S)vx= MAX_SPEED_MM_S; if(vx<-MAX_SPEED_MM_S)vx=-MAX_SPEED_MM_S;
    if(vy> MAX_SPEED_MM_S)vy= MAX_SPEED_MM_S; if(vy<-MAX_SPEED_MM_S)vy=-MAX_SPEED_MM_S;
    if(w >3.0f)w=3.0f; if(w<-3.0f)w=-3.0f;
    g_vx=vx;g_vy=vy;g_w=w;
    if(g_state==ST_IDLE && node_online_count()>=1U) g_state=ST_RUN;
}

void chassis_stop(void) {
    g_vx=0.0f;g_vy=0.0f;g_w=0.0f;
    if(g_state==ST_RUN){send_stop_all(STOP_DECEL);g_state=ST_IDLE;}
}

void chassis_estop(const char *why) {
    send_e_stop(0U); send_stop_all(STOP_FREE);
    g_vx=0.0f;g_vy=0.0f;g_w=0.0f;
    debug_printf("[ESTOP] %s\r\n", why);
    latch_fault(ERR_ESTOP, -1);
}

void chassis_clear_fault(void) {
    send_e_stop(1U);
    g_state=ST_IDLE;g_fault_code=0U;g_fault_motor=-1;
    g_fault_ignore_until=HAL_GetTick()+FAULT_IGNORE_MS;
    g_vx=0.0f;g_vy=0.0f;g_w=0.0f;
    for(uint8_t m=0U;m<4U;m++){g_node[m].cmd_pps=0;g_node[m].out_pps=0;g_node[m].err=0U;g_node[m].fault_bits=0U;}
    debug_printf("[SM] fault cleared -> IDLE\r\n");
}

void chassis_reset_ekf(void) { g_vx=0.0f;g_vy=0.0f;g_w=0.0f; }

int chassis_is_fault(void) { return g_state==ST_FAULT; }
int chassis_is_running(void) { return g_state==ST_RUN; }
float chassis_get_vx(void) { return g_vx; }
float chassis_get_vy(void) { return g_vy; }

int chassis_get_wheel_pps(int32_t *pps) {
    int online = 0;
    uint32_t now = HAL_GetTick();
    for (uint8_t m = 0U; m < 4U; m++) {
        if (g_node[m].ever_online && ((now - g_node[m].last_rx_ms) < NODE_TIMEOUT_MS)) {
            pps[m] = g_node[m].vel_pps;
            online++;
        } else {
            pps[m] = 0;
        }
    }
    return online;
}

__attribute__((section(".itcm"))) void chassis_mecanum_forward(const int32_t *pps, float *vx, float *vy, float *wz) {
    float w[4];
    for (uint8_t m = 0U; m < 4U; m++)
        w[m] = pps_to_mm_s((float)pps[m]);

    *vx = (w[0] + w[1] + w[2] + w[3]) * 0.25f;
    *vy = (w[0]*WHEEL_COEF[0][1] + w[1]*WHEEL_COEF[1][1]
         + w[2]*WHEEL_COEF[2][1] + w[3]*WHEEL_COEF[3][1]) * 0.25f / VY_SIGN();
    float k = GEOM_K();
    *wz = (w[0]*WHEEL_COEF[0][2] + w[1]*WHEEL_COEF[1][2]
        + w[2]*WHEEL_COEF[2][2] + w[3]*WHEEL_COEF[3][2]) * 0.25f;
    if (k > 1e-6f) *wz /= k;
    *vx *= 0.001f;  /* mm/s → m/s */
    *vy *= 0.001f;
}

/* ---- 丝杆电机 (MOTOR_ID=4, 节点4, N32 协议同麦轮板) ---- */
void chassis_screw_pos(int32_t pos, uint16_t max_pps) {
    send_pos_cmd(SCREW_MOTOR_ID, pos, max_pps);
}

int chassis_screw_get_pos(int32_t *pos) {
    if (pos) *pos = g_screw_pos;
    return (g_screw_online && ((HAL_GetTick() - g_screw_last_ms) < NODE_TIMEOUT_MS)) ? 1 : 0;
}

/* ---- X28S 伸缩电机 (ZDT 闭环步进, 扩展帧 + 固定 0x6B 校验) ----
 * 帧 ID = (Addr << 8) | Packet; 数据 = [功能码][字段...][0x6B];
 * 多字节字段大端序 (与 N32 小端序相反); 默认 Emm 固件。 */
#define X28S_ADDR          6U

static void x28s_packet(uint8_t packet, const uint8_t *data, uint8_t len) {
    send_can_ext(((uint32_t)X28S_ADDR << 8U) | packet, data, len);
}

void x28s_enable(uint8_t enable) {
    uint8_t d[5] = { 0xF3, 0xAB, enable ? 0x01U : 0x00U, 0x00U, 0x6B };
    x28s_packet(0U, d, 5U);
}

void x28s_stop(void) {
    uint8_t d[4] = { 0xFE, 0x98, 0x00U, 0x6B };
    x28s_packet(0U, d, 4U);
}

/* 位置模式 (Emm): FD [方向] [速度RPM] [加速度] [脉冲int32] [运动模式] [同步] 6B
 * 12 字节数据 → 拆 2 包 (8+4), 大端序, mode=02 相对当前 */
void x28s_position(uint8_t dir, uint16_t speed_rpm, int32_t pulses) {
    uint8_t d[12];
    uint32_t p = (uint32_t)pulses;
    d[0]  = 0xFD;
    d[1]  = dir;
    d[2]  = (uint8_t)(speed_rpm >> 8);
    d[3]  = (uint8_t)(speed_rpm & 0xFFU);
    d[4]  = 0x00U;
    d[5]  = (uint8_t)(p >> 24);
    d[6]  = (uint8_t)(p >> 16);
    d[7]  = (uint8_t)(p >> 8);
    d[8]  = (uint8_t)(p & 0xFFU);
    d[9]  = 0x02U;
    d[10] = 0x00U;
    d[11] = 0x6B;
    x28s_packet(0U, d, 8U);
    x28s_packet(1U, d + 8, 4U);
}

/* ---- Periodic ---- */
static void can_diag(void) {
    uint32_t psr=READ_REG(g_fdcan->Instance->PSR), ecr=READ_REG(g_fdcan->Instance->ECR);
    uint32_t lec=(psr&FDCAN_PSR_LEC)>>FDCAN_PSR_LEC_Pos;
    uint32_t tec=(ecr&FDCAN_ECR_TEC)>>FDCAN_ECR_TEC_Pos;
    uint32_t rec=(ecr&FDCAN_ECR_REC)>>FDCAN_ECR_REC_Pos;
    if(lec!=0U||tec!=0U||rec!=0U)
        debug_printf("[CAN] DIAG LEC=%lu TEC=%lu REC=%lu\r\n",(unsigned long)lec,(unsigned long)tec,(unsigned long)rec);
}

__attribute__((section(".itcm"))) void chassis_control_update(void) {
    uint32_t now = HAL_GetTick();
    if(g_err_fb_flag){g_err_fb_flag=0U;
        debug_printf("[CAN] ERR M%u code=0x%04X bits=0x%02X\r\n",
            (unsigned)g_err_fb_m,(unsigned)g_err_fb_code,(unsigned)g_err_fb_bits);}
    can_diag();
    if(due(now,g_next_sync)){g_next_sync+=SYNC_PERIOD_MS;if(due(now,g_next_sync))g_next_sync=now+SYNC_PERIOD_MS;send_sync();}
    node_check();
    if(due(now,g_next_link)){g_next_link+=LINK_PERIOD_MS;if(due(now,g_next_link))g_next_link=now+LINK_PERIOD_MS;output_link();}
}

/* ---- CAN bit timing: compute NBTP params for exact 1Mbps ---- */
static int fdcan_calc_timing(uint32_t fclk, uint32_t baud, uint32_t *presc, uint32_t *tseg1, uint32_t *tseg2, uint32_t *sjw) {
    uint32_t total_clk = fclk / baud;
    static const uint32_t tq_tab[] = {8U,10U,16U,20U,12U,5U,25U,4U,6U,9U};
    uint32_t best_brp=1U,best_t1=5U,best_t2=1U,best_sjw=1U,best_bps=0U; float best_sp=0.0f;
    for(uint32_t i=0U;i<sizeof(tq_tab)/sizeof(tq_tab[0]);i++){
        uint32_t tq=tq_tab[i]; if(tq<4U||(total_clk%tq)!=0U)continue;
        uint32_t brp=total_clk/tq; if(brp==0U||brp>512U)continue;
        uint32_t want=(tq*6U)/8U; if(want==0U)want=1U; if(want>tq-2U)want=tq-2U;
        uint32_t t1=want,t2=tq-1U-want; if(t2<1U||t2>t1)continue;
        uint32_t s=t2; if(s<1U)s=1U;
        uint32_t bps=baud>0U?fclk/(brp*tq):0U; float sp=(float)(1U+t1)/(float)tq;
        if(bps>best_bps||(bps==best_bps&&fabsf(sp-0.75f)<fabsf(best_sp-0.75f))){
            best_bps=bps;best_brp=brp;best_t1=t1;best_t2=t2;best_sjw=s;best_sp=sp;
        }
    }
    *presc=best_brp; *tseg1=best_t1; *tseg2=best_t2; *sjw=best_sjw;
    if(best_bps==baud){debug_printf("[CAN] bit timing Presc=%u TSeg1=%u TSeg2=%u SJW=%u SP=%d.%d%%\r\n",
        (unsigned)best_brp,(unsigned)best_t1,(unsigned)best_t2,(unsigned)best_sjw,(int)(best_sp*100.0f),(int)(best_sp*1000.0f)%10);return 0;}
    debug_printf("[CAN] !! no exact match, closest=%lu SP=%d.%d%%\r\n",
        (unsigned long)best_bps,(int)(best_sp*100.0f),(int)(best_sp*1000.0f)%10);
    return (best_bps!=baud)?-1:0;
}

/* ---- MSP / CAN init ---- */
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *hfdcan) {
    if(hfdcan->Instance!=FDCAN2)return;
    __HAL_RCC_FDCAN_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g={0}; g.Pin=GPIO_PIN_12|GPIO_PIN_13; g.Mode=GPIO_MODE_AF_PP;
    g.Pull=GPIO_NOPULL; g.Speed=GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate=GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOB,&g);
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn,2U,0U); HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
}

void chassis_control_init(FDCAN_HandleTypeDef *hfdcan) {
    g_fdcan=hfdcan;

    uint32_t fclk=HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    if(fclk==0U){fclk=192000000U;debug_printf("[CAN] FDCAN clock fallback to %lu Hz\r\n",(unsigned long)fclk);}
    else debug_printf("[CAN] FDCAN2 kernel clock = %lu Hz\r\n",(unsigned long)fclk);

    uint32_t presc=8U,tseg1=6U,tseg2=1U,sjw=1U;
    fdcan_calc_timing(fclk,1000000U,&presc,&tseg1,&tseg2,&sjw);

    hfdcan->Instance=FDCAN2;
    hfdcan->Init.FrameFormat=FDCAN_FRAME_CLASSIC;
    hfdcan->Init.Mode=FDCAN_MODE_NORMAL; hfdcan->Init.AutoRetransmission=ENABLE;
    hfdcan->Init.TransmitPause=DISABLE; hfdcan->Init.ProtocolException=DISABLE;
    hfdcan->Init.NominalPrescaler=presc; hfdcan->Init.NominalSyncJumpWidth=sjw;
    hfdcan->Init.NominalTimeSeg1=tseg1; hfdcan->Init.NominalTimeSeg2=tseg2;
    hfdcan->Init.DataPrescaler=presc; hfdcan->Init.DataSyncJumpWidth=sjw;
    hfdcan->Init.DataTimeSeg1=tseg1; hfdcan->Init.DataTimeSeg2=tseg2;
    hfdcan->Init.StdFiltersNbr=1U; hfdcan->Init.ExtFiltersNbr=1U;
    hfdcan->Init.TxFifoQueueMode=FDCAN_TX_FIFO_OPERATION;
    hfdcan->Init.TxFifoQueueElmtsNbr=8U; hfdcan->Init.TxElmtSize=FDCAN_DATA_BYTES_8;
    hfdcan->Init.TxBuffersNbr=0U; hfdcan->Init.TxEventsNbr=0U;
    hfdcan->Init.RxFifo0ElmtsNbr=8U; hfdcan->Init.RxFifo0ElmtSize=FDCAN_DATA_BYTES_8;
    hfdcan->Init.RxFifo1ElmtsNbr=0U; hfdcan->Init.RxBuffersNbr=0U;
    hfdcan->Init.MessageRAMOffset=0U;
    if(HAL_FDCAN_Init(hfdcan)!=HAL_OK){debug_printf("[CAN] HAL_FDCAN_Init FAIL\r\n");return;}

    HAL_FDCAN_ConfigGlobalFilter(hfdcan,FDCAN_ACCEPT_IN_RX_FIFO0,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
    FDCAN_FilterTypeDef flt={0}; flt.IdType=FDCAN_STANDARD_ID; flt.FilterIndex=0U;
    flt.FilterType=FDCAN_FILTER_RANGE; flt.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1=0x000U; flt.FilterID2=0x7FFU;
    HAL_FDCAN_ConfigFilter(hfdcan,&flt);
    /* 扩展帧全收: X28S 反馈 (ID=(Addr<<8)|Packet), 之前被 NonMatchingExt=REJECT 丢弃 */
    flt.IdType=FDCAN_EXTENDED_ID; flt.FilterIndex=1U;
    flt.FilterType=FDCAN_FILTER_RANGE; flt.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1=0x00000000U; flt.FilterID2=0x1FFFFFFFU;
    HAL_FDCAN_ConfigFilter(hfdcan,&flt);
    HAL_FDCAN_ActivateNotification(hfdcan,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0U);
    if(HAL_FDCAN_Start(hfdcan)!=HAL_OK){debug_printf("[CAN] HAL_FDCAN_Start FAIL\r\n");return;}
    debug_printf("[CAN] FDCAN2 1Mbps init OK\r\n");

    /* Startup: per N32 spec, clear any latched faults before normal operation */
    send_e_stop(1U); HAL_Delay(100);
    debug_printf("[CAN] E_STOP clear sent\r\n");
}

void FDCAN2_IT0_IRQHandler(void) {
    HAL_FDCAN_IRQHandler(g_fdcan);
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    FDCAN_RxHeaderTypeDef rx; uint8_t d[8];
    if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&rx,d)==HAL_OK)
        chassis_on_can_rx(rx.Identifier,d);
}