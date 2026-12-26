#include "AllHeader.h"
#include "center.h"
#include "telemetry_cfg.h"
/* Bench only. External regulated, current-limited supply and physical cutoff required. */
extern volatile u16 next_us[12],mask;
extern volatile u32 frame;
extern volatile u8 fault;
volatile u32 heartbeat;
u8 grop;
float version=1.1f;
#include "stance.h"
#include "cal_store.h"
#if ENABLE_WEB_TELEMETRY
#include "height_table.h"
extern volatile u16 dyn_low[12], dyn_high[12];
static const u16 v24_low_us[12]  = {1271,1294,1411,1301,1493,1205,1414,1395,1267,1461,1379,1284};
static const u16 v24_high_us[12] = {1643,1618,1826,1673,1817,1621,1774,1696,1689,1796,1698,1765};
enum {DRIVE_WALK=0, DRIVE_RUN=1, DRIVE_POSTURE=2};
enum {GAIT_ENGINE_1=0, GAIT_ENGINE_2=1};
#define WALK_SPD_MIN  50
#define WALK_SPD_MAX  130
#define WALK_AMP_MIN  50
#define WALK_AMP_MAX  100
#define RUN_SPD_MIN   50
#define RUN_SPD_MAX   160
#define RUN_AMP_MIN   50
#define RUN_AMP_MAX   115
#define JOINT_OFF_MAX 120
static u8 gait_engine = GAIT_ENGINE_1;
static u8 zero_cal_mode = 0;
static u8 zero_custom = 0;
static u16 zero_us[12] = {1500,1399,1557,1444,1712,1475,1611,1501,1473,1611,1580,1533};
static u16 zero_cal_us[12] = {1500,1500,1500,1500,1500,1500,1500,1500,1500,1500,1500,1500};
static u8 drive_mode = DRIVE_WALK;
static u8 prev_drive_mode = DRIVE_WALK;
static u8 cfg_walk_spd[4] = {100,100,100,100};
static u8 cfg_walk_amp[4] = {100,100,100,100};
static u8 cfg_run_spd[4]  = {115,115,110,110};
static u8 cfg_run_amp[4]  = {100,100,100,100};
static signed char cfg_walk_yaw = 0;
static signed char cfg_walk_fine = 0;
static signed char cfg_run_yaw = 0;
static signed char cfg_run_fine = 0;
static signed char body_height_mm = 0;
static signed char pose_joint_us[12];
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma push
#pragma O2
#pragma Ospace
#endif
static void zero_update_limits(void){
    int k;
    for(k = 0; k < 12; k++){
        if(zero_cal_mode){
            dyn_low[k] = 950;
            dyn_high[k] = 2050;
        }else if(!zero_custom){
            dyn_low[k] = v24_low_us[k];
            dyn_high[k] = v24_high_us[k];
        }else{
            int lo = (int)zero_us[k] + ((int)v24_low_us[k] - (int)midpose[k]);
            int hi = (int)zero_us[k] + ((int)v24_high_us[k] - (int)midpose[k]);
            if(lo < 700) lo = 700;
            if(lo > 1950) lo = 1950;
            if(hi < 1050) hi = 1050;
            if(hi > 2300) hi = 2300;
            if(lo > (int)zero_us[k] - 30) lo = (int)zero_us[k] - 30;
            if(hi < (int)zero_us[k] + 30) hi = (int)zero_us[k] + 30;
            dyn_low[k] = (u16)lo;
            dyn_high[k] = (u16)hi;
        }
    }
}
static int pose_total_offset(int k){
    return height_get((int)body_height_mm, k) + (int)pose_joint_us[k];
}
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma pop
#endif
enum { CFG_NV_IDLE = 0, CFG_NV_WRITING = 1, CFG_NV_DONE = 2, CFG_NV_FAILED = 3 };
static volatile u8 cfg_nv_state;
#include "imu.h"
#include "gait2.h"
#endif
#include "motion.h"
#if ENABLE_WEB_TELEMETRY
#include "cfg_store.h"
#endif
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma push
#pragma O2
#pragma Ospace
#endif
__attribute__((noinline)) static void init_centers(void){
    u8 i;
#if ENABLE_WEB_TELEMETRY
    if(zero_cal_mode){
        for(i = 0; i < 12; i++) next_us[i] = zero_cal_us[i];
        return;
    }
    for(i = 0; i < 12; i++){
        int v = (int)zero_us[i] + pose_total_offset(i) + (int)fine_us[fine_step + FINE_MAX][i] + (int)joint_trim[i];
        next_us[i] = (u16)servo_clamp(i, v);
    }
#else
    for(i=0;i<12;i++) next_us[i]=midpose[i]+joint_trim[i];
#endif
}
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma pop
#endif
#if ENABLE_WEB_TELEMETRY
#include "telemetry.h"
#endif
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma push
#pragma O2
#pragma Ospace
#endif
static void stop(void){
    fault=1; mask=0;
    for(;;){
#if ENABLE_WEB_TELEMETRY
        telem_send_fault_frame();
#endif
        BEEP_ON; delay_ms(60); BEEP_OFF; delay_ms(500);
    }
}
int main(void){
    u32 packet;

    u32 seen=0;

    SystemInit();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init();
    delay_ms(200);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable,ENABLE);
    Servo_GPIO_Init(); PS2_Init(); PS2_SetInit(); delay_ms(1000); init_beep(); BEEP_OFF;
    init_led();
    cal_load();
#if ENABLE_WEB_TELEMETRY
    cfg_load();
    zero_update_limits();
#endif
    init_centers();
#if ENABLE_WEB_TELEMETRY
    telem_init();
    imu_init();
#endif
    TIM1_Int_Init(1999,72);
    for(;;){
        while(seen==frame){
#if ENABLE_WEB_TELEMETRY
            telem_rx_poll();
            imu_poll();
#endif
        }
        seen=frame;
        if(fault) stop();
        heartbeat=seen;
#if ENABLE_WEB_TELEMETRY
        imu_step_50hz();
#endif
        PS2_ClearData();
        PS2_ReadData();
        packet=(u32)Data[1]|((u32)Data[2]<<8)|((u32)Data[3]<<16)|((u32)Data[4]<<24);
#if ENABLE_WEB_TELEMETRY
        packet=telem_override_packet(packet);
#endif
        motion(packet);
#if ENABLE_WEB_TELEMETRY
        telem_step();
#endif
    }
}
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma pop
#endif
