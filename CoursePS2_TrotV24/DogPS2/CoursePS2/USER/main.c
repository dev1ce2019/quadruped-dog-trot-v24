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
enum {DRIVE_WALK=0, DRIVE_RUN=1, DRIVE_POSTURE=2};
#define WALK_SPD_MIN  50
#define WALK_SPD_MAX  130
#define WALK_AMP_MIN  50
#define WALK_AMP_MAX  100
#define RUN_SPD_MIN   50
#define RUN_SPD_MAX   160
#define RUN_AMP_MIN   50
#define RUN_AMP_MAX   115
#define JOINT_OFF_MAX 120
static u8 drive_mode = DRIVE_WALK;
static u8 prev_drive_mode = DRIVE_WALK;
static u8 cfg_walk_spd[4] = {100,100,100,100};
static u8 cfg_walk_amp[4] = {100,100,100,100};
static u8 cfg_run_spd[4]  = {115,115,110,110};
static u8 cfg_run_amp[4]  = {100,100,100,100};
static signed char body_height_mm = 0;
static signed char pose_joint_us[12];
static int pose_total_offset(int k){
    return (int)height_us[(int)body_height_mm - HEIGHT_MIN_MM][k] + (int)pose_joint_us[k];
}
enum { CFG_NV_IDLE = 0, CFG_NV_WRITING = 1, CFG_NV_DONE = 2, CFG_NV_FAILED = 3 };
static volatile u8 cfg_nv_state;
#endif
#include "motion.h"
#if ENABLE_WEB_TELEMETRY
#include "cfg_store.h"
#endif
__attribute__((noinline)) static void init_centers(void){
    u8 i;
#if ENABLE_WEB_TELEMETRY
    int sum = 0, out[12];
    for(i = 0; i < 12; i++){
        int v = (int)midpose[i] + pose_total_offset(i) + (int)fine_us[fine_step + FINE_MAX][i] + (int)joint_trim[i];
        out[i] = servo_clamp(i, v);
        sum += out[i];
    }
    if(sum > 19486){
        int excess = sum - 19486;
        for(i = 0; i < 12 && excess > 0; i++){
            int head = out[i] - servo_clamp(i, 0);
            int take = head < excess ? head : excess;
            if(take > 0){ out[i] -= take; excess -= take; }
        }
    }
    for(i = 0; i < 12; i++) next_us[i] = (u16)out[i];
#else
    for(i=0;i<12;i++) next_us[i]=midpose[i]+joint_trim[i];
#endif
}
#if ENABLE_WEB_TELEMETRY
#include "telemetry.h"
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
#endif
    init_centers();
#if ENABLE_WEB_TELEMETRY
    telem_init();
#endif
    TIM1_Int_Init(1999,72);
    for(;;){
        while(seen==frame){
#if ENABLE_WEB_TELEMETRY
            telem_rx_poll();
#endif
        }
        seen=frame;
        if(fault) stop();
        heartbeat=seen;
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
