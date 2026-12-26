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
static void stop(void){
    fault=1; mask=0;
    for(;;){ BEEP_ON; delay_ms(60); BEEP_OFF; delay_ms(500); }
}
#include "stance.h"
#include "cal_store.h"
__attribute__((noinline)) static void init_centers(void){
    u8 i;
    for(i=0;i<12;i++) next_us[i]=midpose[i]+joint_trim[i];
}
#include "motion.h"
#if ENABLE_WEB_TELEMETRY
#include "telemetry.h"
#endif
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
