/**
* @par Copyright (C): 2010-2019, Shenzhen Yahboom Tech
* @file         bsp_timer.h	
* @author       
* @version      V1.0
* @date         
* @brief        定时器
* @details      
* @par History  见如下说明
*                 
* version:		
*/

#include "AllHeader.h"



/**
* Function       TIM1_Int_Init
* @author        
* @date             
* @brief         定时器1初始化接口
* @param[in]     arr：自动重装值。psc：时钟预分频数
* @param[out]    void
* @retval        void
* @par History   这里时钟选择为APB1的2倍，而APB1为36M
*/
void TIM1_Int_Init(u16 arr,u16 psc)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE); //时钟使能
	
	//定时器TIM1初始化
	TIM_TimeBaseStructure.TIM_Period = arr; //设置在下一个更新事件装入活动的自动重装载寄存器周期的值	
	TIM_TimeBaseStructure.TIM_Prescaler = (psc-1); //设置用来作为TIMx时钟频率除数的预分频值
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; //设置时钟分割:TDTS = Tck_tim   //36Mhz
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  //TIM向上计数模式
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;    //重复计数关闭
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure); //根据指定的参数初始化TIMx的时间基数单位
 
	TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE ); //使能指定的TIM1中断,允许更新中断

	//中断优先级NVIC设置
	NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;  //TIM1中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;  //先占优先级0级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;  //从优先级3级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //IRQ通道被使能
	NVIC_Init(&NVIC_InitStructure);  //初始化NVIC寄存器


	TIM_Cmd(TIM1, ENABLE);
}

#include "limits_pwm.h"
#include "telemetry_cfg.h"
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma push
#pragma O2
#pragma Ospace
#endif
#if ENABLE_WEB_TELEMETRY
volatile u16 dyn_low[12]  = {1271,1294,1411,1301,1493,1205,1414,1395,1267,1461,1379,1284};
volatile u16 dyn_high[12] = {1643,1618,1826,1673,1817,1621,1774,1696,1689,1796,1698,1765};
#endif
extern void calibration_gap(void);
int servo_clamp(int k,int pulse){
#if ENABLE_WEB_TELEMETRY
    if(pulse<(int)dyn_low[k])return (int)dyn_low[k];
    if(pulse>(int)dyn_high[k])return (int)dyn_high[k];
#else
    if(pulse<low_us[k])return low_us[k];
    if(pulse>high_us[k])return high_us[k];
#endif
    return pulse;
}
#define PIN(n) {Servo_J##n##_PORT,Servo_J##n##_PIN}
static const struct {GPIO_TypeDef *port; u16 pin;} motor[12]={
    PIN(1),PIN(5),PIN(9), PIN(6),PIN(10),PIN(2),
    PIN(13),PIN(17),PIN(21), PIN(18),PIN(22),PIN(14)
};
volatile u16 next_us[12],mask;
volatile u32 frame;
volatile u8 fault;
void TIM1_UP_IRQHandler(void)
{
#if ENABLE_WEB_TELEMETRY
    static u8 grp=4, rem=0;
    static u16 active,us[12],total,t_cur=0;
    static u32 last;
    extern volatile u32 heartbeat;
    u8 i, base;
    u16 nxt;
    TIM1->SR=(u16)~TIM_IT_Update;
    if(fault){
        for(i=0;i<12;i++) motor[i].port->BRR=motor[i].pin;
        TIM1->ARR=1999u;
        grp=4; rem=0; t_cur=0;
        frame++;
        return;
    }
    if(grp<4u && t_cur>0u && t_cur<3000u){
        base=(u8)(grp*3u);
        nxt=3000u;
        for(i=0;i<3u;i++){
            if(rem & (1u<<i)){
                u16 w=us[base+i];
                if(w<=t_cur+4u){
                    motor[base+i].port->BRR=motor[base+i].pin;
                    rem&=(u8)~(1u<<i);
                }else if(w<nxt){
                    nxt=w;
                }
            }
        }
        if(!rem){
            TIM1->ARR=(u16)(3000u-t_cur-1u);
            t_cur=3000u;
        }else{
            TIM1->ARR=(u16)(nxt-t_cur-1u);
            t_cur=nxt;
        }
        return;
    }
    if(grp<4u && t_cur>=3000u){
        t_cur=0;
        grp++;
    }
    if(grp<4u){
        base=(u8)(grp*3u);
        rem=0;
        nxt=3000u;
        for(i=0;i<3u;i++){
            if(active & (1u<<(base+i))){
                u16 w=us[base+i];
                motor[base+i].port->BSRR=motor[base+i].pin;
                rem|=(u8)(1u<<i);
                if(w<nxt) nxt=w;
            }
        }
        if(!rem){
            TIM1->ARR=2999u;
            t_cur=3000u;
        }else{
            TIM1->ARR=(u16)(nxt-1u);
            t_cur=nxt;
        }
        return;
    }
    /* Frame latch: 4 banks x 3000 us + 8000 us quiet gap = 20000 us (50.000 Hz) */
    if(frame-last>3u) fault=1;
    last=heartbeat;
    total=0;
    for(i=0;i<12u;i++){
        us[i]=next_us[i];
        if(us[i]<600u || us[i]>2400u || us[i]<dyn_low[i] || us[i]>dyn_high[i]) fault=1;
        total=(u16)(total+us[i]);
    }
    if(fault){
        for(i=0;i<12u;i++) motor[i].port->BRR=motor[i].pin;
        TIM1->ARR=1999u;
        grp=4; rem=0; t_cur=0;
        frame++;
        return;
    }
    active=mask & 0x0FFFu;
    TIM1->ARR=7999u;
    grp=0; rem=0; t_cur=0;
    frame++;
    calibration_gap();
#else
    static u8 slot=12;
    static u16 active,us[12],total;
    static u32 last;
    extern volatile u32 heartbeat;
    u8 i;
    TIM1->SR=(u16)~TIM_IT_Update;
    if(slot) motor[slot-1].port->BRR=motor[slot-1].pin;
    if(slot==12){
        if(frame-last>3) fault=1;
        last=heartbeat;
        total=0;
        for(i=0;i<12;i++){
            us[i]=next_us[i];
            if(us[i]<low_us[i] || us[i]>high_us[i])fault=1;
            total+=us[i];
        }
        if(total>19500) fault=1;
        active=mask & 0x0FFFu; /* M01 through M12. */
        TIM1->ARR=fault?1999:19999-total;
        slot=0;
        frame++;
        if(!fault)calibration_gap();
    }else{
        if(!fault && (active & (1u<<slot)))
            motor[slot].port->BSRR=motor[slot].pin;
        TIM1->ARR=fault?1499:us[slot]-1;
        slot++;
    }
#endif
}

#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma pop
#endif
