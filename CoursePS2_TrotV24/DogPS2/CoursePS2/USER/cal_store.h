/* V24. Included by main.c only. XYZ in mm; convert to zero trims at stand.
   Max positive pulse contribution covers every gait, yaw and RH fine step.
   A trim clipped to its V23 window cannot add more than max(0, trim). */
#include "cal_xyz.h"
extern int servo_clamp(int k,int pulse);
typedef signed char mm_t;
static mm_t xyz_mm[12],saved_mm[12],joint_trim[12];

static u8 make_trim(const mm_t *v, mm_t *out){
    int leg,k,sum=0;
    mm_t tmp[12];
    for(k=0;k<12;k++) if(v[k]<-CAL_RADIUS || v[k]>CAL_RADIUS)return 0;
    for(leg=0;leg<4;leg++){
        const mm_t *p=cal_xyz[leg][v[3*leg]+CAL_RADIUS][v[3*leg+1]+CAL_RADIUS][v[3*leg+2]+CAL_RADIUS];
        for(k=0;k<3;k++){
            tmp[3*leg+k]=p[k];
            if(p[k]>0)sum+=p[k];
        }
    }
    if(sum>CAL_BUDGET)return 0;
    memcpy(out,tmp,12);
    return 1;
}

/* STM32F103RC. Linker excludes [0x08038000,0x08040000).
   Append only. Never erase or overwrite. Last halfword commits each record.
   Data layout: tag, slot, 12 biased coordinates, CRC16, commit. */
#define NV_FIRST 0x08038000ul
#define NV_COUNT 1024
#define NV_TAG 0x24c1
#define NV_COMMIT 0x5aa5
#define NV_ROW(n) ((volatile u16 *)(NV_FIRST+32ul*(n)))
enum {NV_IDLE,NV_WRITING,NV_DONE,NV_FAILED};
static volatile u8 nv_state,nv_index;
static volatile u16 nv_buf[16],nv_next;
static u16 nv_crc(const volatile u16 *p){
    u16 crc=0xffff;
    int i,j;
    for(i=0;i<14;i++){
        crc^=p[i];
        for(j=0;j<16;j++)crc=(u16)((crc<<1)^((crc&0x8000)?0x1021:0));
    }
    return crc;
}
static u8 nv_empty(const volatile u16 *p){
    int i;
    for(i=0;i<16;i++)if(p[i]!=0xffff)return 0;
    return 1;
}
static u8 nv_valid(int n,mm_t *coord){
    const volatile u16 *p=NV_ROW(n);
    int i;
    if(p[0]!=NV_TAG || p[1]!=n || p[15]!=NV_COMMIT || p[14]!=nv_crc(p))return 0;
    for(i=0;i<12;i++){
        if(p[i+2]>2*CAL_RADIUS)return 0;
        coord[i]=(mm_t)(p[i+2]-CAL_RADIUS);
    }
    return 1;
}
__attribute__((noinline)) static void cal_load(void){
    int i;
    mm_t v[12];
    u16 size=*(volatile u16 *)0x1ffff7e0ul;
    u8 foreign=0;
    nv_next=NV_COUNT;
    if(size!=256 && size!=384 && size!=512)return;
    nv_next=0;
    for(i=0;i<NV_COUNT;i++){
        const volatile u16 *p=NV_ROW(i);
        if(nv_empty(p))continue;
        if(p[0]!=NV_TAG)foreign=1;
        nv_next=(u16)(i+1);
    }
    for(i=nv_next-1;i>=0;i--){
        if(nv_valid(i,v) && make_trim(v,joint_trim)){
            memcpy(xyz_mm,v,12);
            memcpy(saved_mm,v,12);
            break;
        }
    }
    if(foreign)nv_next=NV_COUNT;
}
static void nv_start(void){
    int i;
    if(memcmp(xyz_mm,saved_mm,12)==0){nv_state=NV_DONE;return;}
    if(nv_next>=NV_COUNT || !nv_empty(NV_ROW(nv_next))){nv_state=NV_FAILED;return;}
    nv_buf[0]=NV_TAG;
    nv_buf[1]=nv_next;
    for(i=0;i<12;i++)nv_buf[i+2]=(u16)(xyz_mm[i]+CAL_RADIUS);
    nv_buf[14]=nv_crc(nv_buf);
    nv_buf[15]=NV_COMMIT;
    nv_index=0;
    nv_state=NV_WRITING;
}
/* Called only by TIM1 after the last falling edge. F103xC datasheet:
   70 us max per halfword. Do not program if there is not a clear idle gap. */
#if ENABLE_WEB_TELEMETRY
static void cfg_gap(void);
#endif
void calibration_gap(void){
    volatile u16 *dest;
    u16 value;
    u32 sr;
    if(nv_state!=NV_WRITING){
#if ENABLE_WEB_TELEMETRY
        cfg_gap();
#endif
        return;
    }
    if(nv_index>=16 || nv_next>=NV_COUNT || fault || mask!=4095 ||
       !(RCC->CR&RCC_CR_HSIRDY) || (FLASH->SR&FLASH_SR_BSY) ||
       TIM1->CNT+300u>=TIM1->ARR || (TIM1->SR&TIM_SR_UIF)){
        nv_state=NV_FAILED;
        return;
    }
    dest=NV_ROW(nv_next)+nv_index;
    value=nv_buf[nv_index];
    if(*dest!=0xffff){nv_state=NV_FAILED;return;}
    if(FLASH->CR&FLASH_CR_LOCK){
        FLASH->KEYR=0x45670123u;
        FLASH->KEYR=0xcdef89abu;
    }
    if(FLASH->CR&FLASH_CR_LOCK){nv_state=NV_FAILED;return;}
    FLASH->SR=FLASH_SR_PGERR|FLASH_SR_WRPRTERR|FLASH_SR_EOP;
    FLASH->CR=FLASH_CR_PG;
    *dest=value;
    while(FLASH->SR&FLASH_SR_BSY){}
    sr=FLASH->SR;
    FLASH->CR=FLASH_CR_LOCK;
    if((sr&(FLASH_SR_PGERR|FLASH_SR_WRPRTERR)) || !(sr&FLASH_SR_EOP) || *dest!=value){
        nv_state=NV_FAILED;
        return;
    }
    if(++nv_index==16)nv_state=NV_DONE;
}
