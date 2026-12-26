/* Calibration owns the entire input stream until an explicit exit.
   Neutral release re-arms each action; no key repeat, including after loss. */
#define CAL_TOGGLE 0x0009
#define CAL_SAVE 0x0200
#define CAL_RESET 0x0100
#define CAL_REVERT 0x0101
#define CAL_ZERO_ALL 0x0300
static u8 cal_leg,cal_ready,cal_count,cal_blink,cal_more,cal_gap;
static u16 cal_last;

static void cal_signal(u8 count){
    cal_more=count?count-1:0;
    cal_gap=0;
    acknowledge(count?5:25);
}
static void cal_lights(void){
    if(++cal_blink>=40)cal_blink=0;
    if(!ack_left && cal_more){
        if(++cal_gap>=5){
            cal_gap=0;
            cal_more--;
            acknowledge(5);
        }else LED(1);
    }else if(!ack_left){
        if(cal_blink<20){LED(0);}else{LED(1);}
    }
}
static void cal_enter(void){
    phase=CALIBRATING;
    cal_leg=4; /* No implicit leg selection. */
    cal_ready=cal_count=cal_blink=0;
    fine_step=0; /* Temporary RH height never becomes part of the stored zero. */
    cal_signal(2);
}
static u8 cal_edit(u16 k){
    int axis,increment;
    mm_t tmp[12];
    memcpy(tmp,xyz_mm,12);
    if(k==CAL_ZERO_ALL)memset(tmp,0,12);
    else if(k==CAL_REVERT)memcpy(tmp,saved_mm,12);
    else{
        if(cal_leg>=4)return 0;
        if(k==CAL_RESET)memset(tmp+3*cal_leg,0,3);
        else{
            switch(k){
                case 0x10:axis=0;increment=1;break;
                case 0x40:axis=0;increment=-1;break;
                case 0x80:axis=1;increment=1;break;
                case 0x20:axis=1;increment=-1;break;
                case 0x400:axis=2;increment=1;break;
                case 0x800:axis=2;increment=-1;break;
                default:return 0;
            }
            tmp[3*cal_leg+axis]+=increment;
        }
    }
    if(!make_trim(tmp,joint_trim))return 0;
    memcpy(xyz_mm,tmp,12);
    return 1;
}
static void cal_tick(u8 valid,u16 k){
    u8 wait,code;
    cal_lights();
    if(nv_state!=NV_IDLE){
        cal_ready=cal_count=0;
        if(nv_state==NV_WRITING)return;
        if(nv_state==NV_DONE){
            if(memcmp(saved_mm,xyz_mm,12))nv_next++;
            memcpy(saved_mm,xyz_mm,12);
            cal_signal(3);
        }else{
            if(nv_next<NV_COUNT && !nv_empty(NV_ROW(nv_next)))nv_next++;
            cal_signal(0);
        }
        nv_state=NV_IDLE;
        return;
    }
    if(!approach(midpose,COMPARE_LIMIT_US,0) || !valid){
        cal_ready=cal_count=0;
        return;
    }
    if(!k){cal_ready=1;cal_count=0;return;}
    if(!cal_ready)return;
    if(cal_last!=k){cal_last=k;cal_count=0;}
    if(k==1 || k==8){cal_count=0;return;}
    if(k==CAL_TOGGLE || k==CAL_ZERO_ALL)wait=75;
    else if(k==CAL_RESET || k==CAL_REVERT || k==CAL_SAVE)wait=50;
    else if(k==0x10 || k==0x20 || k==0x40 || k==0x80 || k==0x400 || k==0x800 ||
            k==0x1000 || k==0x2000 || k==0x4000 || k==0x8000)wait=6;
    else {cal_count=cal_ready=0;return;}
    if(++cal_count<wait)return;
    cal_count=cal_ready=0;
    if(k==CAL_TOGGLE){
        phase=READY;
        cal_more=cal_gap=0;
        acknowledge(13);
    }else if(k==CAL_SAVE){
        nv_start();
    }else if(k>=0x1000){
        code=(k==0x1000?0:k==0x2000?1:k==0x8000?2:3);
        cal_leg=code;
        cal_signal(code+1);
    }else{
        cal_signal(cal_edit(k)?1:0);
    }
}
