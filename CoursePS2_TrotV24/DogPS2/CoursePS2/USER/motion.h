#include "path.h"
enum {IDLE,CENTER,READY,RUN,RETURNING,ADJUSTING,CALIBRATING};
enum {COMPARE_CMD=CHECK_CMD+1, FRONT_COMPARE, HEIGHT_COMPARE, V15_COMPARE,
      FINE_UP, FINE_DOWN, FINE_CLEAR, YAW_LEFT, YAW_RIGHT, YAW_OFF, YAW_RESTORE};
#define COMPARE_LIMIT_US 2
static u8 phase;
static int fine_step; /* RAM only, zero on startup. */
static int yaw_delta; /* relative to YAW_DEFAULT, RAM only */
#if ENABLE_WEB_TELEMETRY
static u8 telem_dir;
static u16 telem_pos;
static u16 telem_key;
#endif
/* Acknowledge on existing board indicators, without blocking the 50 Hz loop. */
static u8 ack_left;
static void acknowledge(u8 ticks){
    ack_left=ticks;
    BEEP_ON;
    LED(0);
}
/* Require a direction release before switching gears. */
static u8 at_rest(u16 key){
    return key==0 || key==0x400 || key==0x800;
}
static u8 decode_cmd(u16 key){
    u16 arrow=key & 0xfbff;
    u8 cmd;
    if(key==0x0810) return SLOW_CMD;   /* R1 + Up */
    if(key==0x0300) return CHECK_CMD;  /* L2 + R2, unloaded only */
    if(key==0x8100) return FRONT_COMPARE; /* L2 + Square: V11 front only */
    if(key==0x1100) return COMPARE_CMD; /* L2 + Triangle: V10 rear while held */
    if(key==0x4100) return HEIGHT_COMPARE; /* L2 + Cross: V12 height while held */
    if(key==0x2100) return V15_COMPARE; /* L2 + Circle: V15 right hind only */
    if(key==0x1001) return FINE_UP;    /* SELECT + Triangle, lower RH only */
    if(key==0x4001) return FINE_DOWN;  /* SELECT + Cross, raise RH only */
    if(key==0x2001) return FINE_CLEAR; /* SELECT + Circle, right hind default */
    if(key==0x8200) return YAW_LEFT;    /* R2 + Square */
    if(key==0x2200) return YAW_RIGHT;   /* R2 + Circle */
    if(key==0x4200) return YAW_OFF;     /* R2 + Cross: V18 forward */
    if(key==0x1200) return YAW_RESTORE; /* R2 + Triangle */
    cmd=(arrow==16)?1:(arrow==64)?2:(arrow==128)?3:(arrow==32)?4:0;
    if(cmd && (key&0x400))cmd+=4;
    return cmd;
}
/* Common interpolation factor keeps all joints synchronized. */
static u8 approach(const u16 *target, int limit, int trim){
    int i,d,peak=0,diff[12],total=0,move[12];
    for(i=0;i<12;i++){
        d=servo_clamp(i,(int)target[i]+fine_us[trim+FINE_MAX][i]+joint_trim[i])-next_us[i];
        diff[i]=d;
        if(d<0)d=-d;
        if(d>peak)peak=d;
    }
    for(i=0;i<12;i++){
        d=diff[i];
        move[i]=(peak<=limit)?d:d*limit/peak;
        total+=next_us[i]+move[i];
    }
    /* Toward-zero rounding can add <12 us to a common-factor blend.
       Round descending fractional moves down if near the frame budget. */
    for(i=0;i<12;i++){
        if(total>19486 && peak>limit && diff[i]<0 && diff[i]*limit%peak)move[i]--;
        next_us[i]+=move[i];
    }
    return peak<=limit;
}
#include "cal_ui.h"
__attribute__((noinline)) static void motion(u32 packet){
    static u8 enter_ticks,exit_lock;
    static u8 released,dir,stable,last;
    static u16 pos;
    u16 key=(u16)~(packet>>16);
    u8 valid=((u16)packet==0x5a73 || (u16)packet==0x5a41);
    u8 cmd=decode_cmd(key);
    int limit;
    const u16 *target;
#if ENABLE_WEB_TELEMETRY
    telem_dir=dir;
    telem_pos=pos;
    telem_key=valid?key:0;
#endif
    if(fault){mask=0;return;}
    if(ack_left && --ack_left==0){
        BEEP_OFF;
        LED(1);
    }
    if(phase==IDLE){
        if(!valid){released=stable=0;return;}
        if(!key)released=1;
        if(!released || key!=8){stable=0;return;}
        if(++stable>=3){phase=CENTER;stable=released=0;}
        return;
    }
    if(phase==CENTER){
        mask=center_step();
        if(mask==4095){phase=READY;acknowledge(6);}
        return;
    }
    if(phase==CALIBRATING){
        cal_tick(valid,key);
        if(phase!=CALIBRATING){released=0;exit_lock=1;}
        return;
    }
    if(exit_lock){
        if(valid && !key){exit_lock=0;released=1;}
        return;
    }
    if(!valid)released=0;
    if(phase==READY){
        if(valid && released && key==CAL_TOGGLE){
            stable=0;
            if(++enter_ticks>=75){
                enter_ticks=released=0;
                cal_enter();
            }
            return;
        }
        enter_ticks=0;
        if(valid && at_rest(key))released=1;
        if(!released || !cmd){stable=0;return;}
        if(last!=cmd){last=cmd;stable=0;}
        if(++stable<(cmd>=CHECK_CMD?25:3))return;
        stable=0;
        if(cmd>=YAW_LEFT){
            int old_delta=yaw_delta;
            if(cmd==YAW_LEFT && YAW_DEFAULT+yaw_delta<YAW_MAX)yaw_delta++;
            if(cmd==YAW_RIGHT && YAW_DEFAULT+yaw_delta>YAW_MIN)yaw_delta--;
            if(cmd==YAW_OFF)yaw_delta=-YAW_DEFAULT;
            if(cmd==YAW_RESTORE)yaw_delta=0;
            /* Long indication only for a further increment past an end. */
            acknowledge((cmd==YAW_LEFT || cmd==YAW_RIGHT) && old_delta==yaw_delta ? 20 : 6);
            released=0;
            return;
        }
        if(cmd>=FINE_UP){
            if(cmd==FINE_UP && fine_step<FINE_MAX)fine_step++;
            if(cmd==FINE_DOWN && fine_step>-FINE_MAX)fine_step--;
            if(cmd==FINE_CLEAR)fine_step=0;
            released=0;
            phase=ADJUSTING;
        }else{
            dir=cmd;phase=RUN;pos=0;
        }
    }
    if(phase==ADJUSTING){
        if(approach(midpose,COMPARE_LIMIT_US,fine_step))phase=READY;
        return;
    }
    if(phase==RUN){
        if(!valid || cmd!=dir){phase=RETURNING;released=0;}
        else{
            if(dir==V15_COMPARE){
                approach(v15_pose,COMPARE_LIMIT_US,0);
                return;
            }
            if(dir==FRONT_COMPARE){
                approach(v11_pose,COMPARE_LIMIT_US,fine_step);
                return;
            }
            if(dir==COMPARE_CMD || dir==HEIGHT_COMPARE){
                approach(dir==HEIGHT_COMPARE?v12_pose:rear_compare,COMPARE_LIMIT_US,0);
                return;
            }
            limit=(pos<PREP_FRAMES || dir==SLOW_CMD || dir==LONG_CMD || dir==BACK_CMD)?30:RUN_LIMIT_US;
            if(dir==CHECK_CMD)limit=5;
            /* Run the L1 straight phase clock from the first tick. Only
               ticks 0 and 1 from rest need the 30 us slew limit. */
            target=(dir==LONG_CMD)?yaw_paths[YAW_DEFAULT+yaw_delta-YAW_MIN][pos]:paths[dir-1][pos];
            if(approach(target,limit,fine_step) ||
               ((dir==LONG_CMD || dir==BACK_CMD) && pos<2)){
                if(++pos>=periods[dir-1]){
                    if(dir==CHECK_CMD){
                        /* Final row is the stand. No repeat on stuck buttons. */
                        phase=READY;released=0;
                    }else pos=loop_start[dir-1];
                }
            }
            return;
        }
    }
    if(phase==RETURNING){
        limit=(dir>=COMPARE_CMD && dir<=V15_COMPARE)?COMPARE_LIMIT_US:(dir==CHECK_CMD?5:30);
        if(approach(midpose,limit,fine_step)){
            phase=READY;released=valid && at_rest(key);
        }
    }
}
