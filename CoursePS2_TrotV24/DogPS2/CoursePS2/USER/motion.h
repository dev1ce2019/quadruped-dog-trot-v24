#include "path.h"
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma push
#pragma O2
#pragma Ospace
#endif
enum {IDLE,CENTER,READY,RUN,RETURNING,ADJUSTING,CALIBRATING};
enum {COMPARE_CMD=CHECK_CMD+1, FRONT_COMPARE, HEIGHT_COMPARE, V15_COMPARE,
      FINE_UP, FINE_DOWN, FINE_CLEAR, YAW_LEFT, YAW_RIGHT, YAW_OFF, YAW_RESTORE
#if ENABLE_WEB_TELEMETRY
      , MODE_TOGGLE, ENGINE_TOGGLE
      , G2_FWD, G2_BACK, G2_LEFT, G2_RIGHT, G2_FWD_L, G2_FWD_R, G2_BACK_L, G2_BACK_R
#endif
};
#define COMPARE_LIMIT_US 2
static u8 phase;
static int fine_step; /* RAM only, zero on startup. */
static int yaw_delta; /* relative to YAW_DEFAULT, RAM only */
#if ENABLE_WEB_TELEMETRY
#define GAIT_SPEED_MIN 50
#define GAIT_SPEED_MAX 160
#define GAIT_AMP_MIN   50
#define GAIT_AMP_MAX   115
static u8 telem_dir;
static u16 telem_pos;
static u16 telem_key;
static u8 released, dir, stable, last;
static u16 pos;
static u32 pos_q8;
static void init_centers(void);
static u8 sync_active_trims(void){
    int old_f = fine_step;
    if(gait_engine == GAIT_ENGINE_2){
        yaw_delta = (int)g2_yaw_trim_x10;
        fine_step = (int)g2_fine_step;
    }else if(drive_mode == DRIVE_RUN || (drive_mode == DRIVE_POSTURE && prev_drive_mode == DRIVE_RUN)){
        yaw_delta = (int)cfg_run_yaw;
        fine_step = (int)cfg_run_fine;
    }else{
        yaw_delta = (int)cfg_walk_yaw;
        fine_step = (int)cfg_walk_fine;
    }
    return (old_f != fine_step) ? 1u : 0u;
}
#endif
/* Acknowledge on existing board indicators, without blocking the 50 Hz loop. */
static u8 ack_left;
static void acknowledge(u8 ticks){
    ack_left=ticks;
    BEEP_ON;
    LED(0);
}
#if ENABLE_WEB_TELEMETRY
static void motion_switch_engine(u8 target_engine, u8 wake_if_idle){
    gait_engine = target_engine;
    zero_cal_mode = 0;
    if(drive_mode == DRIVE_POSTURE) drive_mode = prev_drive_mode;
    sync_active_trims();
    dir = 0; pos = 0; pos_q8 = 0;
    telem_dir = 0; telem_pos = 0;
    g2_phase_f = 0.0f; g2_ramp_cnt = 0;
    imu_yaw_locked = 0; imu_g2_active = 0;
    stable = 0; last = 0;
    if(phase == IDLE){
        zero_update_limits();
        init_centers();
        if(wake_if_idle){ phase = CENTER; released = 0; }
    }else if(phase != CENTER){
        phase = RETURNING;
        released = 0;
        acknowledge(target_engine == GAIT_ENGINE_2 ? 18 : 6);
    }
}
#endif
/* Require a direction release before switching gears. */
static u8 at_rest(u16 key){
    return key==0 || key==0x400 || key==0x800;
}
static u8 decode_cmd(u16 key){
    u16 arrow=key & 0xfbff;
    u8 cmd;
    if(key==0x0300) return CHECK_CMD;  /* L2 + R2, unloaded only */
#if ENABLE_WEB_TELEMETRY
    /* 遥测单向模式：取消手柄端所有调参/标定/对比/保存组合键，仅保留纯运动与档位/引擎切换 */
    if(key==0x0801) return ENGINE_TOGGLE; /* SELECT + R1: toggle Gait 1 / Gait 2 */
    if(gait_engine == GAIT_ENGINE_2){
        u8 fwd, bck, lft, rgt;
        if(key & 0x0301) return 0; /* Reject L2/R2/SELECT combos in Gait 2; R1 = Turbo */
        fwd = ((key & 0x1000) || (key & 0x0010)) ? 1u : 0u;
        bck = ((key & 0x4000) || (key & 0x0040)) ? 1u : 0u;
        lft = ((key & 0x8000) || (key & 0x0080)) ? 1u : 0u;
        rgt = ((key & 0x2000) || (key & 0x0020)) ? 1u : 0u;
        if((fwd && bck) || (lft && rgt)) return 0;
        if(fwd && lft) return G2_FWD_L;
        if(fwd && rgt) return G2_FWD_R;
        if(bck && lft) return G2_BACK_L;
        if(bck && rgt) return G2_BACK_R;
        if(fwd) return G2_FWD;
        if(bck) return G2_BACK;
        if(lft) return G2_LEFT;
        if(rgt) return G2_RIGHT;
        return 0;
    }
    if(key==0x0810) return SLOW_CMD;   /* R1 + Up */
    if(key==0x0401) return MODE_TOGGLE; /* SELECT + L1: toggle Walk / Run */
#else
    if(key==0x0810) return SLOW_CMD;   /* R1 + Up */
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
#endif
    cmd=(arrow==16)?1:(arrow==64)?2:(arrow==128)?3:(arrow==32)?4:0;
    if(cmd && (key&0x400))cmd+=4;
#if ENABLE_WEB_TELEMETRY
    else if(cmd && drive_mode==DRIVE_RUN)cmd+=4;
#endif
    return cmd;
}
/* Common interpolation factor keeps all joints synchronized. */
static u8 approach(const u16 *target, int limit, int trim){
#if ENABLE_WEB_TELEMETRY
    int i,d,peak=0,diff[12],move[12];
    int use_pose = (phase != CALIBRATING && !zero_cal_mode);
#else
    int i,d,peak=0,diff[12],total=0,move[12];
#endif
    for(i=0;i<12;i++){
#if ENABLE_WEB_TELEMETRY
        int z_shift = (phase == RUN && dir < G2_FWD) ? ((int)zero_us[i] - (int)midpose[i]) : 0;
        int imu_off = (phase == READY && (imu_en_mask & 0x01u) && imu_online && drive_mode != DRIVE_POSTURE) ? imu_stand_leg_offset(i) : 0;
        int raw = zero_cal_mode ? (int)zero_cal_us[i] : ((int)target[i] + z_shift + (use_pose ? pose_total_offset(i) : 0) + fine_us[trim+FINE_MAX][i] + joint_trim[i] + imu_off);
        d = servo_clamp(i, raw) - next_us[i];
#else
        d=servo_clamp(i,(int)target[i]+fine_us[trim+FINE_MAX][i]+joint_trim[i])-next_us[i];
#endif
        diff[i]=d;
        if(d<0)d=-d;
        if(d>peak)peak=d;
    }
    for(i=0;i<12;i++){
        d=diff[i];
        move[i]=(peak<=limit)?d:d*limit/peak;
#if ENABLE_WEB_TELEMETRY
        next_us[i]=(u16)((int)next_us[i]+move[i]);
    }
#else
        total+=next_us[i]+move[i];
    }
    /* Toward-zero rounding can add <12 us to a common-factor blend.
       Round descending fractional moves down if near the frame budget. */
    for(i=0;i<12;i++){
        if(total>19486 && peak>limit && diff[i]<0 && diff[i]*limit%peak)move[i]--;
        next_us[i]+=move[i];
    }
#endif
    return peak<=limit;
}
#if !ENABLE_WEB_TELEMETRY
#include "cal_ui.h"
#else
static u8 cal_leg = 4;
#endif
__attribute__((noinline)) static void motion(u32 packet){
#if !ENABLE_WEB_TELEMETRY
    static u8 enter_ticks,exit_lock;
    static u8 released,dir,stable,last;
    static u16 pos;
#else
    u16 g2_target[12];
#endif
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
#if !ENABLE_WEB_TELEMETRY
    if(phase==CALIBRATING){
        cal_tick(valid,key);
        if(phase!=CALIBRATING){released=0;exit_lock=1;}
        return;
    }
    if(exit_lock){
        if(valid && !key){exit_lock=0;released=1;}
        return;
    }
#endif
    if(!valid)released=0;
    if(phase==READY){
#if ENABLE_WEB_TELEMETRY
        if(cfg_nv_state == CFG_NV_WRITING){
            stable = 0;
            return;
        }
#else
        if(valid && released && key==CAL_TOGGLE){
            stable=0;
            if(++enter_ticks>=75){
                enter_ticks=released=0;
                cal_enter();
            }
            return;
        }
        enter_ticks=0;
#endif
        if(valid && at_rest(key))released=1;
#if ENABLE_WEB_TELEMETRY
        if((imu_en_mask & 0x01u) && imu_online && !zero_cal_mode && drive_mode != DRIVE_POSTURE && (!cmd || !released)){
            approach(zero_us, 2, fine_step);
        }
#endif
        if(!released || !cmd){stable=0;return;}
        if(last!=cmd){last=cmd;stable=0;}
#if ENABLE_WEB_TELEMETRY
        {
            u8 need_ticks = (cmd==CHECK_CMD || cmd==MODE_TOGGLE || cmd==ENGINE_TOGGLE) ? 20 : 3;
            if(++stable < need_ticks) return;
        }
#else
        if(++stable<(cmd>=CHECK_CMD?25:3))return;
#endif
        stable=0;
#if ENABLE_WEB_TELEMETRY
        if(cmd==ENGINE_TOGGLE){
            motion_switch_engine((gait_engine == GAIT_ENGINE_2) ? GAIT_ENGINE_1 : GAIT_ENGINE_2, 0);
            return;
        }
        if(cmd==MODE_TOGGLE){
            if(gait_engine == GAIT_ENGINE_1){
                if(drive_mode == DRIVE_POSTURE) drive_mode = prev_drive_mode;
                else {
                    drive_mode = (drive_mode == DRIVE_RUN) ? DRIVE_WALK : DRIVE_RUN;
                    prev_drive_mode = drive_mode;
                }
                if(sync_active_trims()) phase = ADJUSTING;
                acknowledge(drive_mode == DRIVE_RUN ? 14 : 6);
            }
            released=0;
            return;
        }
        if(cmd<=CHECK_CMD || (cmd>=G2_FWD && cmd<=G2_BACK_R)){
            /* 独立高度/关节姿态模式或软件调零模式下锁定站立，避免误触方向键起步 */
            if(drive_mode == DRIVE_POSTURE || zero_cal_mode){
                acknowledge(20);
                released = 0;
                return;
            }
            dir=cmd;phase=RUN;pos=0;
            pos_q8=0;
            g2_phase_f=0.0f;
            g2_ramp_cnt=0;
            imu_yaw_locked=0;
        }
#else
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
#endif
    }
    if(phase==ADJUSTING){
#if ENABLE_WEB_TELEMETRY
        if(approach(zero_cal_mode?zero_cal_us:zero_us,zero_cal_mode?12:COMPARE_LIMIT_US,fine_step))phase=READY;
#else
        if(approach(midpose,COMPARE_LIMIT_US,fine_step))phase=READY;
#endif
        return;
    }
    if(phase==RUN){
#if ENABLE_WEB_TELEMETRY
        if(dir>=G2_FWD && dir<=G2_BACK_R){
            if(!valid || cmd<G2_FWD || cmd>G2_BACK_R){
                imu_yaw_locked=0;
                phase=RETURNING;released=0;
            }else{
                u8 turbo=(key & 0x0800)?1u:0u;
                u8 reached;
                dir=cmd;
                telem_dir=dir;
                imu_g2_active=1u;
                g2_eval_frame((u8)(dir-G2_FWD),g2_target);
                reached=approach(g2_target,(int)g2_slew_us,(int)g2_fine_step);
                g2_step_phase(turbo,reached);
                pos=(u16)(g2_phase_f*100.0f);
                return;
            }
        }else
#endif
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
#if ENABLE_WEB_TELEMETRY
            if(dir!=CHECK_CMD){
                u8 eff_spd = 100;
                u8 eff_amp = 100;
                u8 use_run = (drive_mode == DRIVE_RUN);
                if(dir >= 1 && dir <= 4){
                    u8 di = (u8)(dir - 1);
                    eff_spd = use_run ? cfg_run_spd[di] : cfg_walk_spd[di];
                    eff_amp = use_run ? cfg_run_amp[di] : cfg_walk_amp[di];
                }else if(dir >= 5 && dir <= 8){
                    u8 di = (u8)(dir - 5);
                    eff_spd = use_run ? cfg_run_spd[di] : cfg_walk_spd[di];
                    eff_amp = use_run ? cfg_run_amp[di] : cfg_walk_amp[di];
                }else if(dir == SLOW_CMD){
                    eff_spd = use_run ? cfg_run_spd[0] : cfg_walk_spd[0];
                    eff_amp = use_run ? cfg_run_amp[0] : cfg_walk_amp[0];
                }
                if(eff_spd != 100 || eff_amp != 100){
                    const u16 (*tbl)[12]=(dir==LONG_CMD)?yaw_paths[YAW_DEFAULT+yaw_delta-YAW_MIN]:paths[dir-1];
                    u16 nlen=periods[dir-1];
                    u16 lstart=loop_start[dir-1];
                    int amp_cap=(dir<=4 && eff_amp>100)?100:(int)eff_amp;
                    u16 p0=(u16)(pos_q8>>8);
                    u16 frac=(u16)(pos_q8&0xFFu);
                    u16 p1;
                    u16 blend[12];
                    int bi;
                    if(p0>=nlen)p0=lstart;
                    p1=(u16)(p0+1u>=nlen?lstart:p0+1u);
                    if((dir==LONG_CMD || dir==BACK_CMD || dir==SLOW_CMD) && p0>=2 && (eff_spd>100 || amp_cap>100)){
                        int scaled=(30*(int)eff_spd*amp_cap+9999)/10000;
                        if(scaled<30) scaled=30;
                        limit=(scaled>RUN_LIMIT_US)?RUN_LIMIT_US:scaled;
                    }
                    for(bi=0;bi<12;bi++){
                        int v0=(int)tbl[p0][bi];
                        int v1=(int)tbl[p1][bi];
                        int vi=v0+((v1-v0)*(int)frac)/256;
                        int vs=(int)midpose[bi]+((vi-(int)midpose[bi])*amp_cap)/100;
                        /* Keep blend in midpose space; approach() adds z_shift and clamps once. */
                        blend[bi]=(u16)(vs<600?600:(vs>2400?2400:vs));
                    }
                    if(approach(blend,limit,fine_step) ||
                       ((dir==LONG_CMD || dir==BACK_CMD) && p0<2)){
                        u32 step_q8=((u32)eff_spd*256u+50u)/100u;
                        u32 span_q8=(u32)(nlen-lstart)<<8;
                        if(step_q8<64u)step_q8=64u;
                        pos_q8+=step_q8;
                        if(span_q8>0u){
                            while((pos_q8>>8)>=nlen)pos_q8-=span_q8;
                        }
                        pos=(u16)(pos_q8>>8);
                    }
                    return;
                }
            }
#endif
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
#if ENABLE_WEB_TELEMETRY
                pos_q8=((u32)pos<<8);
#endif
            }
            return;
        }
    }
    if(phase==RETURNING){
#if ENABLE_WEB_TELEMETRY
        limit=(dir>=G2_FWD && dir<=G2_BACK_R)?35:(dir>=COMPARE_CMD && dir<=V15_COMPARE)?COMPARE_LIMIT_US:(dir==CHECK_CMD?5:30);
        if(approach(zero_cal_mode?zero_cal_us:zero_us,limit,fine_step)){
            phase=READY;released=valid && at_rest(key);
            dir=0;pos=0;pos_q8=0;telem_dir=0;telem_pos=0;
            if(!zero_cal_mode) zero_update_limits();
        }
#else
        limit=(dir>=COMPARE_CMD && dir<=V15_COMPARE)?COMPARE_LIMIT_US:(dir==CHECK_CMD?5:30);
        if(approach(midpose,limit,fine_step)){
            phase=READY;released=valid && at_rest(key);
        }
#endif
    }
}
#if ENABLE_WEB_TELEMETRY && defined(__ARMCC_VERSION)
#pragma pop
#endif
