/*
 * V24 可选 USART1 DMA 轮询遥测与安全在线调参模块（仅由 main.c 在 ENABLE_WEB_TELEMETRY==1 时包含）
 *
 * 设计约束:
 *   - 不定义 USART1_IRQHandler（BSP/bsp_usart.c 已定义并编译进工程），不使能 USART1 / DMA 中断
 *   - TX 使用 DMA1_Channel4 (Normal 模式)，RX 使用 DMA1_Channel5 (Circular 128B 环形缓冲)
 *   - 零中断冲突，零阻塞主循环，对 TIM1_UP_IRQHandler (抢占优先级 0) 零抖动
 *   - Flash 写入期间 (nv_state == NV_WRITING) 自动跳过启动 TX DMA，避免干扰写空隙
 *   - 无浮点、无 sprintf，仅使用轻量整数格式化，ROM 增量 < 2 KB
 */

#ifndef __TELEMETRY_H__
#define __TELEMETRY_H__

#ifdef __ARMCC_VERSION
#pragma push
#pragma O2
#pragma Ospace
#endif

#define TELEM_RX_SZ 128
#define TELEM_TX_SZ 384
#define TELEM_CMD_SZ 96
#define TELEM_KEY_TIMEOUT_FRAMES 15 /* 15 * 20ms = 300ms 看门狗超时自动松键 */

static volatile u8 telem_rx_buf[TELEM_RX_SZ];
static char telem_tx_buf[TELEM_TX_SZ];
static char telem_cmd_buf[TELEM_CMD_SZ];
static u16 telem_rx_pos;
static u8 telem_cmd_len;
static u8 telem_cmd_in;
static u8 telem_div = TELEM_DIV;
static u8 telem_cnt;
static u8 telem_force_stat;
static u8 telem_force_cfg;
static u8 telem_force_zero;
static u8 telem_force_imudbg;
static u8 telem_reply_pending;
static u8 telem_tx_active;
static u8 telem_last_nv_state;
static u8 telem_save_watch;
static u8 telem_cfg_watch;
static u16 telem_vkey;
static u8 telem_vkey_ttl;
static u8 telem_vkey_arm;
static u8 telem_vkey_post;
static char telem_reply_buf[64];
static u16 telem_reply_len;

/* ---- 轻量级无 sprintf 格式化工具 ---- */
static u16 t_put_ch(char *dst, u16 pos, u16 cap, char c){
    if(pos < cap) dst[pos++] = c;
    return pos;
}

static u16 t_put_str(char *dst, u16 pos, u16 cap, const char *s){
    while(*s && pos < cap) dst[pos++] = *s++;
    return pos;
}

static u16 t_put_u32(char *dst, u16 pos, u16 cap, u32 v){
    char tmp[12];
    u8 n = 0;
    if(v == 0) return t_put_ch(dst, pos, cap, '0');
    while(v && n < 12){
        tmp[n++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while(n--) pos = t_put_ch(dst, pos, cap, tmp[n]);
    return pos;
}

static u16 t_put_int(char *dst, u16 pos, u16 cap, int v){
    u32 mag;
    if(v < 0){
        pos = t_put_ch(dst, pos, cap, '-');
        mag = (u32)(-(v + 1)) + 1u;
    }else{
        mag = (u32)v;
    }
    return t_put_u32(dst, pos, cap, mag);
}

static const char t_hex[] = "0123456789ABCDEF";

static u16 t_put_hex8(char *dst, u16 pos, u16 cap, u8 v){
    pos = t_put_ch(dst, pos, cap, t_hex[(v >> 4) & 0x0F]);
    return t_put_ch(dst, pos, cap, t_hex[v & 0x0F]);
}

static u16 t_put_hex16(char *dst, u16 pos, u16 cap, u16 v){
    pos = t_put_hex8(dst, pos, cap, (u8)(v >> 8));
    return t_put_hex8(dst, pos, cap, (u8)v);
}

/* ---- 简易整数解析 ---- */
static u8 t_parse_int(const char **pp, int *out){
    const char *p = *pp;
    int neg = 0;
    int val = 0;
    u8 digits = 0;
    while(*p == ' ') p++;
    if(*p == '-'){ neg = 1; p++; }
    else if(*p == '+'){ p++; }
    while(*p >= '0' && *p <= '9'){
        val = val * 10 + (*p - '0');
        digits++;
        p++;
        if(digits > 9) return 0;
    }
    if(!digits) return 0;
    *out = neg ? -val : val;
    *pp = p;
    return 1;
}

static u8 t_parse_hex16(const char **pp, u16 *out){
    const char *p = *pp;
    u32 val = 0;
    u8 digits = 0;
    while(*p == ' ') p++;
    if(p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
    while(1){
        char c = *p;
        u8 d;
        if(c >= '0' && c <= '9') d = (u8)(c - '0');
        else if(c >= 'a' && c <= 'f') d = (u8)(c - 'a' + 10);
        else if(c >= 'A' && c <= 'F') d = (u8)(c - 'A' + 10);
        else break;
        val = (val << 4) | d;
        digits++;
        p++;
        if(digits > 4) return 0;
    }
    if(!digits) return 0;
    *out = (u16)val;
    *pp = p;
    return 1;
}

static u8 t_parse_csv(const char **pp, int *out, int n){
    int i;
    for(i = 0; i < n; i++){
        if(!t_parse_int(pp, &out[i])) return 0;
        if(i < n - 1 && *(*pp)++ != ',') return 0;
    }
    return 1;
}

static u16 t_put_csv_u32(u16 p, u32 v){
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    return t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, v);
}

static u16 t_put_csv_int(u16 p, int v){
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    return t_put_int(telem_tx_buf, p, TELEM_TX_SZ, v);
}

static u8 t_can_adjust(void){
    return (phase == IDLE || phase == READY || phase == ADJUSTING) ? 1u : 0u;
}

static void telem_apply_idle_centers(void);
static void telem_apply_trim_change(void){
    if(sync_active_trims()){
        if(phase == READY) phase = ADJUSTING;
        else telem_apply_idle_centers();
    }
}

static u8 t_streq(const char *a, const char *b){
    while(*a && *b){
        if(*a != *b) return 0;
        a++; b++;
    }
    return (*a == *b);
}

static void t_reply2(const char *pre, const char *tag, u8 has_num, u32 num){
    u16 p = 0;
    p = t_put_str(telem_reply_buf, p, sizeof(telem_reply_buf), pre);
    p = t_put_str(telem_reply_buf, p, sizeof(telem_reply_buf), tag);
    if(has_num){
        p = t_put_ch(telem_reply_buf, p, sizeof(telem_reply_buf), ',');
        p = t_put_u32(telem_reply_buf, p, sizeof(telem_reply_buf), num);
    }
    p = t_put_str(telem_reply_buf, p, sizeof(telem_reply_buf), "\r\n");
    telem_reply_len = p;
    telem_reply_pending = 1;
}

static void t_queue_reply(const char *tag, u8 has_num, u32 num){ t_reply2("", tag, has_num, num); }

static void t_ok(const char *op){ t_reply2("@OK,", op, 0, 0); }
static void t_ok_u(const char *op, u32 v){ t_reply2("@OK,", op, 1, v); }
static void t_err(const char *op){ t_reply2("@ERR,", op, 0, 0); }
static void t_apply_pose_change(void){
    if(phase == READY) phase = ADJUSTING;
    else telem_apply_idle_centers();
}
static void t_clear_vkey(void){
    telem_vkey = 0;
    telem_vkey_ttl = 0;
    telem_vkey_arm = 0;
    telem_vkey_post = 10;
}

static void t_poll_send_buf(const char *s, u16 len){
    u16 i;
    USART1->CR3 &= ~USART_CR3_DMAT;
    DMA1_Channel4->CCR &= ~DMA_CCR4_EN;
    telem_tx_active = 0;
    for(i = 0; i < len; i++){
        while(!(USART1->SR & USART_SR_TXE)){}
        USART1->DR = (uint8_t)s[i];
    }
    while(!(USART1->SR & USART_SR_TC)){}
}

static u8 t_tx_ready(void){
    if(telem_tx_active){
        if(DMA1->ISR & DMA_ISR_TCIF4){
            DMA1->IFCR = DMA_IFCR_CTCIF4;
            DMA1_Channel4->CCR &= ~DMA_CCR4_EN;
            telem_tx_active = 0;
        }else{
            return 0;
        }
    }
    return 1;
}

static void t_tx_start(u16 len){
    if(len == 0 || nv_state == NV_WRITING || cfg_nv_state == CFG_NV_WRITING) return;
    DMA1->IFCR = DMA_IFCR_CTCIF4;
    DMA1_Channel4->CCR &= ~DMA_CCR4_EN;
    DMA1_Channel4->CMAR = (uint32_t)telem_tx_buf;
    DMA1_Channel4->CNDTR = len;
    DMA1_Channel4->CCR |= DMA_CCR4_EN;
    telem_tx_active = 1;
}

static void telem_init(void){
    /* Direct register setup (zero USART1/DMA interrupts, dead-strips DMA_DeInit/USART_Init/RCC_GetClocksFreq) */
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_IOPAEN;
    RCC->AHBENR  |= RCC_AHBENR_DMA1EN;

    /* PA9: AF_PP 50MHz (0xB), PA10: IPU (0x8 + ODR bit 10) */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFFu << 4)) | (0x8Bu << 4);
    GPIOA->BSRR = (1u << 10);

    /* USART1: 115200 8N1 (PCLK2 = 72 MHz -> BRR = 72e6 / 115200 = 625 = 0x0271) */
    USART1->CR1 = 0;
    USART1->BRR = 0x0271u;
    USART1->CR2 = 0;
    USART1->CR3 = USART_CR3_DMAT | USART_CR3_DMAR;
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;

    /* DMA1_Channel5: USART1_RX -> circular buffer */
    DMA1_Channel5->CCR = 0;
    DMA1_Channel5->CPAR = (uint32_t)&USART1->DR;
    DMA1_Channel5->CMAR = (uint32_t)telem_rx_buf;
    DMA1_Channel5->CNDTR = TELEM_RX_SZ;
    DMA1_Channel5->CCR = DMA_CCR5_MINC | DMA_CCR5_CIRC | DMA_CCR5_PL_0 | DMA_CCR5_EN;

    /* DMA1_Channel4: telem_tx_buf -> USART1_TX (Normal) */
    DMA1_Channel4->CCR = 0;
    DMA1_Channel4->CPAR = (uint32_t)&USART1->DR;
    DMA1_Channel4->CMAR = (uint32_t)telem_tx_buf;
    DMA1_Channel4->CNDTR = 0;
    DMA1_Channel4->CCR = DMA_CCR4_MINC | DMA_CCR4_DIR;

    telem_rx_pos = 0;
    telem_cmd_len = 0;
    telem_cmd_in = 0;
    telem_div = TELEM_DIV;
    telem_cnt = 0;
    telem_force_stat = 0;
    telem_force_cfg = 0;
    telem_force_zero = 0;
    telem_force_imudbg = 0;
    telem_reply_pending = 0;
    telem_tx_active = 0;
    telem_last_nv_state = NV_IDLE;
    telem_save_watch = 0;
    telem_cfg_watch = 0;
    telem_vkey = 0;
    telem_vkey_ttl = 0;
    telem_vkey_arm = 0;
    telem_vkey_post = 0;
}

static void telem_apply_idle_centers(void){
    if(phase == IDLE && mask == 0) init_centers();
}

static int t_cmd_id(const char *op){
    static const char *const tbl[] = {
        "ESTOP","PING","ZGET","CFG_GET","STAT","RATE","STOP","KEY",
        "YAW","WYAW","RYAW","FINE","WFINE","RFINE","GMODE","ZCAL","ZERO1500",
        "ZSET","ZALL","ZSAVE","ZRST","IMU","IMU_ZERO","G2ALL","G2RST","MODE",
        "WALK","WALKALL","RUN","RUNALL","HEIGHT","JOINT","JOINTS","POSERST",
        "CFG_SAVE","CFG_RST","SPEED","AMP","GAIT","GAITRST","XYZ","XYZALL",
        "REVERT","ZERO","SAVE","IMU_DBG"
    };
    int i;
    for(i = 0; i < (int)(sizeof(tbl) / sizeof(tbl[0])); i++){
        if(t_streq(op, tbl[i])) return i;
    }
    return -1;
}

static u8 t_chk_all(const int *v, int n, int lo, int hi){
    int i;
    for(i = 0; i < n; i++){
        if(v[i] < lo || v[i] > hi) return 0;
    }
    return 1;
}

static u8 t_in_yaw(int d){
    return (YAW_DEFAULT + d >= YAW_MIN && YAW_DEFAULT + d <= YAW_MAX) ? 1u : 0u;
}

static void telem_exec_cmd(const char *cmd){
    char op[16];
    u8 oi = 0;
    const char *p = cmd;
    int cid;
    int v[12];
    int i;
    while(*p && *p != ',' && oi < 15) op[oi++] = *p++;
    op[oi] = '\0';
    if(*p == ',') p++;
    cid = t_cmd_id(op);

    if(cid == 0){ /* ESTOP */
        static const char emsg[] = "@OK,ESTOP\r\n";
        fault = 1; mask = 0;
        t_clear_vkey();
        telem_vkey_post = 0;
        t_poll_send_buf(emsg, (u16)(sizeof(emsg) - 1u));
        return;
    }
    if(cid == 1){ t_queue_reply("@PONG,V24_TELEM5", 0, 0); return; }
    if(cid == 2){ telem_force_zero = 1; return; }
    if(cid == 3){ telem_force_cfg = 1; return; }
    if(cid == 4){ telem_force_stat = 1; return; }
    if(cid == 45){ telem_force_imudbg = 1; return; }
    if(cid == 5){ /* RATE */
        if(!t_parse_int(&p, &v[0]) || v[0] < 0 || v[0] > 50) goto err_op;
        telem_div = (u8)v[0]; telem_cnt = 0;
        t_ok_u(op, (u32)telem_div); return;
    }
    if(fault){ t_err("FAULT"); return; }

    switch(cid){
    case 6: /* STOP */
        t_clear_vkey(); goto ok_op;
    case 7: { /* KEY */
        u16 k;
        if(!t_parse_hex16(&p, &k)) goto err_op;
        if(k){
            if(!telem_vkey && !telem_vkey_ttl) telem_vkey_arm = 2;
            telem_vkey = k; telem_vkey_ttl = TELEM_KEY_TIMEOUT_FRAMES; telem_vkey_post = 0;
        }else t_clear_vkey();
        return;
    }
    case 8: case 9: case 10: { /* YAW, WYAW, RYAW */
        u8 use_run;
        if(!t_parse_int(&p, &v[0]) || !t_in_yaw(v[0])) goto err_op;
        use_run = (cid == 10) ? 1u : (cid == 9) ? 0u :
                  (drive_mode == DRIVE_RUN || (drive_mode == DRIVE_POSTURE && prev_drive_mode == DRIVE_RUN));
        if(use_run) cfg_run_yaw = (signed char)v[0];
        else        cfg_walk_yaw = (signed char)v[0];
        sync_active_trims(); goto ok_op;
    }
    case 11: case 12: case 13: /* FINE, WFINE, RFINE */
        if(!t_can_adjust()) goto err_bsy;
        if(!t_parse_int(&p, &v[0]) || v[0] < -FINE_MAX || v[0] > FINE_MAX) goto err_op;
        if(!pose_check_budget(body_height_mm, pose_joint_us, v[0])){ t_err("POSE"); return; }
        if(cid == 11 && gait_engine == GAIT_ENGINE_2) g2_fine_step = (signed char)v[0];
        else if(cid == 13 || (cid == 11 && (drive_mode == DRIVE_RUN || (drive_mode == DRIVE_POSTURE && prev_drive_mode == DRIVE_RUN)))) cfg_run_fine = (signed char)v[0];
        else cfg_walk_fine = (signed char)v[0];
        telem_apply_trim_change(); goto ok_op;
    case 14: /* GMODE */
        v[1] = 0;
        if(!t_parse_int(&p, &v[0]) || v[0] < 0 || v[0] > 1) goto err_op;
        if(*p == ','){ p++; if(!t_parse_int(&p, &v[1]) || v[1] < 0 || v[1] > 1) goto err_op; }
        if(phase == CALIBRATING || cfg_nv_state == CFG_NV_WRITING) goto err_bsy;
        t_clear_vkey();
        motion_switch_engine((u8)v[0], (u8)v[1]);
        t_ok_u(op, (u32)gait_engine); return;
    case 15: case 16: /* ZCAL, ZERO1500 */
        if(!t_parse_int(&p, &v[0]) || v[0] < 0 || v[0] > 2) goto err_op;
        if(phase == CALIBRATING || cfg_nv_state == CFG_NV_WRITING) goto err_bsy;
        t_clear_vkey();
        if(v[0]){
            for(i = 0; i < 12; i++) zero_cal_us[i] = (v[0] == 2) ? zero_us[i] : 1500u;
            zero_cal_mode = 1; drive_mode = DRIVE_POSTURE;
            dir = 0; pos = 0; pos_q8 = 0; telem_dir = 0; telem_pos = 0;
            zero_update_limits();
            if(phase == IDLE){ init_centers(); phase = CENTER; released = 0; }
            else if(phase != CENTER) phase = ADJUSTING;
        }else{
            zero_cal_mode = 0;
            if(phase == IDLE){ zero_update_limits(); init_centers(); }
            else if(phase != CENTER){ phase = RETURNING; released = 0; }
        }
        telem_force_zero = 1; t_ok_u(op, (u32)zero_cal_mode); return;
    case 17: /* ZSET */
        if(!zero_cal_mode || !t_can_adjust()) goto err_bsy;
        if(!t_parse_csv(&p, v, 2) || v[0] < 0 || v[0] > 11 || v[1] < 1000 || v[1] > 2000) goto err_op;
        zero_cal_us[v[0]] = (u16)v[1];
        t_apply_pose_change(); t_ok_u(op, (u32)v[0]); return;
    case 18: /* ZALL */
        if(!zero_cal_mode || !t_can_adjust()) goto err_bsy;
        if(!t_parse_csv(&p, v, 12) || !t_chk_all(v, 12, 1000, 2000)) goto err_op;
        for(i = 0; i < 12; i++) zero_cal_us[i] = (u16)v[i];
        t_apply_pose_change(); goto ok_op;
    case 19: /* ZSAVE */
    case 34: /* CFG_SAVE */
        if(!t_can_adjust() || nv_state != NV_IDLE || cfg_nv_state != CFG_NV_IDLE) goto err_bsy;
        if(cfg_nv_next >= CFG_NV_COUNT && (phase != IDLE || mask != 0)){ t_err("CFG_FULL"); return; }
        if(cid == 19 && zero_cal_mode){
            for(i = 0; i < 12; i++){
                if(zero_cal_us[i] < 1000u || zero_cal_us[i] > 2000u) goto err_op;
            }
            memcpy(zero_us, zero_cal_us, 24);
            zero_custom = 1; body_height_mm = 0; memset(pose_joint_us, 0, 12); zero_cal_mode = 0;
            if(drive_mode == DRIVE_POSTURE) drive_mode = prev_drive_mode;
            if(phase == IDLE){ zero_update_limits(); init_centers(); }
            else { phase = RETURNING; released = 0; }
        }
        cfg_save_kind = (cid == 19) ? 1u : 0u;
        cfg_save_start();
        if(cfg_nv_state == CFG_NV_WRITING){
            telem_cfg_watch = 1;
            t_queue_reply((cid == 19) ? "@INFO,ZSAVING" : "@INFO,CFG_SAVING", 0, 0);
        }else goto err_op;
        return;
    case 20: /* ZRST */
        if(!t_can_adjust()) goto err_bsy;
        memcpy(zero_us, midpose, 24);
        zero_custom = 0; zero_cal_mode = 0; memset(pose_joint_us, 0, 12);
        if(drive_mode == DRIVE_POSTURE) drive_mode = prev_drive_mode;
        if(phase == IDLE){ zero_update_limits(); init_centers(); }
        else { phase = RETURNING; released = 0; }
        telem_force_zero = 1; goto ok_op;
    case 21: /* IMU */
        v[5] = (int)imu_baud_pref;
        if(!t_parse_csv(&p, v, 5) || v[0] < 0 || v[0] > 15 || v[1] < 0 || v[1] > 31 || !t_chk_all(&v[2], 3, 0, 100)) goto err_op;
        if(*p == ','){ p++; if(!t_parse_int(&p, &v[5]) || v[5] < 0 || v[5] > 2) goto err_op; }
        imu_en_mask = (u8)v[0]; imu_mount_cfg = (u8)v[1];
        imu_kp_pitch = (u8)v[2]; imu_kp_roll = (u8)v[3]; imu_kp_yaw = (u8)v[4];
        if((u8)v[5] != imu_baud_pref){
            imu_baud_pref = (u8)v[5];
            if(v[5]) imu_apply_baud((u8)(v[5] == 2));
        }
        imu_update_mapped(); telem_force_zero = 1; goto ok_op;
    case 22: /* IMU_ZERO */
        imu_zero_now(); telem_force_zero = 1; goto ok_op;
    case 23: /* G2ALL */
        if(!t_parse_csv(&p, v, 12) || !g2_params_valid(v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11])) goto err_op;
        if(!pose_check_budget(body_height_mm, pose_joint_us, v[10])){ t_err("POSE"); return; }
        if(gait_engine == GAIT_ENGINE_2 && v[10] != g2_fine_step && !t_can_adjust()) goto err_bsy;
        g2_freq_x10=(u8)v[0]; g2_stride_mm=(u8)v[1]; g2_lift_mm=(u8)v[2]; g2_duty_pct=(u8)v[3];
        g2_turn_deg=(u8)v[4]; g2_yaw_trim_x10=(short)v[5]; g2_icr_x_mm=(signed char)v[6];
        g2_x_bias_mm=(signed char)v[7]; g2_slew_us=(u8)v[8]; g2_dh_mm=(signed char)v[9];
        g2_fine_step=(signed char)v[10]; g2_pitch_mm=(signed char)v[11];
        telem_apply_trim_change(); goto ok_op;
    case 24: /* G2RST */
        if(!t_can_adjust()) goto err_bsy;
        g2_defaults(); telem_apply_trim_change(); goto ok_op;
    case 25: /* MODE */
        if(!t_parse_int(&p, &v[0]) || v[0] < 0 || v[0] > 2) goto err_op;
        if(!t_can_adjust()) goto err_bsy;
        if(v[0] != DRIVE_POSTURE){
            prev_drive_mode = (u8)v[0];
            if(zero_cal_mode){ zero_cal_mode = 0; if(phase != IDLE && phase != CENTER){ phase = RETURNING; released = 0; } }
        }
        drive_mode = (u8)v[0]; telem_apply_trim_change(); t_ok_u(op, (u32)drive_mode); return;
    case 26: case 28: { /* WALK, RUN */
        u8 is_r = (cid == 28);
        if(!t_parse_csv(&p, v, 3) || v[0] < 0 || v[0] > 3 ||
           v[1] < (is_r ? RUN_SPD_MIN : WALK_SPD_MIN) || v[1] > (is_r ? RUN_SPD_MAX : WALK_SPD_MAX) ||
           v[2] < (is_r ? RUN_AMP_MIN : WALK_AMP_MIN) || v[2] > (is_r ? RUN_AMP_MAX : WALK_AMP_MAX)) goto err_op;
        if(is_r){ cfg_run_spd[v[0]]=(u8)v[1]; cfg_run_amp[v[0]]=(u8)v[2]; }
        else    { cfg_walk_spd[v[0]]=(u8)v[1]; cfg_walk_amp[v[0]]=(u8)v[2]; }
        t_ok_u(op, (u32)v[0]); return;
    }
    case 27: case 29: { /* WALKALL, RUNALL */
        u8 is_r = (cid == 29), has_f = 0;
        int n = is_r ? 9 : 8, wy = cfg_walk_yaw, wf = cfg_walk_fine, rf = cfg_run_fine;
        if(!t_parse_csv(&p, v, n)) goto err_op;
        for(i = 0; i < 4; i++){
            if(v[2*i] < (is_r ? RUN_SPD_MIN : WALK_SPD_MIN) || v[2*i] > (is_r ? RUN_SPD_MAX : WALK_SPD_MAX) ||
               v[2*i+1] < (is_r ? RUN_AMP_MIN : WALK_AMP_MIN) || v[2*i+1] > (is_r ? RUN_AMP_MAX : WALK_AMP_MAX)) goto err_op;
        }
        if(is_r && !t_in_yaw(v[8])) goto err_op;
        if(*p == ','){
            p++;
            if(is_r){
                if(!t_parse_int(&p, &rf) || rf < -FINE_MAX || rf > FINE_MAX) goto err_op;
                has_f = 1;
            }else{
                int yf[2];
                if(!t_parse_csv(&p, yf, 2) || !t_in_yaw(yf[0]) || yf[1] < -FINE_MAX || yf[1] > FINE_MAX) goto err_op;
                wy = yf[0]; wf = yf[1]; has_f = 1;
            }
            if(!pose_check_budget(body_height_mm, pose_joint_us, is_r ? rf : wf)){ t_err("POSE"); return; }
            if(gait_engine == GAIT_ENGINE_1 && (is_r ? (drive_mode == DRIVE_RUN && rf != cfg_run_fine) : (drive_mode != DRIVE_RUN && wf != cfg_walk_fine)) && !t_can_adjust()) goto err_bsy;
        }
        for(i = 0; i < 4; i++){
            if(is_r){ cfg_run_spd[i]=(u8)v[2*i]; cfg_run_amp[i]=(u8)v[2*i+1]; }
            else    { cfg_walk_spd[i]=(u8)v[2*i]; cfg_walk_amp[i]=(u8)v[2*i+1]; }
        }
        if(is_r){ cfg_run_yaw = (signed char)v[8]; if(has_f) cfg_run_fine = (signed char)rf; }
        else if(has_f){ cfg_walk_yaw = (signed char)wy; cfg_walk_fine = (signed char)wf; }
        telem_apply_trim_change(); goto ok_op;
    }
    case 30: /* HEIGHT */
        if(!t_can_adjust()) goto err_bsy;
        if(!t_parse_int(&p, &v[0]) || v[0] < HEIGHT_MIN_MM || v[0] > HEIGHT_MAX_MM) goto err_op;
        if(!pose_check_budget_all((signed char)v[0], pose_joint_us, cfg_walk_fine, cfg_run_fine, g2_fine_step)){ t_err("POSE"); return; }
        body_height_mm = (signed char)v[0]; t_apply_pose_change(); goto ok_op;
    case 31: case 32: { /* JOINT, JOINTS */
        signed char tmp[12];
        if(!t_can_adjust()) goto err_bsy;
        if(cid == 31){
            if(!t_parse_csv(&p, v, 2) || v[0] < 0 || v[0] > 11 || v[1] < -JOINT_OFF_MAX || v[1] > JOINT_OFF_MAX) goto err_op;
            memcpy(tmp, pose_joint_us, 12); tmp[v[0]] = (signed char)v[1];
        }else{
            if(!t_parse_csv(&p, v, 12) || !t_chk_all(v, 12, -JOINT_OFF_MAX, JOINT_OFF_MAX)) goto err_op;
            for(i = 0; i < 12; i++) tmp[i] = (signed char)v[i];
        }
        if(!pose_check_budget_all(body_height_mm, tmp, cfg_walk_fine, cfg_run_fine, g2_fine_step)){ t_err("POSE"); return; }
        memcpy(pose_joint_us, tmp, 12); t_apply_pose_change();
        if(cid == 31){ t_ok_u(op, (u32)v[0]); return; }
        goto ok_op;
    }
    case 33: /* POSERST */
        if(!t_can_adjust()) goto err_bsy;
        body_height_mm = 0; memset(pose_joint_us, 0, 12); t_apply_pose_change(); goto ok_op;
    case 35: /* CFG_RST */
        if(!t_can_adjust()) goto err_bsy;
        cfg_defaults(); t_apply_pose_change(); telem_force_cfg = 1; goto ok_op;
    case 36: case 37: { /* SPEED, AMP */
        u8 is_r = (drive_mode == DRIVE_RUN), is_s = (cid == 36);
        int lo = is_s ? (is_r ? RUN_SPD_MIN : WALK_SPD_MIN) : (is_r ? RUN_AMP_MIN : WALK_AMP_MIN);
        int hi = is_s ? (is_r ? RUN_SPD_MAX : WALK_SPD_MAX) : (is_r ? RUN_AMP_MAX : WALK_AMP_MAX);
        if(!t_parse_int(&p, &v[0]) || v[0] < lo || v[0] > hi) goto err_op;
        if(is_s){ if(is_r) cfg_run_spd[0]=cfg_run_spd[1]=(u8)v[0]; else cfg_walk_spd[0]=cfg_walk_spd[1]=(u8)v[0]; }
        else    { if(is_r) cfg_run_amp[0]=cfg_run_amp[1]=(u8)v[0]; else cfg_walk_amp[0]=cfg_walk_amp[1]=(u8)v[0]; }
        t_ok_u(op, (u32)v[0]); return;
    }
    case 38: { /* GAIT */
        u8 wsp, wam;
        if(!t_parse_csv(&p, v, 4) || v[0] < WALK_SPD_MIN || v[0] > RUN_SPD_MAX ||
           v[1] < WALK_AMP_MIN || v[1] > RUN_AMP_MAX || !t_in_yaw(v[2]) || v[3] < -FINE_MAX || v[3] > FINE_MAX) goto err_op;
        if(v[3] != fine_step && !t_can_adjust()) goto err_bsy;
        wsp = (u8)(v[0] > WALK_SPD_MAX ? WALK_SPD_MAX : v[0]);
        wam = (u8)(v[1] > WALK_AMP_MAX ? WALK_AMP_MAX : v[1]);
        for(i = 0; i < 4; i++){ cfg_walk_spd[i]=wsp; cfg_walk_amp[i]=wam; cfg_run_spd[i]=(u8)v[0]; cfg_run_amp[i]=(u8)v[1]; }
        cfg_walk_yaw=cfg_run_yaw=(signed char)v[2]; cfg_walk_fine=cfg_run_fine=(signed char)v[3];
        telem_apply_trim_change(); goto ok_op;
    }
    case 39: /* GAITRST */
        for(i = 0; i < 4; i++){
            if(drive_mode == DRIVE_RUN){ cfg_run_spd[i]=(i<2)?115:110; cfg_run_amp[i]=100; }
            else                       { cfg_walk_spd[i]=100; cfg_walk_amp[i]=100; }
        }
        if(drive_mode == DRIVE_RUN){ cfg_run_yaw=0; cfg_run_fine=0; }
        else                       { cfg_walk_yaw=0; cfg_walk_fine=0; }
        if(sync_active_trims() && t_can_adjust()) t_apply_pose_change();
        goto ok_op;
    case 40: case 41: case 42: case 43: { /* XYZ, XYZALL, REVERT, ZERO */
        mm_t tmp[12];
        if(!t_can_adjust() && phase != CALIBRATING) goto err_bsy;
        if(cid == 40){
            if(!t_parse_csv(&p, v, 4) || v[0] < 0 || v[0] > 3 || !t_chk_all(&v[1], 3, -CAL_RADIUS, CAL_RADIUS)) goto err_op;
            memcpy(tmp, xyz_mm, 12);
            tmp[3*v[0]]=(mm_t)v[1]; tmp[3*v[0]+1]=(mm_t)v[2]; tmp[3*v[0]+2]=(mm_t)v[3];
        }else if(cid == 41){
            if(!t_parse_csv(&p, v, 12) || !t_chk_all(v, 12, -CAL_RADIUS, CAL_RADIUS)) goto err_op;
            for(i = 0; i < 12; i++) tmp[i] = (mm_t)v[i];
        }else if(cid == 42) memcpy(tmp, saved_mm, 12);
        else memset(tmp, 0, 12);
        if(!make_trim(tmp, joint_trim)) goto err_op;
        memcpy(xyz_mm, tmp, 12); t_apply_pose_change(); goto ok_op;
    }
    case 44: /* SAVE */
        if((phase == READY || phase == CALIBRATING) && mask == 4095 && nv_state == NV_IDLE){
            nv_start();
            if(nv_state == NV_DONE){
                if(memcmp(saved_mm, xyz_mm, 12)) nv_next++;
                memcpy(saved_mm, xyz_mm, 12); nv_state = NV_IDLE; t_ok_u(op, nv_next);
            }else if(nv_state == NV_WRITING){
                telem_save_watch = 1; t_queue_reply("@INFO,SAVING", 0, 0);
            }else{
                if(nv_next < NV_COUNT && !nv_empty(NV_ROW(nv_next))) nv_next++;
                nv_state = NV_IDLE; goto err_op;
            }
        }else goto err_op;
        return;
    default:
        t_err("CMD");
        return;
    }
ok_op:
    t_ok(op);
    return;
err_op:
    t_err(op);
    return;
err_bsy:
    t_err("BUSY");
}

static void telem_rx_poll(void){
    u16 wr = (u16)(TELEM_RX_SZ - (u16)DMA1_Channel5->CNDTR);
    if(wr >= TELEM_RX_SZ) wr = 0;
    while(telem_rx_pos != wr){
        char c = (char)telem_rx_buf[telem_rx_pos];
        telem_rx_pos++;
        if(telem_rx_pos >= TELEM_RX_SZ) telem_rx_pos = 0;
        if(c == '$'){
            telem_cmd_in = 1;
            telem_cmd_len = 0;
        }else if(telem_cmd_in){
            if(c == '#'){
                telem_cmd_buf[telem_cmd_len] = '\0';
                telem_cmd_in = 0;
                telem_exec_cmd(telem_cmd_buf);
            }else if(c == '\r' || c == '\n'){
                telem_cmd_in = 0;
            }else if(telem_cmd_len < TELEM_CMD_SZ - 1){
                telem_cmd_buf[telem_cmd_len++] = c;
            }else{
                telem_cmd_in = 0;
            }
        }
    }
}

static u32 telem_override_packet(u32 raw_packet){
    u16 hdr = (u16)raw_packet;
    u8 phys_valid = (hdr == 0x5a73 || hdr == 0x5a41);
    u16 phys_key = phys_valid ? (u16)~(raw_packet >> 16) : 0;
    /* 物理手柄有按键时始终以物理手柄优先，确保急停/人工接管权 */
    if(phys_valid && phys_key != 0){
        telem_vkey = 0;
        telem_vkey_ttl = 0;
        telem_vkey_arm = 0;
        telem_vkey_post = 0;
        return raw_packet;
    }
    if(telem_vkey_arm){
        telem_vkey_arm--;
        return 0xFFFF5A73u;
    }
    if(telem_vkey_ttl){
        u16 kcur = telem_vkey;
        if(--telem_vkey_ttl == 0){
            telem_vkey = 0;
            telem_vkey_post = 10;
        }
        return ((u32)(u16)(~kcur) << 16) | 0x00005A73u;
    }
    if(telem_vkey_post){
        telem_vkey_post--;
        return 0xFFFF5A73u;
    }
    return raw_packet;
}

static u16 telem_build_frame(void){
    u16 p = 0;
    u32 sum = 0;
    int i;
    for(i = 0; i < 12; i++) sum += next_us[i];

    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "@DOG");
    p = t_put_csv_u32(p, frame);
    p = t_put_csv_u32(p, fault);
    p = t_put_csv_u32(p, mask);
    p = t_put_csv_u32(p, phase);
    p = t_put_csv_u32(p, telem_dir);
    p = t_put_csv_u32(p, telem_pos);
    p = t_put_csv_int(p, yaw_delta);
    p = t_put_csv_int(p, fine_step);
    p = t_put_csv_u32(p, cal_leg);
    p = t_put_csv_u32(p, nv_next);
    p = t_put_csv_u32(p, sum);
    for(i = 0; i < 12; i++) p = t_put_csv_u32(p, next_us[i]);
    for(i = 0; i < 12; i++) p = t_put_csv_int(p, xyz_mm[i]);
    for(i = 0; i < 12; i++) p = t_put_csv_int(p, saved_mm[i]);
    for(i = 0; i < 12; i++) p = t_put_csv_int(p, joint_trim[i]);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_hex16(telem_tx_buf, p, TELEM_TX_SZ, telem_key);
    {
        u8 use_run = (drive_mode == DRIVE_RUN || (drive_mode == DRIVE_POSTURE && prev_drive_mode == DRIVE_RUN));
        u8 di = 0;
        if(phase == RUN && telem_dir >= 1 && telem_dir <= 4) di = (u8)(telem_dir - 1);
        else if(phase == RUN && telem_dir >= 5 && telem_dir <= 8) di = (u8)(telem_dir - 5);
        p = t_put_csv_u32(p, use_run ? cfg_run_spd[di] : cfg_walk_spd[di]);
        p = t_put_csv_u32(p, use_run ? cfg_run_amp[di] : cfg_walk_amp[di]);
    }
    p = t_put_csv_u32(p, drive_mode);
    p = t_put_csv_int(p, (int)body_height_mm);
    p = t_put_csv_u32(p, cfg_nv_next);
    p = t_put_csv_u32(p, gait_engine);
    p = t_put_csv_u32(p, (u32)((imu_online ? 1u : 0u) | (imu_baud_idx ? 2u : 0u) | (zero_cal_mode ? 4u : 0u) | (zero_custom ? 8u : 0u)));
    p = t_put_csv_int(p, (int)imu_roll_x10);
    p = t_put_csv_int(p, (int)imu_pitch_x10);
    p = t_put_csv_int(p, (int)imu_gz_x10);
    p = t_put_csv_int(p, imu_dpitch_x100 / 10);
    p = t_put_csv_int(p, imu_droll_x100 / 10);
    p = t_put_csv_int(p, imu_dyaw_x100 / 10);
    p = t_put_csv_int(p, (int)imu_yaw_x10);
    return t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "\r\n");
}

static u16 telem_build_zero_frame(void){
    u16 p = 0;
    int i;
    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "@ZERO");
    p = t_put_csv_u32(p, zero_custom);
    p = t_put_csv_u32(p, zero_cal_mode);
    for(i = 0; i < 12; i++) p = t_put_csv_u32(p, zero_cal_mode ? zero_cal_us[i] : zero_us[i]);
    p = t_put_csv_u32(p, imu_en_mask);
    p = t_put_csv_u32(p, imu_mount_cfg);
    p = t_put_csv_u32(p, imu_kp_pitch);
    p = t_put_csv_u32(p, imu_kp_roll);
    p = t_put_csv_u32(p, imu_kp_yaw);
    p = t_put_csv_int(p, (int)imu_roll_zero_x10);
    p = t_put_csv_int(p, (int)imu_pitch_zero_x10);
    p = t_put_csv_u32(p, imu_baud_pref);
    return t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "\r\n");
}

static u16 telem_build_imudbg_frame(void){
    u16 p = 0;
    u8 i;
    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "@IMUDBG");
    p = t_put_csv_u32(p, imu_online);
    p = t_put_csv_u32(p, imu_baud_idx ? 115200u : 9600u);
    p = t_put_csv_u32(p, imu_proto);
    p = t_put_csv_u32(p, imu_rx_bytes);
    p = t_put_csv_u32(p, imu_pkt_ok);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    for(i = 0; i < 8u; i++){
        p = t_put_hex8(telem_tx_buf, p, TELEM_TX_SZ, imu_last8[(imu_last8_pos + i) & 7u]);
    }
    return t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "\r\n");
}

static u16 telem_build_cfg_frame(void){
    u16 p = 0;
    int i;
    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "@CFG");
    p = t_put_csv_u32(p, drive_mode);
    p = t_put_csv_u32(p, cfg_nv_next);
    p = t_put_csv_int(p, (int)cfg_walk_yaw);
    p = t_put_csv_int(p, (int)cfg_walk_fine);
    p = t_put_csv_int(p, (int)body_height_mm);
    for(i = 0; i < 4; i++){
        p = t_put_csv_u32(p, cfg_walk_spd[i]);
        p = t_put_csv_u32(p, cfg_walk_amp[i]);
    }
    for(i = 0; i < 4; i++){
        p = t_put_csv_u32(p, cfg_run_spd[i]);
        p = t_put_csv_u32(p, cfg_run_amp[i]);
    }
    for(i = 0; i < 12; i++) p = t_put_csv_int(p, (int)pose_joint_us[i]);
    p = t_put_csv_int(p, (int)cfg_run_yaw);
    p = t_put_csv_int(p, (int)cfg_run_fine);
    p = t_put_csv_u32(p, gait_engine);
    p = t_put_csv_u32(p, g2_freq_x10);
    p = t_put_csv_u32(p, g2_stride_mm);
    p = t_put_csv_u32(p, g2_lift_mm);
    p = t_put_csv_u32(p, g2_duty_pct);
    p = t_put_csv_u32(p, g2_turn_deg);
    p = t_put_csv_int(p, (int)g2_yaw_trim_x10);
    p = t_put_csv_int(p, (int)g2_icr_x_mm);
    p = t_put_csv_int(p, (int)g2_x_bias_mm);
    p = t_put_csv_u32(p, g2_slew_us);
    p = t_put_csv_int(p, (int)g2_dh_mm);
    p = t_put_csv_int(p, (int)g2_fine_step);
    p = t_put_csv_int(p, (int)g2_pitch_mm);
    return t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "\r\n");
}

static void telem_send_fault_frame(void){
    t_poll_send_buf(telem_tx_buf, telem_build_frame());
}

static void telem_step(void){
    /* 监控 READY 状态下由串口 $SAVE# 触发的异步 Flash 写入完成 */
    if(telem_save_watch && nv_state != NV_WRITING){
        telem_save_watch = 0;
        if(phase != CALIBRATING){
            if(nv_state == NV_DONE){
                if(memcmp(saved_mm, xyz_mm, 12)) nv_next++;
                memcpy(saved_mm, xyz_mm, 12);
                t_queue_reply("@OK,SAVE", 1, nv_next);
            }else if(nv_state == NV_FAILED){
                if(nv_next < NV_COUNT && !nv_empty(NV_ROW(nv_next))) nv_next++;
                t_queue_reply("@ERR,SAVE", 0, 0);
            }
            nv_state = NV_IDLE;
        }
    }
    /* 在标定模式保存完成后也汇报结果（避免与上面异步写入完成分支同帧重复触发） */
    else if(telem_last_nv_state == NV_WRITING && nv_state == NV_IDLE){
        if(memcmp(saved_mm, xyz_mm, 12) == 0){
            t_queue_reply("@OK,SAVE", 1, nv_next);
        }else{
            t_queue_reply("@ERR,SAVE", 0, 0);
        }
    }
    telem_last_nv_state = nv_state;

    if(telem_cfg_watch && cfg_nv_state != CFG_NV_WRITING){
        u8 was_zero = cfg_save_kind;
        u8 ok = 0;
        telem_cfg_watch = 0;
        if(cfg_nv_state == CFG_NV_DONE){
            ok = was_zero ? zero_nv_valid((int)cfg_nv_next) : cfg_nv_valid((int)cfg_nv_next);
        }
        if(ok){
            cfg_nv_next++;
            if(drive_mode == DRIVE_POSTURE && !zero_cal_mode){
                drive_mode = (prev_drive_mode == DRIVE_RUN) ? DRIVE_RUN : DRIVE_WALK;
            }
            acknowledge(14);
            t_ok_u(was_zero ? "ZSAVE" : "CFG_SAVE", cfg_nv_next);
            if(was_zero) telem_force_zero = 1;
            telem_force_cfg = 1;
        }else{
            if(cfg_nv_next < CFG_NV_COUNT && !cfg_nv_empty(CFG_NV_ROW(cfg_nv_next))) cfg_nv_next++;
            acknowledge(25);
            t_err(was_zero ? "ZSAVE" : "CFG_SAVE");
        }
        cfg_nv_state = CFG_NV_IDLE;
    }

    if(nv_state == NV_WRITING || cfg_nv_state == CFG_NV_WRITING || !t_tx_ready()) return;

    if(telem_reply_pending){
        telem_reply_pending = 0;
        memcpy(telem_tx_buf, telem_reply_buf, telem_reply_len);
        t_tx_start(telem_reply_len);
        return;
    }

    if(telem_force_zero){
        telem_force_zero = 0;
        t_tx_start(telem_build_zero_frame());
        return;
    }

    if(telem_force_imudbg){
        telem_force_imudbg = 0;
        t_tx_start(telem_build_imudbg_frame());
        return;
    }

    if(telem_force_cfg){
        telem_force_cfg = 0;
        t_tx_start(telem_build_cfg_frame());
        return;
    }

    if(telem_force_stat){
        telem_force_stat = 0;
        t_tx_start(telem_build_frame());
        return;
    }

    if(telem_div && ++telem_cnt >= telem_div){
        telem_cnt = 0;
        t_tx_start(telem_build_frame());
    }
}

#ifdef __ARMCC_VERSION
#pragma pop
#endif

#endif /* __TELEMETRY_H__ */
