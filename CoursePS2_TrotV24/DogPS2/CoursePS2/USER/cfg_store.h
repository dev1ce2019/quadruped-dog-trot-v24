/*
 * V25 可选持久化配置存储模块（仅 ENABLE_WEB_TELEMETRY==1 时由 main.c 包含）
 *
 * 独立 Flash 分区: 0x08037000 .. 0x08037FFF (4 KiB = 2 页 × 2 KiB)
 *   - 与 V24 原有 XYZ 标定区 0x08038000..0x0803FFFF (32 KiB) 完全物理隔离
 *   - 链接器 IROM1 已缩减为 0x08000000..0x08036FFF (0x37000)
 *   - 追加式日志: 64 字节/条 (32 半字)，共 64 条槽位，CRC16-CCITT + 0x5AA5 提交标记
 *   - 每帧 TIM1 末尾空闲窗口最多编程 1 个半字（32 帧 ≈ 0.64s 完成），零抖动
 *   - 若 64 槽位写满，仅允许在 IDLE (mask=0) 状态下安全擦除本 4 KiB 配置页后重头写入
 */
#ifndef __CFG_STORE_H__
#define __CFG_STORE_H__

#ifdef __ARMCC_VERSION
#pragma push
#pragma O2
#pragma Ospace
#endif

#define CFG_NV_FIRST    0x08037000ul
#define CFG_NV_PAGES    2u
#define CFG_NV_PAGE_SZ  0x800ul
#define CFG_NV_COUNT    64u
#define CFG_NV_TAG      0x25C1u
#define CFG_NV_COMMIT   0x5AA5u
#define CFG_NV_ROW(n)   ((volatile u16 *)(CFG_NV_FIRST + 64ul * (u32)(n)))

static volatile u8 cfg_nv_index;
static volatile u16 cfg_nv_buf[32];
static volatile u16 cfg_nv_next;

static u8 pose_check_budget(signed char h_mm, const signed char *j_off, int f_step){
    int k, sum = 0;
    if(h_mm < HEIGHT_MIN_MM || h_mm > HEIGHT_MAX_MM) return 0;
    if(f_step < -FINE_MAX || f_step > FINE_MAX) return 0;
    for(k = 0; k < 12; k++){
        int v;
        if(j_off[k] < -JOINT_OFF_MAX || j_off[k] > JOINT_OFF_MAX) return 0;
        v = (int)midpose[k] + (int)height_us[(int)h_mm - HEIGHT_MIN_MM][k] +
            (int)j_off[k] + (int)fine_us[f_step + FINE_MAX][k] + (int)joint_trim[k];
        sum += servo_clamp(k, v);
    }
    return sum <= 19450;
}

static void cfg_defaults(void){
    u8 i;
    if(drive_mode == DRIVE_POSTURE) drive_mode = prev_drive_mode;
    else drive_mode = DRIVE_WALK;
    prev_drive_mode = drive_mode;
    for(i = 0; i < 4; i++){
        cfg_walk_spd[i] = 100;
        cfg_walk_amp[i] = 100;
        cfg_run_spd[i] = (i < 2) ? 115 : 110;
        cfg_run_amp[i] = 100;
    }
    yaw_delta = 0;
    body_height_mm = 0;
    memset(pose_joint_us, 0, sizeof(pose_joint_us));
}

static u16 cfg_crc(const volatile u16 *p){
    u16 crc = 0xFFFFu;
    int i, j;
    for(i = 0; i < 30; i++){
        crc ^= p[i];
        for(j = 0; j < 16; j++){
            crc = (u16)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
        }
    }
    return crc;
}

static u8 cfg_nv_empty(const volatile u16 *p){
    int i;
    for(i = 0; i < 32; i++){
        if(p[i] != 0xFFFFu) return 0;
    }
    return 1;
}

static void cfg_pack(volatile u16 *b, u16 slot){
    int i;
    u8 save_mode = (drive_mode == DRIVE_POSTURE) ? prev_drive_mode : drive_mode;
    if(save_mode > DRIVE_RUN) save_mode = DRIVE_WALK;
    b[0] = CFG_NV_TAG;
    b[1] = slot;
    b[2] = (u16)((u16)save_mode | ((u16)(yaw_delta + 64) << 8));
    b[3] = (u16)((u16)(fine_step + 16) | ((u16)((int)body_height_mm + 64) << 8));
    for(i = 0; i < 4; i++){
        b[4 + i] = (u16)((u16)cfg_walk_spd[i] | ((u16)cfg_walk_amp[i] << 8));
        b[8 + i] = (u16)((u16)cfg_run_spd[i]  | ((u16)cfg_run_amp[i]  << 8));
    }
    for(i = 0; i < 6; i++){
        b[12 + i] = (u16)((u16)((int)pose_joint_us[2 * i] + 128) |
                          ((u16)((int)pose_joint_us[2 * i + 1] + 128) << 8));
    }
    for(i = 18; i < 30; i++) b[i] = 0;
    b[30] = cfg_crc(b);
    b[31] = CFG_NV_COMMIT;
}

static u8 cfg_nv_valid(int n){
    const volatile u16 *p = CFG_NV_ROW(n);
    u8 mode, ws[4], wa[4], rs[4], ra[4];
    int yd, fs, hm, i;
    signed char j_off[12];
    if(p[0] != CFG_NV_TAG || p[1] != (u16)n || p[31] != CFG_NV_COMMIT || p[30] != cfg_crc(p)){
        return 0;
    }
    mode = (u8)(p[2] & 0xFFu);
    yd = (int)(p[2] >> 8) - 64;
    fs = (int)(p[3] & 0xFFu) - 16;
    hm = (int)(p[3] >> 8) - 64;
    if(mode > DRIVE_RUN) return 0;
    if(YAW_DEFAULT + yd < YAW_MIN || YAW_DEFAULT + yd > YAW_MAX) return 0;
    if(fs < -FINE_MAX || fs > FINE_MAX) return 0;
    if(hm < HEIGHT_MIN_MM || hm > HEIGHT_MAX_MM) return 0;
    for(i = 0; i < 4; i++){
        ws[i] = (u8)(p[4 + i] & 0xFFu);
        wa[i] = (u8)(p[4 + i] >> 8);
        rs[i] = (u8)(p[8 + i] & 0xFFu);
        ra[i] = (u8)(p[8 + i] >> 8);
        if(ws[i] < WALK_SPD_MIN || ws[i] > WALK_SPD_MAX) return 0;
        if(wa[i] < WALK_AMP_MIN || wa[i] > WALK_AMP_MAX) return 0;
        if(rs[i] < RUN_SPD_MIN  || rs[i] > RUN_SPD_MAX)  return 0;
        if(ra[i] < RUN_AMP_MIN  || ra[i] > RUN_AMP_MAX)  return 0;
    }
    for(i = 0; i < 6; i++){
        int a = (int)(p[12 + i] & 0xFFu) - 128;
        int b = (int)(p[12 + i] >> 8) - 128;
        if(a < -JOINT_OFF_MAX || a > JOINT_OFF_MAX) return 0;
        if(b < -JOINT_OFF_MAX || b > JOINT_OFF_MAX) return 0;
        j_off[2 * i] = (signed char)a;
        j_off[2 * i + 1] = (signed char)b;
    }
    if(!pose_check_budget((signed char)hm, j_off, fs)) return 0;

    drive_mode = mode;
    prev_drive_mode = mode;
    yaw_delta = yd;
    fine_step = fs;
    body_height_mm = (signed char)hm;
    for(i = 0; i < 4; i++){
        cfg_walk_spd[i] = ws[i];
        cfg_walk_amp[i] = wa[i];
        cfg_run_spd[i] = rs[i];
        cfg_run_amp[i] = ra[i];
    }
    memcpy(pose_joint_us, j_off, 12);
    return 1;
}

static void cfg_load(void){
    int i;
    u16 size = *(volatile u16 *)0x1FFFF7E0ul;
    u8 foreign = 0;
    cfg_nv_next = CFG_NV_COUNT;
    cfg_nv_state = CFG_NV_IDLE;
    if(size != 256 && size != 384 && size != 512) return;
    cfg_nv_next = 0;
    for(i = 0; i < (int)CFG_NV_COUNT; i++){
        const volatile u16 *p = CFG_NV_ROW(i);
        if(cfg_nv_empty(p)) continue;
        if(p[0] != CFG_NV_TAG) foreign = 1;
        cfg_nv_next = (u16)(i + 1);
    }
    for(i = (int)cfg_nv_next - 1; i >= 0; i--){
        if(cfg_nv_valid(i)) break;
    }
    if(foreign) cfg_nv_next = CFG_NV_COUNT;
}

static u8 cfg_erase_idle_pages(void){
    u32 p;
    if(phase != IDLE || mask != 0 || fault) return 0;
    if(!(RCC->CR & RCC_CR_HSIRDY) || (FLASH->SR & FLASH_SR_BSY)) return 0;
    TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);
    if(FLASH->CR & FLASH_CR_LOCK){
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    if(FLASH->CR & FLASH_CR_LOCK){
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
        TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
        return 0;
    }
    for(p = 0; p < CFG_NV_PAGES; p++){
        u32 addr = CFG_NV_FIRST + p * CFG_NV_PAGE_SZ;
        u32 sr;
        FLASH->SR = FLASH_SR_PGERR | FLASH_SR_WRPRTERR | FLASH_SR_EOP;
        FLASH->CR = FLASH_CR_PER;
        FLASH->AR = addr;
        FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;
        while(FLASH->SR & FLASH_SR_BSY){}
        sr = FLASH->SR;
        if((sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) || !(sr & FLASH_SR_EOP)){
            FLASH->CR = FLASH_CR_LOCK;
            TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
            TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
            return 0;
        }
    }
    FLASH->CR = FLASH_CR_LOCK;
    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
    cfg_nv_next = 0;
    return 1;
}

static void cfg_save_start(void){
    if(cfg_nv_next >= CFG_NV_COUNT){
        /* 0x08037000..0x08037FFF 由链接器独占隔离；仅在 IDLE 时安全擦除本 4KiB 配置页 */
        if(!cfg_erase_idle_pages()){
            cfg_nv_state = CFG_NV_FAILED;
            return;
        }
    }
    if(cfg_nv_next >= CFG_NV_COUNT || !cfg_nv_empty(CFG_NV_ROW(cfg_nv_next))){
        cfg_nv_state = CFG_NV_FAILED;
        return;
    }
    cfg_pack(cfg_nv_buf, cfg_nv_next);
    cfg_nv_index = 0;
    cfg_nv_state = CFG_NV_WRITING;
}

static void cfg_gap(void){
    volatile u16 *dest;
    u16 value;
    u32 sr;
    if(cfg_nv_state != CFG_NV_WRITING) return;
    if(cfg_nv_index >= 32 || cfg_nv_next >= CFG_NV_COUNT || fault ||
       !(mask == 0 || mask == 4095) ||
       !(RCC->CR & RCC_CR_HSIRDY) || (FLASH->SR & FLASH_SR_BSY) ||
       TIM1->CNT + 300u >= TIM1->ARR || (TIM1->SR & TIM_SR_UIF)){
        cfg_nv_state = CFG_NV_FAILED;
        return;
    }
    dest = CFG_NV_ROW(cfg_nv_next) + cfg_nv_index;
    value = cfg_nv_buf[cfg_nv_index];
    if(*dest != 0xFFFFu){ cfg_nv_state = CFG_NV_FAILED; return; }
    if(FLASH->CR & FLASH_CR_LOCK){
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    if(FLASH->CR & FLASH_CR_LOCK){ cfg_nv_state = CFG_NV_FAILED; return; }
    FLASH->SR = FLASH_SR_PGERR | FLASH_SR_WRPRTERR | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PG;
    *dest = value;
    while(FLASH->SR & FLASH_SR_BSY){}
    sr = FLASH->SR;
    FLASH->CR = FLASH_CR_LOCK;
    if((sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) || !(sr & FLASH_SR_EOP) || *dest != value){
        cfg_nv_state = CFG_NV_FAILED;
        return;
    }
    if(++cfg_nv_index == 32) cfg_nv_state = CFG_NV_DONE;
}

#ifdef __ARMCC_VERSION
#pragma pop
#endif

#endif /* __CFG_STORE_H__ */
