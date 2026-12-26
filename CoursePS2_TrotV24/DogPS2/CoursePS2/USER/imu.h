/*
 * V28 Yahboom (0x7E 0x23 @ 115200) & Wit-compatible (0x55) 6-axis IMU Driver
 * (USART3 + DMA1_Channel3)
 * Included by main.c only when ENABLE_WEB_TELEMETRY == 1.
 *
 * Pinout (partial remap USART3): PC10 = TX3, PC11 = RX3
 *   IMU TX -> PC11 (RX3), IMU RX -> PC10 (TX3), GND -> GND, 3.3V/5V -> VCC
 *
 * Zero-interrupt DMA circular polling. Full 6-axis Euler + gyro parsing,
 * phase-lead PD+I attitude stabilization, and heading-hold yaw lock.
 */
#ifndef __IMU_H__
#define __IMU_H__

#ifdef __ARMCC_VERSION
#pragma push
#pragma O2
#pragma Ospace
#endif

#define IMU_RX_SZ 128

static volatile u8 imu_rx_buf[IMU_RX_SZ];
static u16 imu_rx_pos;
static u8 imu_pkt[40];
static u8 imu_pkt_idx;
static u8 imu_pkt_len;

static u8 imu_online;
static u32 imu_last_frame;
static u8 imu_baud_idx;     /* 0 = 9600, 1 = 115200 */
static u8 imu_baud_pref;    /* 0 = auto, 1 = 9600, 2 = 115200 */
static u8 imu_baud_ticks;
static u8 imu_proto;        /* 0 = none, 1 = Yahboom 0x7E 0x23, 2 = Wit 0x55 */
static u32 imu_rx_bytes;
static u32 imu_pkt_ok;
static u8 imu_last8[8];
static u8 imu_last8_pos;

static short imu_raw_r_x10;
static short imu_raw_p_x10;
static short imu_raw_y_x10;
static short imu_raw_gx_x10;
static short imu_raw_gy_x10;
static short imu_raw_gz_x10;

static short imu_roll_x10;
static short imu_pitch_x10;
static short imu_yaw_x10;
static short imu_gx_x10;
static short imu_gy_x10;
static short imu_gz_x10;

/* Persistent IMU config (saved in Flash TAG 0x26C3) */
static u8 imu_en_mask;      /* bit0=stand, bit1=g2_pitch, bit2=g2_roll, bit3=g2_yaw */
static u8 imu_mount_cfg;    /* bit0..1=rot(0/90/180/270), bit2=invP, bit3=invR, bit4=invGz */
static u8 imu_kp_pitch = 45;
static u8 imu_kp_roll = 40;
static u8 imu_kp_yaw = 35;
static short imu_roll_zero_x10;
static short imu_pitch_zero_x10;

/* Closed-loop state */
static short imu_yaw_ref_x10;
static u8 imu_yaw_locked;
static u8 imu_g2_active;
static int imu_ipitch_x100;

/* Filtered closed-loop outputs (fixed-point x100: mm*100 or deg*100) */
static int imu_dpitch_x100;
static int imu_droll_x100;
static int imu_dyaw_x100;
static int imu_stand_p_x100;
static int imu_stand_r_x100;

static int imu_clamp_i(int v, int lim){
    if(v > lim) return lim;
    if(v < -lim) return -lim;
    return v;
}

static void imu_apply_baud(u8 idx){
    imu_baud_idx = idx ? 1u : 0u;
    USART3->CR1 = 0;
    /* PCLK1 = 36 MHz: BRR = 36e6 / 9600 = 3750 (0x0EA6), 36e6 / 115200 = 313 (0x0139) */
    USART3->BRR = imu_baud_idx ? 0x0139u : 0x0EA6u;
    USART3->CR2 = 0;
    USART3->CR3 = USART_CR3_DMAR;
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;
    imu_pkt_idx = 0;
}

static void imu_init(void){
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;
    RCC->AHBENR  |= RCC_AHBENR_DMA1EN;
    /* Preserve write-only AFIO->MAPR SWJ_CFG bits (avoid re-enabling JTAG on PA15/PB3/PB4) */
    GPIO_PinRemapConfig(GPIO_PartialRemap_USART3, ENABLE);

    /* PC10 = AF_PP 50MHz (0xB), PC11 = IPU (0x8 + ODR bit 11) */
    GPIOC->CRH = (GPIOC->CRH & ~(0xFFu << 8)) | (0x8Bu << 8);
    GPIOC->BSRR = (1u << 11);

    /* DMA1_Channel3: circular RX */
    DMA1_Channel3->CCR = 0;
    DMA1_Channel3->CPAR = (uint32_t)&USART3->DR;
    DMA1_Channel3->CMAR = (uint32_t)imu_rx_buf;
    DMA1_Channel3->CNDTR = IMU_RX_SZ;
    DMA1_Channel3->CCR = DMA_CCR3_MINC | DMA_CCR3_CIRC | DMA_CCR3_EN;

    imu_rx_pos = 0;
    imu_pkt_idx = 0;
    imu_pkt_len = 0;
    imu_proto = 0;
    imu_rx_bytes = 0;
    imu_pkt_ok = 0;
    imu_last8_pos = 0;
    imu_online = 0;
    imu_baud_ticks = 0;
    imu_yaw_locked = 0;
    imu_g2_active = 0;
    imu_ipitch_x100 = 0;
    /* Default to 115200 bps (Yahboom IMU factory default) unless fixed 9600 is selected */
    imu_apply_baud((imu_baud_pref == 1u) ? 0u : 1u);
}

static void imu_rot_xy(short a, short b, short *oa, short *ob){
    short mr, mp;
    switch(imu_mount_cfg & 3u){
        case 1:  mr = (short)(-b); mp = a;          break;
        case 2:  mr = (short)(-a); mp = (short)(-b); break;
        case 3:  mr = b;           mp = (short)(-a); break;
        default: mr = a;           mp = b;          break;
    }
    if(imu_mount_cfg & 0x04u) mp = (short)(-mp);
    if(imu_mount_cfg & 0x08u) mr = (short)(-mr);
    *oa = mr;
    *ob = mp;
}

static void imu_update_mapped(void){
    short mr, mp, mgx, mgy;
    short my = imu_raw_y_x10, mgz = imu_raw_gz_x10;
    imu_rot_xy(imu_raw_r_x10, imu_raw_p_x10, &mr, &mp);
    imu_rot_xy(imu_raw_gx_x10, imu_raw_gy_x10, &mgx, &mgy);
    if(imu_mount_cfg & 0x10u){
        mgz = (short)(-mgz);
        my  = (short)(-my);
    }
    imu_roll_x10  = (short)(mr - imu_roll_zero_x10);
    imu_pitch_x10 = (short)(mp - imu_pitch_zero_x10);
    imu_yaw_x10   = my;
    imu_gx_x10    = mgx;
    imu_gy_x10    = mgy;
    imu_gz_x10    = mgz;
}

static void imu_zero_now(void){
    short mr, mp;
    imu_rot_xy(imu_raw_r_x10, imu_raw_p_x10, &mr, &mp);
    imu_roll_zero_x10  = (short)imu_clamp_i((int)mr, 450);
    imu_pitch_zero_x10 = (short)imu_clamp_i((int)mp, 450);
    imu_dpitch_x100  = 0;
    imu_droll_x100   = 0;
    imu_dyaw_x100    = 0;
    imu_ipitch_x100  = 0;
    imu_stand_p_x100 = 0;
    imu_stand_r_x100 = 0;
    imu_yaw_locked   = 0;
    imu_update_mapped();
    imu_yaw_ref_x10  = imu_yaw_x10;
}

static short imu_f32_rad_to_deg_x10(const u8 *b){
    union { u32 u; float f; } v;
    v.u = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
    if((v.u & 0x7F800000u) == 0x7F800000u) return 0;
    return (short)imu_clamp_i((int)(v.f * 572.9578f), 1800);
}

static int imu_lpf(int cur, int tgt, int lim, int alpha_pct){
    tgt = imu_clamp_i(tgt, lim);
    return cur + ((tgt - cur) * alpha_pct) / 100;
}

static short imu_s16_scale(const u8 *b, int mul){
    short s = (short)((u16)b[0] | ((u16)b[1] << 8));
    return (short)(((int)s * mul) >> 15);
}

static void imu_poll(void){
    u16 wr = (u16)(IMU_RX_SZ - (u16)DMA1_Channel3->CNDTR);
    if(wr >= IMU_RX_SZ) wr = 0;
    while(imu_rx_pos != wr){
        u8 b = imu_rx_buf[imu_rx_pos++];
        if(imu_rx_pos >= IMU_RX_SZ) imu_rx_pos = 0;
        imu_rx_bytes++;
        imu_last8[imu_last8_pos++ & 7u] = b;
        if(imu_pkt_idx == 0){
            if(b == 0x7Eu || b == 0x55u){ imu_pkt[0] = b; imu_pkt_idx = 1u; imu_pkt_len = 0u; }
        }else if(imu_pkt_idx == 1u && ((imu_pkt[0] == 0x7Eu && b == 0x23u) || (imu_pkt[0] == 0x55u && b >= 0x51u && b <= 0x56u))){
            imu_pkt[1] = b;
            imu_pkt_idx = 2u;
            imu_pkt_len = (imu_pkt[0] == 0x55u) ? 11u : 0u;
        }else if(imu_pkt_idx == 2u && imu_pkt[0] == 0x7Eu && b >= 5u && b <= 40u){
            imu_pkt[2] = b;
            imu_pkt_len = b;
            imu_pkt_idx = 3u;
        }else if(imu_pkt_idx < 2u || (imu_pkt_idx == 2u && imu_pkt[0] == 0x7Eu)){
            if(b == 0x7Eu || b == 0x55u){ imu_pkt[0] = b; imu_pkt_idx = 1u; imu_pkt_len = 0u; }
            else imu_pkt_idx = 0u;
        }else{
            imu_pkt[imu_pkt_idx++] = b;
            if(imu_pkt_idx >= imu_pkt_len){
                u8 i, sum = 0;
                imu_pkt_idx = 0u;
                for(i = 0; i < imu_pkt_len - 1u; i++) sum = (u8)(sum + imu_pkt[i]);
                if(sum == imu_pkt[imu_pkt_len - 1u]){
                    imu_pkt_ok++;
                    if(imu_pkt[0] == 0x7Eu){
                        imu_proto = 1u;
                        if(imu_pkt[3] == 0x26u && imu_pkt_len >= 17u){
                            imu_raw_r_x10 = imu_f32_rad_to_deg_x10(&imu_pkt[4]);
                            imu_raw_p_x10 = imu_f32_rad_to_deg_x10(&imu_pkt[8]);
                            imu_raw_y_x10 = imu_f32_rad_to_deg_x10(&imu_pkt[12]);
                            imu_online = 1u;
                            imu_last_frame = frame;
                            imu_baud_ticks = 0;
                            imu_update_mapped();
                        }else if(imu_pkt[3] == 0x04u && imu_pkt_len >= 23u){
                            imu_raw_gx_x10 = imu_s16_scale(&imu_pkt[10], 20000);
                            imu_raw_gy_x10 = imu_s16_scale(&imu_pkt[12], 20000);
                            imu_raw_gz_x10 = imu_s16_scale(&imu_pkt[14], 20000);
                            imu_update_mapped();
                        }
                    }else{
                        imu_proto = 2u;
                        if(imu_pkt[1] == 0x52u){
                            imu_raw_gx_x10 = imu_s16_scale(&imu_pkt[2], 20000);
                            imu_raw_gy_x10 = imu_s16_scale(&imu_pkt[4], 20000);
                            imu_raw_gz_x10 = imu_s16_scale(&imu_pkt[6], 20000);
                            imu_update_mapped();
                        }else if(imu_pkt[1] == 0x53u){
                            imu_raw_r_x10 = imu_s16_scale(&imu_pkt[2], 1800);
                            imu_raw_p_x10 = imu_s16_scale(&imu_pkt[4], 1800);
                            imu_raw_y_x10 = imu_s16_scale(&imu_pkt[6], 1800);
                            imu_online = 1u;
                            imu_last_frame = frame;
                            imu_baud_ticks = 0;
                            imu_update_mapped();
                        }
                    }
                }
            }
        }
    }
}

/* err_x10: tenths of deg (or deg/s), gain_num/gain_div: output_x100 per err_x10, lim_x100: max abs */
static int imu_db_x100(int err_x10, int db_x10, int gain_num, int gain_div, int lim_x100){
    if(err_x10 > db_x10) err_x10 -= db_x10;
    else if(err_x10 < -db_x10) err_x10 += db_x10;
    else return 0;
    return imu_clamp_i((err_x10 * gain_num) / gain_div, lim_x100);
}

static int imu_decay85(int v){ return (v * 85) / 100; }

static void imu_step_50hz(void){
    int p_p, p_d, r_p, r_d, y_p = 0, y_d;
    if(imu_online && (frame - imu_last_frame > 25u)) imu_online = 0;
    if(!imu_online){
        if(imu_baud_pref == 0u && ++imu_baud_ticks >= 150u){
            imu_baud_ticks = 0;
            imu_apply_baud((u8)(imu_baud_idx ^ 1u));
        }
        imu_dpitch_x100  = imu_decay85(imu_dpitch_x100);
        imu_droll_x100   = imu_decay85(imu_droll_x100);
        imu_dyaw_x100    = imu_decay85(imu_dyaw_x100);
        imu_ipitch_x100  = imu_decay85(imu_ipitch_x100);
        imu_stand_p_x100 = imu_decay85(imu_stand_p_x100);
        imu_stand_r_x100 = imu_decay85(imu_stand_r_x100);
        imu_yaw_locked   = 0;
        imu_g2_active    = 0;
        return;
    }

    /* Pitch PD + leaky I (kills rear sag & provides phase lead against servo lag) */
    p_p = imu_db_x100(imu_pitch_x10, 4, (int)imu_kp_pitch * 5, 10, 1400);
    p_d = imu_clamp_i(((int)imu_gy_x10 * (int)imu_kp_pitch) / 300, 600);
    if(imu_g2_active && (imu_en_mask & 0x02u)){
        imu_ipitch_x100 = imu_clamp_i(imu_ipitch_x100 + ((int)imu_pitch_x10 * (int)imu_kp_pitch) / 600, 1000);
    }else{
        imu_ipitch_x100 = (imu_ipitch_x100 * 92) / 100;
    }
    imu_dpitch_x100 = imu_lpf(imu_dpitch_x100, p_p + p_d + imu_ipitch_x100, 1600, 32);

    /* Roll PD */
    r_p = imu_db_x100(imu_roll_x10, 4, (int)imu_kp_roll * 45, 100, 1200);
    r_d = imu_clamp_i(((int)imu_gx_x10 * (int)imu_kp_roll) / 320, 500);
    imu_droll_x100 = imu_lpf(imu_droll_x100, r_p + r_d, 1200, 32);

    /* Yaw Heading-Hold P + Gz D damping */
    if(imu_yaw_locked){
        int yerr = (int)imu_yaw_x10 - (int)imu_yaw_ref_x10;
        if(yerr > 1800) yerr -= 3600;
        else if(yerr < -1800) yerr += 3600;
        y_p = imu_db_x100(-yerr, 4, (int)imu_kp_yaw * 4, 10, 1000);
    }
    y_d = imu_db_x100(-imu_gz_x10, 10, (int)imu_kp_yaw * 8, 100, 500);
    imu_dyaw_x100 = imu_lpf(imu_dyaw_x100, y_p + y_d, 1200, 30);

    /* Stand leveling (smooth slow response) */
    if(imu_en_mask & 0x01u){
        imu_stand_p_x100 = imu_lpf(imu_stand_p_x100, imu_db_x100(imu_pitch_x10, 6, (int)imu_kp_pitch * 22, 100, 1000), 1000, 5);
        imu_stand_r_x100 = imu_lpf(imu_stand_r_x100, imu_db_x100(imu_roll_x10,  6, (int)imu_kp_roll  * 20, 100, 800),  800,  5);
    }else{
        imu_stand_p_x100 = imu_decay85(imu_stand_p_x100);
        imu_stand_r_x100 = imu_decay85(imu_stand_r_x100);
    }
    imu_g2_active = 0;
}

static int imu_stand_leg_offset(int ch){
    int leg = ch / 3;
    int r_num = (leg < 2) ? 95 : 105; /* 182.4 / 201.0 mm front/rear track proportionality */
    int dh_x100 = ((leg < 2) ? -imu_stand_p_x100 : imu_stand_p_x100) / 2 +
                  (((leg & 1) ? imu_stand_r_x100 : -imu_stand_r_x100) * r_num) / 200;
    int di = (dh_x100 >= 0) ? (dh_x100 + 50) / 100 : (dh_x100 - 50) / 100;
    di = imu_clamp_i(di, 15);
    return height_get(di, ch);
}

#ifdef __ARMCC_VERSION
#pragma pop
#endif

#endif /* __IMU_H__ */
