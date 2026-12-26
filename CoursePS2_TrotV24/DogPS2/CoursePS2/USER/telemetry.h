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

#define TELEM_RX_SZ 128
#define TELEM_TX_SZ 384
#define TELEM_CMD_SZ 96
#define TELEM_KEY_TIMEOUT_FRAMES 15 /* 15 * 20ms = 300ms 看门狗超时自动松键 */

static u8 telem_rx_buf[TELEM_RX_SZ];
static char telem_tx_buf[TELEM_TX_SZ];
static char telem_cmd_buf[TELEM_CMD_SZ];
static u16 telem_rx_pos;
static u8 telem_cmd_len;
static u8 telem_cmd_in;
static u8 telem_div = TELEM_DIV;
static u8 telem_cnt;
static u8 telem_force_stat;
static u8 telem_reply_pending;
static u8 telem_tx_active;
static u8 telem_last_nv_state;
static u8 telem_save_watch;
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

static u16 t_put_hex16(char *dst, u16 pos, u16 cap, u16 v){
    static const char hex[] = "0123456789ABCDEF";
    pos = t_put_ch(dst, pos, cap, hex[(v >> 12) & 0x0F]);
    pos = t_put_ch(dst, pos, cap, hex[(v >> 8) & 0x0F]);
    pos = t_put_ch(dst, pos, cap, hex[(v >> 4) & 0x0F]);
    pos = t_put_ch(dst, pos, cap, hex[v & 0x0F]);
    return pos;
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

static u8 t_streq(const char *a, const char *b){
    while(*a && *b){
        if(*a != *b) return 0;
        a++; b++;
    }
    return (*a == *b);
}

static void t_queue_reply(const char *tag, u8 has_num, u32 num){
    u16 p = 0;
    p = t_put_str(telem_reply_buf, p, sizeof(telem_reply_buf), tag);
    if(has_num){
        p = t_put_ch(telem_reply_buf, p, sizeof(telem_reply_buf), ',');
        p = t_put_u32(telem_reply_buf, p, sizeof(telem_reply_buf), num);
    }
    p = t_put_str(telem_reply_buf, p, sizeof(telem_reply_buf), "\r\n");
    telem_reply_len = p;
    telem_reply_pending = 1;
}

static u8 t_tx_ready(void){
    if(telem_tx_active){
        if(DMA_GetFlagStatus(DMA1_FLAG_TC4) != RESET){
            DMA_ClearFlag(DMA1_FLAG_TC4);
            DMA_Cmd(DMA1_Channel4, DISABLE);
            telem_tx_active = 0;
        }else{
            return 0;
        }
    }
    return 1;
}

static void t_tx_start(u16 len){
    if(len == 0 || nv_state == NV_WRITING) return;
    DMA_ClearFlag(DMA1_FLAG_TC4);
    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA1_Channel4->CMAR = (uint32_t)telem_tx_buf;
    DMA1_Channel4->CNDTR = len;
    DMA_Cmd(DMA1_Channel4, ENABLE);
    telem_tx_active = 1;
}

static void telem_init(void){
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    DMA_InitTypeDef dma;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* PA9: USART1_TX */
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA10: USART1_RX */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* USART1: 115200 8N1, 不使能任何中断（避免与 bsp_usart.c 中 USART1_IRQHandler 冲突） */
    usart.USART_BaudRate = TELEM_BAUD;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    USART_ITConfig(USART1, USART_IT_TXE, DISABLE);

    /* 清空可能由上电浮空毛刺残留的 ORE/RXNE 标志后再开启 DMA RX */
    (void)USART1->SR;
    (void)USART1->DR;

    /* DMA1_Channel5: USART1_RX -> 循环接收缓冲 */
    DMA_DeInit(DMA1_Channel5);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)telem_rx_buf;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = TELEM_RX_SZ;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = DMA_Priority_Medium;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &dma);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* DMA1_Channel4: telem_tx_buf -> USART1_TX */
    DMA_DeInit(DMA1_Channel4);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)telem_tx_buf;
    dma.DMA_DIR = DMA_DIR_PeripheralDST;
    dma.DMA_BufferSize = 0;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_Low;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &dma);

    USART_DMACmd(USART1, USART_DMAReq_Tx | USART_DMAReq_Rx, ENABLE);
    USART_Cmd(USART1, ENABLE);

    telem_rx_pos = 0;
    telem_cmd_len = 0;
    telem_cmd_in = 0;
    telem_div = TELEM_DIV;
    telem_cnt = 0;
    telem_force_stat = 0;
    telem_reply_pending = 0;
    telem_tx_active = 0;
    telem_last_nv_state = NV_IDLE;
    telem_save_watch = 0;
    telem_vkey = 0;
    telem_vkey_ttl = 0;
    telem_vkey_arm = 0;
    telem_vkey_post = 0;
}

static void telem_exec_cmd(const char *cmd){
    char op[16];
    u8 oi = 0;
    const char *p = cmd;
    while(*p && *p != ',' && oi < 15){
        op[oi++] = *p++;
    }
    op[oi] = '\0';
    if(*p == ',') p++;

    /* 急停随时生效：先切断舵机输出，再停 DMA 并轮询刷出确认回执（避免进入 stop() 后回执丢失） */
    if(t_streq(op, "ESTOP")){
        static const char estop_msg[] = "@OK,ESTOP\r\n";
        u8 i;
        fault = 1;
        mask = 0;
        telem_vkey = 0;
        telem_vkey_ttl = 0;
        telem_vkey_arm = 0;
        telem_vkey_post = 0;
        DMA_Cmd(DMA1_Channel4, DISABLE);
        telem_tx_active = 0;
        for(i = 0; estop_msg[i]; i++){
            while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET){}
            USART_SendData(USART1, (uint8_t)estop_msg[i]);
        }
        while(USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET){}
        return;
    }

    if(t_streq(op, "PING")){
        t_queue_reply("@PONG,V24_TELEM", 0, 0);
        return;
    }
    if(t_streq(op, "STAT")){
        telem_force_stat = 1;
        return;
    }
    if(t_streq(op, "RATE")){
        int r;
        if(!t_parse_int(&p, &r) || r < 0 || r > 50){
            t_queue_reply("@ERR,RATE", 0, 0);
            return;
        }
        telem_div = (u8)r;
        telem_cnt = 0;
        t_queue_reply("@OK,RATE", 1, (u32)telem_div);
        return;
    }

    if(fault){
        t_queue_reply("@ERR,FAULT", 0, 0);
        return;
    }

    if(t_streq(op, "STOP")){
        telem_vkey = 0;
        telem_vkey_ttl = 0;
        telem_vkey_arm = 0;
        telem_vkey_post = 10;
        t_queue_reply("@OK,STOP", 0, 0);
        return;
    }

    if(t_streq(op, "KEY")){
        u16 k;
        if(!t_parse_hex16(&p, &k)){
            t_queue_reply("@ERR,KEY", 0, 0);
            return;
        }
        if(k){
            /* 无物理手柄时先补 2 帧中性有效包，确保 motion.h 的 released=1 */
            if(telem_vkey == 0 && telem_vkey_ttl == 0) telem_vkey_arm = 2;
            telem_vkey = k;
            telem_vkey_ttl = TELEM_KEY_TIMEOUT_FRAMES;
            telem_vkey_post = 0;
        }else{
            telem_vkey = 0;
            telem_vkey_ttl = 0;
            telem_vkey_arm = 0;
            telem_vkey_post = 10;
        }
        return;
    }

    if(t_streq(op, "YAW")){
        int d;
        if(!t_parse_int(&p, &d) || YAW_DEFAULT + d < YAW_MIN || YAW_DEFAULT + d > YAW_MAX){
            t_queue_reply("@ERR,YAW", 0, 0);
            return;
        }
        yaw_delta = d;
        t_queue_reply("@OK,YAW", 0, 0);
        return;
    }

    if(t_streq(op, "FINE")){
        int s;
        if(!t_parse_int(&p, &s) || s < -FINE_MAX || s > FINE_MAX){
            t_queue_reply("@ERR,FINE", 0, 0);
            return;
        }
        fine_step = s;
        if(phase == READY) phase = ADJUSTING;
        t_queue_reply("@OK,FINE", 0, 0);
        return;
    }

    if(t_streq(op, "XYZ")){
        int leg, dx, dy, dz;
        mm_t tmp[12];
        if(!t_parse_int(&p, &leg) || leg < 0 || leg > 3 || *p++ != ',' ||
           !t_parse_int(&p, &dx)  || *p++ != ',' ||
           !t_parse_int(&p, &dy)  || *p++ != ',' ||
           !t_parse_int(&p, &dz)){
            t_queue_reply("@ERR,XYZ", 0, 0);
            return;
        }
        memcpy(tmp, xyz_mm, 12);
        tmp[3*leg]   = (mm_t)dx;
        tmp[3*leg+1] = (mm_t)dy;
        tmp[3*leg+2] = (mm_t)dz;
        if(dx < -CAL_RADIUS || dx > CAL_RADIUS ||
           dy < -CAL_RADIUS || dy > CAL_RADIUS ||
           dz < -CAL_RADIUS || dz > CAL_RADIUS ||
           !make_trim(tmp, joint_trim)){
            t_queue_reply("@ERR,XYZ", 0, 0);
            return;
        }
        memcpy(xyz_mm, tmp, 12);
        if(phase == READY) phase = ADJUSTING;
        t_queue_reply("@OK,XYZ", 0, 0);
        return;
    }

    if(t_streq(op, "XYZALL")){
        int i, v;
        mm_t tmp[12];
        for(i = 0; i < 12; i++){
            if(!t_parse_int(&p, &v) || v < -CAL_RADIUS || v > CAL_RADIUS){
                t_queue_reply("@ERR,XYZALL", 0, 0);
                return;
            }
            if(i < 11 && *p++ != ','){
                t_queue_reply("@ERR,XYZALL", 0, 0);
                return;
            }
            tmp[i] = (mm_t)v;
        }
        if(!make_trim(tmp, joint_trim)){
            t_queue_reply("@ERR,XYZALL", 0, 0);
            return;
        }
        memcpy(xyz_mm, tmp, 12);
        if(phase == READY) phase = ADJUSTING;
        t_queue_reply("@OK,XYZALL", 0, 0);
        return;
    }

    if(t_streq(op, "REVERT")){
        if(!make_trim(saved_mm, joint_trim)){
            t_queue_reply("@ERR,REVERT", 0, 0);
            return;
        }
        memcpy(xyz_mm, saved_mm, 12);
        if(phase == READY) phase = ADJUSTING;
        t_queue_reply("@OK,REVERT", 0, 0);
        return;
    }

    if(t_streq(op, "ZERO")){
        mm_t tmp[12];
        memset(tmp, 0, 12);
        if(!make_trim(tmp, joint_trim)){
            t_queue_reply("@ERR,ZERO", 0, 0);
            return;
        }
        memcpy(xyz_mm, tmp, 12);
        if(phase == READY) phase = ADJUSTING;
        t_queue_reply("@OK,ZERO", 0, 0);
        return;
    }

    if(t_streq(op, "SAVE")){
        if((phase == READY || phase == CALIBRATING) && mask == 4095 && nv_state == NV_IDLE){
            nv_start();
            if(nv_state == NV_DONE){
                if(memcmp(saved_mm, xyz_mm, 12)) nv_next++;
                memcpy(saved_mm, xyz_mm, 12);
                nv_state = NV_IDLE;
                t_queue_reply("@OK,SAVE", 1, nv_next);
            }else if(nv_state == NV_WRITING){
                telem_save_watch = 1;
                t_queue_reply("@INFO,SAVING", 0, 0);
            }else{
                if(nv_next < NV_COUNT && !nv_empty(NV_ROW(nv_next))) nv_next++;
                nv_state = NV_IDLE;
                t_queue_reply("@ERR,SAVE", 0, 0);
            }
        }else{
            t_queue_reply("@ERR,SAVE", 0, 0);
        }
        return;
    }

    t_queue_reply("@ERR,CMD", 0, 0);
}

static void telem_rx_poll(void){
    u16 wr = (u16)(TELEM_RX_SZ - DMA_GetCurrDataCounter(DMA1_Channel5));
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

    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "@DOG,");
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, frame);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, fault);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, mask);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, phase);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, telem_dir);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, telem_pos);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_int(telem_tx_buf, p, TELEM_TX_SZ, yaw_delta);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_int(telem_tx_buf, p, TELEM_TX_SZ, fine_step);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, cal_leg);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, nv_next);
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, sum);

    for(i = 0; i < 12; i++){
        p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
        p = t_put_u32(telem_tx_buf, p, TELEM_TX_SZ, next_us[i]);
    }
    for(i = 0; i < 12; i++){
        p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
        p = t_put_int(telem_tx_buf, p, TELEM_TX_SZ, xyz_mm[i]);
    }
    for(i = 0; i < 12; i++){
        p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
        p = t_put_int(telem_tx_buf, p, TELEM_TX_SZ, saved_mm[i]);
    }
    for(i = 0; i < 12; i++){
        p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
        p = t_put_int(telem_tx_buf, p, TELEM_TX_SZ, joint_trim[i]);
    }
    p = t_put_ch(telem_tx_buf, p, TELEM_TX_SZ, ',');
    p = t_put_hex16(telem_tx_buf, p, TELEM_TX_SZ, telem_key);
    p = t_put_str(telem_tx_buf, p, TELEM_TX_SZ, "\r\n");
    return p;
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
    /* 在标定模式保存完成后也汇报结果 */
    if(telem_last_nv_state == NV_WRITING && nv_state == NV_IDLE && !telem_save_watch){
        if(memcmp(saved_mm, xyz_mm, 12) == 0){
            t_queue_reply("@OK,SAVE", 1, nv_next);
        }else{
            t_queue_reply("@ERR,SAVE", 0, 0);
        }
    }
    telem_last_nv_state = nv_state;

    if(nv_state == NV_WRITING || !t_tx_ready()) return;

    if(telem_reply_pending){
        telem_reply_pending = 0;
        memcpy(telem_tx_buf, telem_reply_buf, telem_reply_len);
        t_tx_start(telem_reply_len);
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

#endif /* __TELEMETRY_H__ */
