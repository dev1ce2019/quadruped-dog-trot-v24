#ifndef __TELEMETRY_CFG_H__
#define __TELEMETRY_CFG_H__

/*
 * USB 串口 / Web Serial 遥测与在线调参开关
 *
 *   1 = 开启 USART1 / 板载 USB 转串口 (CH340, PA9 TX / PA10 RX) DMA 轮询遥测与安全在线调参（当前默认开启）
 *   0 = 完全关闭：恢复与原版 CoursePS2_TrotV24 100% 一致的编译行为和时序
 *
 * 使用步骤:
 *   1. 保持 ENABLE_WEB_TELEMETRY 为 1，在 Keil 中 Rebuild（生成新 OBJ/CoursePS2.hex）
 *   2. 用 FlyMcu 通过 USB 串口烧录（切勿整片擦除，以保留 0x08038000 处的标定记录）
 *   3. 关闭 FlyMcu 释放串口，双击根目录 "启动步态调试上位机.bat"
 *   4. 在网页右上角选择 115200 bps，点击 "连接串口" 并选择对应 COM 口
 */
#define ENABLE_WEB_TELEMETRY 1

/* 默认遥测上报分频: 50Hz / TELEM_DIV (5 -> 10Hz, 1 -> 50Hz, 0 -> 暂停主动上报) */
#define TELEM_DIV 5

/* USART1 波特率（复用板载下载口 PA9 TX / PA10 RX） */
#define TELEM_BAUD 115200

#endif /* __TELEMETRY_CFG_H__ */
