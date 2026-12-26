/* Same joint on all four legs, separated by 10 frames. */
static u16 center_step(void){
    static u8 ticks;
    ticks++;
    return ticks<=10?0x249:(ticks<=20?0x6db:0xfff);
}
