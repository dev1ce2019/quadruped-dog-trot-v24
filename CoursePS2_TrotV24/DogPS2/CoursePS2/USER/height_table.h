/* V28 compact 10mm-node IK body height table (-30..+20 mm, <= 1 us max error).
 * Columns: [FL_H, FL_K, HL_H, HL_K, HR_H, HR_K]; Roll==0, FR==-FL.
 */
#ifndef __HEIGHT_TABLE_H__
#define __HEIGHT_TABLE_H__
#define HEIGHT_MIN_MM (-30)
#define HEIGHT_MAX_MM 20
#define HEIGHT_KNOTS  6
static const short height_us6[HEIGHT_KNOTS][6] = {
    {126,187,126,189,-125,-196}, /* -30 mm */
    {83,127,83,128,-83,-132},    /* -20 mm */
    {41,64,41,65,-42,-67},       /* -10 mm */
    {0,0,0,0,0,0},               /*   0 mm */
    {-42,-66,-42,-67,43,70},     /* +10 mm */
    {-84,-136,-84,-137,86,144},  /* +20 mm */
};
static int height_get(int h_mm, int ch){
    static const signed char col_map[12] = {-1,0,1,-1,0,1,-1,2,3,-1,4,5};
    int col, idx, k, rem, v;
    if((unsigned)ch >= 12u) return 0;
    col = col_map[ch];
    if(col < 0) return 0;
    if(h_mm < HEIGHT_MIN_MM) h_mm = HEIGHT_MIN_MM;
    else if(h_mm > HEIGHT_MAX_MM) h_mm = HEIGHT_MAX_MM;
    idx = h_mm - HEIGHT_MIN_MM;
    k = idx / 10;
    rem = idx - k * 10;
    v = (int)height_us6[k][col];
    if(rem){
        int dv = (int)height_us6[k + 1][col] - v;
        v += (dv * rem + ((dv >= 0) ? 5 : -5)) / 10;
    }
    return (ch == 4 || ch == 5) ? -v : v;
}
#endif /* __HEIGHT_TABLE_H__ */
