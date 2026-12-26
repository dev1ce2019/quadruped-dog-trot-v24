/*
 * Gait 2 (V28): Real-Time 3D-IK + Early-Land Quintic + SE(2) ICR + IMU Stance-Weighted Engine
 * Included by main.c only when ENABLE_WEB_TELEMETRY == 1.
 *
 * Self-contained single-precision polynomial math (< 0.007 us max PWM error,
 * zero libm dependency). Uses exact V24 leg geometry & standing reference angles.
 */
#ifndef __GAIT2_H__
#define __GAIT2_H__

#ifdef __ARMCC_VERSION
#pragma push
#pragma O2
#pragma Ospace
#endif

#define G2_PI       3.14159265f
#define G2_TWO_PI   6.28318531f
#define G2_HALF_PI  1.57079633f
#define G2_DEG2RAD  0.01745329f
#define G2_US_RAD   636.619772f /* (180/PI) / 0.09 us/deg */

#define G2_FREQ_MIN   10   /* 1.0 Hz */
#define G2_FREQ_MAX   33   /* 3.3 Hz */
#define G2_STRIDE_MIN 30   /* mm */
#define G2_STRIDE_MAX 100  /* mm */
#define G2_LIFT_MIN   12   /* mm */
#define G2_LIFT_MAX   44   /* mm */
#define G2_DUTY_MIN   45   /* % */
#define G2_DUTY_MAX   68   /* % */
#define G2_TURN_MIN   10   /* deg/stride */
#define G2_TURN_MAX   38   /* deg/stride */
#define G2_YAW_MIN   -150  /* 0.1 deg/stride */
#define G2_YAW_MAX    150  /* 0.1 deg/stride */
#define G2_ICRX_MIN  -60   /* mm */
#define G2_ICRX_MAX   60   /* mm */
#define G2_XBIAS_MIN -30   /* mm */
#define G2_XBIAS_MAX  10   /* mm */
#define G2_SLEW_MIN   30   /* us/frame */
#define G2_SLEW_MAX   95   /* us/frame */
#define G2_DH_MIN    -20   /* mm */
#define G2_DH_MAX     10   /* mm */
#define G2_PITCH_MIN -20   /* mm (+: lower front / raise rear) */
#define G2_PITCH_MAX  20   /* mm */

static u8 g2_freq_x10 = 12;
static u8 g2_stride_mm = 56;
static u8 g2_lift_mm = 28;
static u8 g2_duty_pct = 62;
static u8 g2_turn_deg = 20;
static u8 g2_slew_us = 58;
static signed char g2_pitch_mm = 0;
static signed char g2_icr_x_mm = -20;
static signed char g2_x_bias_mm = -12;
static signed char g2_dh_mm = 0;
static signed char g2_fine_step = 0;
static short g2_yaw_trim_x10 = 0;

static float g2_phase_f = 0.0f;
static u8 g2_ramp_cnt = 0;

static void g2_defaults(void){
    g2_freq_x10 = 12;
    g2_stride_mm = 56;
    g2_lift_mm = 28;
    g2_duty_pct = 62;
    g2_turn_deg = 20;
    g2_slew_us = 58;
    g2_pitch_mm = 0;
    g2_icr_x_mm = -20;
    g2_x_bias_mm = -12;
    g2_dh_mm = 0;
    g2_fine_step = 0;
    g2_yaw_trim_x10 = 0;
}

static u8 g2_params_valid(int freq, int stride, int lift, int duty, int turn,
                          int yaw_x10, int icr_x, int x_bias, int slew,
                          int dh, int fine, int pitch){
    if(freq < G2_FREQ_MIN || freq > G2_FREQ_MAX) return 0;
    if(stride < G2_STRIDE_MIN || stride > G2_STRIDE_MAX) return 0;
    if(lift < G2_LIFT_MIN || lift > G2_LIFT_MAX) return 0;
    if(duty < G2_DUTY_MIN || duty > G2_DUTY_MAX) return 0;
    if(turn < G2_TURN_MIN || turn > G2_TURN_MAX) return 0;
    if(yaw_x10 < G2_YAW_MIN || yaw_x10 > G2_YAW_MAX) return 0;
    if(icr_x < G2_ICRX_MIN || icr_x > G2_ICRX_MAX) return 0;
    if(x_bias < G2_XBIAS_MIN || x_bias > G2_XBIAS_MAX) return 0;
    if(slew < G2_SLEW_MIN || slew > G2_SLEW_MAX) return 0;
    if(dh < G2_DH_MIN || dh > G2_DH_MAX) return 0;
    if(fine < -FINE_MAX || fine > FINE_MAX) return 0;
    if(pitch < G2_PITCH_MIN || pitch > G2_PITCH_MAX) return 0;
    return 1;
}

/* ---- Compact single-precision math (zero libm) ---- */
static float g2_sqrtf(float x){
    float v, s, g;
    int i;
    if(x <= 0.0f) return 0.0f;
    v = x;
    s = 1.0f;
    while(v > 4.0f){ v *= 0.25f; s *= 2.0f; }
    while(v < 0.25f){ v *= 4.0f; s *= 0.5f; }
    g = 0.5f * (v + 1.0f);
    for(i = 0; i < 5; i++){
        g = 0.5f * (g + v / g);
    }
    return g * s;
}

static float g2_sinf(float x){
    int k = (int)(x / G2_TWO_PI);
    float x2;
    x -= (float)k * G2_TWO_PI;
    if(x > G2_PI) x -= G2_TWO_PI;
    else if(x < -G2_PI) x += G2_TWO_PI;
    if(x > G2_HALF_PI) x = G2_PI - x;
    else if(x < -G2_HALF_PI) x = -G2_PI - x;
    x2 = x * x;
    return x * (1.0f + x2 * (-0.16666667f + x2 * (0.008333333f + x2 * (-0.0001984127f + x2 * 0.000002755732f))));
}

static float g2_cosf(float x){
    return g2_sinf(x + G2_HALF_PI);
}

static float g2_atanf(float z){
    float z2;
    if(z > 1.0f){
        return G2_HALF_PI - g2_atanf(1.0f / z);
    }
    z2 = z * z;
    /* Abramowitz & Stegun 4.4.49 */
    return z * (0.9998660f + z2 * (-0.3302995f + z2 * (0.1801410f + z2 * (-0.0851330f + z2 * 0.0208351f))));
}

static float g2_atan2f(float y, float x){
    if(x > 0.0f){
        return (y >= 0.0f) ? g2_atanf(y / x) : -g2_atanf(-y / x);
    }
    if(x < 0.0f){
        return (y >= 0.0f) ? (G2_PI - g2_atanf(y / (-x))) : (-G2_PI + g2_atanf((-y) / (-x)));
    }
    if(y > 0.0f) return G2_HALF_PI;
    if(y < 0.0f) return -G2_HALF_PI;
    return 0.0f;
}

static float g2_acosf(float x){
    if(x >= 1.0f) return 0.0f;
    if(x <= -1.0f) return G2_PI;
    return g2_atan2f(g2_sqrtf(1.0f - x * x), x);
}

static const float g2_hip_x[4] = {114.9f, 114.9f, -114.9f, -114.9f};

static void g2_ik_leg(int i, float x, float y, float h, u16 *out3){
    static const signed char g2_signs[12] = {1,-1,1, 1,1,-1, -1,-1,1, -1,1,-1};
    static const float g2_hip_y[4]   = {27.0f, -27.0f, 27.0f, -27.0f};
    static const float g2_hip_z[4]   = {139.3f, 139.3f, 142.3f, 142.3f};
    static const float g2_lat_c[4]   = {64.2f, -64.2f, 73.5f, -73.5f};
    static const float g2_ref[4][3]  = {
        {0.0f, -1.0914744f, 1.9253557f},
        {0.0f, -1.0914744f, 1.9253557f},
        {0.0f, -1.0719187f, 1.8944600f},
        {0.0f, -0.9997387f, 1.7781822f}
    };
    u8 sym_hr = (zero_custom && i == 3) ? 1u : 0u;
    float dx = x - g2_hip_x[i];
    float dy = y - g2_hip_y[i];
    float c = g2_lat_c[i];
    float z = g2_hip_z[i] - ((i == 3 && !sym_hr) ? (h - 11.0f) : h);
    float disc = z * z + dy * dy - c * c;
    float f, roll, ck, knee, hip, ang[3];
    const float *ref = sym_hr ? g2_ref[2] : g2_ref[i];
    int j;

    if(disc < 100.0f) disc = 100.0f;
    f = g2_sqrtf(disc);
    roll = g2_atan2f(dy, z) - g2_atan2f(c, f);

    /* LINK_A = 110.0, LINK_B = 131.8: A^2 + B^2 = 29471.24, 2*A*B = 28996.0 */
    ck = (dx * dx + f * f - 29471.24f) / 28996.0f;
    if(ck > 0.9995f) ck = 0.9995f;
    else if(ck < -0.9995f) ck = -0.9995f;
    knee = g2_acosf(ck);
    hip = g2_atan2f(dx, f) - g2_atan2f(131.8f * g2_sinf(knee), 110.0f + 131.8f * g2_cosf(knee));

    ang[0] = roll;
    ang[1] = hip;
    ang[2] = knee;
    for(j = 0; j < 3; j++){
        int k = 3 * i + j;
        float df = (ang[j] - ref[j]) * G2_US_RAD;
        int delta = (df >= 0.0f) ? (int)(df + 0.5f) : (int)(df - 0.5f);
        out3[j] = (u16)servo_clamp(k, (int)zero_us[k] + (int)g2_signs[k] * delta);
    }
}

static void g2_eval_frame(u8 g2_dir_idx, u16 *out12){
    static const float g2_stand_y[4] = {91.2f, -91.2f, 100.5f, -100.5f};
    static const float g2_off[4]     = {0.0f, 0.5f, 0.5f, 0.0f};
    static const signed char s_k[8]  = {100,-100,0,0, 72,72,-72,-72};
    static const signed char t_k[8]  = {0,0,100,-100, 50,-50,50,-50};
    float stride = (float)g2_stride_mm;
    float turn = (float)g2_turn_deg;
    float yaw_t = (float)g2_yaw_trim_x10 * 0.1f;
    float S = 0.0f, Y = 0.0f;
    float ramp, H, pitch_st, p_imu, r_imu, duty, sw, xb, dh;
    int i;

    if(g2_dir_idx <= 1u && imu_online && (imu_en_mask & 0x08u)){
        if(!imu_yaw_locked){
            imu_yaw_ref_x10 = imu_yaw_x10;
            imu_yaw_locked = 1u;
        }
    }else{
        imu_yaw_locked = 0u;
    }

    if(g2_dir_idx < 8u){
        S = stride * (float)s_k[g2_dir_idx] * 0.01f;
        Y = turn   * (float)t_k[g2_dir_idx] * 0.01f;
        if(g2_dir_idx == 0u || g2_dir_idx == 4u || g2_dir_idx == 5u) Y += yaw_t;
        if(g2_dir_idx <= 1u && (imu_en_mask & 0x08u)) Y += (float)imu_dyaw_x100 * 0.01f;
    }

    /* Tilt guard: shrink stride smoothly when chassis tilts past 12 deg */
    if(imu_online && (imu_en_mask & 0x06u)){
        int ap = (imu_pitch_x10 < 0) ? -imu_pitch_x10 : imu_pitch_x10;
        int ar = (imu_roll_x10  < 0) ? -imu_roll_x10  : imu_roll_x10;
        int mt = (ap > ar) ? ap : ar;
        if(mt > 120){
            int sc = 1000 - ((mt - 120) * 13) / 2;
            if(sc < 350) sc = 350;
            S *= (float)sc * 0.001f;
        }
    }

    ramp = (g2_ramp_cnt < 20u) ? ((float)(g2_ramp_cnt + 1u) * 0.05f) : 1.0f;
    S *= ramp;
    Y *= ramp;
    H = (float)g2_lift_mm * ramp;
    pitch_st = (float)g2_pitch_mm * ramp;
    p_imu = ((imu_en_mask & 0x02u) ? (float)imu_dpitch_x100 * 0.01f : 0.0f) * ramp;
    r_imu = ((imu_en_mask & 0x04u) ? (float)imu_droll_x100  * 0.01f : 0.0f) * ramp;
    xb = (float)g2_x_bias_mm * ramp;
    dh = (float)g2_dh_mm * ramp;
    duty = (float)g2_duty_pct * 0.01f;
    sw = 1.0f - duty;

    for(i = 0; i < 4; i++){
        float p = g2_phase_f + g2_off[i];
        float sn, h, swx, w_st, qx, qy, rx, ry, r_arm, p_off;
        if(p >= 1.0f) p -= 1.0f;
        if(p < sw){
            float u = p / sw;
            float u2 = u * u;
            float om = 1.0f - u;
            float ul = (u < 0.90f) ? (u * 1.1111111f) : 1.0f; /* early-land bell to absorb servo lag */
            float v = 4.0f * ul * (1.0f - ul);
            sn = u2 * (u * (10.0f - 15.0f * u + 6.0f * u2) + 0.35f * om) - 0.5f;
            h = ((i < 2) ? (1.10f * H) : H) * v * v;
            swx = 0.45f * h; /* backward-knee workspace centering */
            w_st = 1.0f - 0.80f * v; /* preserve swing ground clearance against IMU shifts */
        }else{
            float u = (p - sw) / duty;
            sn = 0.5f - u;
            h = -6.0f * ramp * u * (1.0f - u); /* mild mid-stance preload (-1.5mm peak) */
            swx = 0.0f;
            w_st = 1.0f;
        }
        qx = g2_hip_x[i] + xb;
        qy = g2_stand_y[i];
        if(Y > 0.05f || Y < -0.05f){
            float theta = Y * G2_DEG2RAD;
            float y_icr = S / theta;
            float x_icr = (float)g2_icr_x_mm;
            float alpha = theta * sn;
            float ca = g2_cosf(alpha);
            float sa = g2_sinf(alpha);
            float dx0 = qx - x_icr;
            float dy0 = qy - y_icr;
            rx = x_icr + dx0 * ca - dy0 * sa + swx;
            ry = y_icr + dx0 * sa + dy0 * ca;
        }else{
            rx = qx + S * sn + swx;
            ry = qy;
        }
        r_arm = (i < 2) ? 0.475f : 0.525f; /* 182.4 / 201.0 mm front/rear track ratio */
        p_off = ((i < 2) ? 0.5f : -0.5f) * (pitch_st + w_st * p_imu) +
                ((i & 1) ? -r_arm : r_arm) * (w_st * r_imu);
        g2_ik_leg(i, rx, ry, h - dh + p_off, &out12[3 * i]);
    }
}

static void g2_step_phase(u8 turbo, u8 reached){
    float freq = (float)g2_freq_x10 * (turbo ? 0.115f : 0.1f);
    if(freq > 3.3f) freq = 3.3f;
    g2_phase_f += freq * 0.02f * (reached ? 1.0f : 0.35f);
    if(g2_phase_f >= 1.0f) g2_phase_f -= 1.0f;
    if(g2_phase_f < 0.0f) g2_phase_f = 0.0f;
    if(g2_ramp_cnt < 20u) g2_ramp_cnt++;
}

#ifdef __ARMCC_VERSION
#pragma pop
#endif

#endif /* __GAIT2_H__ */
