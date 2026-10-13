#include <stdio.h>
#include <string.h>
#include <math.h>

/* Linux <sys/types.h> (pulled by stdlib.h) defines pid_t as int,
   conflicting with our pid_t struct. Rename the system one away. */
#define pid_t linux_pid_t
#include <stdlib.h>
#undef pid_t

#include "pid.h"


/* ---- simulation config ---- */
#define DT        0.001f
#define SIM_TIME  2.0f
#define STEPS     ((int)(SIM_TIME / DT))
#define TARGET    1.0f            /* 1 rad step */

/* ---- plant: position loop outputs velocity command, integrator -> angle ----
   G(s) = 1/s  (velocity loop assumed ideal)                          ---- */

/* ---- pass/fail thresholds ---- */
#define MAX_OVERSHOOT    25.0f
#define MAX_SETTLE_TIME  1.0f
#define MAX_SS_ERROR     0.01f

int main(void)
{
    pid_t pid;
    memset(&pid, 0, sizeof(pid));
    PID_Param_Init(&pid, POSITION_PID,
                   10.0f,   /* max_out  */
                   5.0f,    /* max_iout */
                   20.0f,   /* Kp */
                   20.0f,   /* Ki */
                   1.0f);   /* Kd */

    float *hist = (float *)malloc(STEPS * sizeof(float));
    if (!hist) { printf("alloc fail\n"); return 1; }

    float theta = 0.0f;

    for (int i = 0; i < STEPS; i++) {
        float omega_cmd = PID_Calc(&pid, theta, TARGET);  /* PID output = velocity target */
        theta += omega_cmd * DT;                           /* integrator */
        hist[i] = theta;
    }

    /* steady-state: average of last 10% */
    int tail = STEPS / 10;
    float sum = 0.0f;
    for (int i = STEPS - tail; i < STEPS; i++) sum += hist[i];
    float theta_ss = sum / tail;

    float ess       = fabsf(TARGET - theta_ss);
    float max_theta = 0.0f;
    for (int i = 0; i < STEPS; i++) if (hist[i] > max_theta) max_theta = hist[i];
    float overshoot = (max_theta > theta_ss) ? (max_theta - theta_ss) / theta_ss * 100.0f : 0.0f;

    /* settling time (2% band): scan backwards */
    float band = 0.02f * theta_ss;
    int t_s_step = 0;
    for (int i = STEPS - 1; i >= 0; i--) {
        if (fabsf(hist[i] - theta_ss) > band) { t_s_step = i + 1; break; }
    }
    float t_s = t_s_step * DT;

    /* rise time 10% -> 90% */
    int t10 = -1, t90 = -1;
    for (int i = 0; i < STEPS; i++) {
        if (t10 < 0 && hist[i] >= 0.1f * theta_ss) t10 = i;
        if (t90 < 0 && hist[i] >= 0.9f * theta_ss) { t90 = i; break; }
    }
    float t_r = (t10 >= 0 && t90 >= 0) ? (t90 - t10) * DT : -1.0f;

    printf("=== SIL Step Response ===\n");
    printf("Target            : %.4f rad\n", TARGET);
    printf("Steady state      : %.4f rad\n", theta_ss);
    printf("Steady-state error: %.6f rad\n", ess);
    printf("Overshoot         : %.2f %%\n", overshoot);
    printf("Settling time (2%%): %.4f s\n", t_s);
    printf("Rise time (10-90%%): %.4f s\n", t_r);

    int fail = 0;
    if (overshoot > MAX_OVERSHOOT)    { printf("FAIL: overshoot > %.0f%%\n", MAX_OVERSHOOT); fail = 1; }
    if (t_s > MAX_SETTLE_TIME)        { printf("FAIL: settling time > %.1fs\n", MAX_SETTLE_TIME); fail = 1; }
    if (ess > MAX_SS_ERROR)           { printf("FAIL: ss error > %.2f rad\n", MAX_SS_ERROR); fail = 1; }

    free(hist);
    if (fail) { printf("SIL FAILED\n"); return 1; }
    printf("SIL PASSED\n");
    return 0;
}
