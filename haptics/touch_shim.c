/*
 * touch_shim.c - C layer between the OpenHaptics HD API and Python (ctypes).
 *
 * The HD servo loop must run at ~1 kHz, which Python cannot guarantee, so it runs here:
 * every tick it samples the stylus pose / buttons and renders the force last commanded
 * from Python -- low-pass filtered, slew-rate limited, with a little damping and a hard cap,
 * faded to zero if Python stops updating it (watchdog).
 *
 * Device frame: x right, y up, z towards the user. Positions in mm, forces in N.
 */
#include <HD/hd.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define MAX_FORCE   3.0     /* N, hardware safety cap (Python caps lower, see configs/teleop.yml) */
#define FILTER      0.05    /* per-tick low-pass factor towards the commanded force */
#define MAX_DF      0.02    /* N per tick slew-rate limit */
#define DAMPING     0.0005  /* N/(mm/s) viscous damping while force is enabled */
#define WATCHDOG_S  0.2     /* zero the force if Python has not updated it for this long */

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static HHD g_hhd = HD_INVALID_HANDLE;
static HDSchedulerHandle g_cb = 0;
static int g_running = 0;
static double g_T[16];          /* column-major 4x4, translation in mm */
static int g_buttons = 0;
static double g_cmd[3];         /* commanded force */
static double g_cmd_time = 0;   /* when it was last set */
static int g_enabled = 0;
static double g_filtered[3];
static char g_err_msg[256] = "";

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static HDCallbackCode HDCALLBACK servo_cb(void *unused) {
    (void)unused;
    double T[16], v[3], target[3], out[3];
    int buttons = 0, enabled;
    double t = now_s();

    hdBeginFrame(g_hhd);
    hdGetDoublev(HD_CURRENT_TRANSFORM, T);
    hdGetDoublev(HD_CURRENT_VELOCITY, v);
    hdGetIntegerv(HD_CURRENT_BUTTONS, &buttons);

    pthread_mutex_lock(&g_lock);
    memcpy(target, g_cmd, sizeof(target));
    enabled = g_enabled && (t - g_cmd_time) <= WATCHDOG_S;
    pthread_mutex_unlock(&g_lock);

    for (int i = 0; i < 3; ++i) {
        double step = FILTER * ((enabled ? target[i] : 0.0) - g_filtered[i]);
        if (step > MAX_DF) step = MAX_DF;
        if (step < -MAX_DF) step = -MAX_DF;
        g_filtered[i] += step;
        out[i] = g_filtered[i] - (enabled ? DAMPING * v[i] : 0.0);
    }
    double mag = sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
    if (mag > MAX_FORCE)
        for (int i = 0; i < 3; ++i) out[i] *= MAX_FORCE / mag;
    hdSetDoublev(HD_CURRENT_FORCE, out);
    hdEndFrame(g_hhd);

    pthread_mutex_lock(&g_lock);
    memcpy(g_T, T, sizeof(T));
    g_buttons = buttons;
    pthread_mutex_unlock(&g_lock);
    return HD_CALLBACK_CONTINUE;
}

/* ---------------- API exported to Python ---------------- */

const char *touch_last_error_message(void) { return g_err_msg; }

int touch_start(void) {
    if (g_running) return 0;
    HDErrorInfo e;
    memset(g_filtered, 0, sizeof(g_filtered));
    g_hhd = hdInitDevice(HD_DEFAULT_DEVICE);
    e = hdGetError();
    if (HD_DEVICE_ERROR(e)) {
        snprintf(g_err_msg, sizeof(g_err_msg), "hdInitDevice: %s", hdGetErrorString(e.errorCode));
        return -1;
    }
    hdEnable(HD_FORCE_OUTPUT);
    g_cb = hdScheduleAsynchronous(servo_cb, NULL, HD_MAX_SCHEDULER_PRIORITY);
    hdStartScheduler();
    e = hdGetError();
    if (HD_DEVICE_ERROR(e)) {
        snprintf(g_err_msg, sizeof(g_err_msg), "hdStartScheduler: %s", hdGetErrorString(e.errorCode));
        hdDisableDevice(g_hhd);
        return -2;
    }
    g_running = 1;
    return 0;
}

void touch_stop(void) {
    if (!g_running) return;
    pthread_mutex_lock(&g_lock);
    g_enabled = 0;
    pthread_mutex_unlock(&g_lock);
    hdStopScheduler();
    hdUnschedule(g_cb);
    hdDisableDevice(g_hhd);
    g_running = 0;
}

/* out_T: 16 doubles (column-major, mm). Returns the button bitmask. */
int touch_get_state(double *out_T) {
    pthread_mutex_lock(&g_lock);
    memcpy(out_T, g_T, sizeof(g_T));
    int b = g_buttons;
    pthread_mutex_unlock(&g_lock);
    return b;
}

void touch_set_force(double fx, double fy, double fz) {
    pthread_mutex_lock(&g_lock);
    g_cmd[0] = fx;
    g_cmd[1] = fy;
    g_cmd[2] = fz;
    g_cmd_time = now_s();
    pthread_mutex_unlock(&g_lock);
}

void touch_enable_force(int enabled) {
    pthread_mutex_lock(&g_lock);
    g_enabled = enabled ? 1 : 0;
    pthread_mutex_unlock(&g_lock);
}
