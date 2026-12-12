/*
 * QNX Neutrino 8 / Raspberry Pi 5
 * EADI-inspired inertial sensing application
 *
 * Sensors share ONE I2C controller (/dev/i2c1):
 *   MPU6500: 0x68
 *   BMP280 : 0x76
 *
 * Architecture:
 *   acquisition thread: 100 Hz, sole owner of I2C fd, reads both sensors
 *   telemetry thread  : 25 Hz TCP sender, never touches I2C
 *   supervisor thread : QNX channel/pulse watchdog and worker heartbeat monitor
 *   status resource manager: read-only /dev/eadi_status
 *
 * Build with the QNX SDP 8.0 AArch64 toolchain. This source is a hardware
 * engineering baseline, not certified flight software. Validate the exact
 * I2C devctl behaviour, sensor axes, scheduling privileges and timing on target.
 */

#define _QNX_SOURCE 1
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <sys/neutrino.h>
#include <sys/iomsg.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/resmgr.h>
#include <sys/uio.h>
#include <devctl.h>
#include <hw/i2c.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define I2C_PATH             "/dev/i2c1"
#define MPU_ADDR             0x68
#define BMP_ADDR             0x76
#define DASH_IP              "10.0.0.1"
#define DASH_PORT            8080

/*
 * Sea-level pressure setting (QNH), in pascals.
 * Default 101325 Pa is ISA standard pressure, NOT a live local QNH.
 * For best MSL indication, set this to the current official local QNH
 * (hPa * 100) before building. Example: 1008.6 hPa -> 100860.0f.
 */
#define BMP_QNH_PA            101325.0f

#define ACQ_PERIOD_NS        10000000LL  /* MPU6500: 100 Hz */
#define BMP_READ_PERIOD_NS   40000000ULL /* BMP280: 25 Hz, independent of MPU */
#define BMP_STALE_NS         200000000ULL /* invalidate barometer after 200 ms */
#define TX_PERIOD_NS         40000000LL  /* TCP telemetry: 25 Hz */
#define WATCHDOG_PERIOD_NS   250000000LL /* 4 Hz */
#define HEARTBEAT_LIMIT_NS   300000000LL
#define REPORT_PERIOD_S      1

#define MPU_GYRO_LSB         65.5f       /* +/-500 dps */
#define MPU_ACCEL_LSB        16384.0f    /* +/-2 g */
#define RAD2DEG              57.2957795131f
#define DEG2RAD              0.01745329252f
#define FILTER_TAU           0.50f
#define ACCEL_GATE_G         0.15f
#define MAX_PITCH_DEG        85.0f
#define PITCH_SIGN           (+1.0f)
#define ROLL_SIGN            (+1.0f)

#define PULSE_HEARTBEAT      (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_SHUTDOWN       (_PULSE_CODE_MINAVAIL + 2)
#define PULSE_WATCHDOG       (_PULSE_CODE_MINAVAIL + 3)

#define RESMGR_PATH          "/dev/eadi_status"
#define STATUS_MAX           2048

static volatile sig_atomic_t g_running = 1;
static int g_i2c_fd = -1;
static int g_channel = -1;
static int g_coid = -1;

static pthread_mutex_t g_sample_mutex;
static pthread_mutex_t g_stats_mutex;
static pthread_mutex_t g_print_mutex;

typedef struct {
    uint64_t seq;
    uint64_t mono_ns;
    float pitch_deg, roll_deg;
    float pitch_rate_dps, roll_rate_dps, yaw_rate_dps;
    float temperature_c, pressure_pa, altitude_m;
    int mpu_valid, bmp_valid, valid;
    uint64_t mpu_errors, bmp_errors, deadline_misses;
    double exec_ms, wake_latency_ms, period_ms;
} Sample;

typedef struct {
    uint64_t acq_heartbeat_ns;
    uint64_t tx_heartbeat_ns;
    uint64_t deadline_misses;
    uint64_t mpu_errors, bmp_errors, tcp_errors, reconnects;
    uint64_t tx_packets;
    double last_exec_ms, max_exec_ms;
    double last_wake_ms, max_wake_ms;
    double min_period_ms, max_period_ms;
    int watchdog_fault;
    int acq_alive, tx_alive;
} Diagnostics;

static Sample g_latest;
static Diagnostics g_diag;

static void on_signal(int sig) { (void)sig; g_running = 0; }

static uint64_t monotonic_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static void ts_add_ns(struct timespec *t, int64_t ns)
{
    t->tv_sec += ns / 1000000000LL;
    t->tv_nsec += ns % 1000000000LL;
    if (t->tv_nsec >= 1000000000L) { t->tv_sec++; t->tv_nsec -= 1000000000L; }
    if (t->tv_nsec < 0) { t->tv_sec--; t->tv_nsec += 1000000000L; }
}

static double ts_ms(const struct timespec *a, const struct timespec *b)
{
    return ((double)(b->tv_sec - a->tv_sec) +
            (double)(b->tv_nsec - a->tv_nsec) / 1.0e9) * 1000.0;
}

static void log_line(const char *s)
{
    pthread_mutex_lock(&g_print_mutex);
    printf("%s\n", s);
    fflush(stdout);
    pthread_mutex_unlock(&g_print_mutex);
}

static int set_fifo_priority(const char *name, int offset)
{
    int hi = sched_get_priority_max(SCHED_FIFO);
    int lo = sched_get_priority_min(SCHED_FIFO);
    if (hi < 0 || lo < 0) {
        fprintf(stderr, "[%s] cannot query FIFO priority: %s\n", name, strerror(errno));
        return -1;
    }

    int wanted = hi - offset;
    if (wanted < lo) wanted = lo;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = wanted;

    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    int policy = SCHED_OTHER;
    struct sched_param actual;
    memset(&actual, 0, sizeof(actual));
    (void)pthread_getschedparam(pthread_self(), &policy, &actual);

    pthread_mutex_lock(&g_print_mutex);
    printf("[%s] FIFO requested=%d result=%s actual_policy=%d actual_priority=%d\n",
           name, wanted, rc ? strerror(rc) : "accepted", policy, actual.sched_priority);
    pthread_mutex_unlock(&g_print_mutex);
    return rc;
}

/* One transaction helper for BOTH slave addresses. Only acquisition calls it. */
static int i2c_write_reg(uint8_t address, uint8_t reg, uint8_t value)
{
    i2c_sendrecv_t h;
    uint8_t bytes[2] = { reg, value };
    iov_t siov[2], riov[1];

    memset(&h, 0, sizeof(h));
    h.slave.addr = address;
    h.slave.fmt = I2C_ADDRFMT_7BIT;
    h.send_len = 2;
    h.recv_len = 0;
    h.stop = 1;

    SETIOV(&siov[0], &h, sizeof(h));
    SETIOV(&siov[1], bytes, sizeof(bytes));
    SETIOV(&riov[0], &h, sizeof(h));
    return devctlv(g_i2c_fd, DCMD_I2C_SENDRECV, 2, 1, siov, riov, NULL);
}

static int i2c_read_regs(uint8_t address, uint8_t reg, uint8_t *buf, int len)
{
    i2c_sendrecv_t h;
    iov_t siov[2], riov[2];
    if (!buf || len <= 0) return EINVAL;

    memset(&h, 0, sizeof(h));
    h.slave.addr = address;
    h.slave.fmt = I2C_ADDRFMT_7BIT;
    h.send_len = 1;
    h.recv_len = (uint32_t)len;
    h.stop = 1;

    SETIOV(&siov[0], &h, sizeof(h));
    SETIOV(&siov[1], &reg, 1);
    SETIOV(&riov[0], &h, sizeof(h));
    SETIOV(&riov[1], buf, (size_t)len);
    return devctlv(g_i2c_fd, DCMD_I2C_SENDRECV, 2, 2, siov, riov, NULL);
}

static int16_t s16be(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint16_t u16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[1] << 8 | p[0]);
}
static int16_t s16le(const uint8_t *p)
{
    return (int16_t)u16le(p);
}
static float clampf1(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ----------------------------- MPU6500 ---------------------------------- */
#define MPU_REG_SMPLRT_DIV   0x19
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_CFG2   0x1D
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_WHO_AM_I     0x75

static int mpu_init(void)
{
    uint8_t id = 0;
    int rc = i2c_read_regs(MPU_ADDR, MPU_REG_WHO_AM_I, &id, 1);
    if (rc) return rc;
    if (id != 0x70 && id != 0x71 && id != 0x73) {
        fprintf(stderr, "MPU6500 WHO_AM_I unexpected: 0x%02X\n", id);
        return ENODEV;
    }

    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_PWR_MGMT_1, 0x80)) != 0) return rc;
    delay(100);
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_PWR_MGMT_1, 0x01)) != 0) return rc;
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_SMPLRT_DIV, 0x00)) != 0) return rc;
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_CONFIG, 0x03)) != 0) return rc;
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_GYRO_CONFIG, 0x08)) != 0) return rc;
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_ACCEL_CONFIG, 0x00)) != 0) return rc;
    if ((rc = i2c_write_reg(MPU_ADDR, MPU_REG_ACCEL_CFG2, 0x03)) != 0) return rc;
    delay(50);
    return 0;
}

static int mpu_read(float a[3], float g[3])
{
    uint8_t b[14];
    int rc = i2c_read_regs(MPU_ADDR, MPU_REG_ACCEL_XOUT_H, b, sizeof(b));
    if (rc) return rc;
    for (int i = 0; i < 3; ++i) a[i] = (float)s16be(&b[2*i]) / MPU_ACCEL_LSB;
    for (int i = 0; i < 3; ++i) g[i] = (float)s16be(&b[8+2*i]) / MPU_GYRO_LSB;
    return 0;
}

/* ------------------------------ BMP280 ---------------------------------- */
#define BMP_REG_ID          0xD0
#define BMP_REG_RESET       0xE0
#define BMP_REG_STATUS      0xF3
#define BMP_REG_CTRL_MEAS   0xF4
#define BMP_REG_CONFIG      0xF5
#define BMP_REG_CALIB       0x88
#define BMP_REG_DATA        0xF7

typedef struct {
    uint16_t T1;
    int16_t T2, T3;
    uint16_t P1;
    int16_t P2, P3, P4, P5, P6, P7, P8, P9;
    int32_t t_fine;
    int valid;
} BmpCal;

static int bmp_init(BmpCal *c)
{
    uint8_t id = 0, raw[24];
    int rc = i2c_read_regs(BMP_ADDR, BMP_REG_ID, &id, 1);
    if (rc) return rc;
    if (id != 0x58) {
        fprintf(stderr, "BMP280 chip ID unexpected: 0x%02X (expected 0x58)\n", id);
        return ENODEV;
    }

    if ((rc = i2c_write_reg(BMP_ADDR, BMP_REG_RESET, 0xB6)) != 0) return rc;
    delay(10);
    if ((rc = i2c_read_regs(BMP_ADDR, BMP_REG_CALIB, raw, 24)) != 0) return rc;

    c->T1 = u16le(&raw[0]);  c->T2 = s16le(&raw[2]);  c->T3 = s16le(&raw[4]);
    c->P1 = u16le(&raw[6]);  c->P2 = s16le(&raw[8]);  c->P3 = s16le(&raw[10]);
    c->P4 = s16le(&raw[12]); c->P5 = s16le(&raw[14]); c->P6 = s16le(&raw[16]);
    c->P7 = s16le(&raw[18]); c->P8 = s16le(&raw[20]); c->P9 = s16le(&raw[22]);
    if (c->P1 == 0 || c->T1 == 0) return EIO;

    /*
     * High-resolution pressure configuration:
     *   osrs_t = x1, osrs_p = x8, normal mode
     *   t_standby = 0.5 ms, IIR coefficient = 16
     *   ctrl_meas (0xF4) = 0x33; config (0xF5) = 0x10
     * Bosch specifies max conversion time 22.5 ms and 50 Hz ODR
     * for this setting. We read at 25 Hz from the 100 Hz owner thread.
     */
    if ((rc = i2c_write_reg(BMP_ADDR, BMP_REG_CONFIG, 0x10)) != 0) return rc;
    if ((rc = i2c_write_reg(BMP_ADDR, BMP_REG_CTRL_MEAS, 0x33)) != 0) return rc;
    c->t_fine = 0;
    c->valid = 1;
    return 0;
}

/* Bosch BMP280 floating-point compensation, datasheet Appendix 8.1. */
static int bmp_read_compensated(BmpCal *c, float *temp_c, float *pressure_pa)
{
    uint8_t status = 0;
    int rc = i2c_read_regs(BMP_ADDR, BMP_REG_STATUS, &status, 1);
    if (rc) return rc;

    /* Bit 3 = measuring; bit 0 = NVM image update in progress. */
    if (status & 0x09U) return EAGAIN;

    /* One burst read preserves pressure/temperature register consistency. */
    uint8_t b[6];
    rc = i2c_read_regs(BMP_ADDR, BMP_REG_DATA, b, sizeof(b));
    if (rc) return rc;

    int32_t adc_P = (int32_t)(((uint32_t)b[0] << 12) |
                              ((uint32_t)b[1] << 4) | (b[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)b[3] << 12) |
                              ((uint32_t)b[4] << 4) | (b[5] >> 4));
    if (adc_P == 0x80000 || adc_T == 0x80000) return EAGAIN;

    /*
     * Bosch BMP280 floating-point compensation, Datasheet Rev 1.26,
     * Appendix 8.1. Important: t_fine is a SIGNED 32-bit integer.
     */
    double var1 = (((double)adc_T / 16384.0) -
                   ((double)c->T1 / 1024.0)) * (double)c->T2;
    double var2 = (((double)adc_T / 131072.0 -
                    (double)c->T1 / 8192.0) *
                   ((double)adc_T / 131072.0 -
                    (double)c->T1 / 8192.0)) * (double)c->T3;

    int32_t t_fine = (int32_t)(var1 + var2);
    *temp_c = (float)((var1 + var2) / 5120.0);
    c->t_fine = t_fine;

    var1 = ((double)t_fine / 2.0) - 64000.0;
    var2 = var1 * var1 * (double)c->P6 / 32768.0;
    var2 = var2 + var1 * (double)c->P5 * 2.0;
    var2 = (var2 / 4.0) + ((double)c->P4 * 65536.0);
    var1 = (((double)c->P3 * var1 * var1 / 524288.0) +
            ((double)c->P2 * var1)) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * (double)c->P1;
    if (var1 == 0.0) return ERANGE;

    double p = 1048576.0 - (double)adc_P;
    p = (p - (var2 / 4096.0)) * 6250.0 / var1;
    var1 = (double)c->P9 * p * p / 2147483648.0;
    var2 = p * (double)c->P8 / 32768.0;
    p = p + (var1 + var2 + (double)c->P7) / 16.0;

    *pressure_pa = (float)p;
    return isfinite(*temp_c) && isfinite(*pressure_pa) &&
           p >= 30000.0 && p <= 110000.0 ? 0 : ERANGE;
}

/*
 * Poll the BMP280 only at its own 25 Hz schedule. Return:
 *   1  new compensated measurement
 *   0  not due / conversion still running
 *  <0  I2C or data error (the positive errno value is negated)
 *
 * The acquisition thread remains the sole I2C owner.
 */
static int bmp_service_if_due(BmpCal *c,
                              uint64_t now_ns,
                              uint64_t *next_due_ns,
                              float *last_temp_c,
                              float *last_pressure_pa,
                              uint64_t *last_sample_ns,
                              uint64_t *error_count)
{
    if (!c->valid || now_ns < *next_due_ns) return 0;

    float t = 0.0f, p = 0.0f;
    int rc = bmp_read_compensated(c, &t, &p);
    if (rc == EAGAIN) {
        /* Conversion still in progress: retry on the next 100 Hz tick. */
        return 0;
    }
    if (rc != 0) {
        ++(*error_count);
        *next_due_ns = now_ns + BMP_READ_PERIOD_NS;
        return -rc;
    }

    *last_temp_c = t;
    *last_pressure_pa = p;
    *last_sample_ns = monotonic_ns();

    /* Preserve a minimum 40 ms sample interval even after scheduling jitter. */
    *next_due_ns = *last_sample_ns + BMP_READ_PERIOD_NS;
    return 1;
}

/* --------------------------- attitude math ------------------------------ */
static float acc_pitch(const float a[3])
{
    return atan2f(-a[0], sqrtf(a[1]*a[1] + a[2]*a[2])) * RAD2DEG;
}
static float acc_roll(const float a[3])
{
    return atan2f(a[1], a[2]) * RAD2DEG;
}
static void body_to_euler_rates(float p, float q, float r,
                                float roll, float pitch,
                                float *roll_dot, float *pitch_dot, float *yaw_dot)
{
    float phi = roll * DEG2RAD;
    float th = clampf1(pitch, -MAX_PITCH_DEG, MAX_PITCH_DEG) * DEG2RAD;
    float ct = cosf(th), st = sinf(th), sp = sinf(phi), cp = cosf(phi);
    if (fabsf(ct) < 0.087f) ct = (ct < 0.0f) ? -0.087f : 0.087f;
    *roll_dot = p + q * sp * st / ct + r * cp * st / ct;
    *pitch_dot = q * cp - r * sp;
    *yaw_dot = (q * sp + r * cp) / ct;
}

static void publish_sample(const Sample *s)
{
    pthread_mutex_lock(&g_sample_mutex);
    g_latest = *s;
    pthread_mutex_unlock(&g_sample_mutex);
}

static void diag_heartbeat(int acquisition)
{
    pthread_mutex_lock(&g_stats_mutex);
    if (acquisition) {
        g_diag.acq_heartbeat_ns = monotonic_ns();
        g_diag.acq_alive = 1;
    } else {
        g_diag.tx_heartbeat_ns = monotonic_ns();
        g_diag.tx_alive = 1;
    }
    pthread_mutex_unlock(&g_stats_mutex);
}

/* -------------------------- acquisition task ---------------------------- */
static void *acquisition_thread(void *unused)
{
    (void)unused;
    set_fifo_priority("ACQUISITION", 10);

    g_i2c_fd = open(I2C_PATH, O_RDWR);
    if (g_i2c_fd < 0) {
        perror("open /dev/i2c1");
        g_running = 0;
        return NULL;
    }

    BmpCal bmp;
    memset(&bmp, 0, sizeof(bmp));
    int mrc = mpu_init();
    int brc = bmp_init(&bmp);
    if (mrc) fprintf(stderr, "MPU6500 init failed: %s\n", strerror(mrc));
    if (brc) fprintf(stderr, "BMP280 init failed: %s\n", strerror(brc));
    if (mrc) { g_running = 0; close(g_i2c_fd); g_i2c_fd = -1; return NULL; }

    float a[3], gyro[3], bias[3] = {0}, accel_ref[3] = {0};
    int good = 0;
    uint64_t bmp_errors = 0;
    uint64_t bmp_next_due_ns = monotonic_ns() + BMP_READ_PERIOD_NS;
    uint64_t bmp_last_sample_ns = 0;
    float bmp_last_temp_c = 0.0f, bmp_last_pressure_pa = 0.0f;
    /* BMP280 uses factory trim coefficients; MSL altitude uses configured QNH. */

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    log_line("[ACQ] Keep MPU6500 stationary: gyro bias calibration (2 s)");
    for (int i = 0; i < 200 && g_running; ++i) {
        if (mpu_read(a, gyro) == 0) {
            for (int k = 0; k < 3; ++k) bias[k] += gyro[k];
            good++;
        }

        (void)bmp_service_if_due(&bmp, monotonic_ns(), &bmp_next_due_ns,
                                 &bmp_last_temp_c, &bmp_last_pressure_pa,
                                 &bmp_last_sample_ns, &bmp_errors);

        diag_heartbeat(1);
        ts_add_ns(&next, ACQ_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    if (good < 150) {
        fprintf(stderr, "[ACQ] gyro calibration failed (%d/200)\n", good);
        g_running = 0; goto acq_done;
    }
    for (int k = 0; k < 3; ++k) bias[k] /= (float)good;

    good = 0;
    log_line("[ACQ] Keep platform level: accelerometer reference (1 s)");
    for (int i = 0; i < 100 && g_running; ++i) {
        if (mpu_read(a, gyro) == 0) {
            for (int k = 0; k < 3; ++k) accel_ref[k] += a[k];
            good++;
        }

        (void)bmp_service_if_due(&bmp, monotonic_ns(), &bmp_next_due_ns,
                                 &bmp_last_temp_c, &bmp_last_pressure_pa,
                                 &bmp_last_sample_ns, &bmp_errors);

        diag_heartbeat(1);
        ts_add_ns(&next, ACQ_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    if (good < 75) {
        fprintf(stderr, "[ACQ] level reference failed (%d/100)\n", good);
        g_running = 0; goto acq_done;
    }
    for (int k = 0; k < 3; ++k) accel_ref[k] /= (float)good;

    float pitch0 = acc_pitch(accel_ref);
    float roll0 = acc_roll(accel_ref);
    float pitch = pitch0, roll = roll0;

    /*
     * MSL barometric altitude:
     *   h = 44330.77 * [1 - (P / QNH)^0.190263]
     *
     * P and QNH are absolute pressures in the same units (Pa here).
     * QNH must be the current local sea-level-reduced pressure. The default
     * 101325 Pa is ISA standard pressure and only gives standard-atmosphere
     * indicated altitude until replaced with an actual local QNH.
     */
    {
        char qnh_msg[128];
        snprintf(qnh_msg, sizeof(qnh_msg),
                 "[BMP] MSL altimeter QNH=%.2f hPa (%s)",
                 BMP_QNH_PA / 100.0f,
                 (fabsf(BMP_QNH_PA - 101325.0f) < 0.01f)
                    ? "ISA standard default; set local QNH"
                    : "configured local QNH");
        log_line(qnh_msg);
    }

    log_line("[ACQ] Calibration complete; MPU acquisition 100 Hz, BMP280 readout 25 Hz");
    clock_gettime(CLOCK_MONOTONIC, &next);
    struct timespec previous = next;
    uint64_t seq = 0, mpu_errors = 0, misses = 0;
    double max_exec = 0.0, min_period = 1.0e9, max_period = 0.0;

    while (g_running) {
        ts_add_ns(&next, ACQ_PERIOD_NS);
        int sleep_rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (sleep_rc != 0 && sleep_rc != EINTR) continue;
        if (!g_running) break;

        struct timespec wake, finish;
        clock_gettime(CLOCK_MONOTONIC, &wake);
        double wake_latency = ts_ms(&next, &wake);
        double period = ts_ms(&previous, &wake);
        previous = wake;

        Sample s;
        memset(&s, 0, sizeof(s));
        s.seq = ++seq;
        s.mono_ns = monotonic_ns();
        s.period_ms = period;
        s.wake_latency_ms = wake_latency;

        int rc = mpu_read(a, gyro);
        if (rc == 0) {
            float dt = (float)(period / 1000.0);
            if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;
            float p = gyro[0] - bias[0];
            float q = gyro[1] - bias[1];
            float r = gyro[2] - bias[2];
            float roll_rate, pitch_rate, yaw_rate;
            body_to_euler_rates(p, q, r, roll, pitch,
                                &roll_rate, &pitch_rate, &yaw_rate);

            pitch += pitch_rate * dt;
            roll += roll_rate * dt;

            float an = sqrtf(accel_ref[0]*accel_ref[0] +
                             accel_ref[1]*accel_ref[1] +
                             accel_ref[2]*accel_ref[2]);
            float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
            int accel_trust = an > 0.1f && fabsf(norm - an) <= ACCEL_GATE_G * an;
            if (accel_trust) {
                float alpha = FILTER_TAU / (FILTER_TAU + dt);
                pitch = alpha*pitch + (1.0f-alpha)*acc_pitch(a);
                if (fabsf(pitch) < 78.0f)
                    roll = alpha*roll + (1.0f-alpha)*acc_roll(a);
            }

            s.pitch_deg = clampf1(PITCH_SIGN*(pitch-pitch0), -MAX_PITCH_DEG, MAX_PITCH_DEG);
            s.roll_deg = clampf1(ROLL_SIGN*(roll-roll0), -180.0f, 180.0f);
            s.pitch_rate_dps = pitch_rate;
            s.roll_rate_dps = roll_rate;
            s.yaw_rate_dps = yaw_rate;
            s.mpu_valid = 1;
            s.valid = 1;
        } else {
            ++mpu_errors;
            s.mpu_valid = 0;
            s.valid = 0;
        }

        /* BMP280 has its own 25 Hz schedule; do not poll it at 100 Hz. */
        (void)bmp_service_if_due(&bmp, monotonic_ns(), &bmp_next_due_ns,
                                 &bmp_last_temp_c, &bmp_last_pressure_pa,
                                 &bmp_last_sample_ns, &bmp_errors);

        uint64_t bmp_now_ns = monotonic_ns();
        if (bmp.valid && bmp_last_sample_ns != 0 &&
            bmp_now_ns >= bmp_last_sample_ns &&
            (bmp_now_ns - bmp_last_sample_ns) <= BMP_STALE_NS) {
            s.temperature_c = bmp_last_temp_c;
            s.pressure_pa = bmp_last_pressure_pa;
            if (BMP_QNH_PA > 0.0f && bmp_last_pressure_pa > 0.0f) {
                const float pressure_ratio = bmp_last_pressure_pa / BMP_QNH_PA;
                s.altitude_m = 44330.77f *
                               (1.0f - powf(pressure_ratio, 0.190263f));
            }
            s.bmp_valid = 1;
        } else {
            s.bmp_valid = 0;
        }

        clock_gettime(CLOCK_MONOTONIC, &finish);
        s.exec_ms = ts_ms(&wake, &finish);
        if (s.exec_ms > max_exec) max_exec = s.exec_ms;
        if (period < min_period) min_period = period;
        if (period > max_period) max_period = period;

        struct timespec after;
        clock_gettime(CLOCK_MONOTONIC, &after);
        if (ts_ms(&next, &after) >= 0.0) {
            /* A deadline is missed if execution has consumed the next release. */
            if (after.tv_sec > next.tv_sec ||
                (after.tv_sec == next.tv_sec && after.tv_nsec > next.tv_nsec)) {
                ++misses;
                do { ts_add_ns(&next, ACQ_PERIOD_NS); }
                while (after.tv_sec > next.tv_sec ||
                       (after.tv_sec == next.tv_sec && after.tv_nsec > next.tv_nsec));
            }
        }

        s.mpu_errors = mpu_errors;
        s.bmp_errors = bmp_errors;
        s.deadline_misses = misses;
        publish_sample(&s);

        pthread_mutex_lock(&g_stats_mutex);
        g_diag.deadline_misses = misses;
        g_diag.mpu_errors = mpu_errors;
        g_diag.bmp_errors = bmp_errors;
        g_diag.last_exec_ms = s.exec_ms;
        if (s.exec_ms > g_diag.max_exec_ms) g_diag.max_exec_ms = s.exec_ms;
        g_diag.last_wake_ms = wake_latency;
        if (wake_latency > g_diag.max_wake_ms) g_diag.max_wake_ms = wake_latency;
        g_diag.min_period_ms = min_period;
        g_diag.max_period_ms = max_period;
        pthread_mutex_unlock(&g_stats_mutex);

        diag_heartbeat(1);
        if (g_coid >= 0)
            MsgSendPulse(g_coid, SIGEV_PULSE_PRIO_INHERIT, PULSE_HEARTBEAT, 1);
    }

acq_done:
    if (g_i2c_fd >= 0) { close(g_i2c_fd); g_i2c_fd = -1; }
    return NULL;
}

/* ----------------------------- telemetry -------------------------------- */
static int connect_dashboard(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(DASH_PORT);
    if (inet_pton(AF_INET, DASH_IP, &sa.sin_addr) != 1 ||
        connect(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static int send_all(int fd, const char *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len && g_running) {
        ssize_t n = send(fd, buf + sent, len - sent, 0);
        if (n < 0) { if (errno == EINTR) continue; return -1; }
        if (n == 0) return -1;
        sent += (size_t)n;
    }
    return 0;
}

static void *telemetry_thread(void *unused)
{
    (void)unused;
    set_fifo_priority("TELEMETRY", 30);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    int sock = -1;
    uint64_t tx_errors = 0, reconnects = 0;

    while (g_running) {
        ts_add_ns(&next, TX_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (!g_running) break;

        if (sock < 0) {
            sock = connect_dashboard();
            if (sock < 0) {
                sleep(1);
                continue;
            }
            ++reconnects;
            pthread_mutex_lock(&g_stats_mutex);
            g_diag.reconnects = reconnects;
            pthread_mutex_unlock(&g_stats_mutex);
        }

        Sample s;
        pthread_mutex_lock(&g_sample_mutex);
        s = g_latest;
        pthread_mutex_unlock(&g_sample_mutex);

        if (!s.valid || s.seq == 0) continue;

        char line[320];
        int n = snprintf(line, sizeof(line),
            "%llu,%llu,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
            (unsigned long long)s.seq, (unsigned long long)s.mono_ns,
            s.pitch_deg, s.roll_deg, s.pitch_rate_dps, s.roll_rate_dps,
            s.yaw_rate_dps, s.altitude_m * 100.0f,
            s.temperature_c, s.pressure_pa / 100.0f);
        if (n <= 0 || (size_t)n >= sizeof(line) ||
            send_all(sock, line, (size_t)n) != 0) {
            ++tx_errors;
            close(sock);
            sock = -1;
            pthread_mutex_lock(&g_stats_mutex);
            g_diag.tcp_errors = tx_errors;
            pthread_mutex_unlock(&g_stats_mutex);
            continue;
        }

        pthread_mutex_lock(&g_stats_mutex);
        ++g_diag.tx_packets;
        g_diag.tcp_errors = tx_errors;
        g_diag.tx_alive = 1;
        g_diag.tx_heartbeat_ns = monotonic_ns();
        pthread_mutex_unlock(&g_stats_mutex);
        if (g_coid >= 0)
            MsgSendPulse(g_coid, SIGEV_PULSE_PRIO_INHERIT, PULSE_HEARTBEAT, 2);
    }

    if (sock >= 0) close(sock);
    return NULL;
}

/* ----------------------- supervisor/watchdog ---------------------------- */
static void *supervisor_thread(void *unused)
{
    (void)unused;
    set_fifo_priority("SUPERVISOR", 20);

    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    if (chid < 0) {
        perror("ChannelCreate");
        g_running = 0;
        return NULL;
    }
    g_channel = chid;
    g_coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (g_coid < 0) {
        perror("ConnectAttach");
        g_running = 0;
        return NULL;
    }

    struct sigevent event;
    SIGEV_PULSE_INIT(&event, g_coid, SIGEV_PULSE_PRIO_INHERIT,
                     PULSE_WATCHDOG, 0);
    int timer = TimerCreate(CLOCK_MONOTONIC, &event);
    if (timer < 0) {
        perror("TimerCreate");
        g_running = 0;
        return NULL;
    }
    struct _itimer its;
    memset(&its, 0, sizeof(its));
    its.nsec = WATCHDOG_PERIOD_NS;
    its.interval_nsec = WATCHDOG_PERIOD_NS;
    if (TimerSettime(timer, 0, &its, NULL) < 0) {
        perror("TimerSettime");
        g_running = 0;
        return NULL;
    }

    log_line("[SUP] QNX channel active; watchdog timer armed");
    while (g_running) {
        struct _pulse pulse;
        int rc = MsgReceive(chid, &pulse, sizeof(pulse), NULL);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (rc == 0 && pulse.code == PULSE_WATCHDOG) {
            uint64_t now = monotonic_ns();
            pthread_mutex_lock(&g_stats_mutex);
            uint64_t hb = g_diag.acq_heartbeat_ns;
            int fault = (hb == 0 || now - hb > HEARTBEAT_LIMIT_NS);
            g_diag.watchdog_fault = fault;
            pthread_mutex_unlock(&g_stats_mutex);
            if (fault) {
                log_line("[WATCHDOG] ACQUISITION HEARTBEAT STALE: marking data invalid");
                pthread_mutex_lock(&g_sample_mutex);
                g_latest.valid = 0;
                pthread_mutex_unlock(&g_sample_mutex);
            }
        } else if (rc == 0 && pulse.code == PULSE_SHUTDOWN) {
            break;
        }
    }

    TimerDelete(timer);
    ConnectDetach(g_coid);
    ChannelDestroy(chid);
    g_coid = -1;
    g_channel = -1;
    return NULL;
}

/* ----------------------- read-only status resource manager -------------- */
static resmgr_connect_funcs_t g_connect_funcs;
static resmgr_io_funcs_t g_io_funcs;
static iofunc_attr_t g_status_attr;

static int status_io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    (void)ocb;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    Sample s;
    Diagnostics d;
    pthread_mutex_lock(&g_sample_mutex); s = g_latest; pthread_mutex_unlock(&g_sample_mutex);
    pthread_mutex_lock(&g_stats_mutex); d = g_diag; pthread_mutex_unlock(&g_stats_mutex);

    char out[STATUS_MAX];
    int n = snprintf(out, sizeof(out),
        "valid=%d\nseq=%llu\npitch_deg=%.3f\nroll_deg=%.3f\n"
        "pitch_rate_dps=%.3f\nroll_rate_dps=%.3f\n"
        "temperature_c=%.2f\npressure_hpa=%.2f\naltitude_m=%.3f\n"
        "deadline_misses=%llu\nmpu_errors=%llu\nbmp_errors=%llu\n"
        "tcp_errors=%llu\ntx_packets=%llu\nwatchdog_fault=%d\n"
        "exec_last_ms=%.4f\nexec_max_ms=%.4f\nwake_last_ms=%.4f\nwake_max_ms=%.4f\n",
        s.valid, (unsigned long long)s.seq, s.pitch_deg, s.roll_deg,
        s.pitch_rate_dps, s.roll_rate_dps, s.temperature_c,
        s.pressure_pa/100.0f, s.altitude_m,
        (unsigned long long)d.deadline_misses,
        (unsigned long long)d.mpu_errors, (unsigned long long)d.bmp_errors,
        (unsigned long long)d.tcp_errors, (unsigned long long)d.tx_packets,
        d.watchdog_fault, d.last_exec_ms, d.max_exec_ms,
        d.last_wake_ms, d.max_wake_ms);

    if (n < 0) return EIO;
    if (n > (int)sizeof(out)) n = sizeof(out);
    _IO_SET_READ_NBYTES(ctp, n);
    int rc = resmgr_msgwrite(ctp, out, (size_t)n, 0);
    if (rc == -1) return errno;
    return _RESMGR_NPARTS(0);
}

static void *status_resmgr_thread(void *unused)
{
    (void)unused;
    dispatch_t *dpp = dispatch_create();
    if (!dpp) { perror("dispatch_create"); return NULL; }

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g_connect_funcs,
                     _RESMGR_IO_NFUNCS, &g_io_funcs);
    g_io_funcs.read = status_io_read;
    iofunc_attr_init(&g_status_attr, S_IFNAM | 0444, 0, 0);

    if (resmgr_attach(dpp, NULL, RESMGR_PATH, _FTYPE_ANY, 0,
                      &g_connect_funcs, &g_io_funcs, &g_status_attr) == -1) {
        perror("resmgr_attach /dev/eadi_status");
        dispatch_destroy(dpp);
        return NULL;
    }

    log_line("[RESMGR] Read-only status node: /dev/eadi_status");
    while (g_running) {
        dispatch_context_t *ctp = dispatch_context_alloc(dpp);
        if (!ctp) break;
        if (dispatch_block(ctp) == NULL) {
            dispatch_context_free(ctp);
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
        dispatch_context_free(ctp);
    }
    dispatch_destroy(dpp);
    return NULL;
}

/* ------------------------------- main ----------------------------------- */
static int init_mutexes(void)
{
    pthread_mutexattr_t attr;
    int rc = pthread_mutexattr_init(&attr);
    if (rc) return rc;
    rc = pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
    if (rc) {
        pthread_mutexattr_destroy(&attr);
        return rc;
    }
    rc = pthread_mutex_init(&g_sample_mutex, &attr);
    if (!rc) rc = pthread_mutex_init(&g_stats_mutex, &attr);
    pthread_mutexattr_destroy(&attr);
    if (rc) return rc;
    return pthread_mutex_init(&g_print_mutex, NULL);
}

int main(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    int rc = init_mutexes();
    if (rc) {
        fprintf(stderr, "mutex initialization failed: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }

    printf("\nQNX Neutrino EADI-inspired inertial sensing system\n");
    printf("I2C bus: %s | MPU6500=0x68 | BMP280=0x76\n", I2C_PATH);
    printf("Acquisition target: 100 Hz | TCP telemetry target: 25 Hz\n");

    pthread_t acq, tx, sup, rm;
    if ((rc = pthread_create(&sup, NULL, supervisor_thread, NULL)) != 0) {
        fprintf(stderr, "supervisor create: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }

    /* Wait briefly for supervisor channel/connection before workers start. */
    for (int i = 0; i < 100 && g_coid < 0 && g_running; ++i) delay(10);

    if ((rc = pthread_create(&rm, NULL, status_resmgr_thread, NULL)) != 0) {
        fprintf(stderr, "resource manager create: %s\n", strerror(rc));
        g_running = 0;
        pthread_join(sup, NULL);
        return EXIT_FAILURE;
    }
    if ((rc = pthread_create(&acq, NULL, acquisition_thread, NULL)) != 0) {
        fprintf(stderr, "acquisition create: %s\n", strerror(rc));
        g_running = 0;
        pthread_join(sup, NULL);
        pthread_join(rm, NULL);
        return EXIT_FAILURE;
    }
    if ((rc = pthread_create(&tx, NULL, telemetry_thread, NULL)) != 0) {
        fprintf(stderr, "telemetry create: %s\n", strerror(rc));
        g_running = 0;
        pthread_join(acq, NULL);
        pthread_join(sup, NULL);
        pthread_join(rm, NULL);
        return EXIT_FAILURE;
    }

    pthread_join(acq, NULL);
    g_running = 0;
    if (g_coid >= 0) MsgSendPulse(g_coid, SIGEV_PULSE_PRIO_INHERIT, PULSE_SHUTDOWN, 0);
    pthread_join(tx, NULL);
    pthread_join(sup, NULL);
    pthread_join(rm, NULL);

    pthread_mutex_destroy(&g_sample_mutex);
    pthread_mutex_destroy(&g_stats_mutex);
    pthread_mutex_destroy(&g_print_mutex);
    log_line("EADI sensing application stopped cleanly.");
    return EXIT_SUCCESS;
}