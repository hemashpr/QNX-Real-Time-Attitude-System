/*
 * EADI_qnx.c - QNX Neutrino 8 / Raspberry Pi 5
 * 100 Hz acquisition/attitude task + 25 Hz TCP telemetry task.
 * Packet: seq,mono_ns,pitch_deg,roll_deg,pitch_rate_dps,roll_rate_dps,yaw_rate_dps
 *
 * Build as AArch64 QNX application; link -lm if not already linked.
 * SCHED_FIFO requests are best-effort; runtime policy/priority are printed.
 * Verify axis signs, timing, and angle accuracy on the actual rig.
 */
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
#include <sys/uio.h>
#include <devctl.h>
#include <hw/i2c.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define I2C_DEVICE "/dev/i2c1"
#define MPU_ADDR 0x68
#define DASH_IP "10.0.0.1"
#define DASH_PORT 8080
#define PERIOD_NS 10000000LL
#define TX_PERIOD_NS 40000000LL
#define GYRO_LSB 65.5f
#define ACC_LSB 16384.0f
#define RAD2DEG 57.2957795131f
#define DEG2RAD 0.01745329252f
#define FILTER_TAU 0.50f
#define MAX_PITCH 85.0f
#define ACC_GATE 0.15f
#define PITCH_SIGN (+1.0f)
#define ROLL_SIGN (+1.0f)

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_CONFIG2 0x1D
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1 0x6B

static volatile sig_atomic_t running = 1;
static int i2c_fd = -1;
static pthread_mutex_t data_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t print_mtx = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
    uint64_t seq, mono_ns, i2c_errors, deadline_misses;
    float pitch, roll, pitch_rate, roll_rate, yaw_rate;
    double exec_ms, max_exec_ms, period_ms, min_period_ms, max_period_ms;
    int valid;
} Sample;
static Sample latest;

static void stop_handler(int sig) { (void)sig; running = 0; }

static void add_ns(struct timespec *t, int64_t ns) {
    t->tv_sec += ns / 1000000000LL;
    t->tv_nsec += ns % 1000000000LL;
    if (t->tv_nsec >= 1000000000L) { ++t->tv_sec; t->tv_nsec -= 1000000000L; }
    if (t->tv_nsec < 0) { --t->tv_sec; t->tv_nsec += 1000000000L; }
}
static int cmp_ts(const struct timespec *a, const struct timespec *b) {
    if (a->tv_sec != b->tv_sec) return a->tv_sec > b->tv_sec ? 1 : -1;
    if (a->tv_nsec != b->tv_nsec) return a->tv_nsec > b->tv_nsec ? 1 : -1;
    return 0;
}
static double ms_between(const struct timespec *a, const struct timespec *b) {
    return ((double)(b->tv_sec-a->tv_sec) +
            (double)(b->tv_nsec-a->tv_nsec)/1e9) * 1000.0;
}
static uint64_t ns_of(const struct timespec *t) {
    return (uint64_t)t->tv_sec * 1000000000ULL + (uint64_t)t->tv_nsec;
}

/* Retains the devctlv I2C transaction pattern used by the working MPU path. */
static int i2c_write_reg(uint8_t reg, uint8_t value) {
    i2c_sendrecv_t h;
    uint8_t d[2] = {reg, value};
    iov_t sv[2], rv[1];
    memset(&h, 0, sizeof(h));
    h.slave.addr = MPU_ADDR; h.slave.fmt = I2C_ADDRFMT_7BIT;
    h.send_len = 2; h.recv_len = 0; h.stop = 1;
    SETIOV(&sv[0], &h, sizeof(h)); SETIOV(&sv[1], d, sizeof(d));
    SETIOV(&rv[0], &h, sizeof(h));
    return devctlv(i2c_fd, DCMD_I2C_SENDRECV, 2, 1, sv, rv, NULL);
}
static int i2c_read_regs(uint8_t reg, uint8_t *buf, int len) {
    i2c_sendrecv_t h;
    iov_t sv[2], rv[2];
    if (!buf || len <= 0) return EINVAL;
    memset(&h, 0, sizeof(h));
    h.slave.addr = MPU_ADDR; h.slave.fmt = I2C_ADDRFMT_7BIT;
    h.send_len = 1; h.recv_len = (uint32_t)len; h.stop = 1;
    SETIOV(&sv[0], &h, sizeof(h)); SETIOV(&sv[1], &reg, 1);
    SETIOV(&rv[0], &h, sizeof(h)); SETIOV(&rv[1], buf, (size_t)len);
    return devctlv(i2c_fd, DCMD_I2C_SENDRECV, 2, 2, sv, rv, NULL);
}
static int16_t be16(const uint8_t *p) {
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static float clampf1(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static int configure_mpu(void) {
    int r;
    if ((r=i2c_write_reg(REG_PWR_MGMT_1,0x80))!=0) return r;
    usleep(100000);
    if ((r=i2c_write_reg(REG_PWR_MGMT_1,0x01))!=0) return r;
    if ((r=i2c_write_reg(REG_SMPLRT_DIV,0x00))!=0) return r;
    if ((r=i2c_write_reg(REG_CONFIG,0x03))!=0) return r;
    if ((r=i2c_write_reg(REG_GYRO_CONFIG,0x08))!=0) return r; /* +/-500 dps */
    if ((r=i2c_write_reg(REG_ACCEL_CONFIG,0x00))!=0) return r; /* +/-2 g */
    if ((r=i2c_write_reg(REG_ACCEL_CONFIG2,0x03))!=0) return r;
    usleep(100000);
    return 0;
}
static int read_imu(float a[3], float g[3]) {
    uint8_t b[14];
    int r=i2c_read_regs(REG_ACCEL_XOUT_H,b,14);
    if (r) return r;
    for (int k=0;k<3;k++) a[k]=(float)be16(&b[2*k])/ACC_LSB;
    for (int k=0;k<3;k++) g[k]=(float)be16(&b[8+2*k])/GYRO_LSB;
    return 0;
}
static float acc_pitch(const float a[3]) {
    return atan2f(-a[0],sqrtf(a[1]*a[1]+a[2]*a[2]))*RAD2DEG;
}
static float acc_roll(const float a[3]) {
    return atan2f(a[1],a[2])*RAD2DEG;
}

/* ZYX Euler-rate mapping: body p,q,r -> roll-dot, pitch-dot, yaw-dot. */
static void body_to_euler_rates(float p,float q,float r,float roll,float pitch,
                                float *rdot,float *pdot,float *ydot) {
    float phi=roll*DEG2RAD;
    float th=clampf1(pitch,-MAX_PITCH,MAX_PITCH)*DEG2RAD;
    float ct=cosf(th), st=sinf(th), sp=sinf(phi), cp=cosf(phi);
    if (fabsf(ct)<0.087f) ct=(ct<0.0f)?-0.087f:0.087f;
    *rdot=p+q*sp*st/ct+r*cp*st/ct;
    *pdot=q*cp-r*sp;
    *ydot=(q*sp+r*cp)/ct;
}
static void set_thread_policy(const char *name,int offset) {
    int hi=sched_get_priority_max(SCHED_FIFO), lo=sched_get_priority_min(SCHED_FIFO);
    int wanted=(hi>lo+offset)?hi-offset:lo+1;
    struct sched_param sp, got; int pol=SCHED_OTHER;
    memset(&sp,0,sizeof(sp)); sp.sched_priority=wanted;
    int rc=pthread_setschedparam(pthread_self(),SCHED_FIFO,&sp);
    pthread_getschedparam(pthread_self(),&pol,&got);
    pthread_mutex_lock(&print_mtx);
    if (rc) printf("[%s] FIFO request denied (%s); actual policy=%d priority=%d\n",
                   name,strerror(rc),pol,got.sched_priority);
    else printf("[%s] actual policy=%d priority=%d\n",name,pol,got.sched_priority);
    pthread_mutex_unlock(&print_mtx);
}
static void publish(const Sample *s) {
    pthread_mutex_lock(&data_mtx); latest=*s; pthread_mutex_unlock(&data_mtx);
}

static void *acquisition(void *unused) {
    (void)unused;
    set_thread_policy("ACQ",20);
    i2c_fd=open(I2C_DEVICE,O_RDWR);
    if (i2c_fd<0) { perror("open /dev/i2c1"); running=0; return NULL; }
    int rc=configure_mpu();
    if (rc) {
        pthread_mutex_lock(&print_mtx);
        printf("MPU configuration failed: rc=%d (%s)\n",rc,strerror(rc));
        pthread_mutex_unlock(&print_mtx);
        running=0; close(i2c_fd); i2c_fd=-1; return NULL;
    }

    float a[3],g[3],bias[3]={0},am[3]={0};
    int good=0;
    struct timespec deadline;
    clock_gettime(CLOCK_MONOTONIC,&deadline);
    printf("Gyro calibration: keep still for 2 seconds.\n");
    for (int i=0;i<200 && running;i++) {
        if (read_imu(a,g)==0) { for(int k=0;k<3;k++) bias[k]+=g[k]; good++; }
        add_ns(&deadline,PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&deadline,NULL);
    }
    if (good<150) { printf("Gyro calibration failed: %d/200 samples\n",good); running=0; goto done; }
    for(int k=0;k<3;k++) bias[k]/=(float)good;

    good=0;
    printf("Level reference: keep still in normal level pose for 1 second.\n");
    for (int i=0;i<100 && running;i++) {
        if (read_imu(a,g)==0) { for(int k=0;k<3;k++) am[k]+=a[k]; good++; }
        add_ns(&deadline,PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&deadline,NULL);
    }
    if (good<75) { printf("Level reference failed: %d/100 samples\n",good); running=0; goto done; }
    for(int k=0;k<3;k++) am[k]/=(float)good;
    float p0=acc_pitch(am), r0=acc_roll(am);
    float an=sqrtf(am[0]*am[0]+am[1]*am[1]+am[2]*am[2]);
    float pitch=p0, roll=r0;
    printf("Calibration complete. Bias dps: %.3f %.3f %.3f; level P=%.2f R=%.2f\n",
           bias[0],bias[1],bias[2],p0,r0);

    clock_gettime(CLOCK_MONOTONIC,&deadline);
    struct timespec previous=deadline;
    uint64_t seq=0, errors=0, misses=0;
    double max_exec=0.0,min_period=1e9,max_period=0.0;

    while(running) {
        add_ns(&deadline,PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&deadline,NULL);
        struct timespec start,now,finish;
        clock_gettime(CLOCK_MONOTONIC,&start);
        if(read_imu(a,g)!=0) {
            errors++;
            pthread_mutex_lock(&data_mtx);
            latest.valid=0; latest.i2c_errors=errors;
            pthread_mutex_unlock(&data_mtx);
            clock_gettime(CLOCK_MONOTONIC,&now);
            while(cmp_ts(&now,&deadline)>=0) { misses++; add_ns(&deadline,PERIOD_NS); }
            continue;
        }
        clock_gettime(CLOCK_MONOTONIC,&now);
        float dt=(float)ms_between(&previous,&now)/1000.0f;
        if(dt<=0.0f || dt>0.1f) dt=0.01f;
        previous=now;

        float p=g[0]-bias[0], q=g[1]-bias[1], r=g[2]-bias[2];
        float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
        int accel_ok=(an>0.1f && fabsf(norm-an)<=ACC_GATE*an);

        float rr=0,pr=0,yr=0;
        body_to_euler_rates(p,q,r,roll,pitch,&rr,&pr,&yr);
        pitch+=pr*dt; roll+=rr*dt;
        float alpha=FILTER_TAU/(FILTER_TAU+dt);
        if(accel_ok) {
            pitch=alpha*pitch+(1.0f-alpha)*acc_pitch(a);
            if(fabsf(pitch)<78.0f) roll=alpha*roll+(1.0f-alpha)*acc_roll(a);
        }
        float outp=clampf1(PITCH_SIGN*(pitch-p0),-MAX_PITCH,MAX_PITCH);
        float outr=clampf1(ROLL_SIGN*(roll-r0),-180.0f,180.0f);

        clock_gettime(CLOCK_MONOTONIC,&finish);
        double execms=ms_between(&start,&finish);
        static uint64_t prev_ns=0;
        uint64_t nowns=ns_of(&now);
        double periodms=prev_ns ? (double)(nowns-prev_ns)/1e6 : 10.0;
        prev_ns=nowns;
        if(execms>max_exec) max_exec=execms;
        if(periodms<min_period) min_period=periodms;
        if(periodms>max_period) max_period=periodms;

        Sample s;
        memset(&s,0,sizeof(s));
        s.seq=++seq; s.mono_ns=nowns; s.pitch=outp; s.roll=outr;
        s.pitch_rate=pr; s.roll_rate=rr; s.yaw_rate=yr; s.valid=1;
        s.i2c_errors=errors; s.deadline_misses=misses;
        s.exec_ms=execms; s.max_exec_ms=max_exec;
        s.period_ms=periodms; s.min_period_ms=min_period; s.max_period_ms=max_period;
        publish(&s);

        clock_gettime(CLOCK_MONOTONIC,&now);
        while(cmp_ts(&now,&deadline)>=0) { misses++; add_ns(&deadline,PERIOD_NS); }
    }
done:
    if(i2c_fd>=0) { close(i2c_fd); i2c_fd=-1; }
    return NULL;
}

static int send_all(int fd,const char *p,size_t n) {
    size_t off=0;
    while(off<n && running) {
        ssize_t k=send(fd,p+off,n-off,0);
        if(k<0) { if(errno==EINTR) continue; return -1; }
        if(k==0) return -1;
        off+=(size_t)k;
    }
    return off==n?0:-1;
}
static int connect_dashboard(void) {
    int fd=socket(AF_INET,SOCK_STREAM,0);
    if(fd<0) return -1;
    struct sockaddr_in sa;
    memset(&sa,0,sizeof(sa)); sa.sin_family=AF_INET; sa.sin_port=htons(DASH_PORT);
    if(inet_pton(AF_INET,DASH_IP,&sa.sin_addr)!=1 ||
       connect(fd,(struct sockaddr *)&sa,sizeof(sa))<0) { close(fd); return -1; }
    return fd;
}
static void *telemetry(void *unused) {
    (void)unused;
    set_thread_policy("TELEMETRY",30);
    struct timespec next; clock_gettime(CLOCK_MONOTONIC,&next);
    int sock=-1; uint64_t txerr=0,last_report=0;
    while(running) {
        add_ns(&next,TX_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&next,NULL);
        if(sock<0) {
            sock=connect_dashboard();
            if(sock<0) { sleep(1); continue; }
            printf("[TX] Connected to %s:%d\n",DASH_IP,DASH_PORT);
        }
        Sample s;
        pthread_mutex_lock(&data_mtx); s=latest; pthread_mutex_unlock(&data_mtx);
        if(!s.valid || s.seq==0) continue;
        char line[256];
        int n=snprintf(line,sizeof(line),"%llu,%llu,%.3f,%.3f,%.3f,%.3f,%.3f\n",
            (unsigned long long)s.seq,(unsigned long long)s.mono_ns,
            s.pitch,s.roll,s.pitch_rate,s.roll_rate,s.yaw_rate);
        if(n<=0 || (size_t)n>=sizeof(line) || send_all(sock,line,(size_t)n)!=0) {
            txerr++; close(sock); sock=-1; continue;
        }
        if(s.seq-last_report>=500) {
            printf("[STATS] seq=%llu I2Cerr=%llu deadline_miss=%llu "
                   "exec_last/max=%.3f/%.3fms period_min/last/max=%.3f/%.3f/%.3fms txerr=%llu\n",
                (unsigned long long)s.seq,(unsigned long long)s.i2c_errors,
                (unsigned long long)s.deadline_misses,s.exec_ms,s.max_exec_ms,
                s.min_period_ms,s.period_ms,s.max_period_ms,(unsigned long long)txerr);
            last_report=s.seq;
        }
    }
    if(sock>=0) close(sock);
    return NULL;
}
int main(void) {
    signal(SIGINT,stop_handler); signal(SIGTERM,stop_handler); signal(SIGPIPE,SIG_IGN);
    printf("\nQNX HIL EADI | MPU attitude pipeline\n100 Hz acquisition target | 25 Hz telemetry target\n");
    pthread_t a,t;
    int r=pthread_create(&a,NULL,acquisition,NULL);
    if(r) { fprintf(stderr,"acquisition pthread_create: %s\n",strerror(r)); return 1; }
    r=pthread_create(&t,NULL,telemetry,NULL);
    if(r) { fprintf(stderr,"telemetry pthread_create: %s\n",strerror(r)); running=0; pthread_join(a,NULL); return 1; }
    pthread_join(a,NULL); running=0; pthread_join(t,NULL);
    pthread_mutex_destroy(&data_mtx); pthread_mutex_destroy(&print_mtx);
    puts("EADI stopped.");
    return 0;
}