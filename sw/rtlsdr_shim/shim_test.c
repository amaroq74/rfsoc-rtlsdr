/* Minimal librtlsdr API exercise: sync and async reads through the shim. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

typedef struct rtlsdr_dev rtlsdr_dev_t;
typedef void (*rtlsdr_read_async_cb_t)(unsigned char *buf, uint32_t len, void *ctx);
uint32_t rtlsdr_get_device_count(void);
const char *rtlsdr_get_device_name(uint32_t index);
int rtlsdr_open(rtlsdr_dev_t **dev, uint32_t index);
int rtlsdr_close(rtlsdr_dev_t *dev);
int rtlsdr_set_sample_rate(rtlsdr_dev_t *dev, uint32_t rate);
int rtlsdr_set_center_freq(rtlsdr_dev_t *dev, uint32_t freq);
int rtlsdr_set_tuner_gain_mode(rtlsdr_dev_t *dev, int manual);
int rtlsdr_set_tuner_gain(rtlsdr_dev_t *dev, int gain);
int rtlsdr_get_tuner_gains(rtlsdr_dev_t *dev, int *gains);
int rtlsdr_get_tuner_type(rtlsdr_dev_t *dev);
int rtlsdr_reset_buffer(rtlsdr_dev_t *dev);
int rtlsdr_read_sync(rtlsdr_dev_t *dev, void *buf, int len, int *n_read);
int rtlsdr_read_async(rtlsdr_dev_t *dev, rtlsdr_read_async_cb_t cb, void *ctx, uint32_t n, uint32_t len);
int rtlsdr_cancel_async(rtlsdr_dev_t *dev);

static int ncb;
static uint64_t nbytes;
static void cb(unsigned char *buf, uint32_t len, void *ctx) {
    (void)buf;
    nbytes += len;
    if (++ncb == 20) rtlsdr_cancel_async((rtlsdr_dev_t *)ctx);
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(void) {
    printf("devices: %u, dev0: %s\n", rtlsdr_get_device_count(), rtlsdr_get_device_name(0));
    rtlsdr_dev_t *d;
    if (rtlsdr_open(&d, 0)) { printf("open failed\n"); return 1; }
    int gains[64];
    int ng = rtlsdr_get_tuner_gains(d, gains);
    printf("tuner type %d, %d gains (max %.1f dB)\n", rtlsdr_get_tuner_type(d), ng, gains[ng - 1] / 10.0);
    rtlsdr_set_sample_rate(d, 2400000);
    rtlsdr_set_center_freq(d, 433700000);
    rtlsdr_set_tuner_gain_mode(d, 1);
    rtlsdr_set_tuner_gain(d, 300);
    rtlsdr_reset_buffer(d);
    static unsigned char buf[1 << 20];
    int n = 0;
    double t0 = now();
    if (rtlsdr_read_sync(d, buf, sizeof buf, &n)) { printf("read_sync failed\n"); return 1; }
    printf("read_sync: %d bytes in %.3f s\n", n, now() - t0);
    t0 = now();
    int r = rtlsdr_read_async(d, cb, d, 0, 262144);
    double dt = now() - t0;
    printf("read_async: ret %d, %d callbacks, %.2f MS/s\n", r, ncb, nbytes / 2.0 / dt / 1e6);
    rtlsdr_close(d);
    int ok = n == (int)sizeof buf && r == 0 && ncb == 20;
    printf("%s\n", ok ? "PASS" : "FAIL");
    return !ok;
}
