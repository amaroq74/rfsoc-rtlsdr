/*
 * Drop-in librtlsdr replacement that talks rtl_tcp instead of USB.
 *
 * Lets programs that only support a local RTL-SDR dongle (rtl_fm, rtl_power,
 * dump1090, rtl_433 without SoapySDR, ...) use a channel of the RFSoC
 * virtual RTL-SDR server unmodified:
 *
 *   RTLSDR_TCP=rfsoc:1234,rfsoc:1235  LD_PRELOAD=./librtlsdr.so.0  rtl_fm -f 100.1M ...
 *
 * RTLSDR_TCP lists host:port pairs; device index i maps to the i-th entry.
 * Each device's serial is "vrtl<port>" so selection by serial works too.
 *
 * Implements the librtlsdr 0.6 API. EEPROM/xtal/IF-gain calls are accepted
 * and ignored.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define EXPORT __attribute__((visibility("default")))
#define MAX_DEVS 32

enum rtlsdr_tuner {
    RTLSDR_TUNER_UNKNOWN = 0, RTLSDR_TUNER_E4000, RTLSDR_TUNER_FC0012,
    RTLSDR_TUNER_FC0013, RTLSDR_TUNER_FC2580, RTLSDR_TUNER_R820T, RTLSDR_TUNER_R828D
};
typedef void (*rtlsdr_read_async_cb_t)(unsigned char *buf, uint32_t len, void *ctx);

typedef struct rtlsdr_dev {
    int sock;
    uint32_t tuner_type, gain_count;
    uint32_t freq, rate;
    int ppm, gain, gain_manual, direct, offset_tuning;
    volatile int cancel;
    char host[256];
    int port;
} rtlsdr_dev_t;

static const int r820t_gains[] = {0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254,
                                  280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496};

static struct { char host[256]; int port; char name[300]; } devs[MAX_DEVS];
static int ndevs = -1;
static pthread_mutex_t init_lock = PTHREAD_MUTEX_INITIALIZER;

static void parse_env(void) {
    pthread_mutex_lock(&init_lock);
    if (ndevs >= 0) { pthread_mutex_unlock(&init_lock); return; }
    ndevs = 0;
    const char *env = getenv("RTLSDR_TCP");
    char *list = strdup(env && *env ? env : "127.0.0.1:1234");
    char *save = NULL;
    for (char *tok = strtok_r(list, ", ", &save); tok && ndevs < MAX_DEVS; tok = strtok_r(NULL, ", ", &save)) {
        char *colon = strrchr(tok, ':');
        int port = 1234;
        if (colon) { *colon = 0; port = atoi(colon + 1); }
        snprintf(devs[ndevs].host, sizeof devs[ndevs].host, "%s", tok);
        devs[ndevs].port = port;
        snprintf(devs[ndevs].name, sizeof devs[ndevs].name, "RFSoC vRTL %s:%d", tok, port);
        ndevs++;
    }
    free(list);
    pthread_mutex_unlock(&init_lock);
}

static int send_cmd(rtlsdr_dev_t *d, uint8_t cmd, uint32_t param) {
    uint8_t b[5] = {cmd, (uint8_t)(param >> 24), (uint8_t)(param >> 16), (uint8_t)(param >> 8), (uint8_t)param};
    size_t off = 0;
    while (off < sizeof b) {
        ssize_t n = send(d->sock, b + off, sizeof b - off, MSG_NOSIGNAL);
        if (n <= 0) { if (errno == EINTR) continue; return -1; }
        off += (size_t)n;
    }
    return 0;
}

/* read up to len bytes, waiting at most timeout_ms for the first byte */
static ssize_t recv_some(rtlsdr_dev_t *d, void *buf, size_t len, int timeout_ms) {
    struct pollfd p = {.fd = d->sock, .events = POLLIN};
    int r = poll(&p, 1, timeout_ms);
    if (r <= 0) return r;   /* 0 = timeout */
    ssize_t n = recv(d->sock, buf, len, 0);
    return n == 0 ? -1 : n;
}

static int recv_all(rtlsdr_dev_t *d, void *buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = recv_some(d, (char *)buf + off, len - off, 5000);
        if (n < 0) return -1;
        if (n == 0) return -1;      /* 5 s with no data: server gone */
        off += (size_t)n;
    }
    return 0;
}

/* ------------------------------------------------------------------ enumeration */
EXPORT uint32_t rtlsdr_get_device_count(void) { parse_env(); return (uint32_t)ndevs; }

EXPORT const char *rtlsdr_get_device_name(uint32_t index) {
    parse_env();
    return index < (uint32_t)ndevs ? devs[index].name : "";
}

EXPORT int rtlsdr_get_device_usb_strings(uint32_t index, char *m, char *p, char *s) {
    parse_env();
    if (index >= (uint32_t)ndevs) return -1;
    if (m) snprintf(m, 256, "RFSoC");
    if (p) snprintf(p, 256, "Virtual RTL-SDR %.200s", devs[index].host);
    if (s) snprintf(s, 256, "vrtl%d", devs[index].port);
    return 0;
}

EXPORT int rtlsdr_get_index_by_serial(const char *serial) {
    parse_env();
    if (!serial) return -1;
    if (ndevs == 0) return -2;
    for (int i = 0; i < ndevs; i++) {
        char s[32];
        snprintf(s, sizeof s, "vrtl%d", devs[i].port);
        if (!strcmp(s, serial)) return i;
    }
    return -3;
}

/* ------------------------------------------------------------------ open/close */
EXPORT int rtlsdr_open(rtlsdr_dev_t **out, uint32_t index) {
    parse_env();
    if (!out || index >= (uint32_t)ndevs) return -1;
    rtlsdr_dev_t *d = calloc(1, sizeof *d);
    if (!d) return -ENOMEM;
    snprintf(d->host, sizeof d->host, "%s", devs[index].host);
    d->port = devs[index].port;

    char port[16];
    snprintf(port, sizeof port, "%d", d->port);
    struct addrinfo hints = {.ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM}, *res = NULL;
    if (getaddrinfo(d->host, port, &hints, &res) != 0) { free(d); return -1; }
    d->sock = -1;
    for (struct addrinfo *a = res; a; a = a->ai_next) {
        int s = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
        if (s < 0) continue;
        if (connect(s, a->ai_addr, a->ai_addrlen) == 0) { d->sock = s; break; }
        close(s);
    }
    freeaddrinfo(res);
    if (d->sock < 0) {
        fprintf(stderr, "rtlsdr_shim: cannot connect to %s:%d\n", d->host, d->port);
        free(d);
        return -1;
    }
    int one = 1, rcv = 4 << 20;
    setsockopt(d->sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    setsockopt(d->sock, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof rcv);

    uint8_t hdr[12];
    if (recv_all(d, hdr, sizeof hdr) || memcmp(hdr, "RTL0", 4)) {
        fprintf(stderr, "rtlsdr_shim: %s:%d is not an rtl_tcp server (or channel busy)\n", d->host, d->port);
        close(d->sock);
        free(d);
        return -1;
    }
    d->tuner_type = (uint32_t)hdr[4] << 24 | hdr[5] << 16 | hdr[6] << 8 | hdr[7];
    d->gain_count = (uint32_t)hdr[8] << 24 | hdr[9] << 16 | hdr[10] << 8 | hdr[11];
    d->rate = 2048000;
    d->freq = 100000000;
    fprintf(stderr, "rtlsdr_shim: connected to %s:%d\n", d->host, d->port);
    *out = d;
    return 0;
}

EXPORT int rtlsdr_close(rtlsdr_dev_t *d) {
    if (!d) return -1;
    d->cancel = 1;
    shutdown(d->sock, SHUT_RDWR);
    close(d->sock);
    free(d);
    return 0;
}

/* ------------------------------------------------------------------ configuration */
EXPORT int rtlsdr_set_center_freq(rtlsdr_dev_t *d, uint32_t f) {
    if (!d || send_cmd(d, 0x01, f)) return -1;
    d->freq = f;
    return 0;
}
EXPORT uint32_t rtlsdr_get_center_freq(rtlsdr_dev_t *d) { return d ? d->freq : 0; }

EXPORT int rtlsdr_set_freq_correction(rtlsdr_dev_t *d, int ppm) {
    if (!d) return -1;
    if (ppm == d->ppm) return -2;          /* librtlsdr returns -2 when unchanged */
    if (send_cmd(d, 0x05, (uint32_t)ppm)) return -1;
    d->ppm = ppm;
    return 0;
}
EXPORT int rtlsdr_get_freq_correction(rtlsdr_dev_t *d) { return d ? d->ppm : 0; }

EXPORT int rtlsdr_set_sample_rate(rtlsdr_dev_t *d, uint32_t rate) {
    if (!d || send_cmd(d, 0x02, rate)) return -1;
    d->rate = rate;
    return 0;
}
EXPORT uint32_t rtlsdr_get_sample_rate(rtlsdr_dev_t *d) { return d ? d->rate : 0; }

EXPORT enum rtlsdr_tuner rtlsdr_get_tuner_type(rtlsdr_dev_t *d) {
    return d ? (enum rtlsdr_tuner)d->tuner_type : RTLSDR_TUNER_UNKNOWN;
}

EXPORT int rtlsdr_get_tuner_gains(rtlsdr_dev_t *d, int *gains) {
    if (!d) return -1;
    int n = (int)(sizeof r820t_gains / sizeof r820t_gains[0]);
    if (gains) memcpy(gains, r820t_gains, sizeof r820t_gains);
    return n;
}

EXPORT int rtlsdr_set_tuner_gain(rtlsdr_dev_t *d, int gain) {
    if (!d || send_cmd(d, 0x04, (uint32_t)gain)) return -1;
    d->gain = gain;
    return 0;
}
EXPORT int rtlsdr_get_tuner_gain(rtlsdr_dev_t *d) { return d ? d->gain : 0; }

EXPORT int rtlsdr_set_tuner_gain_mode(rtlsdr_dev_t *d, int manual) {
    if (!d || send_cmd(d, 0x03, (uint32_t)manual)) return -1;
    d->gain_manual = manual;
    return 0;
}

EXPORT int rtlsdr_set_tuner_if_gain(rtlsdr_dev_t *d, int stage, int gain) {
    if (!d) return -1;
    return send_cmd(d, 0x06, ((uint32_t)stage << 16) | ((uint32_t)gain & 0xFFFF));
}

EXPORT int rtlsdr_set_tuner_bandwidth(rtlsdr_dev_t *d, uint32_t bw) { (void)bw; return d ? 0 : -1; }
EXPORT int rtlsdr_set_agc_mode(rtlsdr_dev_t *d, int on) { return d ? send_cmd(d, 0x08, (uint32_t)on) : -1; }
EXPORT int rtlsdr_set_testmode(rtlsdr_dev_t *d, int on) { return d ? send_cmd(d, 0x07, (uint32_t)on) : -1; }

EXPORT int rtlsdr_set_direct_sampling(rtlsdr_dev_t *d, int on) {
    if (!d || send_cmd(d, 0x09, (uint32_t)on)) return -1;
    d->direct = on;
    return 0;
}
EXPORT int rtlsdr_get_direct_sampling(rtlsdr_dev_t *d) { return d ? d->direct : -1; }

EXPORT int rtlsdr_set_offset_tuning(rtlsdr_dev_t *d, int on) {
    if (!d || send_cmd(d, 0x0a, (uint32_t)on)) return -1;
    d->offset_tuning = on;
    return 0;
}
EXPORT int rtlsdr_get_offset_tuning(rtlsdr_dev_t *d) { return d ? d->offset_tuning : -1; }

EXPORT int rtlsdr_set_bias_tee(rtlsdr_dev_t *d, int on) { return d ? send_cmd(d, 0x0e, (uint32_t)on) : -1; }
EXPORT int rtlsdr_set_bias_tee_gpio(rtlsdr_dev_t *d, int gpio, int on) { (void)gpio; return rtlsdr_set_bias_tee(d, on); }

EXPORT int rtlsdr_set_xtal_freq(rtlsdr_dev_t *d, uint32_t rtl, uint32_t tuner) { (void)rtl; (void)tuner; return d ? 0 : -1; }
EXPORT int rtlsdr_get_xtal_freq(rtlsdr_dev_t *d, uint32_t *rtl, uint32_t *tuner) {
    if (!d) return -1;
    if (rtl) *rtl = 28800000;
    if (tuner) *tuner = 28800000;
    return 0;
}
EXPORT int rtlsdr_get_usb_strings(rtlsdr_dev_t *d, char *m, char *p, char *s) {
    if (!d) return -1;
    if (m) snprintf(m, 256, "RFSoC");
    if (p) snprintf(p, 256, "Virtual RTL-SDR %.200s", d->host);
    if (s) snprintf(s, 256, "vrtl%d", d->port);
    return 0;
}
EXPORT int rtlsdr_write_eeprom(rtlsdr_dev_t *d, uint8_t *data, uint8_t off, uint16_t len) {
    (void)d; (void)data; (void)off; (void)len; return -3;
}
EXPORT int rtlsdr_read_eeprom(rtlsdr_dev_t *d, uint8_t *data, uint8_t off, uint16_t len) {
    (void)d; (void)data; (void)off; (void)len; return -3;
}

/* ------------------------------------------------------------------ streaming */
EXPORT int rtlsdr_reset_buffer(rtlsdr_dev_t *d) {
    if (!d) return -1;
    /* discard whatever is queued so the next read is fresh */
    char tmp[65536];
    while (recv_some(d, tmp, sizeof tmp, 0) > 0) {}
    return 0;
}

EXPORT int rtlsdr_read_sync(rtlsdr_dev_t *d, void *buf, int len, int *n_read) {
    if (!d || len < 0) return -1;
    int r = recv_all(d, buf, (size_t)len);
    if (n_read) *n_read = r ? 0 : len;
    return r;
}

EXPORT int rtlsdr_read_async(rtlsdr_dev_t *d, rtlsdr_read_async_cb_t cb, void *ctx,
                             uint32_t buf_num, uint32_t buf_len) {
    (void)buf_num;
    if (!d || !cb) return -1;
    if (buf_len == 0) buf_len = 16 * 32 * 512;
    unsigned char *buf = malloc(buf_len);
    if (!buf) return -ENOMEM;
    d->cancel = 0;
    int ret = 0;
    while (!d->cancel) {
        size_t off = 0;
        while (off < buf_len && !d->cancel) {
            ssize_t n = recv_some(d, buf + off, buf_len - off, 100);
            if (n < 0) { ret = -1; d->cancel = 1; break; }
            off += (size_t)n;
        }
        if (off == buf_len && !d->cancel) cb(buf, buf_len, ctx);
    }
    free(buf);
    return ret;
}

EXPORT int rtlsdr_wait_async(rtlsdr_dev_t *d, rtlsdr_read_async_cb_t cb, void *ctx) {
    return rtlsdr_read_async(d, cb, ctx, 0, 0);
}

EXPORT int rtlsdr_cancel_async(rtlsdr_dev_t *d) {
    if (!d) return -1;
    d->cancel = 1;
    return 0;
}
