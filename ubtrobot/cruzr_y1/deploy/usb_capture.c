/* Fixed-format USB capture for Android kernels. Build statically on ARM64 Linux.
 * No mixer changes: S24_3LE stereo 48k -> filtered S16LE mono 16k, stdout only.
 */
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sound/asound.h>

static volatile sig_atomic_t running = 1;
static void stop(int sig) { (void)sig; running = 0; }
static void mask(struct snd_pcm_hw_params *p, int id, unsigned value) {
    struct snd_mask *m = &p->masks[id - SNDRV_PCM_HW_PARAM_FIRST_MASK];
    memset(m, 0, sizeof(*m)); m->bits[value / 32] = 1U << (value % 32);
}
static void exact(struct snd_pcm_hw_params *p, int id, unsigned value) {
    struct snd_interval *i = &p->intervals[id - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
    i->min = i->max = value; i->integer = 1;
}
static int sample24(const unsigned char *p) {
    int v = p[0] | p[1] << 8 | p[2] << 16;
    return (v & 0x800000) ? v - 0x1000000 : v;
}
static int write_all(const unsigned char *p, size_t n) {
    while (n && running) {
        ssize_t k = write(STDOUT_FILENO, p, n);
        if (k < 0) { if (errno == EINTR) continue; return -1; }
        p += k; n -= (size_t)k;
    }
    return 0;
}
int main(int argc, char **argv) {
    if (argc != 2 || !*argv[1]) return 2;
    for (char *p = argv[1]; *p; ++p) if (*p < '0' || *p > '9') return 2;
    unsigned long card = strtoul(argv[1], NULL, 10);
    if (card > 31) return 2;
    signal(SIGTERM, stop); signal(SIGINT, stop);
    char path[64]; snprintf(path, sizeof(path), "/dev/snd/pcmC%luD0c", card);
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror("usb_capture_open"); return 1; }
    struct snd_pcm_hw_params hw; memset(&hw, 0, sizeof(hw));
    for (unsigned i = 0; i < sizeof(hw.masks)/sizeof(hw.masks[0]); ++i)
        memset(&hw.masks[i], 0xff, sizeof(hw.masks[i]));
    for (unsigned i = 0; i < sizeof(hw.intervals)/sizeof(hw.intervals[0]); ++i)
        hw.intervals[i].max = UINT_MAX;
    hw.rmask = UINT_MAX;
    mask(&hw, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    mask(&hw, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S24_3LE);
    mask(&hw, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
    exact(&hw, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
    exact(&hw, SNDRV_PCM_HW_PARAM_RATE, 48000);
    exact(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 480);
    exact(&hw, SNDRV_PCM_HW_PARAM_PERIODS, 4);
    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hw) < 0 ||
        ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
        perror("usb_capture_prepare"); close(fd); return 1;
    }
    /* 95-tap windowed-sinc lowpass before decimation; ~1ms group delay.
     * Keep history/phase across reads; no sample dropping or per-block resets.
     */
    enum { TAPS = 95 };
    double taps[TAPS], history[TAPS] = {0}, sum = 0;
    for (int i = 0; i < TAPS; ++i) {
        double x = i - (TAPS-1)/2, cutoff = 7000.0/48000;
        taps[i] = (x == 0 ? 2*cutoff : sin(2*M_PI*cutoff*x)/(M_PI*x)) *
                  (0.42 - 0.5*cos(2*M_PI*i/(TAPS-1)) + 0.08*cos(4*M_PI*i/(TAPS-1)));
        sum += taps[i];
    }
    for (int i = 0; i < TAPS; ++i) taps[i] /= sum;
    unsigned char input[480*6], output[1024];
    unsigned pos = 0, phase = 0, used = 0;
    int result = 0;
    while (running) {
        struct snd_xferi transfer = {.buf = input, .frames = 480};
        if (ioctl(fd, SNDRV_PCM_IOCTL_READI_FRAMES, &transfer) < 0) {
            if (errno == EINTR) continue;
            /* Never silently splice an overrun into an apparently healthy stream. */
            perror("usb_capture_read"); result = 1; break;
        }
        if (transfer.result <= 0 || transfer.result > 480) { result = 1; break; }
        for (int i = 0; i < transfer.result; ++i) {
            history[pos] = (sample24(input+i*6) + sample24(input+i*6+3))/512.0;
            pos = (pos+1)%TAPS;
            if (++phase != 3) continue;
            phase = 0;
            double value = 0;
            for (int j = 0; j < TAPS; ++j) value += taps[j]*history[(pos+TAPS-1-j)%TAPS];
            int v = (int)lrint(value);
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            output[used++] = v & 255; output[used++] = (v >> 8) & 255;
            if (used == sizeof(output)) {
                if (write_all(output, used) < 0) { result = 1; running = 0; break; }
                used = 0;
            }
        }
    }
    ioctl(fd, SNDRV_PCM_IOCTL_DROP); close(fd); return result;
}
