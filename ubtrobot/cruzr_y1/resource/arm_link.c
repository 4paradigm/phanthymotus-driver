/* Position targets for one Y1 arm through the factory's own command buffer.
 *
 * Layout and protocol as read from libmanipulation_controller.so of avatar_01-v0.6.54:
 * a process-shared mutex at 0, a "has data" byte at 72, the message at 80. The motor
 * loop takes the same mutex 500 times a second, so it is held for a few hundred bytes
 * only, with signals blocked, and never waited for: a busy buffer skips one write.
 * Only the target vector, mode, stamp and ready byte whose positions were read
 * from the vendor controller are written; other fields are left untouched.
 * The mutex is not robust: SIGKILL inside the lock would stall the motor loop. */
#define _GNU_SOURCE
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
enum { SIZE = 19192, JOINTS = 7, READY = 72, STAMP = 80, COUNT = 348, MODE = 15769, FIRST = 15832, FIELD = 480, POSITION = 2 };

void *arm_open(const char *path) {
    struct stat st;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    void *p = MAP_FAILED;
    if (!fstat(fd, &st) && st.st_size == SIZE) p = mmap(0, SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    return p == MAP_FAILED ? 0 : p;
}

/* 0 written; 1 busy, nothing written; negative refused. */
int arm_write(void *buffer, const double *position) {
    char *b = buffer;
    int8_t mode[JOINTS];
    for (int i = 0; i < JOINTS; i++) { if (!isfinite(position[i])) return -1; mode[i] = POSITION; }
    if ((uint8_t)b[COUNT] != JOINTS) return -2;
    sigset_t all, old;
    sigfillset(&all);
    if (pthread_sigmask(SIG_BLOCK, &all, &old)) return -3;
    int rc = pthread_mutex_trylock((pthread_mutex_t *)b);
    if (!rc) {
        struct timespec now;
        clock_gettime(CLOCK_REALTIME, &now);
        int32_t s = (int32_t)now.tv_sec; uint32_t ns = (uint32_t)now.tv_nsec;
        memcpy(b + STAMP, &s, 4); memcpy(b + STAMP + 4, &ns, 4);
        memcpy(b + MODE, mode, sizeof mode);
        memcpy(b + FIRST, position, JOINTS * sizeof(double));
        b[READY] = 1;
        pthread_mutex_unlock((pthread_mutex_t *)b);
    }
    pthread_sigmask(SIG_SETMASK, &old, 0);
    return rc ? 1 : 0;
}
