/* Capture the rkisp_selfpath timestamp before GStreamer can replace it with
 * pipeline running time. One input and one JPEG in flight, even under load. */
#include <err.h>
#include <fcntl.h>
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <inttypes.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

enum { WIDTH = 960, HEIGHT = 696, BUFFERS = 4 };

static void request(int fd, unsigned long op, void *arg, const char *name)
{
    if (ioctl(fd, op, arg) < 0)
        err(1, "%s", name);
}

#define VIDEO(op, arg) request(fd, VIDIOC_##op, arg, "VIDIOC_" #op)

static uint64_t monotonic_ns(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        err(1, "CLOCK_MONOTONIC");
    return t.tv_sec * GST_SECOND + t.tv_nsec;
}

/* APP15 contains ASCII only, so a timestamp cannot look like a JPEG end
 * marker to a legacy relay client. An unstamped frame is still viewable. */
static void emit(const struct v4l2_buffer *b, uint64_t now, const guint8 *jpeg, size_t size)
{
    if (size < 4 || jpeg[0] != 0xff || jpeg[1] != 0xd8)
        errx(1, "invalid jpegenc output");
    unsigned event = b->flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
    struct timeval t = b->timestamp;
    if ((b->flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
        (event == V4L2_BUF_FLAG_TSTAMP_SRC_SOE || event == V4L2_BUF_FLAG_TSTAMP_SRC_EOF) &&
        t.tv_sec >= 0 && t.tv_sec <= INT32_MAX && t.tv_usec >= 0 && t.tv_usec < 1000000) {
        uint64_t stamp = t.tv_sec * GST_SECOND + t.tv_usec * GST_USECOND;
        if (stamp && stamp <= now && now - stamp < GST_SECOND) {
            if (fwrite("\xff\xd8\xff\xef\x00\x23", 1, 6, stdout) != 6 ||
                printf("Q1TS1:%016" PRIx64 ":%08x:%c",
                       stamp, b->sequence, event == V4L2_BUF_FLAG_TSTAMP_SRC_SOE ? 'S' : 'E') < 0)
                err(1, "write APP15");
            jpeg += 2;
            size -= 2;
        }
    }
    if (fwrite(jpeg, 1, size, stdout) != size || fflush(stdout))
        err(1, "write JPEG");
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--selftest")) {
        /* Exercise the real wire encoder without opening a camera. */
        const guint8 jpeg[] = {0xff, 0xd8, 0xff, 0xd9};
        const struct v4l2_buffer frame = {
            .flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE,
            .timestamp = {.tv_sec = 1, .tv_usec = 234567},
            .sequence = 42,
        };
        emit(&frame, GST_SECOND + 250 * GST_MSECOND, jpeg, sizeof(jpeg));
        return 0;
    }
    if (argc != 6)
        errx(1, "usage: q1-isp DEVICE FPS QUALITY WIDTH HEIGHT | --selftest");
    int fps = atoi(argv[2]), quality = atoi(argv[3]), w = atoi(argv[4]), h = atoi(argv[5]);
    if (fps < 1 || fps > 30 || quality < 1 || quality > 100 || w < 320 || w > WIDTH ||
        w % 2 || h != HEIGHT * w / (2 * WIDTH) * 2)
        errx(1, "invalid capture settings");

    int fd = open(argv[1], O_RDWR | O_CLOEXEC);
    if (fd < 0)
        err(1, "open ISP");
    struct v4l2_capability caps = {0};
    VIDEO(QUERYCAP, &caps);
    unsigned flags = caps.capabilities & V4L2_CAP_DEVICE_CAPS ? caps.device_caps : caps.capabilities;
    int multi = flags & V4L2_CAP_VIDEO_CAPTURE_MPLANE;
    enum v4l2_buf_type type = multi ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_format fmt = {.type = type};
    /* rkisp_selfpath supports NM12 (independent Y/UV) as well as NV12. */
    if (multi)
        fmt.fmt.pix_mp = (struct v4l2_pix_format_mplane){
            .width = WIDTH, .height = HEIGHT, .pixelformat = V4L2_PIX_FMT_NV12M, .num_planes = 2};
    else
        fmt.fmt.pix = (struct v4l2_pix_format){
            .width = WIDTH, .height = HEIGHT, .pixelformat = V4L2_PIX_FMT_NV12};
    VIDEO(S_FMT, &fmt);
    unsigned count = multi ? fmt.fmt.pix_mp.num_planes : 1;
    unsigned fourcc = multi ? fmt.fmt.pix_mp.pixelformat : fmt.fmt.pix.pixelformat;
    if ((multi ? fmt.fmt.pix_mp.width : fmt.fmt.pix.width) != WIDTH ||
        (multi ? fmt.fmt.pix_mp.height : fmt.fmt.pix.height) != HEIGHT ||
        !((count == 1 && fourcc == V4L2_PIX_FMT_NV12) || (count == 2 && fourcc == V4L2_PIX_FMT_NV12M)))
        errx(1, "expected 960x696 NV12 or NM12");

    struct v4l2_requestbuffers req = {.type = type, .memory = V4L2_MEMORY_MMAP, .count = BUFFERS};
    VIDEO(REQBUFS, &req);
    if (req.count < 2 || req.count > BUFFERS)
        errx(1, "unexpected ISP buffer count");
    guint8 *memory[BUFFERS][2];
    size_t length[BUFFERS][2];
    struct v4l2_plane planes[2] = {0};
    struct v4l2_buffer b = {.type = type, .memory = V4L2_MEMORY_MMAP};
    if (multi) {
        b.m.planes = planes;
        b.length = count;
    }
    for (unsigned i = 0; i < req.count; i++) {
        b.index = i;
        VIDEO(QUERYBUF, &b);
        for (unsigned p = 0; p < count; p++) {
            length[i][p] = multi ? planes[p].length : b.length;
            memory[i][p] = mmap(NULL, length[i][p], PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                                multi ? planes[p].m.mem_offset : b.m.offset);
            if (memory[i][p] == MAP_FAILED)
                err(1, "mmap ISP");
        }
        VIDEO(QBUF, &b);
    }

    gst_init(NULL, NULL);
    char *description = g_strdup_printf(
        "appsrc name=raw is-live=true format=time "
        "! video/x-raw,format=NV12,width=%d,height=%d,framerate=%d/1 "
        "! videoscale n-threads=4 ! video/x-raw,width=%d,height=%d "
        "! videoconvert n-threads=4 ! jpegenc quality=%d ! appsink name=jpeg sync=false",
        WIDTH, HEIGHT, fps, w, h, quality);
    GError *error = NULL;
    GstElement *pipeline = gst_parse_launch(description, &error);
    g_free(description);
    if (error)
        errx(1, "%s", error->message);
    GstAppSrc *src = GST_APP_SRC(gst_bin_get_by_name(GST_BIN(pipeline), "raw"));
    GstAppSink *sink = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline), "jpeg"));
    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE)
        errx(1, "could not start JPEG encoder");
    VIDEO(STREAMON, &type);
    uint64_t next = 0, period = GST_SECOND / fps;
    for (;;) {
        VIDEO(DQBUF, &b);
        uint64_t now = monotonic_ns();  /* pacing and sanity check only */
        if (b.index >= req.count)
            errx(1, "invalid buffer index");
        if ((b.flags & V4L2_BUF_FLAG_ERROR) || now + 5 * GST_MSECOND < next) {
            VIDEO(QBUF, &b);
            continue;
        }
        next = next && now < next + period ? next + period : now + period;
        GstBuffer *raw = gst_buffer_new_allocate(NULL, WIDTH * HEIGHT * 3 / 2, NULL);
        GstMapInfo map;
        if (!raw || !gst_buffer_map(raw, &map, GST_MAP_WRITE))
            errx(1, "map NV12");
        for (unsigned p = 0; p < count; p++) {
            size_t rows = count == 1 ? HEIGHT * 3 / 2 : (p ? HEIGHT / 2 : HEIGHT);
            size_t offset = multi ? planes[p].data_offset : 0;
            size_t used = multi ? planes[p].bytesused : b.bytesused;
            size_t stride = multi ? fmt.fmt.pix_mp.plane_fmt[p].bytesperline : fmt.fmt.pix.bytesperline;
            if (stride < WIDTH || used > length[b.index][p] || used < offset + stride * rows)
                errx(1, "invalid ISP plane");
            for (size_t y = 0; y < rows; ++y)
                memcpy(map.data + (p * HEIGHT + y) * WIDTH, memory[b.index][p] + offset + y * stride, WIDTH);
        }
        gst_buffer_unmap(raw, &map);
        struct v4l2_buffer captured = b;
        VIDEO(QBUF, &b);
        if (gst_app_src_push_buffer(src, raw) != GST_FLOW_OK)
            errx(1, "push NV12");
        GstSample *sample = gst_app_sink_try_pull_sample(sink, 2 * GST_SECOND);
        if (!sample || !gst_buffer_map(gst_sample_get_buffer(sample), &map, GST_MAP_READ))
            errx(1, "JPEG encoder failed");
        emit(&captured, now, map.data, map.size);
        gst_buffer_unmap(gst_sample_get_buffer(sample), &map);
        gst_sample_unref(sample);
    }
}
