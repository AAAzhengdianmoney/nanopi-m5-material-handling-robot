#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>
#include <rga/im2d.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <errno.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

static bool write_all(int fd, const void *data, size_t size) {
    const char *p = static_cast<const char *>(data);
    while (size) {
        ssize_t n = write(fd, p, size);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += n;
        size -= static_cast<size_t>(n);
    }
    return true;
}

int main(int argc, char **argv) {
    const char *video = argc > 1 ? argv[1] : "/home/pi/bootanim.mp4";
    const char *fbpath = argc > 2 ? argv[2] : "/dev/fb0";
    const int out_w = 1600, out_h = 900, fb_stride_px = 1920;
    const size_t fb_bytes = static_cast<size_t>(fb_stride_px) * out_h * 4;

    gst_init(&argc, &argv);
    std::string desc =
        "filesrc location=\"" + std::string(video) + "\" ! qtdemux ! h264parse ! mppvideodec ! "
        "video/x-raw,format=NV12 ! appsink name=framesink sync=true max-buffers=2 drop=true";
    GError *err = nullptr;
    GstElement *pipeline = gst_parse_launch(desc.c_str(), &err);
    if (!pipeline) {
        fprintf(stderr, "pipeline: %s\n", err ? err->message : "creation failed");
        if (err) g_error_free(err);
        return 1;
    }
    GstElement *sink_elem = gst_bin_get_by_name(GST_BIN(pipeline), "framesink");
    if (!sink_elem) { fprintf(stderr, "appsink missing\n"); gst_object_unref(pipeline); return 1; }
    GstAppSink *sink = GST_APP_SINK(sink_elem);
    int fb = open(fbpath, O_RDWR | O_CLOEXEC);
    if (fb < 0) { perror(fbpath); gst_object_unref(sink_elem); gst_object_unref(pipeline); return 1; }

    void *dst_mem = mmap(nullptr, fb_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fb, 0);
    if (dst_mem == MAP_FAILED) {
        perror("mmap framebuffer"); close(fb); gst_object_unref(sink_elem); gst_object_unref(pipeline); return 1;
    }
    rga_buffer_t dst = wrapbuffer_virtualaddr(dst_mem, out_w, out_h, RK_FORMAT_BGRX_8888, fb_stride_px, out_h);
    im_rect dst_rect = {0, 0, out_w, out_h};
    im_rect empty = {0, 0, 0, 0};

    gst_element_set_state(pipeline, GST_STATE_PLAYING);
    unsigned long frames = 0;
    bool failed = false;
    while (true) {
        GstSample *sample = gst_app_sink_pull_sample(sink);
        if (!sample) break;
        GstCaps *caps = gst_sample_get_caps(sample);
        GstBuffer *buffer = gst_sample_get_buffer(sample);
        GstVideoInfo info;
        if (!caps || !buffer || !gst_video_info_from_caps(&info, caps)) {
            fprintf(stderr, "invalid video sample\n"); gst_sample_unref(sample); failed = true; break;
        }
        GstVideoFrame frame;
        if (!gst_video_frame_map(&frame, &info, buffer, GST_MAP_READ)) {
            fprintf(stderr, "cannot map decoded frame\n"); gst_sample_unref(sample); failed = true; break;
        }
        int sw = GST_VIDEO_INFO_WIDTH(&info), sh = GST_VIDEO_INFO_HEIGHT(&info);
        int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0);
        int hstride = GST_VIDEO_FRAME_COMP_HEIGHT(&frame, 0);
        auto *src_mem = GST_VIDEO_FRAME_PLANE_DATA(&frame, 0);
        rga_buffer_t src = wrapbuffer_virtualaddr(src_mem, sw, sh, RK_FORMAT_YCbCr_420_SP, stride, hstride);
        im_rect src_rect = {0, 0, sw, sh};
        IM_STATUS st = improcess(src, dst, {}, src_rect, dst_rect, empty, -1, nullptr, nullptr, IM_SYNC);
        if (st != IM_STATUS_SUCCESS) {
            fprintf(stderr, "RGA frame %lu failed: %s (%d), size=%dx%d stride=%d hstride=%d\n",
                    frames, imStrError(st), st, sw, sh, stride, hstride);
            gst_video_frame_unmap(&frame); gst_sample_unref(sample); failed = true; break;
        }
        gst_video_frame_unmap(&frame);
        // RGA writes directly into the mapped framebuffer; no per-frame CPU copy.
        if (frames == 0) fprintf(stderr, "RGA active: NV12 %dx%d stride=%d -> BGRX %dx%d fb_stride=%d (direct fb mmap)\n", sw, sh, stride, out_w, out_h, fb_stride_px);
        frames++;
        gst_sample_unref(sample);
    }

    gst_element_set_state(pipeline, GST_STATE_NULL);
    GstBus *bus = gst_element_get_bus(pipeline);
    GstMessage *msg = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
    if (msg) {
        GError *e = nullptr; gchar *debug = nullptr;
        gst_message_parse_error(msg, &e, &debug);
        fprintf(stderr, "GStreamer: %s\n", e ? e->message : "error");
        if (e) g_error_free(e); g_free(debug); gst_message_unref(msg); failed = true;
    }
    gst_object_unref(bus);
    fprintf(stderr, "RGA animation finished: %lu frames\n", frames);
    munmap(dst_mem, fb_bytes); close(fb); gst_object_unref(sink_elem); gst_object_unref(pipeline);
    return failed || frames == 0 ? 1 : 0;
}
