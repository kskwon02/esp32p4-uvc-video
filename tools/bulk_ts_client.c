/*
 * bulk_ts_client.c — High-throughput host tool for ESP32-P4 bulk MPEG-TS.
 *
 * libusb-1.0 async URB pipeline: N in-flight IN transfers, each resubmitted
 * after its callback writes bytes to the output fd. Async ordering is
 * preserved per endpoint by libusb, so stdout/file receives the MPEG-TS
 * stream in on-wire order without explicit reassembly.
 *
 * Build:  gcc -O2 -o bulk_ts_client bulk_ts_client.c -lusb-1.0 -lpthread
 * Usage:
 *   bulk_ts_client play                 # write TS bytes to stdout
 *   bulk_ts_client save capture.ts      # write to file
 *   bulk_ts_client info                 # send '?' and print stats line
 *   bulk_ts_client stop                 # send 'X'
 *
 * Typical pipe:
 *   ./bulk_ts_client play | ffplay -fflags nobuffer -flags low_delay -f mpegts -i -
 *
 * Derived from esp32p4-usb-hs-experiments/usb-hs-bulk-speed-test/test-bulk.c.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <time.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <libusb-1.0/libusb.h>

#define VID          0x303a
#define PID          0x4020
#define EP_OUT       0x01
#define EP_IN        0x81
#define TIMEOUT_MS   5000

/* In-flight URB count × per-URB byte size. Keeps the bus saturated even
 * when the writer momentarily blocks (write() to pipe, file flush, etc.).
 * 8 × 64 KB = 512 KB in flight — comfortable margin over one 1080p IDR. */
#define NUM_XFERS    8
#define XFER_SIZE    (64 * 1024)

static volatile bool g_running = true;
static int           g_out_fd  = -1;   /* where URB payloads land */
static _Atomic uint64_t g_rx_bytes = 0;
static _Atomic int      g_errors   = 0;

static void on_sigint(int sig)
{
    (void)sig;
    g_running = false;
}

static double now_mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void write_all(int fd, const uint8_t *buf, size_t len)
{
    while (len > 0) {
        ssize_t n = write(fd, buf, len);
        if (n > 0) {
            buf += n; len -= n;
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && errno == EPIPE) { g_running = false; return; }
        /* other errors: count and drop this chunk */
        g_errors++;
        return;
    }
}

/* ---------- libusb URB callbacks ------------------------------------------ */

static void LIBUSB_CALL in_cb(struct libusb_transfer *xfer)
{
    switch (xfer->status) {
        case LIBUSB_TRANSFER_COMPLETED:
            if (xfer->actual_length > 0) {
                g_rx_bytes += (uint64_t)xfer->actual_length;
                write_all(g_out_fd, xfer->buffer, (size_t)xfer->actual_length);
            }
            break;
        case LIBUSB_TRANSFER_TIMED_OUT:
            /* Expected when device is idle (play not yet effective, or stopped) */
            break;
        case LIBUSB_TRANSFER_CANCELLED:
            /* Teardown — don't resubmit */
            free(xfer->buffer);
            libusb_free_transfer(xfer);
            return;
        default:
            g_errors++;
            break;
    }

    if (g_running) {
        int r = libusb_submit_transfer(xfer);
        if (r != 0) {
            g_errors++;
            free(xfer->buffer);
            libusb_free_transfer(xfer);
        }
    } else {
        free(xfer->buffer);
        libusb_free_transfer(xfer);
    }
}

static void *event_thread(void *arg)
{
    libusb_context *usb_ctx = (libusb_context *)arg;
    struct timeval tv = { 0, 1000 };   /* 1 ms tight poll */
    while (g_running) {
        libusb_handle_events_timeout(usb_ctx, &tv);
    }
    /* drain any pending completions/cancellations */
    struct timeval drain = { 1, 0 };
    libusb_handle_events_timeout(usb_ctx, &drain);
    return NULL;
}

/* ---------- device helpers ------------------------------------------------ */

static libusb_device_handle *open_device(libusb_context *ctx)
{
    libusb_device_handle *dev = libusb_open_device_with_vid_pid(ctx, VID, PID);
    if (!dev) {
        fprintf(stderr, "ERROR: device %04x:%04x not found — is the firmware flashed and the USB HS port connected?\n",
                VID, PID);
        fprintf(stderr, "       (udev rule for non-root: see comment at top of bulk_ts_host.py)\n");
        return NULL;
    }
    if (libusb_kernel_driver_active(dev, 0) == 1) {
        libusb_detach_kernel_driver(dev, 0);
    }
    /* Clear any stale state from a previous crashed client (common cause of
     * EP_OUT transfers timing out: the previous owner left an URB queued). */
    libusb_reset_device(dev);
    int r = libusb_claim_interface(dev, 0);
    if (r < 0) {
        fprintf(stderr, "ERROR: claim_interface failed: %s\n", libusb_strerror(r));
        libusb_close(dev);
        return NULL;
    }
    libusb_clear_halt(dev, EP_OUT);
    libusb_clear_halt(dev, EP_IN);
    return dev;
}

static int send_cmd(libusb_device_handle *dev, uint8_t cmd)
{
    int transferred = 0;
    return libusb_bulk_transfer(dev, EP_OUT, &cmd, 1, &transferred, TIMEOUT_MS);
}

static void do_info(libusb_device_handle *dev)
{
    if (send_cmd(dev, '?') != 0) {
        fprintf(stderr, "ERROR: failed to send '?' command\n");
        return;
    }
    uint8_t buf[512];
    int transferred = 0;
    int r = libusb_bulk_transfer(dev, EP_IN, buf, sizeof(buf), &transferred, 1000);
    if (r == 0 && transferred > 0) {
        fwrite(buf, 1, (size_t)transferred, stdout);
        if (buf[transferred - 1] != '\n') fputc('\n', stdout);
    } else {
        fprintf(stderr, "ERROR: no stats response (%s)\n", libusb_strerror(r));
    }
}

static void do_stop(libusb_device_handle *dev)
{
    if (send_cmd(dev, 'X') != 0) {
        fprintf(stderr, "ERROR: failed to send 'X' command\n");
    }
}

/* ---------- streaming (play / save) --------------------------------------- */

static void drain_in_quick(libusb_device_handle *dev)
{
    uint8_t buf[16 * 1024];
    int transferred = 0;
    /* short timeout drains; one iteration usually enough after STOP */
    while (libusb_bulk_transfer(dev, EP_IN, buf, sizeof(buf), &transferred, 50) == 0
           && transferred > 0) {
        /* discard */
    }
}

static int do_stream(libusb_device_handle *dev, libusb_context *usb_ctx, int out_fd)
{
    g_out_fd = out_fd;
    g_rx_bytes = 0;
    g_errors = 0;
    g_running = true;

    int cmd_err = send_cmd(dev, 'P');
    if (cmd_err != 0) {
        fprintf(stderr, "ERROR: failed to send 'P' command: %s (code %d)\n",
                libusb_strerror(cmd_err), cmd_err);
        return 2;
    }

    /* Allocate and submit N URBs */
    for (int i = 0; i < NUM_XFERS; i++) {
        struct libusb_transfer *xfer = libusb_alloc_transfer(0);
        uint8_t *buf = malloc(XFER_SIZE);
        if (!xfer || !buf) {
            fprintf(stderr, "ERROR: URB alloc failed\n");
            return 1;
        }
        libusb_fill_bulk_transfer(xfer, dev, EP_IN, buf, XFER_SIZE,
                                  in_cb, NULL, TIMEOUT_MS);
        int r = libusb_submit_transfer(xfer);
        if (r != 0) {
            fprintf(stderr, "ERROR: initial submit failed: %s\n", libusb_strerror(r));
            free(buf); libusb_free_transfer(xfer);
            return 1;
        }
    }

    pthread_t evt;
    pthread_create(&evt, NULL, event_thread, usb_ctx);

    /* Progress reporter thread (stderr, ~1 Hz) */
    double t0 = now_mono();
    uint64_t last_bytes = 0;
    double last_t = t0;
    while (g_running) {
        struct timespec ts = { 0, 500 * 1000 * 1000 };  /* 500 ms */
        nanosleep(&ts, NULL);
        double now = now_mono();
        uint64_t b = g_rx_bytes;
        double dt = now - last_t;
        if (dt >= 1.0) {
            double mbps = (b - last_bytes) * 8.0 / dt / 1e6;
            double mbs  = (b - last_bytes) / 1024.0 / 1024.0 / dt;
            fprintf(stderr, "[%5.1fs] rx %.2f MB (%.2f MB/s, %.2f Mbps)%s\n",
                    now - t0, b / 1024.0 / 1024.0, mbs, mbps,
                    g_errors > 0 ? "  -- ERRORS" : "");
            last_bytes = b; last_t = now;
        }
    }

    /* Teardown: stop submission, let callbacks drop pending URBs */
    send_cmd(dev, 'X');

    /* Cancel any still-armed URBs. handle_events in drain phase will free them. */
    /* Event thread still runs until g_running flips and drain completes. */
    pthread_join(evt, NULL);

    drain_in_quick(dev);
    fprintf(stderr, "done. %.2f MB total%s\n",
            (double)g_rx_bytes / 1024.0 / 1024.0,
            g_errors > 0 ? " (errors occurred)" : "");
    return 0;
}

/* ---------- main ---------------------------------------------------------- */

static void usage(const char *argv0)
{
    fprintf(stderr,
        "usage: %s <play|save FILE|info|stop> [--vid HEX] [--pid HEX]\n"
        "\n"
        "  play             stream MPEG-TS bytes to stdout\n"
        "  save FILE.ts     stream MPEG-TS bytes to file\n"
        "  info             request and print a one-line stats response\n"
        "  stop             send stop command (X) and exit\n"
        "\n"
        "pipe: %s play | ffplay -fflags nobuffer -flags low_delay -f mpegts -i -\n"
        "\n"
        "build: gcc -O2 -o %s %s.c -lusb-1.0 -lpthread\n",
        argv0, argv0, argv0, argv0);
}

int main(int argc, char *argv[])
{
    if (argc < 2) { usage(argv[0]); return 1; }
    const char *cmd = argv[1];

    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);
    signal(SIGPIPE, SIG_IGN);

    libusb_context *usb_ctx;
    if (libusb_init(&usb_ctx) < 0) {
        fprintf(stderr, "ERROR: libusb_init failed\n");
        return 1;
    }

    libusb_device_handle *dev = open_device(usb_ctx);
    if (!dev) { libusb_exit(usb_ctx); return 1; }

    int rc = 0;
    if (strcmp(cmd, "info") == 0) {
        do_info(dev);
    } else if (strcmp(cmd, "stop") == 0) {
        do_stop(dev);
    } else if (strcmp(cmd, "play") == 0) {
        rc = do_stream(dev, usb_ctx, STDOUT_FILENO);
    } else if (strcmp(cmd, "save") == 0) {
        if (argc < 3) {
            fprintf(stderr, "ERROR: save requires a FILE argument\n");
            rc = 1;
        } else {
            int fd = open(argv[2], O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (fd < 0) { perror("open"); rc = 1; }
            else { rc = do_stream(dev, usb_ctx, fd); close(fd); }
        }
    } else {
        usage(argv[0]);
        rc = 1;
    }

    libusb_release_interface(dev, 0);
    libusb_attach_kernel_driver(dev, 0);  /* best-effort */
    libusb_close(dev);
    libusb_exit(usb_ctx);
    return rc;
}
