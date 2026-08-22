/*
 * Live IMX219 preview for JAJ + Modalix.
 *
 * SiMa libcamera ISP NV12 is currently unusable (Y-only / green chroma).
 * This reads CSI RAW10 (RGGB packed) from /dev/video0, unpacks, debayers,
 * and shows RGB in an X11 window.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/XKBlib.h>
#include <X11/keysym.h>

#define W    3280
#define H    2464
#define BPL  4100
#define NBUF 4
#define OW   (W / 2)   /* 1640 */
#define OH   (H / 2)   /* 1232 */

struct buf {
	void *start;
	size_t len;
};

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;
	do {
		r = ioctl(fd, req, arg);
	} while (r == -1 && errno == EINTR);
	return r;
}

int main(void)
{
	const char *dev = getenv("JAJ_VIDEO_DEV") ? getenv("JAJ_VIDEO_DEV") : "/dev/video0";
	int fd = open(dev, O_RDWR | O_NONBLOCK);
	if (fd < 0) {
		perror(dev);
		return 1;
	}

	struct v4l2_format fmt;
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = W;
	fmt.fmt.pix.height = H;
	fmt.fmt.pix.pixelformat = v4l2_fourcc('R', 'G', '1', '0');
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("VIDIOC_S_FMT");
		return 1;
	}

	struct v4l2_requestbuffers req;
	memset(&req, 0, sizeof(req));
	req.count = NBUF;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
		perror("VIDIOC_REQBUFS");
		return 1;
	}

	struct buf bufs[NBUF];
	for (unsigned i = 0; i < req.count; i++) {
		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = i;
		if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("VIDIOC_QUERYBUF");
			return 1;
		}
		bufs[i].len = b.length;
		bufs[i].start = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
		if (bufs[i].start == MAP_FAILED) {
			perror("mmap");
			return 1;
		}
		if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
			perror("VIDIOC_QBUF");
			return 1;
		}
	}

	enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
		perror("VIDIOC_STREAMON");
		return 1;
	}

	Display *dpy = XOpenDisplay(NULL);
	if (!dpy) {
		fprintf(stderr, "cannot open X display (is XFCE running on HDMI?)\n");
		return 1;
	}
	int screen = DefaultScreen(dpy);
	unsigned int sw = DisplayWidth(dpy, screen);
	unsigned int sh = DisplayHeight(dpy, screen);
	Window win = XCreateSimpleWindow(dpy, RootWindow(dpy, screen), 0, 0, sw, sh, 0,
					 BlackPixel(dpy, screen), BlackPixel(dpy, screen));
	XStoreName(dpy, win, "JAJ Camera (software debayer)");
	XSelectInput(dpy, win, ExposureMask | KeyPressMask | StructureNotifyMask);
	XMapRaised(dpy, win);

	/* 32-bit ZPixmap buffer, BGRX */
	char *ximg_data = calloc((size_t)OW * OH * 4, 1);
	if (!ximg_data)
		return 1;
	XImage *ximg = XCreateImage(dpy, DefaultVisual(dpy, screen), 24, ZPixmap, 0,
				    ximg_data, OW, OH, 32, 0);
	if (!ximg) {
		fprintf(stderr, "XCreateImage failed\n");
		return 1;
	}

	GC gc = DefaultGC(dpy, screen);
	printf("JAJ camera preview %dx%d from %s — press q in the window to quit\n", OW, OH, dev);
	fflush(stdout);

	for (;;) {
		XEvent ev;
		while (XPending(dpy)) {
			XNextEvent(dpy, &ev);
			if (ev.type == KeyPress) {
				KeySym ks = XkbKeycodeToKeysym(dpy, (KeyCode)ev.xkey.keycode, 0, 0);
				if (ks == XK_q || ks == XK_Escape)
					goto done;
			}
		}

		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
			if (errno == EAGAIN) {
				usleep(2000);
				continue;
			}
			perror("VIDIOC_DQBUF");
			break;
		}

		const unsigned char *src = bufs[b.index].start;
		unsigned char *dst = (unsigned char *)ximg_data;
		/* 2x2 RGGB -> 1 BGRX pixel using 8 MSBs of packed RAW10 */
		for (int y = 0; y < OH; y++) {
			const unsigned char *row0 = src + (size_t)(y * 2) * BPL;
			const unsigned char *row1 = src + (size_t)(y * 2 + 1) * BPL;
			unsigned char *drow = dst + (size_t)y * OW * 4;
			for (int x = 0; x < OW; x++) {
				int bx = x * 2;
				int gi = (bx / 4) * 5;
				int off = bx % 4;
				unsigned r = row0[gi + off];
				unsigned g0 = row0[gi + off + 1];
				unsigned g1 = row1[gi + off];
				unsigned bl = row1[gi + off + 1];
				unsigned g = (g0 + g1) >> 1;
				r = r + (r >> 1); if (r > 255) r = 255;
				g = g + (g >> 1); if (g > 255) g = 255;
				bl = bl + (bl >> 1); if (bl > 255) bl = 255;
				drow[x * 4 + 0] = (unsigned char)bl;
				drow[x * 4 + 1] = (unsigned char)g;
				drow[x * 4 + 2] = (unsigned char)r;
				drow[x * 4 + 3] = 0;
			}
		}

		if (xioctl(fd, VIDIOC_QBUF, &b) < 0)
			perror("VIDIOC_QBUF");

		XPutImage(dpy, win, gc, ximg, 0, 0, (int)((sw - OW) / 2), (int)((sh - OH) / 2), OW, OH);
		XFlush(dpy);
	}

done:
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	xioctl(fd, VIDIOC_STREAMOFF, &type);
	XDestroyImage(ximg);
	XDestroyWindow(dpy, win);
	XCloseDisplay(dpy);
	close(fd);
	return 0;
}
