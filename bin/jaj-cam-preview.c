/*
 * Live IMX219 preview for JAJ + Modalix.
 *
 * SiMa libcamera ISP NV12 has empty chroma. This reads CSI packed RAW10
 * (V4L2 RG10) from /dev/video0, unpacks, 2x2-bins RGGB, applies black
 * level / AWB / gamma, and blits RGB through X11.
 *
 * The imx219 subdev often boots at exposure=4 and analogue_gain=0, which
 * looks like grain. We set sane AE values before streaming.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <stdint.h>
#include <math.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <linux/videodev2.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>

#define SRC_W  3280
#define SRC_H  2464
#define NBUF   4
#define OUT_W  (SRC_W / 2)
#define OUT_H  (SRC_H / 2)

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

static int xerr(Display *dpy, XErrorEvent *e)
{
	char msg[128];
	XGetErrorText(dpy, e->error_code, msg, sizeof(msg));
	fprintf(stderr, "X error %d (%s) request %d minor %d\n",
		e->error_code, msg, e->request_code, e->minor_code);
	return 0;
}

static int mask_shift(unsigned long mask)
{
	int s = 0;
	if (!mask)
		return 0;
	while ((mask & 1UL) == 0) {
		mask >>= 1;
		s++;
	}
	return s;
}

static int set_ctrl(int fd, unsigned int id, int value)
{
	struct v4l2_control c = { .id = id, .value = value };
	if (xioctl(fd, VIDIOC_S_CTRL, &c) < 0) {
		fprintf(stderr, "S_CTRL 0x%x=%d: %s\n", id, value, strerror(errno));
		return -1;
	}
	return 0;
}

static int open_imx219_subdev(void)
{
	DIR *d = opendir("/dev");
	struct dirent *de;
	if (!d)
		return -1;
	while ((de = readdir(d)) != NULL) {
		char path[280];
		int fd;
		struct v4l2_queryctrl q;
		if (strncmp(de->d_name, "v4l-subdev", 10) != 0)
			continue;
		snprintf(path, sizeof(path), "/dev/%s", de->d_name);
		fd = open(path, O_RDWR);
		if (fd < 0)
			continue;
		memset(&q, 0, sizeof(q));
		q.id = V4L2_CID_EXPOSURE;
		if (xioctl(fd, VIDIOC_QUERYCTRL, &q) == 0) {
			fprintf(stderr, "imx219 controls on %s\n", path);
			closedir(d);
			return fd;
		}
		close(fd);
	}
	closedir(d);
	return -1;
}

static int env_int(const char *name, int fallback)
{
	const char *s = getenv(name);
	if (!s || !*s)
		return fallback;
	return atoi(s);
}

static void build_gamma(uint8_t *lut, float gamma)
{
	for (int i = 0; i < 256; i++) {
		float x = (float)i / 255.0f;
		float y = 255.0f * powf(x, 1.0f / gamma);
		if (y < 0)
			y = 0;
		if (y > 255)
			y = 255;
		lut[i] = (uint8_t)(y + 0.5f);
	}
}

/*
 * CSI-2 packed RAW10: 4 pixels / 5 bytes.
 * 2x2 RGGB bin -> RGB. AWB scales are Q8 (256 = 1.0).
 */
static void debayer_frame(const uint8_t *src, int bpl,
			  uint8_t *dst, int dst_bpl, int bpp,
			  int rshift, int gshift, int bshift,
			  int byte_order, const uint8_t *gamma,
			  int rs, int gs, int bs,
			  uint64_t *sum_r, uint64_t *sum_g, uint64_t *sum_b)
{
	uint64_t sr = 0, sg = 0, sb = 0;
	for (int y = 0; y < OUT_H; y++) {
		const uint8_t *row0 = src + (size_t)(y * 2) * (size_t)bpl;
		const uint8_t *row1 = src + (size_t)(y * 2 + 1) * (size_t)bpl;
		uint8_t *drow = dst + (size_t)y * (size_t)dst_bpl;
		for (int x = 0; x < OUT_W; x++) {
			int bx = x * 2;
			int gi = (bx / 4) * 5;
			int off = bx & 3;
			int ls = off * 2;
			unsigned r10 = ((unsigned)row0[gi + off] << 2) | ((row0[gi + 4] >> ls) & 3);
			unsigned g10a = ((unsigned)row0[gi + off + 1] << 2) | ((row0[gi + 4] >> (ls + 2)) & 3);
			unsigned g10b = ((unsigned)row1[gi + off] << 2) | ((row1[gi + 4] >> ls) & 3);
			unsigned b10 = ((unsigned)row1[gi + off + 1] << 2) | ((row1[gi + 4] >> (ls + 2)) & 3);
			unsigned g10 = (g10a + g10b) >> 1;
			if (r10 > 64)
				r10 -= 64;
			else
				r10 = 0;
			if (g10 > 64)
				g10 -= 64;
			else
				g10 = 0;
			if (b10 > 64)
				b10 -= 64;
			else
				b10 = 0;
			unsigned r = (r10 * 255u) / 959u;
			unsigned g = (g10 * 255u) / 959u;
			unsigned b = (b10 * 255u) / 959u;
			r = (r * (unsigned)rs) >> 8;
			g = (g * (unsigned)gs) >> 8;
			b = (b * (unsigned)bs) >> 8;
			if (r > 255)
				r = 255;
			if (g > 255)
				g = 255;
			if (b > 255)
				b = 255;
			r = gamma[r];
			g = gamma[g];
			b = gamma[b];
			sr += r;
			sg += g;
			sb += b;
			unsigned long pixel = ((unsigned long)r << rshift) |
					      ((unsigned long)g << gshift) |
					      ((unsigned long)b << bshift);
			int dx = x * (bpp / 8);
			if (bpp >= 32) {
				if (byte_order == LSBFirst) {
					drow[dx + 0] = (uint8_t)(pixel);
					drow[dx + 1] = (uint8_t)(pixel >> 8);
					drow[dx + 2] = (uint8_t)(pixel >> 16);
					drow[dx + 3] = (uint8_t)(pixel >> 24);
				} else {
					drow[dx + 0] = (uint8_t)(pixel >> 24);
					drow[dx + 1] = (uint8_t)(pixel >> 16);
					drow[dx + 2] = (uint8_t)(pixel >> 8);
					drow[dx + 3] = (uint8_t)(pixel);
				}
			} else {
				if (byte_order == LSBFirst) {
					drow[dx + 0] = (uint8_t)(pixel);
					drow[dx + 1] = (uint8_t)(pixel >> 8);
					drow[dx + 2] = (uint8_t)(pixel >> 16);
				} else {
					drow[dx + 0] = (uint8_t)(pixel >> 16);
					drow[dx + 1] = (uint8_t)(pixel >> 8);
					drow[dx + 2] = (uint8_t)(pixel);
				}
			}
		}
	}
	*sum_r = sr;
	*sum_g = sg;
	*sum_b = sb;
}

int main(void)
{
	const char *dev = getenv("JAJ_VIDEO_DEV") ? getenv("JAJ_VIDEO_DEV") : "/dev/video0";
	int exposure = env_int("JAJ_EXPOSURE", 1600);
	int again = env_int("JAJ_AGAIN", 48);
	int dgain = env_int("JAJ_DGAIN", 256);
	int sfd = open_imx219_subdev();
	if (sfd >= 0) {
		set_ctrl(sfd, V4L2_CID_EXPOSURE, exposure);
		set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, again);
#ifdef V4L2_CID_DIGITAL_GAIN
		set_ctrl(sfd, V4L2_CID_DIGITAL_GAIN, dgain);
#else
		(void)dgain;
#endif
		fprintf(stderr, "sensor exposure=%d analogue_gain=%d\n", exposure, again);
	} else {
		fprintf(stderr, "warning: could not find imx219 subdev for exposure/gain\n");
	}

	int fd = open(dev, O_RDWR | O_NONBLOCK);
	if (fd < 0) {
		perror(dev);
		return 1;
	}

	struct v4l2_format fmt;
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = SRC_W;
	fmt.fmt.pix.height = SRC_H;
	fmt.fmt.pix.pixelformat = v4l2_fourcc('R', 'G', '1', '0');
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("VIDIOC_S_FMT");
		return 1;
	}
	int bpl = (int)fmt.fmt.pix.bytesperline;
	if (bpl < (SRC_W * 10) / 8)
		bpl = (SRC_W * 10) / 8;
	fprintf(stderr, "capture %dx%d RG10 bpl=%d size=%u\n",
		fmt.fmt.pix.width, fmt.fmt.pix.height, bpl, fmt.fmt.pix.sizeimage);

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
	unsigned nbuf = req.count;
	if (nbuf > NBUF)
		nbuf = NBUF;
	for (unsigned i = 0; i < nbuf; i++) {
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
		fprintf(stderr, "hint: start libcamera once (cam -l) if the CSI pads are 0x0\n");
		return 1;
	}

	XSetErrorHandler(xerr);
	Display *dpy = XOpenDisplay(NULL);
	if (!dpy) {
		fprintf(stderr, "cannot open X display (is XFCE running on HDMI?)\n");
		return 1;
	}
	int screen = DefaultScreen(dpy);
	unsigned int sw = (unsigned)DisplayWidth(dpy, screen);
	unsigned int sh = (unsigned)DisplayHeight(dpy, screen);
	int depth = DefaultDepth(dpy, screen);
	Visual *vis = DefaultVisual(dpy, screen);
	int bpp = 32;
	int nfmt = 0;
	XPixmapFormatValues *pf = XListPixmapFormats(dpy, &nfmt);
	if (pf) {
		for (int i = 0; i < nfmt; i++) {
			if (pf[i].depth == depth) {
				bpp = pf[i].bits_per_pixel;
				break;
			}
		}
		XFree(pf);
	}
	if (bpp != 24 && bpp != 32)
		bpp = 32;
	int rshift = mask_shift(vis->red_mask);
	int gshift = mask_shift(vis->green_mask);
	int bshift = mask_shift(vis->blue_mask);

	Window win = XCreateSimpleWindow(dpy, RootWindow(dpy, screen), 0, 0, sw, sh, 0,
					 BlackPixel(dpy, screen), BlackPixel(dpy, screen));
	XStoreName(dpy, win, "JAJ Camera");
	XSelectInput(dpy, win, ExposureMask | KeyPressMask | StructureNotifyMask);
	XMapRaised(dpy, win);
	for (;;) {
		XEvent ev;
		XNextEvent(dpy, &ev);
		if (ev.type == MapNotify)
			break;
	}

	int dst_bpl = (bpp >= 32) ? (OUT_W * 4) : (((OUT_W * 3) + 3) & ~3);
	char *ximg_data = calloc(1, (size_t)dst_bpl * OUT_H);
	if (!ximg_data)
		return 1;
	XImage *ximg = XCreateImage(dpy, vis, (unsigned)depth, ZPixmap, 0,
				    ximg_data, OUT_W, OUT_H, 32, dst_bpl);
	if (!ximg) {
		fprintf(stderr, "XCreateImage failed (depth=%d bpp=%d)\n", depth, bpp);
		return 1;
	}
	ximg->byte_order = ImageByteOrder(dpy);
	ximg->bitmap_bit_order = BitmapBitOrder(dpy);

	GC gc = XCreateGC(dpy, win, 0, NULL);
	XSetForeground(dpy, gc, BlackPixel(dpy, screen));
	XFillRectangle(dpy, win, gc, 0, 0, sw, sh);

	int ox = (int)(sw > (unsigned)OUT_W ? (sw - (unsigned)OUT_W) / 2 : 0);
	int oy = (int)(sh > (unsigned)OUT_H ? (sh - (unsigned)OUT_H) / 2 : 0);
	int xfd = ConnectionNumber(dpy);
	uint8_t gamma[256];
	build_gamma(gamma, 2.2f);
	int rs = 256, gs = 256, bs = 256;
	unsigned frame = 0;

	fprintf(stderr, "preview %dx%d from %s (X depth=%d bpp=%d) — press q to quit\n",
		OUT_W, OUT_H, dev, depth, bpp);
	fflush(stderr);

	for (;;) {
		fd_set rfds;
		FD_ZERO(&rfds);
		FD_SET(fd, &rfds);
		FD_SET(xfd, &rfds);
		int maxfd = fd > xfd ? fd : xfd;
		struct timeval tv = { .tv_sec = 0, .tv_usec = 50000 };
		int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);
		if (sel < 0) {
			if (errno == EINTR)
				continue;
			perror("select");
			break;
		}

		while (XPending(dpy)) {
			XEvent ev;
			XNextEvent(dpy, &ev);
			if (ev.type == KeyPress) {
				KeySym ks = XLookupKeysym(&ev.xkey, 0);
				if (ks == XK_q || ks == XK_Escape)
					goto done;
			}
			if (ev.type == Expose)
				XPutImage(dpy, win, gc, ximg, 0, 0, ox, oy, OUT_W, OUT_H);
		}

		if (!FD_ISSET(fd, &rfds))
			continue;

		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
			if (errno == EAGAIN)
				continue;
			perror("VIDIOC_DQBUF");
			break;
		}
		if (b.index >= nbuf) {
			fprintf(stderr, "bad buffer index %u\n", b.index);
			break;
		}

		uint64_t sr, sg, sb;
		debayer_frame((const uint8_t *)bufs[b.index].start, bpl,
			      (uint8_t *)ximg->data, ximg->bytes_per_line, ximg->bits_per_pixel,
			      rshift, gshift, bshift, ximg->byte_order, gamma,
			      rs, gs, bs, &sr, &sg, &sb);

		if (xioctl(fd, VIDIOC_QBUF, &b) < 0)
			perror("VIDIOC_QBUF");

		/* Gray-world AWB for the next frame, clamped. */
		if ((frame & 7u) == 7u) {
			uint64_t npix = (uint64_t)OUT_W * OUT_H;
			uint64_t mr = sr / npix, mg = sg / npix, mb = sb / npix;
			uint64_t m = (mr + mg + mb) / 3;
			if (mr < 1)
				mr = 1;
			if (mg < 1)
				mg = 1;
			if (mb < 1)
				mb = 1;
			int nrs = (int)((m * 256) / mr);
			int ngs = (int)((m * 256) / mg);
			int nbs = (int)((m * 256) / mb);
			if (nrs < 128)
				nrs = 128;
			if (nrs > 512)
				nrs = 512;
			if (ngs < 128)
				ngs = 128;
			if (ngs > 512)
				ngs = 512;
			if (nbs < 128)
				nbs = 128;
			if (nbs > 512)
				nbs = 512;
			rs = nrs;
			gs = ngs;
			bs = nbs;
		}

		XPutImage(dpy, win, gc, ximg, 0, 0, ox, oy, OUT_W, OUT_H);
		if ((++frame & 1u) == 0)
			XSync(dpy, False);
		else
			XFlush(dpy);
	}

done:
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	xioctl(fd, VIDIOC_STREAMOFF, &type);
	if (sfd >= 0)
		close(sfd);
	XFreeGC(dpy, gc);
	XDestroyImage(ximg);
	XDestroyWindow(dpy, win);
	XCloseDisplay(dpy);
	close(fd);
	return 0;
}
