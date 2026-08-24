/*
 * Live IMX219 preview for JAJ + Modalix.
 *
 * SiMa's ARM ISP NV12 is unusable on this IMX219 (no imx219.yaml, AE
 * sticks at exposure=4 / max gain). This captures analog-binned
 * 1640x1232 RAW10 (~60 fps CSI), bilinear-debayers on the display
 * thread, and blits onto HDMI. Capture runs on its own thread so
 * CSI DMA is not stalled by XPutImage.
 *
 * Keys: q/Esc quit; 1 RGGB (default)  2 BGGR  3 GRBG  4 GBRG
 * Env:  JAJ_EXPOSURE JAJ_AGAIN JAJ_BAYER=RG|BG|GR|GB JAJ_VIDEO_DEV
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <stdint.h>
#include <math.h>
#include <dirent.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <linux/videodev2.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <X11/extensions/XShm.h>

#define NBUF 8
#define BL8  16 /* 10-bit black level 64, using MSBs */

enum phase { PH_RGGB = 0, PH_BGGR, PH_GRBG, PH_GBRG };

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

struct capture {
	int fd;
	struct buf *bufs;
	unsigned nbuf;
	size_t raw_bytes;
	uint8_t *latest;
	pthread_mutex_t lock;
	volatile int have;
	volatile int stop;
	volatile unsigned captured;
};

static void *capture_thread(void *arg)
{
	struct capture *c = arg;
	while (!c->stop) {
		fd_set rfds;
		FD_ZERO(&rfds);
		FD_SET(c->fd, &rfds);
		struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 };
		int sel = select(c->fd + 1, &rfds, NULL, NULL, &tv);
		if (sel < 0) {
			if (errno == EINTR)
				continue;
			break;
		}
		if (!FD_ISSET(c->fd, &rfds))
			continue;
		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		if (xioctl(c->fd, VIDIOC_DQBUF, &b) < 0) {
			if (errno == EAGAIN)
				continue;
			break;
		}
		if (b.index < c->nbuf) {
			pthread_mutex_lock(&c->lock);
			memcpy(c->latest, c->bufs[b.index].start, c->raw_bytes);
			c->have = 1;
			c->captured++;
			pthread_mutex_unlock(&c->lock);
		}
		if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0)
			break;
	}
	return NULL;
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

static enum phase parse_phase(void)
{
	const char *s = getenv("JAJ_BAYER");
	if (!s || !*s)
		return PH_RGGB;
	if (!strcasecmp(s, "RG") || !strcasecmp(s, "RGGB"))
		return PH_RGGB;
	if (!strcasecmp(s, "BG") || !strcasecmp(s, "BGGR"))
		return PH_BGGR;
	if (!strcasecmp(s, "GR") || !strcasecmp(s, "GRBG"))
		return PH_GRBG;
	if (!strcasecmp(s, "GB") || !strcasecmp(s, "GBRG"))
		return PH_GBRG;
	return PH_RGGB;
}

static const char *phase_name(enum phase p)
{
	switch (p) {
	case PH_RGGB: return "RGGB";
	case PH_BGGR: return "BGGR";
	case PH_GRBG: return "GRBG";
	default:      return "GBRG";
	}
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

static int clampi(int v, int lo, int hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

static int video_is_binned(const char *dev)
{
	int fd = open(dev, O_RDWR);
	struct v4l2_format fmt;
	int ok = 0;
	if (fd < 0)
		return 0;
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (xioctl(fd, VIDIOC_G_FMT, &fmt) == 0 &&
	    fmt.fmt.pix.width == 1640 && fmt.fmt.pix.height == 1232 &&
	    fmt.fmt.pix.pixelformat == v4l2_fourcc('R', 'G', '1', '0'))
		ok = 1;
	close(fd);
	return ok;
}

/*
 * Analog-binned 1640x1232. SiMa CSI only locks if DV-timings are the
 * interlaced BT values libcamera programs (query-after-S_FMT returns
 * progressive and then STREAMON times out).
 */
static int configure_binned_mode(const char *dev)
{
	if (video_is_binned(dev)) {
		fprintf(stderr, "video0 already 1640x1232 RG10\n");
		return 0;
	}
	fprintf(stderr, "init IMX219 1640x1232 analog-bin + CSI DV-timings...\n");
	int st = system(
		"media-ctl -d /dev/media0 -V '\"imx219 6-0010\":0[fmt:SRGGB10_1X10/1640x1232 field:none]' && "
		"v4l2-ctl -d /dev/v4l-subdev1 --set-dv-bt-timings="
		"width=1640,height=1232,interlaced=1,polarities=0,pixelclock=456000000,"
		"hfp=16,hs=16,hbp=200,vfp=15,vs=2,vbp=2,il_vfp=2,il_vs=0,il_vbp=0 && "
		"media-ctl -d /dev/media0 -V '\"csidev-40c3000.csi\":0[fmt:SRGGB10_1X10/1640x1232 field:none]' && "
		"media-ctl -d /dev/media0 -V '\"csidev-40c3000.csi\":1[fmt:SRGGB10_1X10/1640x1232 field:none]' && "
		"media-ctl -d /dev/media0 -V '\"vdma.1\":0[fmt:SRGGB10_1X10/1640x1232 field:none]' && "
		"media-ctl -d /dev/media0 -V '\"vdma.1\":4[fmt:SRGGB10_1X10/1640x1232 field:none]'"
	);
	if (st != 0)
		fprintf(stderr, "pipeline init returned %d\n", st);
	return st;
}

/*
 * SiMa VDMA packed RAW10 is 4 pixels / 5 bytes, but groups start at
 * byte 1 of each line (byte 0 is a pad / previous LSB). Using offset 0
 * treats a near-constant byte as a photosite and destroys the CFA.
 */
static void unpack_raw10_msb(const uint8_t *src, int w, int h, int bpl, uint8_t *dst)
{
	const int off = 1;
	int groups = (bpl - off) / 5;
	int max_x = groups * 4;
	if (max_x > w)
		max_x = w;
	max_x &= ~3;
	for (int y = 0; y < h; y++) {
		const uint8_t *s = src + (size_t)y * (size_t)bpl + off;
		uint8_t *d = dst + (size_t)y * (size_t)w;
		int x;
		for (x = 0; x < max_x; x += 4) {
			int gi = (x >> 2) * 5;
			int v;
			v = (int)s[gi] - BL8;
			d[x] = (uint8_t)(v < 0 ? 0 : v);
			v = (int)s[gi + 2] - BL8;
			d[x + 2] = (uint8_t)(v < 0 ? 0 : v);
			v = (int)s[gi + 3] - BL8;
			d[x + 3] = (uint8_t)(v < 0 ? 0 : v);
			/* s[gi+1] is a near-constant pad (vertical lines if used).
			 * Copy the same-CFA sample two pixels over. */
			d[x + 1] = d[x + 3];
		}
		for (; x < w; x++)
			d[x] = 0;
	}
}

static inline void store_px(uint8_t *drow, int x, int bpp, int bo,
			    unsigned long pixel)
{
	int dx = x * (bpp / 8);
	if (bpp >= 32) {
		if (bo == LSBFirst) {
			drow[dx + 0] = (uint8_t)pixel;
			drow[dx + 1] = (uint8_t)(pixel >> 8);
			drow[dx + 2] = (uint8_t)(pixel >> 16);
			drow[dx + 3] = (uint8_t)(pixel >> 24);
		} else {
			drow[dx + 0] = (uint8_t)(pixel >> 24);
			drow[dx + 1] = (uint8_t)(pixel >> 16);
			drow[dx + 2] = (uint8_t)(pixel >> 8);
			drow[dx + 3] = (uint8_t)pixel;
		}
	} else {
		if (bo == LSBFirst) {
			drow[dx + 0] = (uint8_t)pixel;
			drow[dx + 1] = (uint8_t)(pixel >> 8);
			drow[dx + 2] = (uint8_t)(pixel >> 16);
		} else {
			drow[dx + 0] = (uint8_t)(pixel >> 16);
			drow[dx + 1] = (uint8_t)(pixel >> 8);
			drow[dx + 2] = (uint8_t)pixel;
		}
	}
}

static inline unsigned apply_cs(unsigned v, int scale, const uint8_t *gamma)
{
	v = (v * (unsigned)scale) >> 8;
	if (v > 255)
		v = 255;
	return gamma[v];
}

/* 2x2 CFA bin to packed RGB888 at w/2 x h/2. */
static void debayer_bin2_rgb(const uint8_t *bayer, int w, int h,
			     uint8_t *rgb, enum phase phase,
			     const uint8_t *gamma, int rs, int gs, int bs,
			     uint64_t *sum_r, uint64_t *sum_g, uint64_t *sum_b)
{
	uint64_t sr = 0, sg = 0, sb = 0;
	int mw = w / 2, mh = h / 2;
	for (int y = 0; y < mh; y++) {
		const uint8_t *row0 = bayer + (size_t)(y * 2) * (size_t)w;
		const uint8_t *row1 = row0 + w;
		uint8_t *d = rgb + (size_t)y * (size_t)mw * 3;
		for (int x = 0; x < mw; x++) {
			int sx = x * 2;
			unsigned p00 = row0[sx], p01 = row0[sx + 1];
			unsigned p10 = row1[sx], p11 = row1[sx + 1];
			unsigned r, g, b;
			switch (phase) {
			case PH_RGGB:
				r = p00; g = (p01 + p10) >> 1; b = p11;
				break;
			case PH_BGGR:
				b = p00; g = (p01 + p10) >> 1; r = p11;
				break;
			case PH_GRBG:
				g = (p00 + p11) >> 1; r = p01; b = p10;
				break;
			default:
				g = (p00 + p11) >> 1; b = p01; r = p10;
				break;
			}
			r = apply_cs(r, rs, gamma);
			g = apply_cs(g, gs, gamma);
			b = apply_cs(b, bs, gamma);
			d[x * 3 + 0] = (uint8_t)r;
			d[x * 3 + 1] = (uint8_t)g;
			d[x * 3 + 2] = (uint8_t)b;
			sr += r;
			sg += g;
			sb += b;
		}
	}
	*sum_r = sr;
	*sum_g = sg;
	*sum_b = sb;
}

static void hblur3_rgb(uint8_t *rgb, int w, int h)
{
	uint8_t *tmp = malloc((size_t)w * 3);
	if (!tmp)
		return;
	for (int y = 0; y < h; y++) {
		uint8_t *row = rgb + (size_t)y * (size_t)w * 3;
		memcpy(tmp, row, (size_t)w * 3);
		for (int x = 1; x < w - 1; x++) {
			for (int c = 0; c < 3; c++) {
				unsigned s = tmp[(x - 1) * 3 + c] +
					     (unsigned)tmp[x * 3 + c] * 2u +
					     tmp[(x + 1) * 3 + c];
				row[x * 3 + c] = (uint8_t)(s >> 2);
			}
		}
	}
	free(tmp);
}

static void scale_rgb_to_ximage(const uint8_t *rgb, int rw, int rh,
				uint8_t *dst, int dw, int dh, int dst_bpl,
				int bpp, int bo, int rshift, int gshift, int bshift)
{
	for (int y = 0; y < dh; y++) {
		int sy = y * rh / dh;
		const uint8_t *srow = rgb + (size_t)sy * (size_t)rw * 3;
		uint8_t *drow = dst + (size_t)y * (size_t)dst_bpl;
		for (int x = 0; x < dw; x++) {
			int sx = x * rw / dw;
			unsigned r = srow[sx * 3 + 0];
			unsigned g = srow[sx * 3 + 1];
			unsigned b = srow[sx * 3 + 2];
			store_px(drow, x, bpp, bo,
				 ((unsigned long)r << rshift) |
				 ((unsigned long)g << gshift) |
				 ((unsigned long)b << bshift));
		}
	}
}

int main(void)
{
	const char *dev = getenv("JAJ_VIDEO_DEV") ? getenv("JAJ_VIDEO_DEV") : "/dev/video0";
	int exposure = env_int("JAJ_EXPOSURE", 900);
	int again = env_int("JAJ_AGAIN", 40);
	int dgain = env_int("JAJ_DGAIN", 256);
	enum phase phase = parse_phase();
	int exp_min = 4, exp_max = 1700, gain_min = 0, gain_max = 232;

	configure_binned_mode(dev);

	int sfd = open_imx219_subdev();
	if (sfd >= 0) {
		struct v4l2_queryctrl q;
		memset(&q, 0, sizeof(q));
		q.id = V4L2_CID_EXPOSURE;
		if (xioctl(sfd, VIDIOC_QUERYCTRL, &q) == 0) {
			exp_min = q.minimum;
			exp_max = q.maximum;
		}
		memset(&q, 0, sizeof(q));
		q.id = V4L2_CID_ANALOGUE_GAIN;
		if (xioctl(sfd, VIDIOC_QUERYCTRL, &q) == 0) {
			gain_min = q.minimum;
			gain_max = q.maximum;
		}
		exposure = clampi(exposure, exp_min, exp_max);
		again = clampi(again, gain_min, gain_max);
		set_ctrl(sfd, V4L2_CID_EXPOSURE, exposure);
		set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, again);
#ifdef V4L2_CID_DIGITAL_GAIN
		set_ctrl(sfd, V4L2_CID_DIGITAL_GAIN, dgain);
#else
		(void)dgain;
#endif
		fprintf(stderr, "sensor exposure=%d analogue_gain=%d bayer=%s\n",
			exposure, again, phase_name(phase));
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
	if (xioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
		perror("VIDIOC_G_FMT");
		return 1;
	}
	int src_w = (int)fmt.fmt.pix.width;
	int src_h = (int)fmt.fmt.pix.height;
	int bpl = (int)fmt.fmt.pix.bytesperline;
	if (src_w < 64 || src_h < 64) {
		fmt.fmt.pix.width = 1640;
		fmt.fmt.pix.height = 1232;
		fmt.fmt.pix.pixelformat = v4l2_fourcc('R', 'G', '1', '0');
		fmt.fmt.pix.field = V4L2_FIELD_NONE;
		if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
			perror("VIDIOC_S_FMT");
			return 1;
		}
		src_w = (int)fmt.fmt.pix.width;
		src_h = (int)fmt.fmt.pix.height;
		bpl = (int)fmt.fmt.pix.bytesperline;
	}
	if (bpl < (src_w * 10) / 8)
		bpl = (src_w * 10) / 8;
	int mid_w = src_w / 2;
	int mid_h = src_h / 2;
	int out_w = src_w;
	int out_h = src_h;
	fprintf(stderr, "capture %dx%d RG10 bpl=%d size=%u → preview %dx%d\n",
		src_w, src_h, bpl, fmt.fmt.pix.sizeimage, out_w, out_h);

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
		fprintf(stderr, "hint: cam init may have failed — see /tmp/jaj-cam-init.log\n");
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

	/* Fit 4:3 camera into the HDMI framebuffer. Do not crop. */
	out_h = (int)sh;
	out_w = src_w * (int)sh / src_h;
	if (out_w > (int)sw) {
		out_w = (int)sw;
		out_h = src_h * (int)sw / src_w;
	}
	if (out_w < 2)
		out_w = 2;
	if (out_h < 2)
		out_h = 2;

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

	int dst_bpl = (bpp >= 32) ? (out_w * 4) : (((out_w * 3) + 3) & ~3);
	size_t img_bytes = (size_t)dst_bpl * (size_t)out_h;
	/* SM768 hangs inside XShmPutImage after a frame or two. */
	int use_shm = 0 && XShmQueryExtension(dpy);
	XShmSegmentInfo shminfo;
	char *ximg_data = NULL;
	XImage *ximg = NULL;
	memset(&shminfo, 0, sizeof(shminfo));
	if (use_shm) {
		ximg = XShmCreateImage(dpy, vis, (unsigned)depth, ZPixmap, NULL,
				       &shminfo, out_w, out_h);
		if (ximg) {
			shminfo.shmid = shmget(IPC_PRIVATE, (size_t)ximg->bytes_per_line * out_h,
					       IPC_CREAT | 0777);
			if (shminfo.shmid >= 0) {
				shminfo.shmaddr = ximg->data = shmat(shminfo.shmid, 0, 0);
				shminfo.readOnly = False;
				if (ximg->data == (char *)-1 || !XShmAttach(dpy, &shminfo)) {
					if (ximg->data && ximg->data != (char *)-1)
						shmdt(ximg->data);
					shmctl(shminfo.shmid, IPC_RMID, NULL);
					ximg->data = NULL;
					XDestroyImage(ximg);
					ximg = NULL;
					use_shm = 0;
				} else {
					shmctl(shminfo.shmid, IPC_RMID, NULL);
					memset(ximg->data, 0, (size_t)ximg->bytes_per_line * out_h);
				}
			} else {
				XDestroyImage(ximg);
				ximg = NULL;
				use_shm = 0;
			}
		} else {
			use_shm = 0;
		}
	}
	if (!ximg) {
		use_shm = 0;
		ximg_data = calloc(1, img_bytes);
		if (!ximg_data)
			return 1;
		ximg = XCreateImage(dpy, vis, (unsigned)depth, ZPixmap, 0,
				    ximg_data, out_w, out_h, 32, dst_bpl);
		if (!ximg) {
			fprintf(stderr, "XCreateImage failed (depth=%d bpp=%d)\n", depth, bpp);
			return 1;
		}
	}
	ximg->byte_order = ImageByteOrder(dpy);
	ximg->bitmap_bit_order = BitmapBitOrder(dpy);

	GC gc = XCreateGC(dpy, win, 0, NULL);
	XSetForeground(dpy, gc, BlackPixel(dpy, screen));
	XFillRectangle(dpy, win, gc, 0, 0, sw, sh);

	int vis_w = out_w;
	int vis_h = out_h;
	int src_x = 0, src_y = 0;
	int ox = (int)(sw > (unsigned)out_w ? (sw - (unsigned)out_w) / 2 : 0);
	int oy = (int)(sh > (unsigned)out_h ? (sh - (unsigned)out_h) / 2 : 0);

	int xfd = ConnectionNumber(dpy);
	uint8_t gamma[256];
	build_gamma(gamma, 2.2f);
	int rs = 256, gs = 256, bs = 256;
	unsigned frame = 0;
	uint8_t *raw8 = malloc((size_t)src_w * (size_t)src_h);
	uint8_t *raw_copy = malloc((size_t)bpl * (size_t)src_h + 64);
	uint8_t *snap = malloc((size_t)bpl * (size_t)src_h + 64);
	uint8_t *rgb = malloc((size_t)mid_w * (size_t)mid_h * 3);
	if (!raw8 || !raw_copy || !snap || !rgb)
		return 1;

	struct capture cap = {
		.fd = fd,
		.bufs = bufs,
		.nbuf = nbuf,
		.raw_bytes = (size_t)bpl * (size_t)src_h,
		.latest = raw_copy,
		.lock = PTHREAD_MUTEX_INITIALIZER,
	};
	pthread_t cap_thr;
	if (pthread_create(&cap_thr, NULL, capture_thread, &cap) != 0) {
		perror("pthread_create");
		return 1;
	}

	struct timeval t0;
	gettimeofday(&t0, NULL);
	setvbuf(stderr, NULL, _IONBF, 0);

	fprintf(stderr, "preview %dx%d (from %dx%d %s, X depth=%d bpp=%d shm=%d) — q quit, 1-4 bayer\n",
		out_w, out_h, src_w, src_h, phase_name(phase), depth, bpp, use_shm);

	for (;;) {
		while (XPending(dpy)) {
			XEvent ev;
			XNextEvent(dpy, &ev);
			if (ev.type == KeyPress) {
				KeySym ks = XLookupKeysym(&ev.xkey, 0);
				if (ks == XK_q || ks == XK_Escape)
					goto done;
				if (ks == XK_1)
					phase = PH_RGGB;
				if (ks == XK_2)
					phase = PH_BGGR;
				if (ks == XK_3)
					phase = PH_GRBG;
				if (ks == XK_4)
					phase = PH_GBRG;
			}
			if (ev.type == Expose) {
				if (use_shm)
					XShmPutImage(dpy, win, gc, ximg, src_x, src_y, ox, oy, vis_w, vis_h, False);
				else
					XPutImage(dpy, win, gc, ximg, src_x, src_y, ox, oy, vis_w, vis_h);
			}
		}

		int ready = 0;
		pthread_mutex_lock(&cap.lock);
		if (cap.have) {
			memcpy(snap, cap.latest, cap.raw_bytes);
			cap.have = 0;
			ready = 1;
		}
		pthread_mutex_unlock(&cap.lock);
		if (!ready) {
			fd_set xf;
			FD_ZERO(&xf);
			FD_SET(xfd, &xf);
			struct timeval tv = { .tv_sec = 0, .tv_usec = 5000 };
			select(xfd + 1, &xf, NULL, NULL, &tv);
			continue;
		}

		unpack_raw10_msb(snap, src_w, src_h, bpl, raw8);

		uint64_t sr, sg, sb;
		debayer_bin2_rgb(raw8, src_w, src_h, rgb, phase, gamma, rs, gs, bs,
				 &sr, &sg, &sb);
		hblur3_rgb(rgb, mid_w, mid_h);
		scale_rgb_to_ximage(rgb, mid_w, mid_h,
				    (uint8_t *)ximg->data, out_w, out_h, ximg->bytes_per_line,
				    ximg->bits_per_pixel, ximg->byte_order, rshift, gshift, bshift);

		uint64_t npix = (uint64_t)mid_w * (uint64_t)mid_h;
		if (npix < 1)
			npix = 1;
		unsigned mean = (unsigned)((sr + sg + sb) / (3 * npix));

		if ((frame & 7u) == 7u) {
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
			rs = clampi(nrs, 160, 360);
			gs = clampi(ngs, 160, 360);
			bs = clampi(nbs, 160, 360);

			if (sfd >= 0) {
				if (mean < 70) {
					if (exposure < exp_max)
						exposure = clampi((exposure * 5) / 4 + 8, exp_min, exp_max);
					else if (again < gain_max)
						again = clampi(again + 8, gain_min, gain_max);
					set_ctrl(sfd, V4L2_CID_EXPOSURE, exposure);
					set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, again);
				} else if (mean > 170) {
					if (again > 16)
						again = clampi(again - 8, gain_min, gain_max);
					else
						exposure = clampi((exposure * 3) / 4, exp_min, exp_max);
					set_ctrl(sfd, V4L2_CID_EXPOSURE, exposure);
					set_ctrl(sfd, V4L2_CID_ANALOGUE_GAIN, again);
				}
			}
		}

		if (use_shm)
			XShmPutImage(dpy, win, gc, ximg, src_x, src_y, ox, oy, vis_w, vis_h, False);
		else
			XPutImage(dpy, win, gc, ximg, src_x, src_y, ox, oy, vis_w, vis_h);
		if ((frame & 3u) == 0)
			XSync(dpy, False);
		else
			XFlush(dpy);
		++frame;
		if (frame <= 3)
			fprintf(stderr, "frame %u put mean=%u\n", frame, mean);
		if ((frame % 30u) == 0) {
			struct timeval t1;
			gettimeofday(&t1, NULL);
			double dt = (t1.tv_sec - t0.tv_sec) + (t1.tv_usec - t0.tv_usec) / 1e6;
			double fps = dt > 0.05 ? 30.0 / dt : 0;
			t0 = t1;
			fprintf(stderr, "%.1f fps  mean=%u  exp=%d gain=%d  %s\n",
				fps, mean, exposure, again, phase_name(phase));
		}
	}

done:
	cap.stop = 1;
	pthread_join(cap_thr, NULL);
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	xioctl(fd, VIDIOC_STREAMOFF, &type);
	if (sfd >= 0)
		close(sfd);
	XFreeGC(dpy, gc);
	if (use_shm) {
		XShmDetach(dpy, &shminfo);
		shmdt(shminfo.shmaddr);
		ximg->data = NULL;
	}
	XDestroyImage(ximg);
	XDestroyWindow(dpy, win);
	XCloseDisplay(dpy);
	free(raw8);
	free(raw_copy);
	free(snap);
	free(rgb);
	close(fd);
	return 0;
}
