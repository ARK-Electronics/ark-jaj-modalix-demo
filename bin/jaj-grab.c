/*
 * Fast IMX219 RGB grabber for the YOLO overlay.
 * Analog-bin 1640x1232 RGGB8, black-level + 2x gain, 2x2 debayer,
 * 16:9 crop, scale to 1280x720 RGB, write frames to stdout.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#define SRC_W 1640
#define SRC_H 1232
#define CROP_TOP 154 /* even */
#define CROP_H 922
#define OUT_W 1280
#define OUT_H 720
#define NBUF 6
#define BL8 16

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
	int fd, i;
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	struct buf bufs[NBUF];
	unsigned nbuf;
	enum v4l2_buf_type type;
	uint8_t *small;
	uint8_t *out;
	int small_w = SRC_W / 2;
	int small_h = CROP_H / 2;

	if (system("media-ctl -d /dev/media0 -V '\"imx219 6-0010\":0[fmt:SRGGB8_1X8/1640x1232 field:none]' >/dev/null 2>&1") != 0)
		fprintf(stderr, "jaj-grab: media-ctl may already be set\n");

	fd = open(dev, O_RDWR);
	if (fd < 0) {
		perror(dev);
		return 1;
	}
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = SRC_W;
	fmt.fmt.pix.height = SRC_H;
	fmt.fmt.pix.pixelformat = v4l2_fourcc('R', 'G', 'G', 'B');
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("S_FMT");
		return 1;
	}

	memset(&req, 0, sizeof(req));
	req.count = NBUF;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
		perror("REQBUFS");
		return 1;
	}
	nbuf = req.count;
	if (nbuf > NBUF)
		nbuf = NBUF;
	for (i = 0; i < (int)nbuf; i++) {
		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = (unsigned)i;
		if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("QUERYBUF");
			return 1;
		}
		bufs[i].len = b.length;
		bufs[i].start = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
		if (bufs[i].start == MAP_FAILED) {
			perror("mmap");
			return 1;
		}
		if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
			perror("QBUF");
			return 1;
		}
	}
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
		perror("STREAMON");
		return 1;
	}

	small = malloc((size_t)small_w * (size_t)small_h * 3);
	out = malloc((size_t)OUT_W * (size_t)OUT_H * 3);
	if (!small || !out)
		return 1;

	fprintf(stderr, "jaj-grab: %dx%d RGGB -> %dx%d RGB stdout\n", SRC_W, SRC_H, OUT_W, OUT_H);

	for (;;) {
		struct v4l2_buffer b;
		const uint8_t *src;
		int bpl;
		int y, x;

		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
			if (errno == EAGAIN) {
				usleep(2000);
				continue;
			}
			break;
		}
		src = bufs[b.index].start;
		bpl = SRC_W;
		/* 2x2 RGGB debayer on 16:9 crop, black-level 16, 2x gain. */
		for (y = 0; y < small_h; y++) {
			int sy = CROP_TOP + y * 2;
			const uint8_t *row0 = src + (size_t)sy * (size_t)bpl;
			const uint8_t *row1 = row0 + bpl;
			uint8_t *dst = small + (size_t)y * (size_t)small_w * 3;
			for (x = 0; x < small_w; x++) {
				int sx = x * 2;
				int r = (int)row0[sx] - BL8;
				int g = ((int)row0[sx + 1] + (int)row1[sx]) / 2 - BL8;
				int bl = (int)row1[sx + 1] - BL8;
				if (r < 0) r = 0;
				if (g < 0) g = 0;
				if (bl < 0) bl = 0;
				r = (r * 512) >> 8;
				g = (g * 512) >> 8;
				bl = (bl * 512) >> 8;
				if (r > 255) r = 255;
				if (g > 255) g = 255;
				if (bl > 255) bl = 255;
				dst[x * 3 + 0] = (uint8_t)r;
				dst[x * 3 + 1] = (uint8_t)g;
				dst[x * 3 + 2] = (uint8_t)bl;
			}
		}
		for (y = 0; y < OUT_H; y++) {
			int sy = y * small_h / OUT_H;
			const uint8_t *srow = small + (size_t)sy * (size_t)small_w * 3;
			uint8_t *drow = out + (size_t)y * (size_t)OUT_W * 3;
			for (x = 0; x < OUT_W; x++) {
				int sx = x * small_w / OUT_W;
				drow[x * 3 + 0] = srow[sx * 3 + 0];
				drow[x * 3 + 1] = srow[sx * 3 + 1];
				drow[x * 3 + 2] = srow[sx * 3 + 2];
			}
		}
		if (write(STDOUT_FILENO, out, (size_t)OUT_W * OUT_H * 3) != (ssize_t)OUT_W * OUT_H * 3)
			break;
		if (xioctl(fd, VIDIOC_QBUF, &b) < 0)
			break;
	}
	return 0;
}
