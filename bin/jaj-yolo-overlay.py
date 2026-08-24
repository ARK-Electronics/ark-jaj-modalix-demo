#!/usr/bin/env python3
"""HDMI YOLOv8n overlay for ARK Just a Jetson + SiMa.ai Modalix.

Hardware path: simaaidecoder (or live IMX219 → simaaiencoder → decoder)
→ CVU preprocess → MLA (YOLOv8n ELF) → simaaiboxdecode. SiMa's
overlay2/render plugins hang or reject these caps, so boxes are
composited with cairooverlay onto BGRx and shown with ximagesink.
"""
from __future__ import annotations

import argparse
import fcntl
import math
import os
import queue as queue_mod
import signal
import struct
import subprocess
import sys
import threading
import time

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstVideo", "1.0")
try:
    gi.require_foreign("cairo")
except Exception:
    pass

from gi.repository import GLib, Gst  # noqa: E402

import cairo  # noqa: E402

BOX_HDR = struct.Struct("<I")
BOX_REC = struct.Struct("<IIIIfI")  # x, y, w, h, score, class
BOX_REC_SIZE = BOX_REC.size
MAX_BOXES = 24

PALETTE = (
    (0.00, 0.90, 0.76),
    (1.00, 0.69, 0.13),
    (0.27, 0.55, 1.00),
    (0.96, 0.28, 0.23),
    (0.73, 0.33, 0.96),
    (0.36, 0.84, 0.36),
    (1.00, 0.48, 0.16),
    (0.95, 0.40, 0.62),
    (0.35, 0.85, 1.00),
    (0.93, 0.90, 0.22),
    (0.20, 0.78, 0.68),
    (0.85, 0.55, 0.22),
)


def log(msg: str) -> None:
    line = f"[jaj-yolo] {msg}"
    print(line, flush=True)
    try:
        with open(os.environ.get("JAJ_DEMO_LOG", "/tmp/jaj-demo.log"), "a") as fh:
            fh.write(line + "\n")
    except OSError:
        pass


def load_labels(path: str) -> list[str]:
    with open(path, "r", encoding="utf-8") as fh:
        return [ln.strip() for ln in fh if ln.strip()]


def parse_boxes(data: bytes, labels: list[str], thresh: float) -> list[tuple]:
    if not data or len(data) < BOX_HDR.size:
        return []
    count = BOX_HDR.unpack_from(data, 0)[0]
    if count > MAX_BOXES:
        count = MAX_BOXES
    out = []
    off = BOX_HDR.size
    for _ in range(count):
        if off + BOX_REC_SIZE > len(data):
            break
        x, y, w, h, score, cls = BOX_REC.unpack_from(data, off)
        off += BOX_REC_SIZE
        if score < thresh or w == 0 or h == 0:
            continue
        name = labels[cls] if 0 <= cls < len(labels) else f"cls{cls}"
        out.append((int(x), int(y), int(w), int(h), float(score), int(cls), name))
    return out


def buffer_bytes(buf) -> bytes:
    size = buf.get_size()
    if size <= 0:
        return b""
    try:
        data = buf.extract_dup(0, size)
        return bytes(data)
    except Exception:
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return b""
        try:
            return bytes(info.data)
        finally:
            buf.unmap(info)


def class_color(cls: int) -> tuple[float, float, float]:
    return PALETTE[cls % len(PALETTE)]


def _run(cmd: str) -> int:
    log(f"$ {cmd}")
    return subprocess.call(cmd, shell=True)


def imx219_is_bayer8(dev: str) -> bool:
    try:
        out = subprocess.check_output(["v4l2-ctl", "-d", dev, "--get-fmt-video"], text=True, timeout=3)
    except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired):
        return False
    return "1640/1232" in out and "RGGB" in out


def configure_imx219(dev: str = "/dev/video0") -> None:
    """Analog-bin 1640x1232 8-bit RGGB. Same media-ctl as jaj-cam-preview."""
    if imx219_is_bayer8(dev):
        log(f"{dev} already 1640x1232 RGGB8")
    else:
        log("init IMX219 1640x1232 SRGGB8 + CSI DV-timings")
        st = _run(
            "media-ctl -d /dev/media0 -V '\"imx219 6-0010\":0[fmt:SRGGB8_1X8/1640x1232 field:none]' && "
            "v4l2-ctl -d /dev/v4l-subdev1 --set-dv-bt-timings="
            "width=1640,height=1232,interlaced=1,polarities=0,pixelclock=456000000,"
            "hfp=16,hs=16,hbp=200,vfp=15,vs=2,vbp=2,il_vfp=2,il_vs=0,il_vbp=0 && "
            "media-ctl -d /dev/media0 -V '\"csidev-40c3000.csi\":0[fmt:SRGGB8_1X8/1640x1232 field:none]' && "
            "media-ctl -d /dev/media0 -V '\"csidev-40c3000.csi\":1[fmt:SRGGB8_1X8/1640x1232 field:none]' && "
            "media-ctl -d /dev/media0 -V '\"vdma.1\":0[fmt:SRGGB8_1X8/1640x1232 field:none]' && "
            "media-ctl -d /dev/media0 -V '\"vdma.1\":4[fmt:SRGGB8_1X8/1640x1232 field:none]'"
        )
        if st != 0:
            log(f"pipeline init returned {st}")
    exposure = int(os.environ.get("JAJ_EXPOSURE", "1500"))
    again = int(os.environ.get("JAJ_AGAIN", "80"))
    for i in range(8):
        sub = f"/dev/v4l-subdev{i}"
        if not os.path.exists(sub):
            continue
        try:
            ctrls = subprocess.check_output(["v4l2-ctl", "-d", sub, "--list-ctrls"], text=True, timeout=3)
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            continue
        if "exposure" not in ctrls:
            continue
        log(f"imx219 controls on {sub} exposure={exposure} again={again}")
        _run(f"v4l2-ctl -d {sub} --set-ctrl=exposure={exposure}")
        if "analogue_gain" in ctrls or "analog" in ctrls:
            _run(f"v4l2-ctl -d {sub} --set-ctrl=analogue_gain={again}")
        break


def _gain88(name: str, default: float) -> int:
    try:
        v = float(os.environ.get(name, str(default)))
    except ValueError:
        v = default
    return max(16, min(1024, int(v * 256.0)))


def gst_plugin_path() -> None:
    prefix = os.environ.get("JAJ_DEMO_PREFIX", "/opt/ark-jaj-demo")
    extra = os.path.join(prefix, "bin")
    cur = os.environ.get("GST_PLUGIN_PATH", "")
    if extra not in cur.split(":"):
        os.environ["GST_PLUGIN_PATH"] = extra + ((":" + cur) if cur else "")


def rounded_rect(cr: cairo.Context, x: float, y: float, w: float, h: float, r: float) -> None:
    r = min(r, w * 0.5, h * 0.5)
    cr.new_sub_path()
    cr.arc(x + w - r, y + r, r, -0.5 * math.pi, 0)
    cr.arc(x + w - r, y + h - r, r, 0, 0.5 * math.pi)
    cr.arc(x + r, y + h - r, r, 0.5 * math.pi, math.pi)
    cr.arc(x + r, y + r, r, math.pi, 1.5 * math.pi)
    cr.close_path()


def draw_corners(
    cr: cairo.Context,
    x: float,
    y: float,
    w: float,
    h: float,
    length: float,
    thickness: float,
    r: float,
    g: float,
    b: float,
    a: float,
) -> None:
    cr.set_source_rgba(r, g, b, a)
    cr.set_line_width(thickness)
    cr.set_line_cap(cairo.LINE_CAP_SQUARE)
    cr.move_to(x, y + length)
    cr.line_to(x, y)
    cr.line_to(x + length, y)
    cr.move_to(x + w - length, y)
    cr.line_to(x + w, y)
    cr.line_to(x + w, y + length)
    cr.move_to(x, y + h - length)
    cr.line_to(x, y + h)
    cr.line_to(x + length, y + h)
    cr.move_to(x + w - length, y + h)
    cr.line_to(x + w, y + h)
    cr.line_to(x + w, y + h - length)
    cr.stroke()


class OverlayDemo:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.labels = load_labels(args.labels)
        self.lock = threading.Lock()
        self.boxes: list[tuple] = []
        self.frame_w = args.width
        self.frame_h = args.height
        self.inferences = 0
        self.last_n = 0
        self.infer_times: list[float] = []
        self.infer_fps = 0.0
        self.draw_times: list[float] = []
        self.disp_fps = 0.0
        self.pipeline = None
        self.mla_pipeline = None
        self.mla_appsrc = None
        self.mla_busy = False
        self.mla_q: queue_mod.Queue = queue_mod.Queue(maxsize=1)
        self.mla_thread = None
        self.grab_proc = None
        self.grab_fd = -1
        self.loop = GLib.MainLoop()
        self.stop_requested = False
        self.had_error = False
        self.windows_before: set[str] = set()
        self.got_boxes = False
        self.drew_frames = 0
        self.restart_clip = False
        self.dumped_frame = False
        # Channel gains after demosaic. Defaults pull IMX219 off cyan/green toward skin.
        self.gain_r = _gain88("JAJ_RGAIN", 1.18)
        self.gain_g = _gain88("JAJ_GGAIN", 0.84)
        self.gain_b = _gain88("JAJ_BGAIN", 1.02)

    def pipeline_desc(self) -> str:
        if self.args.camera:
            return self._camera_pipe()
        return self._file_pipe()

    def _display_branch(self, live: bool = False) -> str:
        q = (
            "queue max-size-buffers=1 leaky=downstream max-size-time=0 max-size-bytes=0 name=dispq"
            if live
            else "queue max-size-buffers=4 name=dispq"
        )
        return (
            f"t. ! {q} ! "
            "videoconvert ! video/x-raw,format=BGRx ! "
            "cairooverlay name=overlay draw-on-transparent-surface=true ! "
            "ximagesink name=xsink handle-events=false force-aspect-ratio=true sync=false "
        )

    def _mla_after_decoder(self) -> str:
        a = self.args
        return (
            f"simaaiprocesscvu name=simaai_preprocess num-buffers=3 config={a.preproc} ! "
            f"simaaiprocessmla name=simaai_process_mla num-buffers=3 config={a.mla} ! "
            f"simaaiboxdecode name=simaai_boxdecode config={a.box} ! "
            f"fakesink name=boxsink async=false sync=false"
        )

    def _file_pipe(self) -> str:
        a = self.args
        sleep_us = int(1_000_000 / max(1, a.fps))
        return (
            f"filesrc location={a.video} ! qtdemux ! h264parse ! "
            f"simaaidecoder name=decoder sima-allocator-type=2 "
            f"ip-queue-min-buffers=2 ip-queue-max-buffers=4 op-pool-cnt=10 ! "
            f"identity name=pace sleep-time={sleep_us} ! "
            f"video/x-raw,format=NV12,width={a.width},height={a.height} ! "
            f"tee name=t "
            f"{self._display_branch()}"
            f"t. ! queue max-size-buffers=2 leaky=downstream name=mlq ! "
            f"{self._mla_after_decoder()}"
        )

    def _camera_pipe(self) -> str:
        """Live IMX219 8-bit RGGB. Drop late CSI frames before demosaic.
        Crop Bayer with even offsets (odd crop would rotate the mosaic and
        go magenta). CVU needs SiMa metadata, so NV12 is hardware-encoded
        then decoded before MLA. HDMI shows the camera NV12."""
        a = self.args
        fps = max(1, a.fps)
        frame_bytes = a.width * a.height * 3
        return (
            f"fdsrc fd={self.grab_fd} blocksize={frame_bytes} ! "
            f"rawvideoparse format=rgb width={a.width} height={a.height} "
            f"framerate={fps}/1 ! "
            f"videoconvert ! video/x-raw,format=RGBx,width={a.width},height={a.height} ! "
            f"tee name=t "
            f"{self._display_branch(live=True)}"
            f"t. ! queue max-size-buffers=1 leaky=downstream max-size-time=0 max-size-bytes=0 name=mlq ! "
            f"videoconvert ! video/x-raw,format=NV12,width={a.width},height={a.height} ! "
            f"appsink name=mlasrc emit-signals=true max-buffers=1 drop=true sync=false async=false"
        )

    def _start_grab(self) -> None:
        prefix = os.environ.get("JAJ_DEMO_PREFIX", "/opt/ark-jaj-demo")
        grab = os.path.join(prefix, "bin", "jaj-grab")
        if not os.path.isfile(grab):
            raise RuntimeError(f"missing {grab} — re-run scripts/deploy.sh")
        self.grab_proc = subprocess.Popen(
            [grab],
            stdout=subprocess.PIPE,
            stderr=None,
        )
        fd = self.grab_proc.stdout.fileno()
        flags = fcntl.fcntl(fd, fcntl.F_GETFD)
        fcntl.fcntl(fd, fcntl.F_SETFD, flags & ~fcntl.FD_CLOEXEC)
        self.grab_fd = fd
        log(f"jaj-grab pid={self.grab_proc.pid} fd={fd}")

    def _camera_mla_pipe(self) -> str:
        a = self.args
        fps = max(1, a.fps)
        return (
            f"appsrc name=mlain is-live=true format=time block=false max-bytes=0 "
            f"caps=video/x-raw,format=NV12,width={a.width},height={a.height},framerate={fps}/1 ! "
            f"simaaiencoder name=enc enc-width={a.width} enc-height={a.height} "
            f"enc-fmt=NV12 enc-type=h264 enc-bitrate=2500 enc-frame-rate={fps} "
            f"enc-profile=main enc-level=4.0 enc-ip-mode=async ignore-caps-event=true "
            f"ip-queue-min-buffers=1 ip-queue-max-buffers=3 ! "
            f"h264parse ! "
            f"simaaidecoder name=decoder sima-allocator-type=2 "
            f"ip-queue-min-buffers=2 ip-queue-max-buffers=4 op-pool-cnt=10 ! "
            f"{self._mla_after_decoder()}"
        )

    def on_cam_sample(self, sink):
        sample = sink.emit("pull-sample")
        if sample is None or self.mla_appsrc is None:
            return Gst.FlowReturn.OK
        buf = sample.get_buffer()
        if buf is None:
            return Gst.FlowReturn.OK
        if self.mla_q.full():
            return Gst.FlowReturn.OK
        try:
            data = bytes(buf.extract_dup(0, buf.get_size()))
            self.mla_q.put_nowait((data, buf.pts, buf.dts, buf.duration))
        except Exception:
            pass
        return Gst.FlowReturn.OK

    def _mla_worker(self):
        while not self.stop_requested:
            try:
                data, pts, dts, duration = self.mla_q.get(timeout=0.25)
            except queue_mod.Empty:
                continue
            if self.mla_appsrc is None:
                continue
            buf = Gst.Buffer.new_wrapped(data)
            buf.pts = pts
            buf.dts = dts
            buf.duration = duration
            ret = self.mla_appsrc.emit("push-buffer", buf)
            if ret != Gst.FlowReturn.OK and self.inferences < 4:
                log(f"appsrc push {ret}")

    def on_probe(self, pad, info):
        buf = info.get_buffer()
        if buf is None:
            return Gst.PadProbeReturn.OK
        data = buffer_bytes(buf)
        boxes = parse_boxes(data, self.labels, self.args.threshold)
        now = time.monotonic()
        with self.lock:
            self.boxes = boxes
            self.inferences += 1
            self.last_n = len(boxes)
            self.infer_times.append(now)
            cutoff = now - 1.0
            self.infer_times = [t for t in self.infer_times if t >= cutoff]
            self.infer_fps = float(len(self.infer_times))
            self.got_boxes = self.got_boxes or bool(data)
            self.mla_busy = False
        if self.inferences <= 3 or self.inferences % 40 == 0:
            summary = ", ".join(f"{b[6]} {b[4]:.2f}" for b in boxes[:6]) or "none"
            log(f"infer #{self.inferences} boxes={len(boxes)} [{summary}] bytes={len(data)}")
        return Gst.PadProbeReturn.OK

    def on_caps(self, overlay, caps) -> None:
        struct_ = caps.get_structure(0)
        ok_w, w = struct_.get_int("width")
        ok_h, h = struct_.get_int("height")
        if ok_w and ok_h:
            self.frame_w, self.frame_h = w, h
            log(f"overlay caps {w}x{h}")

    def on_draw(self, overlay, cr: cairo.Context, timestamp: int, duration: int) -> None:
        now = time.monotonic()
        with self.lock:
            boxes = list(self.boxes)
            infer_fps = self.infer_fps
            inferences = self.inferences
        self.draw_times.append(now)
        cutoff = now - 1.0
        self.draw_times = [t for t in self.draw_times if t >= cutoff]
        self.disp_fps = float(len(self.draw_times))
        self.drew_frames += 1
        if self.drew_frames == 1:
            log("cairo overlay drawing")
        elif self.drew_frames % 45 == 0:
            log(f"hdmi {self.disp_fps:.0f} fps  mla {self.infer_fps:.1f} fps")
        w, h = float(self.frame_w), float(self.frame_h)
        self._draw_hud(cr, w, h, boxes, infer_fps, inferences, timestamp)
        for box in boxes:
            self._draw_box(cr, w, h, box)

    def _draw_hud(
        self,
        cr: cairo.Context,
        w: float,
        h: float,
        boxes: list[tuple],
        infer_fps: float,
        inferences: int,
        timestamp: int,
    ) -> None:
        header_h = 54.0
        footer_h = 34.0
        cr.set_source_rgba(0.03, 0.06, 0.10, 0.78)
        cr.rectangle(0, 0, w, header_h)
        cr.fill()
        cr.set_source_rgba(0.03, 0.06, 0.10, 0.72)
        cr.rectangle(0, h - footer_h, w, footer_h)
        cr.fill()

        pulse = 0.45 + 0.55 * (0.5 + 0.5 * math.sin((timestamp / Gst.SECOND) * 3.2))
        cr.set_source_rgba(0.00, 0.90, 0.76, 0.55 + 0.45 * pulse)
        cr.rectangle(0, header_h, w, 3)
        cr.fill()
        cr.set_source_rgb(1.00, 0.69, 0.13)
        cr.rectangle(0, 0, 6, header_h)
        cr.fill()

        cr.select_font_face("Sans", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(20)
        cr.set_source_rgb(0.95, 0.97, 1.00)
        cr.move_to(18, 24)
        cr.show_text("ARK + SiMa.ai")
        cr.set_font_size(12)
        cr.set_source_rgba(0.70, 0.80, 0.86, 0.95)
        cr.move_to(18, 42)
        if self.args.camera:
            cr.show_text("Just a Jetson  ·  IMX219 live  ·  Modalix MLA  ·  YOLOv8n")
        else:
            cr.show_text("Just a Jetson  ·  Modalix MLA  ·  YOLOv8n")

        counts: dict[str, int] = {}
        for b in boxes:
            counts[b[6]] = counts.get(b[6], 0) + 1
        n = len(boxes)
        stats = f"{n} object{'s' if n != 1 else ''}   MLA {infer_fps:0.1f} fps   HDMI {self.disp_fps:0.0f} fps"
        cr.select_font_face("Sans", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(14)
        tw = cr.text_extents(stats)[2]
        cr.set_source_rgb(0.00, 0.90, 0.76)
        cr.move_to(w - tw - 18, 24)
        cr.show_text(stats)

        if self.args.camera:
            badge = "CAM LIVE" if inferences else "CAM WAIT"
        else:
            badge = "MLA LIVE" if inferences else "MLA WAIT"
        br, bg, bb = (0.00, 0.90, 0.76) if inferences else (1.00, 0.69, 0.13)
        cr.set_font_size(11)
        bw = cr.text_extents(badge)[2] + 16
        bx = w - bw - 18
        cr.set_source_rgba(br, bg, bb, 0.20 + 0.25 * pulse)
        rounded_rect(cr, bx, 32, bw, 16, 3)
        cr.fill()
        cr.set_source_rgb(br, bg, bb)
        cr.move_to(bx + 8, 44)
        cr.show_text(badge)

        cr.set_font_size(12)
        cr.set_source_rgba(0.75, 0.86, 0.90, 0.95)
        if self.args.camera:
            foot = "IMX219 RGGB  →  simaaiencoder  →  decoder  →  CVU  →  MLA"
        else:
            foot = "simaaidecoder  →  CVU preprocess  →  MLA  →  boxdecode"
        cr.move_to(18, h - 12)
        cr.show_text(foot)

        if counts:
            parts = [f"{k} ×{v}" for k, v in sorted(counts.items(), key=lambda kv: -kv[1])[:6]]
            summary = "   ".join(parts)
            tw = cr.text_extents(summary)[2]
            cr.set_source_rgb(1.00, 0.69, 0.13)
            cr.move_to(w - tw - 18, h - 12)
            cr.show_text(summary)

    def _draw_box(self, cr: cairo.Context, fw: float, fh: float, box: tuple) -> None:
        x, y, bw, bh, score, cls, name = box
        x = max(0, min(x, fw - 1))
        y = max(0, min(y, fh - 1))
        bw = max(8, min(bw, fw - x))
        bh = max(8, min(bh, fh - y))
        r, g, b = class_color(cls)

        cr.set_source_rgba(r, g, b, 0.18)
        cr.set_line_width(1.0)
        cr.rectangle(x, y, bw, bh)
        cr.stroke()

        corner = max(14.0, min(bw, bh) * 0.22)
        draw_corners(cr, x, y, bw, bh, corner, 3.2, r, g, b, 0.95)
        draw_corners(cr, x - 1, y - 1, bw + 2, bh + 2, corner + 2, 1.2, r, g, b, 0.35)

        label = f"{name}  {score * 100:.0f}%"
        cr.select_font_face("Sans", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(13)
        xb, yb, tw, th, _, _ = cr.text_extents(label)
        pad_x, pad_y = 7, 4
        chip_w, chip_h = tw + pad_x * 2, th + pad_y * 2
        lx, ly = x, y - chip_h - 3
        if ly < 58:
            ly = min(y + 3, fh - chip_h - 36)
        if lx + chip_w > fw - 4:
            lx = max(4, fw - chip_w - 4)
        cr.set_source_rgba(r, g, b, 0.92)
        rounded_rect(cr, lx, ly, chip_w, chip_h, 3)
        cr.fill()
        cr.set_source_rgb(0.05, 0.07, 0.10)
        cr.move_to(lx + pad_x - xb, ly + pad_y - yb)
        cr.show_text(label)

    def on_bus(self, bus, msg) -> bool:
        if msg.type == Gst.MessageType.EOS:
            log("EOS — looping clip")
            self._loop_clip()
        elif msg.type == Gst.MessageType.ERROR:
            err, dbg = msg.parse_error()
            log(f"GStreamer error: {err} ({dbg})")
            if self._is_loopable(err, dbg):
                log("treating as end-of-clip — looping")
                self._loop_clip()
            else:
                self.had_error = True
                self.loop.quit()
        elif msg.type == Gst.MessageType.WARNING:
            err, dbg = msg.parse_warning()
            log(f"GStreamer warning: {err}")
        elif msg.type == Gst.MessageType.STATE_CHANGED and msg.src == self.pipeline:
            _old, new, _pending = msg.parse_state_changed()
            if new == Gst.State.PLAYING:
                log("pipeline PLAYING")
                GLib.timeout_add(400, self._try_fullscreen)
        return True

    @staticmethod
    def _is_loopable(err, dbg) -> bool:
        text = f"{err} {dbg}".lower()
        return (
            "input buffer is null" in text
            or "end of stream" in text
            or "incorrect state" in text
        )

    def _loop_clip(self) -> None:
        if self.stop_requested:
            return
        log("rebuilding pipeline to loop clip")
        self.restart_clip = True
        self.loop.quit()

    def _teardown(self) -> None:
        if self.mla_pipeline is not None:
            self.mla_pipeline.set_state(Gst.State.NULL)
            self.mla_pipeline.get_state(2 * Gst.SECOND)
            self.mla_pipeline = None
            self.mla_appsrc = None
        if self.pipeline is None:
            return
        bus = self.pipeline.get_bus()
        try:
            bus.remove_signal_watch()
        except Exception:
            pass
        self.pipeline.set_state(Gst.State.NULL)
        self.pipeline.get_state(2 * Gst.SECOND)
        self.pipeline = None
        if self.grab_proc is not None:
            self.grab_proc.terminate()
            try:
                self.grab_proc.wait(timeout=1)
            except Exception:
                self.grab_proc.kill()
            self.grab_proc = None
            self.grab_fd = -1

    def _window_ids(self) -> dict[str, str]:
        env = os.environ.copy()
        try:
            out = subprocess.check_output(["wmctrl", "-l"], env=env, text=True, timeout=2)
        except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired):
            return {}
        found = {}
        for line in out.splitlines():
            parts = line.split(None, 3)
            if parts:
                found[parts[0]] = parts[3] if len(parts) > 3 else ""
        return found

    def _try_fullscreen(self) -> bool:
        after = self._window_ids()
        new = [wid for wid in after if wid not in self.windows_before]
        targets = new or list(after)
        env = os.environ.copy()
        for wid in targets:
            title = after.get(wid, "")
            low = title.lower()
            if any(s in low for s in ("xfce", "panel", "desktop", "whisker")):
                continue
            if new or any(s in low for s in ("gstreamer", "jaj", "yolo", "ximagesink", "xsink")):
                subprocess.call(
                    ["wmctrl", "-i", "-r", wid, "-b", "add,fullscreen"],
                    env=env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                log(f"fullscreen {wid} ({title})")
                return False
        return True

    def request_stop(self, *_args) -> bool:
        self.stop_requested = True
        log("stopping")
        if self.mla_pipeline is not None:
            self.mla_pipeline.set_state(Gst.State.NULL)
        if self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
        if self.loop.is_running():
            self.loop.quit()
        return False

    def build(self) -> None:
        if self.args.camera:
            self._start_grab()
        desc = self.pipeline_desc()
        log(f"pipeline: {desc}")
        self.pipeline = Gst.parse_launch(desc)
        overlay = self.pipeline.get_by_name("overlay")
        overlay.connect("draw", self.on_draw)
        overlay.connect("caps-changed", self.on_caps)
        if self.args.camera:
            log(
                f"IMX219 WB r={self.gain_r / 256:.2f} g={self.gain_g / 256:.2f} "
                f"b={self.gain_b / 256:.2f}"
            )
            mla_desc = self._camera_mla_pipe()
            log(f"mla pipeline: {mla_desc}")
            self.mla_pipeline = Gst.parse_launch(mla_desc)
            self.mla_appsrc = self.mla_pipeline.get_by_name("mlain")
            mlasrc = self.pipeline.get_by_name("mlasrc")
            mlasrc.set_property("emit-signals", True)
            mlasrc.connect("new-sample", self.on_cam_sample)
            box = self.mla_pipeline.get_by_name("simaai_boxdecode")
        else:
            box = self.pipeline.get_by_name("simaai_boxdecode")
        src = box.get_static_pad("src")
        if src is None:
            raise RuntimeError("simaaiboxdecode has no src pad")
        src.add_probe(Gst.PadProbeType.BUFFER, self.on_probe)
        if self.args.dump_frame:
            overlay_src = overlay.get_static_pad("src")
            if overlay_src is not None:
                overlay_src.add_probe(Gst.PadProbeType.BUFFER, self.on_overlay_buf)
        self._connect_bus()

    def on_overlay_buf(self, pad, info):
        if self.dumped_frame or self.drew_frames < 8:
            return Gst.PadProbeReturn.OK
        with self.lock:
            n = len(self.boxes)
        if n == 0:
            return Gst.PadProbeReturn.OK
        buf = info.get_buffer()
        if buf is None:
            return Gst.PadProbeReturn.OK
        data = buffer_bytes(buf)
        w, h = int(self.frame_w), int(self.frame_h)
        expected = w * h * 4
        if w <= 0 or h <= 0 or len(data) < expected:
            return Gst.PadProbeReturn.OK
        try:
            from PIL import Image

            img = Image.frombytes("RGB", (w, h), bytes(data[:expected]), "raw", "BGRX")
            path = "/tmp/jaj-yolo-frame.png"
            img.save(path)
            self.dumped_frame = True
            log(f"wrote overlay snapshot {path} {w}x{h} boxes={n}")
        except Exception as exc:
            self.dumped_frame = True
            log(f"overlay snapshot failed: {exc}")
        return Gst.PadProbeReturn.OK

    def _connect_bus(self) -> None:
        bus = self.pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message", self.on_bus)

    def run(self) -> int:
        GLib.set_prgname("JAJ-SiMa-YOLO")
        GLib.set_application_name("JAJ SiMa YOLO")
        self.windows_before = set(self._window_ids())

        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGINT, self.request_stop)
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGTERM, self.request_stop)
        if self.args.seconds > 0:
            GLib.timeout_add(self.args.seconds * 1000, self.request_stop)

        if self.args.camera:
            src_line = "  Live IMX219 with SiMa YOLOv8n detections on HDMI."
        else:
            src_line = "  Looping clip with live detections on HDMI."
        print(
            "============================================================\n"
            "  ARK Just a Jetson + SiMa.ai YOLOv8n MLA\n"
            f"{src_line}\n"
            "  Leave this terminal open (Ctrl+C stops the demo).\n"
            "============================================================",
            flush=True,
        )
        try:
            while not self.stop_requested:
                self.restart_clip = False
                self.build()
                if self.mla_pipeline is not None:
                    mret = self.mla_pipeline.set_state(Gst.State.PLAYING)
                    mok, mstate, _ = self.mla_pipeline.get_state(15 * Gst.SECOND)
                    log(f"mla pipeline {mret} {mstate.value_nick}")
                    if mstate != Gst.State.PLAYING:
                        log("MLA pipeline did not reach PLAYING")
                        self.had_error = True
                        break
                    self.mla_thread = threading.Thread(target=self._mla_worker, daemon=True)
                    self.mla_thread.start()
                ret = self.pipeline.set_state(Gst.State.PLAYING)
                if ret == Gst.StateChangeReturn.FAILURE:
                    log("failed to set PLAYING")
                    self.had_error = True
                    break
                ok, state, pending = self.pipeline.get_state(15 * Gst.SECOND)
                log(f"state {ok} {state.value_nick} pending={pending.value_nick}")
                if state != Gst.State.PLAYING:
                    log("did not reach PLAYING — see log")
                    self.had_error = True
                    break
                self.loop.run()
                self._teardown()
                if self.stop_requested or self.had_error:
                    break
                if self.restart_clip:
                    self._reexec()
                    return 75
                break
        finally:
            self._teardown()
        return 1 if self.had_error else 0

    def _reexec(self) -> None:
        log("restarting process to loop clip")
        time.sleep(0.8)
        os.execv(sys.executable, [sys.executable] + sys.argv)


def setup_display() -> None:
    os.environ.setdefault("DISPLAY", ":0")
    if not os.environ.get("XAUTHORITY"):
        for path in ("/home/sima/.Xauthority", "/var/run/lightdm/root/:0"):
            if os.path.exists(path):
                os.environ["XAUTHORITY"] = path
                break


def default_paths() -> dict[str, str]:
    prefix = os.environ.get("JAJ_DEMO_PREFIX", "/opt/ark-jaj-demo")
    sima = os.path.join(prefix, "share", "sima")
    media = os.path.join(prefix, "share", "media")
    return {
        "video": os.environ.get("JAJ_DEMO_VIDEO", os.path.join(media, "loop.mp4")),
        "preproc": os.path.join(sima, "preproc_yolov8n.json"),
        "mla": os.path.join(sima, "mla_yolov8n.json"),
        "box": os.path.join(sima, "boxdecode_yolov8n.json"),
        "labels": os.path.join(sima, "coco.names"),
    }


def main() -> int:
    try:
        sys.stdout.reconfigure(line_buffering=True)
        sys.stderr.reconfigure(line_buffering=True)
    except Exception:
        pass
    setup_display()
    paths = default_paths()
    p = argparse.ArgumentParser(description="SiMa YOLOv8n HDMI overlay demo")
    p.add_argument("--video", default=paths["video"])
    p.add_argument("--preproc", default=paths["preproc"])
    p.add_argument("--mla", default=paths["mla"])
    p.add_argument("--box", default=paths["box"])
    p.add_argument("--labels", default=paths["labels"])
    p.add_argument("--width", type=int, default=int(os.environ.get("JAJ_DEMO_WIDTH", "1280")))
    p.add_argument("--height", type=int, default=int(os.environ.get("JAJ_DEMO_HEIGHT", "720")))
    p.add_argument("--threshold", type=float, default=float(os.environ.get("JAJ_DEMO_THRESHOLD", "0.5")))
    p.add_argument("--fps", type=int, default=int(os.environ.get("JAJ_DEMO_FPS", "0")))
    p.add_argument("--seconds", type=int, default=int(os.environ.get("JAJ_DEMO_SECONDS", "0")))
    p.add_argument("--camera", action="store_true", help="Live IMX219 instead of the looping clip")
    p.add_argument("--device", default=os.environ.get("JAJ_VIDEO_DEV", "/dev/video0"))
    p.add_argument("--dump-frame", action="store_true", help="Write one overlaid PNG to /tmp/jaj-yolo-frame.png")
    args = p.parse_args()
    if args.fps <= 0:
        args.fps = 25 if args.camera else 16

    needed = [args.preproc, args.mla, args.box, args.labels]
    if not args.camera:
        needed.append(args.video)
    for path in needed:
        if not os.path.isfile(path):
            log(f"missing {path}")
            return 1

    gst_plugin_path()
    Gst.init(None)
    if args.camera:
        configure_imx219(args.device)
    log(
        f"display={os.environ.get('DISPLAY')} "
        f"{'camera '+args.device if args.camera else 'video='+args.video} "
        f"{args.width}x{args.height} fps={args.fps} thresh={args.threshold}"
    )
    return OverlayDemo(args).run()


if __name__ == "__main__":
    sys.exit(main())
