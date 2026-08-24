#!/usr/bin/env python3
"""HDMI YOLOv8n overlay for ARK Just a Jetson + SiMa.ai Modalix.

Hardware path: simaaidecoder → CVU preprocess → MLA (YOLOv8n ELF) →
simaaiboxdecode. SiMa's overlay2/render plugins hang or reject these
caps (pixel-aspect-ratio subset), so boxes are composited with
cairooverlay onto BGRx and shown with ximagesink.
"""
from __future__ import annotations

import argparse
import math
import os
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
        self.last_infer_t = 0.0
        self.infer_fps = 0.0
        self.draw_times: list[float] = []
        self.disp_fps = 0.0
        self.pipeline = None
        self.loop = GLib.MainLoop()
        self.stop_requested = False
        self.had_error = False
        self.windows_before: set[str] = set()
        self.got_boxes = False
        self.drew_frames = 0
        self.restart_clip = False

    def pipeline_desc(self) -> str:
        a = self.args
        sleep_us = int(1_000_000 / max(1, a.fps))
        return (
            f"filesrc location={a.video} ! qtdemux ! h264parse ! "
            f"simaaidecoder name=decoder sima-allocator-type=2 "
            f"ip-queue-min-buffers=2 ip-queue-max-buffers=4 op-pool-cnt=10 ! "
            f"identity name=pace sleep-time={sleep_us} ! "
            f"video/x-raw,format=NV12,width={a.width},height={a.height} ! "
            f"tee name=t "
            f"t. ! queue max-size-buffers=4 name=dispq ! "
            f"videoconvert ! video/x-raw,format=BGRx ! "
            f"cairooverlay name=overlay draw-on-transparent-surface=true ! "
            f"ximagesink name=xsink handle-events=false force-aspect-ratio=true sync=false "
            f"t. ! queue max-size-buffers=2 leaky=downstream name=mlq ! "
            f"simaaiprocesscvu name=simaai_preprocess num-buffers=3 config={a.preproc} ! "
            f"simaaiprocessmla name=simaai_process_mla num-buffers=3 config={a.mla} ! "
            f"simaaiboxdecode name=simaai_boxdecode config={a.box} ! "
            f"fakesink name=boxsink async=false sync=false"
        )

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
            dt = now - self.last_infer_t
            if dt > 0:
                self.infer_fps = (0.8 * self.infer_fps + 0.2 / dt) if self.last_infer_t else 1.0 / max(dt, 1e-3)
            self.last_infer_t = now
            self.got_boxes = self.got_boxes or bool(data)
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
        if self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
        if self.loop.is_running():
            self.loop.quit()
        return False

    def build(self) -> None:
        desc = self.pipeline_desc()
        log(f"pipeline: {desc}")
        self.pipeline = Gst.parse_launch(desc)
        overlay = self.pipeline.get_by_name("overlay")
        overlay.connect("draw", self.on_draw)
        overlay.connect("caps-changed", self.on_caps)
        box = self.pipeline.get_by_name("simaai_boxdecode")
        src = box.get_static_pad("src")
        if src is None:
            raise RuntimeError("simaaiboxdecode has no src pad")
        src.add_probe(Gst.PadProbeType.BUFFER, self.on_probe)
        self._connect_bus()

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
            GLib.timeout_add_seconds(self.args.seconds, self.request_stop)

        print(
            "============================================================\n"
            "  ARK Just a Jetson + SiMa.ai YOLOv8n MLA\n"
            "  Looping clip with live detections on HDMI.\n"
            "  Leave this terminal open (Ctrl+C stops the demo).\n"
            "============================================================",
            flush=True,
        )
        try:
            while not self.stop_requested:
                self.restart_clip = False
                self.build()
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
    p.add_argument("--fps", type=int, default=int(os.environ.get("JAJ_DEMO_FPS", "16")))
    p.add_argument("--seconds", type=int, default=int(os.environ.get("JAJ_DEMO_SECONDS", "0")))
    args = p.parse_args()

    for path in (args.video, args.preproc, args.mla, args.box, args.labels):
        if not os.path.isfile(path):
            log(f"missing {path}")
            return 1

    Gst.init(None)
    log(
        f"display={os.environ.get('DISPLAY')} video={args.video} "
        f"{args.width}x{args.height} thresh={args.threshold}"
    )
    return OverlayDemo(args).run()


if __name__ == "__main__":
    sys.exit(main())
