#!/usr/bin/env bash
# Install the JAJ + SiMa HDMI demo on a live Modalix board (eLxr).
#
# Usage:
#   BOARD=sima@192.168.7.50 ./scripts/deploy.sh
#   PASSWORD=edgeai BOARD=sima@192.168.7.50 ./scripts/deploy.sh --autologin
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BOARD="${BOARD:-sima@192.168.7.50}"
PASSWORD="${PASSWORD:-edgeai}"
REMOTE_OPT=/opt/ark-jaj-demo
AUTOLOGIN=0
SSH_OPTS=(-o PreferredAuthentications=password -o PubkeyAuthentication=no -o StrictHostKeyChecking=accept-new)

while [[ $# -gt 0 ]]; do
    case "$1" in
        --autologin) AUTOLOGIN=1; shift ;;
        --board) BOARD="$2"; shift 2 ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "Unknown: $1" >&2; exit 1 ;;
    esac
done

ASKPASS=$(mktemp)
trap 'rm -f "$ASKPASS"' EXIT
cat > "$ASKPASS" <<EOF
#!/bin/sh
echo '$PASSWORD'
EOF
chmod 700 "$ASKPASS"
export DISPLAY= SSH_ASKPASS="$ASKPASS" SSH_ASKPASS_REQUIRE=force

ssh_() { ssh "${SSH_OPTS[@]}" "$BOARD" "$@"; }
scp_() { scp "${SSH_OPTS[@]}" "$@"; }

ELF_SRC=""
for c in \
    "$REPO_DIR/share/sima/yolo_v8n_stage1_mla.elf" \
    "${SIMA_WORK:-$HOME/sima-work}/pipeline-multichannel/plugins/processmla/modalix/res/yolo_v8n_stage1_mla.elf" \
    "${SIMA_WORK:-$HOME/sima-work}/plugins/processmla/modalix/res/yolo_v8n_stage1_mla.elf"
do
    [[ -f "$c" ]] && ELF_SRC="$c" && break
done
[[ -n "$ELF_SRC" ]] || { echo "ERROR: yolo_v8n_stage1_mla.elf not found. Set SIMA_WORK or copy the ELF into share/sima/" >&2; exit 1; }

VIDEO_SRC=""
for c in \
    "$REPO_DIR/share/media/loop.mp4" \
    "${SIMA_WORK:-$HOME/sima-work}/videos-720p16/video01.mp4" \
    "${SIMA_WORK:-$HOME/sima-work}/videos-480p30/video01.mp4"
do
    [[ -f "$c" ]] && VIDEO_SRC="$c" && break
done

echo "==> Target: $BOARD"
echo "==> ELF:    $ELF_SRC"
echo "==> Video:  ${VIDEO_SRC:-"(none — camera-only until you drop an MP4 on the board)"}"

STAGE=/tmp/ark-jaj-demo-stage
ssh_ "rm -rf $STAGE && mkdir -p $STAGE/share/sima $STAGE/share/media $STAGE/bin $STAGE/desktop $STAGE/systemd $STAGE/lightdm"

scp_ "$REPO_DIR/bin/jaj-demo" "$REPO_DIR/bin/jaj-cam-preview.c" "$REPO_DIR/bin/jaj-yolo-overlay.py" "$REPO_DIR/bin/jaj-color.c" "$REPO_DIR/bin/jaj-grab.c" "$BOARD:$STAGE/bin/"
scp_ "$REPO_DIR/share/sima/"*.json "$REPO_DIR/share/sima/"*.names "$BOARD:$STAGE/share/sima/"
scp_ "$ELF_SRC" "$BOARD:$STAGE/share/sima/yolo_v8n_stage1_mla.elf"
[[ -n "$VIDEO_SRC" ]] && scp_ "$VIDEO_SRC" "$BOARD:$STAGE/share/media/loop.mp4"
scp_ "$REPO_DIR/desktop/"*.desktop "$BOARD:$STAGE/desktop/"
scp_ "$REPO_DIR/systemd/jaj-demo.service" "$BOARD:$STAGE/systemd/"
scp_ "$REPO_DIR/lightdm/50-autologin.conf" "$BOARD:$STAGE/lightdm/"

ssh_ "echo '$PASSWORD' | sudo -S bash -c '
set -e
install -d $REMOTE_OPT/bin $REMOTE_OPT/share/sima $REMOTE_OPT/share/media
install -m 0755 $STAGE/bin/jaj-demo $REMOTE_OPT/bin/jaj-demo
install -m 0755 $STAGE/bin/jaj-yolo-overlay.py $REMOTE_OPT/bin/jaj-yolo-overlay.py
export DEBIAN_FRONTEND=noninteractive
if [ ! -f /usr/include/X11/extensions/XShm.h ]; then
  apt-get install -y libxext-dev >/dev/null
fi
gcc -O2 -Wall -o /tmp/jaj-cam-preview $STAGE/bin/jaj-cam-preview.c -lX11 -lXext -lpthread -lm
install -m 0755 /tmp/jaj-cam-preview $REMOTE_OPT/bin/jaj-cam-preview
rm -f /tmp/jaj-cam-preview
gcc -O2 -Wall -fPIC -shared -o /tmp/libgstjajcolor.so $STAGE/bin/jaj-color.c \
  \$(pkg-config --cflags --libs gstreamer-1.0 gstreamer-base-1.0) -lm
install -m 0755 /tmp/libgstjajcolor.so $REMOTE_OPT/bin/libgstjajcolor.so
rm -f /tmp/libgstjajcolor.so
gcc -O2 -Wall -o /tmp/jaj-grab $STAGE/bin/jaj-grab.c
install -m 0755 /tmp/jaj-grab $REMOTE_OPT/bin/jaj-grab
rm -f /tmp/jaj-grab
install -m 0644 $STAGE/share/sima/* $REMOTE_OPT/share/sima/
if [ -f $STAGE/share/media/loop.mp4 ]; then
  install -m 0644 $STAGE/share/media/loop.mp4 $REMOTE_OPT/share/media/loop.mp4
fi
install -d /usr/share/applications /home/sima/Desktop /home/sima/.config/autostart
install -m 0755 $STAGE/desktop/jaj-demo.desktop /usr/share/applications/jaj-demo.desktop
install -m 0755 $STAGE/desktop/jaj-demo.desktop /home/sima/Desktop/jaj-demo.desktop
install -m 0755 $STAGE/desktop/jaj-demo-video.desktop /home/sima/Desktop/jaj-demo-video.desktop
chown -R sima:sima /home/sima/Desktop
# Mark as trusted so XFCE shows it as a launcher, not a text file
for f in /home/sima/Desktop/*.desktop; do
  chmod 0755 \"\$f\"
  sudo -u sima dbus-launch gio set \"\$f\" metadata::trusted true 2>/dev/null || true
done
install -m 0644 $STAGE/systemd/jaj-demo.service /etc/systemd/system/jaj-demo.service
systemctl daemon-reload
if [ \"$AUTOLOGIN\" = \"1\" ]; then
  install -d /etc/lightdm/lightdm.conf.d
  install -m 0644 $STAGE/lightdm/50-autologin.conf /etc/lightdm/lightdm.conf.d/50-autologin.conf
  groupadd -f -r autologin
  gpasswd -a sima autologin >/dev/null
  systemctl restart lightdm || true
fi
command -v gst-inspect-1.0 >/dev/null
gst-inspect-1.0 ximagesink >/dev/null 2>&1 || apt-get install -y gstreamer1.0-x gstreamer1.0-gtk3 xfce4-terminal >/dev/null
gst-inspect-1.0 cairooverlay >/dev/null 2>&1 || apt-get install -y gstreamer1.0-plugins-good >/dev/null
apt-get install -y python3-gi python3-gi-cairo python3-cairo gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 >/dev/null
command -v wmctrl >/dev/null || apt-get install -y wmctrl >/dev/null
echo INSTALLED
ls -la $REMOTE_OPT/bin $REMOTE_OPT/share/sima $REMOTE_OPT/share/media /home/sima/Desktop
'"

echo
echo "Desktop launchers:"
echo "  JAJ SiMa Demo          — live IMX219 YOLOv8n overlay"
echo "  JAJ SiMa Video Detect  — looping clip YOLOv8n overlay"
echo
echo "Or from SSH:"
echo "  ssh $BOARD /opt/ark-jaj-demo/bin/jaj-demo detect"
