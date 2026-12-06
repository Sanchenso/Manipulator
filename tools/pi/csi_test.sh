#!/bin/bash
# usage: csi_test.sh <label> [seconds]
L=${1:-test}; S=${2:-60}
if pgrep -a rpicam; then echo "CAMERA BUSY"; exit 1; fi
D0=$(sudo -n dmesg 2>/dev/null | wc -l || echo 0)
J0=$(date '+%Y-%m-%d %H:%M:%S')
rpicam-vid -t $((S*1000)) -n --width 1920 --height 1080 --framerate 30 \
  --save-pts /tmp/pts_$L.txt -o /dev/null > /tmp/vid_$L.log 2>&1
echo "exit=$?"
grep -i -E "error|fail|timeout|timer|drop" /tmp/vid_$L.log | head -10
awk -v L=$L '!/^#/ { if (n>0) { d=$1-p; if (d>max) max=d; if (d>1.5*33.33) { gaps++; lost+=int(d/33.33+0.5)-1 } }
  p=$1; n++ }
  END { printf "%s: frames=%d  duration=%.1fs  fps=%.2f  max_gap=%.1fms  gaps=%d  lost~%d\n", L, n, p/1000, (n-1)/(p/1000), max, gaps, lost }' /tmp/pts_$L.txt
echo "--- kernel/camera log since start:"
journalctl -k --since "$J0" --no-pager 2>/dev/null | grep -i -E "unicam|csi|ov5647|dma|timeout" | tail -10 || true
echo "--- throttled: $(vcgencmd get_throttled)  temp: $(vcgencmd measure_temp)"
