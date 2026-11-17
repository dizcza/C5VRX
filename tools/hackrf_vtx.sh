#!/bin/bash
# Bench analog-FPV "VTX" from a HackRF with hacktv (FM composite, NTSC/PAL),
# for testing C5VRX on 5 GHz and the experimental 2.4 GHz band.
#
#   tools/hackrf_vtx.sh R1                 # 5658 MHz, NTSC colour bars
#   tools/hackrf_vtx.sh G5 --pal           # 2450 MHz, PAL
#   tools/hackrf_vtx.sh 2414 --dev 0.7     # any frequency in MHz, deviation 0.7
#   tools/hackrf_vtx.sh A1 --input clip.mp4 --gain 20
#
# Channels: R1-R8 A1-A8 B1-B8 E1-E8 F1-F8 L1-L8 (C5VRX tables), LR1-LR8
# (Lowrace 5333..5613), G1-G8 (2.4 GHz 2370..2510 step 20) or MHz.
# Deviation 1.0 = 6.7 MHz sync tip to peak white (research/sim.py DEV_PP);
# hacktv's FM levels run sync -0.5 .. white +0.5, so -D = deviation * 6.7 MHz.
# The carrier sits mid-level; blanking lands 1.4 MHz below it (the C5VRX AFC
# pulls that in). TX power: --gain 0..47 dB (VGA), --amp adds ~11 dB. Start
# low: bench links need little, and at 5.8/2.4 GHz keep within your local
# limits (a HackRF with VGA 0 and no amp is well under 1 mW).
#
# hacktv: built from https://codeberg.org/fsphil/hacktv in the "hacktv" conda
# env (ffmpeg, libhackrf); override with HACKTV=/path/to/hacktv.
set -euo pipefail
HACKTV=${HACKTV:-$HOME/tools/hacktv-src/hacktv/src/hacktv}

declare -A CH=(
  [R1]=5658 [R2]=5695 [R3]=5732 [R4]=5769 [R5]=5806 [R6]=5843 [R7]=5880 [R8]=5917
  [A1]=5865 [A2]=5845 [A3]=5825 [A4]=5805 [A5]=5785 [A6]=5765 [A7]=5745 [A8]=5725
  [B1]=5733 [B2]=5752 [B3]=5771 [B4]=5790 [B5]=5809 [B6]=5828 [B7]=5847 [B8]=5866
  [E1]=5705 [E2]=5685 [E3]=5665 [E4]=5645 [E5]=5885 [E6]=5905 [E7]=5925 [E8]=5945
  [F1]=5740 [F2]=5760 [F3]=5780 [F4]=5800 [F5]=5820 [F6]=5840 [F7]=5860 [F8]=5880
  [L1]=5362 [L2]=5399 [L3]=5436 [L4]=5473 [L5]=5510 [L6]=5547 [L7]=5584 [L8]=5621
  [LR1]=5333 [LR2]=5373 [LR3]=5413 [LR4]=5453 [LR5]=5493 [LR6]=5533 [LR7]=5573 [LR8]=5613
  [G1]=2370 [G2]=2390 [G3]=2410 [G4]=2430 [G5]=2450 [G6]=2470 [G7]=2490 [G8]=2510
)

usage() { sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
[ $# -ge 1 ] || usage
target=${1^^}; shift
mode=ntsc-fm; dev=1.0; gain=0; amp=(); input=test; rate=16000000; extra=()
while [ $# -gt 0 ]; do
  case "$1" in
    --pal) mode=pal-fm ;;
    --ntsc) mode=ntsc-fm ;;
    --dev) dev=$2; shift ;;
    --gain) gain=$2; shift ;;
    --amp) amp=(-a) ;;
    --input) input=$2; shift ;;
    --rate) rate=$2; shift ;;
    --) shift; extra=("$@"); break ;;
    *) usage ;;
  esac
  shift
done
if [[ $target =~ ^[0-9]{4}$ ]]; then mhz=$target
elif [ -n "${CH[$target]:-}" ]; then mhz=${CH[$target]}
else echo "unknown channel $target" >&2; exit 1; fi
[ -x "$HACKTV" ] || { echo "hacktv not found at $HACKTV" >&2; exit 1; }
deviation_hz=$(awk -v d="$dev" 'BEGIN { printf "%d", d * 6.7e6 }')
loop=(); [ "$input" != "test" ] && loop=(--repeat)
echo "VTX $target $mhz MHz $mode deviation $dev (${deviation_hz} Hz p-p) gain $gain dB${amp:+ amp} input $input"
# pixel rate 13.5 MHz (ITU-R 601: 858/864 pixels per NTSC/PAL line, exact);
# hacktv resamples it to the sample rate. Without it the sample rate is the
# pixel rate and a non-integer line length made the C5 find ~20 % of syncs.
exec "$HACKTV" -o hackrf -f "${mhz}000000" -m "$mode" -s "$rate" --pixelrate 13500000 -D "$deviation_hz" \
  -g "$gain" "${amp[@]}" --noaudio "${loop[@]}" "${extra[@]}" "$input"
