#!/usr/bin/env bash
set -euo pipefail
if [[ "$(id -u)" != 0 ]]; then
  echo "Run: sudo bash scripts/imx477/install.sh" >&2
  exit 1
fi
base=/boot/kernel_tegra234-p3768-0000+p3767-0005-nv-super-uartpio.dtb
camera=/boot/tegra234-p3767-camera-p3768-imx477-C.dtbo
header=/boot/jetson-io-hdr40-user-custom.dtbo
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
fdtoverlay -i "$base" -o "$work/imx477-cam1.dtb" "$header" "$camera"
fdtget -t s "$work/imx477-cam1.dtb" /bus@0/cam_i2cmux/i2c@1/rbpcv3_imx477_c@1a compatible
backup="/boot/extlinux/extlinux.conf.before-imx477-$(date +%Y%m%d-%H%M%S)"
cp -a /boot/extlinux/extlinux.conf "$backup"
install -m 0644 "$work/imx477-cam1.dtb" /boot/imx477-cam1.dtb
python3 - <<'PY'
from pathlib import Path
import re
path = Path('/boot/extlinux/extlinux.conf')
text = path.read_text()
entry = re.search(r'(?ms)^LABEL imx708\s*\n(.*?)(?=^LABEL |\Z)', text)
if entry is None:
    raise SystemExit('Missing existing imx708 boot entry')
append = next(line.strip() for line in entry[1].splitlines() if line.strip().startswith('APPEND '))
block = ('LABEL imx477\n'
         '      MENU LABEL IMX477 HQ Camera on CAM1\n'
         '      LINUX /boot/Image\n'
         '      FDT /boot/imx477-cam1.dtb\n'
         '      INITRD /boot/initrd\n'
         f'      {append}\n')
text = re.sub(r'(?ms)^LABEL imx477\s*\n.*?(?=^LABEL |\Z)', '', text)
text = re.sub(r'(?m)^DEFAULT\s+.*$', 'DEFAULT imx477', text)
if not re.search(r'(?m)^DEFAULT\s', text):
    text = 'DEFAULT imx477\n' + text
path.write_text(text.rstrip() + '\n\n' + block)
PY
echo "Default boot set to IMX477 CAM1. Backup: $backup"
echo "Reboot to apply."
