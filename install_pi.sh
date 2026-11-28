#!/bin/bash
# Human Radar v2 installer for Raspberry Pi (Raspberry Pi OS with desktop).
# Run inside the unzipped folder:
#     bash install_pi.sh              -> install
#     bash install_pi.sh --autostart  -> install + start radar automatically at login
set -e
SRC="$(cd "$(dirname "$0")" && pwd)"
DIR="$HOME/human_radar"
mkdir -p "$DIR"
if [ "$SRC" != "$DIR" ]; then
  cp "$SRC"/human_radar.py "$SRC"/radar.cfg "$SRC"/radar_static.cfg "$SRC"/diagnose.py "$SRC"/README.md "$DIR"/
fi

echo "== Installing libraries =="
sudo apt-get update
sudo apt-get install -y python3-serial python3-pygame

echo "== Serial port permission =="
sudo usermod -a -G dialout "$USER"

echo "== Desktop shortcut =="
mkdir -p "$HOME/Desktop"
cat > "$HOME/Desktop/HumanRadar.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=Human Radar
Exec=python3 $DIR/human_radar.py --fullscreen --max-people 2
Terminal=false
EOF
chmod +x "$HOME/Desktop/HumanRadar.desktop"

if [ "$1" == "--autostart" ]; then
  echo "== Autostart at login =="
  mkdir -p "$HOME/.config/autostart"
  sed "s|^Exec=.*|Exec=bash -c 'sleep 8; python3 $DIR/human_radar.py --fullscreen --max-people 2'|" \
      "$HOME/Desktop/HumanRadar.desktop" > "$HOME/.config/autostart/HumanRadar.desktop"
fi

echo
echo "Done. Reboot once:  sudo reboot"
echo "Then:  cd ~/human_radar && python3 human_radar.py --max-people 2"
echo "(Turn autostart off: rm ~/.config/autostart/HumanRadar.desktop)"
