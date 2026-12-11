#!/usr/bin/env bash
# Copy the Smart Walker code from this Jetson into the GitHub repo and push it.
#
# Run on the Jetson:
#   bash push_from_jetson.sh            # copy, commit, show summary, ask before pushing
#   bash push_from_jetson.sh --yes      # same, push without asking
#
# What goes where in the repo:
#   ros2_ws/src/          <- ~/ros2_walker/src   (ROS2 packages + esp32_code firmware)
#   jetson_home/          <- walker scripts, launch files and settings from ~/
#   maps/                 <- ~/maps
# Left out: build/ install/ log/ .pio/ __pycache__, ~/param_backup, logs/CSVs, bags,
# and any file over 20 MB. Third-party packages (slam_toolbox, rplidar_ros) are
# recorded in third_party.txt instead of copied when they are their own git clones.

set -euo pipefail

REPO_URL="https://github.com/DanielCeideburgSJSU/ARMS-Lab-Smart-Walker-Model-2.git"
WORK="${HOME}/ARMS-Lab-Smart-Walker-Model-2"
WS="${HOME}/ros2_walker"
MAX_MB=20
AUTO_YES=0
[[ "${1:-}" == "--yes" ]] && AUTO_YES=1

command -v rsync >/dev/null || { echo "Installing rsync..."; sudo apt-get install -y rsync; }
[[ -d "$WS/src" ]] || { echo "ERROR: $WS/src not found"; exit 1; }

# 1. Get the repo
if [[ -d "$WORK/.git" ]]; then
  git -C "$WORK" pull --ff-only
else
  git clone "$REPO_URL" "$WORK"
fi
cd "$WORK"
git config user.name  >/dev/null || git config user.name  "ARMS Lab Jetson"
git config user.email >/dev/null || git config user.email "arms-lab-jetson@users.noreply.github.com"

EXCLUDES=(
  --exclude '.git/' --exclude 'build/' --exclude 'install/' --exclude 'log/'
  --exclude '.pio/' --exclude '__pycache__/' --exclude '*.pyc'
  --exclude '.vscode/' --exclude '*.db3' --exclude '*.bag' --exclude '*.mcap'
  --exclude "*.bak_*" --max-size="${MAX_MB}m"
)

# 2. ROS2 workspace source. Third-party git clones are recorded, not copied.
mkdir -p ros2_ws/src
: > third_party.txt
THIRD_PARTY_EXCLUDES=()
for d in "$WS"/src/*/; do
  name="$(basename "$d")"
  if [[ -d "$d/.git" ]] && [[ "$name" =~ ^(slam_toolbox|rplidar_ros|sllidar_ros2)$ ]]; then
    url="$(git -C "$d" remote get-url origin 2>/dev/null || echo unknown)"
    rev="$(git -C "$d" rev-parse HEAD 2>/dev/null || echo unknown)"
    br="$(git -C "$d" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
    echo "$name  $url  branch=$br  commit=$rev" >> third_party.txt
    if ! git -C "$d" diff --quiet 2>/dev/null; then
      git -C "$d" diff > "third_party_${name}_local_changes.patch"
      echo "  (local changes saved in third_party_${name}_local_changes.patch)" >> third_party.txt
    fi
    THIRD_PARTY_EXCLUDES+=(--exclude "/$name/")
  fi
done
[[ -s third_party.txt ]] || rm -f third_party.txt
rsync -a --delete "${EXCLUDES[@]}" "${THIRD_PARTY_EXCLUDES[@]}" "$WS/src/" ros2_ws/src/

# 3. Scripts, launch files and settings that live in ~/ on the Jetson
mkdir -p jetson_home
shopt -s nullglob
HOME_FILES=(
  "$HOME"/*.py "$HOME"/*.sh "$HOME"/*.launch.py "$HOME"/*.yaml "$HOME"/*.yml
  "$HOME"/walker_settings.txt
)
for f in "${HOME_FILES[@]}"; do
  [[ -f "$f" ]] || continue
  [[ $(stat -c %s "$f") -le $((MAX_MB*1024*1024)) ]] || continue
  cp -p "$f" jetson_home/
done
shopt -u nullglob

# 4. Maps
if [[ -d "$HOME/maps" ]]; then
  mkdir -p maps
  rsync -a --max-size="${MAX_MB}m" "$HOME/maps/" maps/
fi

# 5. Basic secret check before committing
if grep -rIlE '(ghp_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|AKIA[0-9A-Z]{16}|-----BEGIN [A-Z ]*PRIVATE KEY-----)' \
     ros2_ws jetson_home maps 2>/dev/null; then
  echo "ERROR: the files above look like they contain a token or private key. Remove them and re-run."
  exit 1
fi

# 6. Commit
git add -A
if git diff --cached --quiet; then
  echo "Nothing new to commit."; exit 0
fi
git commit -q -m "Add Smart Walker code from the Jetson ($(hostname), $(date +%F))

- ros2_ws/src: ROS2 packages and ESP32 firmware from ~/ros2_walker/src
- jetson_home: walker scripts, launch files and settings from ~/
- maps: saved SLAM maps"

echo
echo "=== Committed $(git show --stat --oneline HEAD | tail -1) ==="
du -sh --exclude=.git . 2>/dev/null || true
echo "Top-level contents:"; ls
echo

# 7. Push
if [[ $AUTO_YES -eq 0 ]]; then
  read -r -p "Push to GitHub now? [y/N] " ans
  [[ "$ans" =~ ^[Yy] ]] || { echo "Not pushed. Run: cd $WORK && git push"; exit 0; }
fi
echo "GitHub will ask for your username and a personal access token (not your password)."
git push origin HEAD:main
echo "Done: https://github.com/DanielCeideburgSJSU/ARMS-Lab-Smart-Walker-Model-2"
