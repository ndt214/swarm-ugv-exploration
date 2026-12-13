#!/bin/bash
# sync_from_lab.sh — copy the files that were ACTUALLY used in the experiments into this repo.
#
# Run on the PC, from the repo root:
#   bash tools/sync_from_lab.sh                                   # robots from the default list below
#   bash tools/sync_from_lab.sh jetson@10.11.162.94 jetson1@10.11.162.252
#   FORCE=1 bash tools/sync_from_lab.sh                           # also overwrite code that differs
#
# What it does
#   - Parameter files (nav2_params.yaml, slam_params*.yaml): always copied from the lab, because the
#     versions on the machines are the ones the results were measured with.
#   - Code that is missing from the repo (e.g. scan_correct.py): copied.
#   - Code that exists in both places but differs: only reported (diff size), copied with FORCE=1.
#     Check the diff first: the repo copy may contain fixes made after the experiments.
#   - udev rules of each robot -> code/jetson/udev/<robot>.rules
#   - Logs of the real runs (~/maps/explore_multi_log_*, traffic_*) -> example/results/real/
# Nothing is ever deleted.

set -u
MAPS=${MAPS:-$HOME/maps}
ROBOTS=("$@")
[ ${#ROBOTS[@]} -eq 0 ] && ROBOTS=("jetson@10.11.162.94" "jetson1@10.11.162.252")   # robot1, robot2
FORCE=${FORCE:-0}
[ -d code/pc ] || { echo "Run from the repo root (folder that contains code/)"; exit 1; }

changed=0; skipped=0; missing=0
put() {   # put <src> <dst> <kind: param|code>
  local src=$1 dst=$2 kind=$3
  if [ ! -f "$src" ]; then echo "  -- not found: $src"; missing=$((missing+1)); return; fi
  mkdir -p "$(dirname "$dst")"
  if [ ! -f "$dst" ]; then cp "$src" "$dst"; echo "  ++ added   $dst"; changed=$((changed+1)); return; fi
  if cmp -s "$src" "$dst"; then return; fi
  local n; n=$(diff "$dst" "$src" | grep -c '^[<>]')
  if [ "$kind" = param ] || [ "$FORCE" = 1 ]; then
    cp "$src" "$dst"; echo "  ** updated $dst ($n lines differ)"; changed=$((changed+1))
  else
    echo "  !! differs $dst ($n lines) -> check: diff $dst $src   (FORCE=1 to copy)"; skipped=$((skipped+1))
  fi
}

echo "== PC ($MAPS)"
for f in nav2_params.yaml slam_params.yaml slam_params_multi.yaml; do put "$MAPS/$f" "code/pc/$f" param; done
for f in swarm_pc.launch.py merge_maps.py frontier_allocator.py robot_scan_filter.py robot_markers.py \
         traffic_manager.py path_reservation.py map_align.py swarm.rviz; do
  put "$MAPS/$f" "code/pc/$f" code
done
for f in explore_metrics_multi.py map_vs_plan.py bag_export.py; do put "$MAPS/$f" "eval/$f" code; done

echo "== Logs of the real runs -> example/results/real/"
mkdir -p example/results/real
for f in "$MAPS"/explore_multi_log_*.csv "$MAPS"/explore_multi_summary_*.txt \
         "$MAPS"/traffic_swarm_*.txt "$MAPS"/traffic_swarm_*_dist.csv; do
  [ -f "$f" ] && put "$f" "example/results/real/$(basename "$f")" param
done

i=0
for r in "${ROBOTS[@]}"; do
  i=$((i+1)); name=robot$i; tmp=$(mktemp -d)
  echo "== $name ($r)"
  if ! scp -q -o ConnectTimeout=5 \
        "$r:~/ros2_ws/base_driver.py" "$r:~/ros2_ws/scan_correct.py" \
        "$r:~/ros2_ws/launch/bringup_multi.launch.py" "$r:~/start_swarm.sh" \
        "$r:/etc/udev/rules.d/99-robot.rules" "$tmp/" 2>"$tmp/err"; then
    echo "  (some files could not be copied: $(tr '\n' ' ' < "$tmp/err" | cut -c1-200))"
  fi
  scp -q -o ConnectTimeout=5 "$r:~/ros2_ws/nav2_params.yaml" "$tmp/nav2_params_robot.yaml" 2>/dev/null
  put "$tmp/scan_correct.py"            code/jetson/scan_correct.py         code
  put "$tmp/base_driver.py"             code/jetson/base_driver.py          code
  put "$tmp/bringup_multi.launch.py"    code/jetson/bringup_multi.launch.py code
  put "$tmp/start_swarm.sh"             code/jetson/start_swarm.sh          code
  put "$tmp/99-robot.rules"             code/jetson/udev/$name.rules        param
  if [ -f "$tmp/nav2_params_robot.yaml" ] && [ -f code/pc/nav2_params.yaml ] && \
     ! cmp -s "$tmp/nav2_params_robot.yaml" code/pc/nav2_params.yaml; then
    echo "  !! $name ~/ros2_ws/nav2_params.yaml differs from the PC copy (configuration E reads the robot copy)"
  fi
  rm -rf "$tmp"
done

echo "== Check: Nav2 parameters of configuration D in code/pc/nav2_params.yaml"
chk() { grep -qE "$1" code/pc/nav2_params.yaml && echo "  ok  $2" || echo "  ??  $2  (not found, check by hand)"; }
chk 'inflation_radius: *0\.4'      'inflation_radius 0.40'
chk 'ObstacleFootprint'            'DWB critic ObstacleFootprint'
chk 'min_vel_x: *-0\.08'           'min_vel_x -0.08'
chk 'acc_lim_theta: *3\.5'         'acc_lim_theta 3.5'
[ -f code/jetson/scan_correct.py ] || echo "  !!  code/jetson/scan_correct.py is still missing: bringup_multi.launch.py needs it"

echo "== Done: $changed added/updated, $skipped differing code files left as they are, $missing not found"
echo "   Review with: git status && git diff"
