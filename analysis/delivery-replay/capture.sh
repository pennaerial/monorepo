#!/usr/bin/env bash
# Run from the repository root with Gazebo Harmonic. The destination must be new.
set -euo pipefail
out=${1:?Give a new directory for temporary Gazebo data}
mkdir "$out"
out=$(realpath "$out")
export GZ_PARTITION="delivery_replay_$$"
export GZ_SIM_RESOURCE_PATH="$PWD/gz-models/models:$PWD/gz-models/worlds:${GZ_SIM_RESOURCE_PATH:-}"
sed '/OpticalFlowSystem/d' gz-models/server.config > "$out/server.config"
export GZ_SIM_SERVER_CONFIG_PATH="$out/server.config"

# Keep the prototype dynamics and camera. Replace the test torque inputs with
# velocity-controlled wheels for this repeatable, open-loop reverse maneuver.
sed -e '/<plugin filename="gz-sim-apply-joint-force-system"/,/<\/plugin>/d' \
    -e 's|<update_rate>30</update_rate>|<update_rate>10</update_rate>|' \
    -e '/<\/robot>/d' gz-models/models/payload_pwm/model.urdf > "$out/rover.urdf"
cat >> "$out/rover.urdf" <<'XML'
  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>front_left_wheel_joint</left_joint>
      <left_joint>rear_left_wheel_joint</left_joint>
      <right_joint>front_right_wheel_joint</right_joint>
      <right_joint>rear_right_wheel_joint</right_joint>
      <wheel_separation>0.12132</wheel_separation>
      <wheel_radius>0.01611839</wheel_radius>
      <max_linear_acceleration>0.3</max_linear_acceleration>
      <min_linear_acceleration>-0.3</min_linear_acceleration>
      <topic>/replay/drive</topic>
    </plugin>
  </gazebo>
</robot>
XML

world=/world/payload_aircraft
gz sim -s --headless-rendering gz-models/worlds/payload_aircraft.sdf > "$out/server.log" 2>&1 &
server=$!
pids=("$server")
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
sleep 3
gz service -s "$world/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 8000 \
  --req "sdf_filename: \"$out/rover.urdf\", name: \"payload_0\", pose: {position: {x: 0.60, y: 0.018, z: 0.025}}"
sleep 1
step() {
  gz service -s "$world/control" --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
    --timeout 5000 --req "pause: true, multi_step: $1"
  for ((i=0;i<60;i++)); do
    sleep 0.25
    if timeout 3 gz topic -t "$world/stats" --json-output -e -n 1 | grep -q '"paused":true'; then
      return
    fi
  done
  echo 'Gazebo timed out, inspect server.log' >&2
  exit 1
}
step 500
camera="$world/model/payload_0/link/camera_link/sensor/camera"
for item in "$camera/image:images" "$world/dynamic_pose/info:poses" "$camera/camera_info:info"; do
  gz topic -t "${item%:*}" --json-output -e > "$out/${item#*:}.jsonl" &
  pids+=("$!")
done
sleep 1
step 1100
# Back clear of the spar, arc toward +Y while reversing, then stop in the northwest.
gz topic -t /replay/drive -m gz.msgs.Twist -p 'linear: {x: -0.1}, angular: {z: 0}'
step 1250
gz topic -t /replay/drive -m gz.msgs.Twist -p 'linear: {x: -0.1}, angular: {z: -0.98}'
step 1150
gz topic -t /replay/drive -m gz.msgs.Twist -p 'linear: {x: -0.13}, angular: {z: 0}'
step 7420
gz topic -t /replay/drive -m gz.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}'
step 2400
sleep 1
wc -l "$out"/*.jsonl
