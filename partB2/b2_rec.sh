#!/bin/bash
# B-2 시연을 1개만 녹화한다. 사용법: bash /root/so101_lab/s3050/b2_rec.sh
ROOT=/root/so101_lab/data/so101_b2_g4
export DISPLAY=:1

count() { python -c "import json;print(json.load(open('$ROOT/meta/info.json'))['total_episodes'])" 2>/dev/null || echo 0; }

if pgrep -f "bin/lerobot-(record|teleoperate|rollout)" >/dev/null; then
  echo "다른 로봇 프로그램이 실행 중입니다. 먼저 종료하세요."; exit 1
fi

N=$(count)
EXTRA=()
if [ "$N" -gt 0 ]; then
  EXTRA=(--resume=true)
elif [ -e "$ROOT" ]; then
  echo "$ROOT 폴더는 있는데 저장된 시연이 없습니다. 녹화를 멈춥니다."; exit 1
fi

echo "지금까지 저장된 시연: ${N}개  →  이번 녹화: 에피소드 ${N}번"
echo "큐브와 두 팔을 준비 자세로 맞추세요. Enter를 누르면 follower가 바로 움직입니다."
read -r -p "시작: Enter / 취소: Ctrl+C " || exit 1

lerobot-record \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=leader_g4 \
  --dataset.repo_id=local/so101_b2_g4 --dataset.root="$ROOT" \
  --dataset.single_task="Pick up the cube and put it in the box" \
  --dataset.num_episodes=1 --dataset.episode_time_s=35 --dataset.reset_time_s=15 \
  --dataset.push_to_hub=false --dataset.no_stamp=true --dataset.fps=25 \
  --display_data=true "${EXTRA[@]}"

M=$(count)
echo "----------------------------------------"
if [ "$M" -gt "$N" ]; then echo "저장 완료. 총 ${M}개"; else echo "저장되지 않았습니다. 총 ${M}개 (위 오류 메시지를 확인하세요)"; fi
