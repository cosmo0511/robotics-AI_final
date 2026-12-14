#!/bin/bash
# B-2 평가 1회 (손목 카메라 영상 저장). 사용법: bash /root/so101_lab/s3050/b2_eval.sh E-01 [제한시간(초), 기본 40]
ID="$1"; LIMIT="${2:-40}"
CKPT=/root/so101_lab/outputs/train/act_b2_g4/checkpoints/020000/pretrained_model
ROOT="${B2_EVAL_ROOT:-/root/so101_lab/data/rollout_b2_g4_eval}"
PORT="${B2_PORT:-/dev/ttyACM1}"
LOGDIR=/root/so101_lab/s3050/b2_eval_logs
unset DISPLAY WAYLAND_DISPLAY   # 맥 터미널에서 키(n=저장·끝, q=끝)를 받게 한다. 영상은 이미 떠 있는 Rerun 창(:1)으로 보낸다

[[ "$ID" =~ ^E-[0-9]{2}$ ]] || { echo "시도 ID를 붙여 주세요. 예: bash $0 E-01"; exit 1; }
mkdir -p "$LOGDIR"; LOG="$LOGDIR/$ID.log"
[ -e "$LOG" ] && { echo "$ID 기록이 이미 있습니다($LOG). 다른 ID를 쓰세요."; exit 1; }
if pgrep -f "bin/lerobot-(record|teleoperate|rollout)" >/dev/null; then echo "다른 로봇 프로그램이 실행 중입니다. 먼저 종료하세요."; exit 1; fi

count() { python -c "import json;print(json.load(open('$ROOT/meta/info.json'))['total_episodes'])" 2>/dev/null || echo 0; }
N=$(count); EXTRA=()
if [ "$N" -gt 0 ]; then EXTRA=(--resume=true)
elif [ -e "$ROOT" ]; then echo "$ROOT 폴더는 있는데 저장된 시도가 없습니다. 멈춥니다."; exit 1; fi

echo "시도 $ID · checkpoint 020000 · 제한 ${LIMIT}초 · 영상 저장 번호 ${N}번"
echo "follower를 준비 자세로 두고 큐브를 놓으세요. 실행 중에는 작업 공간에 손을 넣지 않습니다."
echo "성공이 확정되면 이 터미널에서 n (Enter 없이). r 은 누르지 마세요(시도가 지워짐)."
read -r -p "시작: Enter / 취소: Ctrl+C " || exit 1
echo "start $(date '+%F %T') limit=${LIMIT}s ckpt=020000 episode=$N" > "$LOG"

lerobot-rollout --strategy.type=episodic --policy.path="$CKPT" \
  --robot.type=so101_follower --robot.port="$PORT" --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --dataset.repo_id=local/rollout_b2_g4_eval --dataset.root="$ROOT" \
  --dataset.single_task="Pick up the cube and put it in the box" \
  --dataset.num_episodes=1 --dataset.episode_time_s="$LIMIT" --dataset.reset_time_s=0 \
  --dataset.push_to_hub=false --dataset.fps=25 \
  --fps=25 --device=cuda --display_data=true "${EXTRA[@]}" 2>&1 | tee -i -a "$LOG"

M=$(count)
echo "end $(date '+%F %T') episodes=$M" >> "$LOG"
echo "----------------------------------------"
if [ "$M" -gt "$N" ]; then echo "$ID 끝. 영상 저장됨 (에피소드 $N번, 총 ${M}개)"; else echo "$ID 끝. 영상이 저장되지 않았습니다. 위 메시지를 확인하세요."; fi
echo "결과(성공/실패, 실패 유형)를 알려 주세요. 로그: $LOG"
