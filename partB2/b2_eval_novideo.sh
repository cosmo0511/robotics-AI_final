#!/bin/bash
# B-2 평가 1회. 사용법: bash /root/so101_lab/s3050/b2_eval.sh E-01 [제한시간(초), 기본 40]
ID="$1"; LIMIT="${2:-40}"
CKPT=/root/so101_lab/outputs/train/act_b2_g4/checkpoints/020000/pretrained_model
LOGDIR=/root/so101_lab/s3050/b2_eval_logs
export DISPLAY=:1

[[ "$ID" =~ ^E-[0-9]{2}$ ]] || { echo "시도 ID를 붙여 주세요. 예: bash $0 E-01"; exit 1; }
mkdir -p "$LOGDIR"
LOG="$LOGDIR/$ID.log"
[ -e "$LOG" ] && { echo "$ID 기록이 이미 있습니다($LOG). 다른 ID를 쓰세요."; exit 1; }
if pgrep -f "bin/lerobot-(record|teleoperate|rollout)" >/dev/null; then
  echo "다른 로봇 프로그램이 실행 중입니다. 먼저 종료하세요."; exit 1
fi

echo "시도 $ID · checkpoint 020000 · 제한 시간 ${LIMIT}초"
echo "follower를 준비 자세로 두고 큐브를 놓으세요. 실행 중에는 작업 공간에 손을 넣지 않습니다."
read -r -p "시작: Enter / 취소: Ctrl+C " || exit 1
echo "start $(date '+%F %T') limit=${LIMIT}s ckpt=020000" > "$LOG"

lerobot-rollout --strategy.type=base --policy.path="$CKPT" \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --task="Pick up the cube and put it in the box" \
  --fps=25 --duration="$LIMIT" --device=cuda --display_data=true 2>&1 | tee -i -a "$LOG"

echo "end $(date '+%F %T')" >> "$LOG"
echo "----------------------------------------"
echo "$ID 끝. 결과(성공/실패, 실패 유형, 걸린 시간)를 기록표에 적으세요. 로그: $LOG"
