# R1 확인 결과 (2026-12-11 02:58)

> 실행 환경: Isaac Sim 6.2 headless, **CPU PhysX, `--no-camera`** (이 PC 는 NVIDIA 드라이버 미로딩으로 RTX 렌더링 불가).
> 바퀴·LED 서비스 결과는 Isaac 물리에서 측정한 실제 값. 카메라 항목 FAIL 은 카메라를 끈 상태라서이며, GPU PC 에서 `ros2 run duckie_control r1_check` 로 다시 측정해 교체할 것.
> LED 의 *화면 색* 은 GPU 렌더링 화면 캡처로 별도 확인.

r = 0.02 m, L = 0.1 m, wL = (v - L w/2)/r, wR = (v + L w/2)/r

| 항목 | 기대 | 측정 | 판정 |
|---|---|---|---|
| LED red | success, led_state=red | True, led_state=red | PASS |
| LED green | success, led_state=green | True, led_state=green | PASS |
| LED blue | success, led_state=blue | True, led_state=blue | PASS |
| LED off | success, led_state=off | True, led_state=off | PASS |
| LED 잘못된 색 거부 | success=False | success=False | PASS |
| 저수준: 왼쪽 바퀴만 5 rad/s | wL=+5.00 wR=+0.00 rad/s, v=+0.050 m/s, w=-1.00 rad/s | wL=+4.81 wR=+0.07, v=+0.049, w=-0.94 (sim 2.0s) | PASS |
| 저수준: 오른쪽 바퀴만 5 rad/s | wL=+0.00 wR=+5.00 rad/s, v=+0.050 m/s, w=+1.00 rad/s | wL=+0.06 wR=+4.92, v=+0.048, w=+0.95 (sim 2.0s) | PASS |
| 고수준: 전진 v=0.10 m/s | wL=+5.00 wR=+5.00 rad/s, v=+0.100 m/s, w=+0.00 rad/s | wL=+4.90 wR=+4.91, v=+0.098, w=+0.00 (sim 2.0s) | PASS |
| 고수준: 제자리 회전 w=+1.0 rad/s | wL=-2.50 wR=+2.50 rad/s, v=+0.000 m/s, w=+1.00 rad/s | wL=-2.34 wR=+2.35, v=-0.000, w=+0.94 (sim 2.0s) | PASS |
| 고수준: 곡선 v=0.08, w=-0.5 | wL=+5.25 wR=+2.75 rad/s, v=+0.080 m/s, w=-0.50 rad/s | wL=+5.10 wR=+2.73, v=+0.078, w=-0.47 (sim 2.0s) | PASS |
| 고수준: 정지 (0, 0) | wL=+0.00 wR=+0.00 rad/s, v=+0.000 m/s, w=+0.00 rad/s | wL=+0.00 wR=-0.00, v=-0.000, w=+0.00 (sim 2.0s) | PASS |
| 카메라 영상 | 320x240, >= 15 Hz (시뮬레이션 시간 기준) | None, 0.0 Hz, 0 frames | FAIL |
