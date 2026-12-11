# R1 확인 결과 (2026-12-11 07:32)

r = 0.02 m, L = 0.1 m, wL = (v - L w/2)/r, wR = (v + L w/2)/r

| 항목 | 기대 | 측정 | 판정 |
|---|---|---|---|
| LED red | success, led_state=red | True, led_state=red | PASS |
| LED green | success, led_state=green | True, led_state=green | PASS |
| LED blue | success, led_state=blue | True, led_state=blue | PASS |
| LED off | success, led_state=off | True, led_state=off | PASS |
| LED 잘못된 색 거부 | success=False | success=False | PASS |
| 저수준: 왼쪽 바퀴만 5 rad/s | wL=+5.00 wR=+0.00 rad/s, v=+0.050 m/s, w=-1.00 rad/s | wL=+4.77 wR=+0.08, v=+0.049, w=-0.94 (sim 2.0s) | PASS |
| 저수준: 오른쪽 바퀴만 5 rad/s | wL=+0.00 wR=+5.00 rad/s, v=+0.050 m/s, w=+1.00 rad/s | wL=+0.07 wR=+4.92, v=+0.048, w=+0.95 (sim 2.0s) | PASS |
| 고수준: 전진 v=0.10 m/s | wL=+5.00 wR=+5.00 rad/s, v=+0.100 m/s, w=+0.00 rad/s | wL=+4.90 wR=+4.91, v=+0.098, w=+0.00 (sim 2.0s) | PASS |
| 고수준: 제자리 회전 w=+1.0 rad/s | wL=-2.50 wR=+2.50 rad/s, v=+0.000 m/s, w=+1.00 rad/s | wL=-2.34 wR=+2.35, v=-0.000, w=+0.94 (sim 2.0s) | PASS |
| 고수준: 곡선 v=0.08, w=-0.5 | wL=+5.25 wR=+2.75 rad/s, v=+0.080 m/s, w=-0.50 rad/s | wL=+5.12 wR=+2.73, v=+0.078, w=-0.47 (sim 2.0s) | PASS |
| 고수준: 정지 (0, 0) | wL=+0.00 wR=+0.00 rad/s, v=+0.000 m/s, w=+0.00 rad/s | wL=+0.00 wR=-0.00, v=-0.000, w=+0.00 (sim 2.0s) | PASS |
| 카메라 영상 | 320x240, >= 15 Hz (시뮬레이션 시간 기준) | (320, 240), 30.0 Hz, 60 frames | PASS |
