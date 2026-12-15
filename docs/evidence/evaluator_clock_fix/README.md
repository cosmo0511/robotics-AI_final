# mission_evaluator `/clock` 경쟁 조건 재현 시험 (커밋 2eaacd3)

`tools/jazzy_test/py/race_test.py`: latched `/mission/state`(DRIVING) 를 먼저 보내고 4 s 동안 `/clock` 없이 둔 뒤,
시뮬레이션 시각 100 s 부터 시계를 돌려 108.0 s 에 LOADING, 127.5 s 에 DONE 을 보낸다. 기대값은 주행 8.00 s, 적재 19.50 s.

| 파일 | 코드 | t_drive / t_load / t_total (s) |
|---|---|---|
| `before_fix.csv` | 수정 전 (51df23f) | 108.05 / 19.50 / 127.55 (오류 재현) |
| `after_fix.csv` | 수정 후 (2eaacd3) | 8.05 / 19.50 / 27.55 |

0.05 s 차이는 시계 한 칸(0.05 s)이다. 실행: `ROS_DOMAIN_ID=88 tools/jazzy_test/ros_jazzy.sh "python3 /jz/race_test.py /home/u/duckie_tests/race.csv"`
