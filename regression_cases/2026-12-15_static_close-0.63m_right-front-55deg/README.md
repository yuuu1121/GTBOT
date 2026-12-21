# 2026-12-15 정지 표적, 근거리 0.63 m, 우전방 55°

## 장면

녹화 2026-12-15 15:57:50 KST, 12.9초, `/ouster/points` 127장(128x2048, 10 Hz). 코드 `GTBOT-MAIN` 0b218ab + 미커밋 변경.
`ros2 launch gtbot_web web.launch.py`에서 웹 버튼으로 드라이버, `step_block_node`(`agent_imu:=false`), IMU, GNSS, rko_lio를 띄운 상태.

아래 값은 bag에서 계산한 것이다(게이트를 푼 재생 결과 기준).

| 항목 | 값 |
|:---|:---|
| 표적 수 | 1개, 정지 (KF 평균 속도 0.0004 m/s) |
| 블록 중심, 라이다 프레임 | x=-0.358, y=+0.520, z=-0.243 m, heading 57.5° |
| 블록 중심, 로봇 프레임(`base_link`) | 전방 0.358 m, 우측 0.520 m → 거리 0.63 m, 우전방 55° |
| 테이프 중심까지 거리 | 0.49 m (블록 몸체보다 약 9 cm 가깝게 측정됨) |
| 테이프 높이 | z=-0.26..-0.17 m (라이다 기준) |
| 자선 기울기 | roll 1.2°, pitch -1.9° |
| 기타 | 2.05 m 거리, z=-1.19..-1.13 m 에 반사율 150 이상 점 약 50개짜리 물체가 하나 더 있음(`preprocess_z_min=-0.31` 아래라 검출 대상 밖) |

물 위인지 육상인지, 어느 에이전트의 표적인지는 bag으로 알 수 없어 적지 않았다(GNSS는 NoFix, 위성 0개).

## 기대 결과

표적이 매 프레임 탐지되고 `/step_block/pose_kf`가 10 Hz로 나온다.
참고값(같은 bag, `gate_tape_r2_min=0`): 검출 127/127, ICP 125/127, 위치 표준편차 x 0.8 mm, y 0.7 mm.

## 저장 당시 결과

`/step_block/pose*` 0건. 재생에서도 0/127이고 탈락 사유는 127프레임 모두 `reject tape count`다.

- 게이트: `tape_count * range^2 >= gate_tape_r2_min(40)` (`step_block_detect.hpp:1007`). 이 장면의 값은 31.8~37.4.
- 표적 영역에서 반사율 100 이상인 테이프 화소는 513개인데 `anchor_refl_min=150`을 넘는 것은 133개다(100~124: 49, 125~149: 331, 150~174: 126, 175~199: 7). 문턱이 테이프 반사율 분포 한가운데에 걸려 있다.
- 거리는 테이프 중심(0.49 m)으로 재는데 블록 몸체(0.58~0.63 m)보다 가깝게 나와 `range^2`도 작다.
- 나머지 게이트는 전부 통과한다: `low_width` 0.113~0.133, `width_ratio` 0.56~0.64, `rms` 6~8.5 mm, `offset` 19~26 mm.

같은 bag에서 값 하나만 바꾼 재생 결과:

| 변경 | 검출 프레임 |
|:---|:---|
| 없음(녹화 당시 값) | 0/127 |
| `gate_tape_r2_min=30` | 126/127 |
| `gate_tape_r2_min=20` | 127/127 |
| `gate_tape_r2_min=0` | 127/127 |
| `anchor_refl_min=125` | 127/127 |

## 수정 이력

- 2026-12-15: `step_block.launch.py`의 `gate_tape_r2_min` 40 → 20. `replay_args.txt`도 20으로 맞췄다(녹화 시점 값 40은 `step_block_node.params.yaml`에 그대로 있다). 재생 결과 검출 127/127, ICP 125/127.

## 재생

```bash
C=~/hero_ws/regression_cases/2026-12-15_static_close-0.63m_right-front-55deg
ros2 run ouster_cluster step_block_bag_eval $C/bag --icp --kf $(cat $C/replay_args.txt) --param debug_gate_log=true
```
