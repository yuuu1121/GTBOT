# 2026-12-22_static-two-agents-0.8m-black-tape-narrow-strips

## 장면

static two-agents 0.8m black-tape-narrow-strips

녹화 2026-12-22 11:25:04, 6.2초, `/ouster/points` 38장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 40건 (스캔 38장 중).

## 장면 설명

검정 가림 띠의 폭을 좁힌 뒤 가까이 둔 케이스. 두 에이전트가 정지: agent 1(20도 무늬)이 (0.65, 0.35), 거리 0.74 m. agent 2(45도 무늬)가 (0.87, -0.23), 거리 0.90 m.

## 분석

launch 값(`tape_strip_depth` 0.15, `gate_tape_r2_min` 12)으로 녹화했다.
- 번호: agent 2가 먼저, 이어서 agent 1이 맞는 번호로 잡혔다. 번호 변경, 탈락, 후보 거부 기록 없음. agent 2 물체는 확정 전 잠깐 0번 칸에 있다가 판정이 선 뒤 2번으로 확정됐다.
- 고반사 점: agent 1이 85~98개, agent 2가 100~107개. 점 수 x 거리 제곱은 agent 1이 47~54, agent 2가 81~87. 띠를 좁히기 전 같은 거리에서 agent 1은 30~31개, 값 19~20이었다.
- agent 1: 상태 줄 11개 모두 판정 1, 띠 간격 28 mm.
- agent 2: 상태 줄 15개 모두 판정 2, 띠 간격 53 mm.

## 기대 결과

노드 재생에서 A1이 (0.65, 0.35), A2가 (0.87, -0.23), `swapped`나 `renumbered` 없음.
