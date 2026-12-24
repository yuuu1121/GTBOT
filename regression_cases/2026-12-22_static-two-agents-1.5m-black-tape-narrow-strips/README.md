# 2026-12-22_static-two-agents-1.5m-black-tape-narrow-strips

## 장면

static two-agents 1.5m black-tape-narrow-strips

녹화 2026-12-22 11:20:23, 6.2초, `/ouster/points` 34장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 36건 (스캔 34장 중).

## 장면 설명

검정 가림 띠의 폭을 좁힌 뒤 약 1.5 m에 둔 케이스. 두 에이전트가 정지: agent 1(20도 무늬)이 (1.40, 0.40), 거리 1.46 m. agent 2(45도 무늬)가 (1.49, -0.10), 거리 1.49 m.

## 분석

launch 값(`tape_strip_depth` 0.15, `gate_tape_r2_min` 12)으로 녹화했다.
- 번호: A1, A2가 처음부터 맞게 잡혔고 번호 변경, 탈락, 후보 거부 기록 없음.
- 고반사 점: agent 1이 26~39개, agent 2가 37~38개. 점 수 x 거리 제곱은 agent 1이 55~83, agent 2가 82~84.
- agent 1: 상태 줄 12개 모두 판정 1. 띠 간격 21~30 mm(기준 45 mm).
- agent 2: 상태 줄 2개 모두 판정 2. 띠 간격 78 mm. 2.1 m에서는 62 mm였다. 판정 2의 위쪽 한계는 90 mm이고, 넘으면 판정 없음(0)이 된다.
- 상태 줄은 2초에 한 번만 찍혀 agent 2의 표본이 2개뿐이다. 프레임별 분포는 보지 않았다.

## 기대 결과

노드 재생에서 A1이 (1.40, 0.40), A2가 (1.49, -0.10), `swapped`나 `renumbered` 없음.
