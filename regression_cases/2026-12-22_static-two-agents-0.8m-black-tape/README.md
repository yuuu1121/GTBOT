# 2026-12-22_static-two-agents-0.8m-black-tape

## 장면

static two-agents-0.8m black-tape

녹화 2026-12-22 10:54:52, 6.1초, `/ouster/points` 57장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 58건 (스캔 57장 중).

## 장면 설명

가림 테이프를 검정 절연테이프로 바꾼 뒤의 첫 케이스. 두 에이전트가 약 0.8 m에 정지: agent 1(20도 무늬)이 (0.84, 0.35), agent 2(45도 무늬)가 (0.90, -0.16).

## 분석

- 녹화 당시(launch `gate_tape_r2_min` 20): agent 2만 잡혔다. agent 1 후보는 폭 비율 0.56, 맞춤 오차 3.7 mm, 계단까지 정상인데 `reject tape count`로만 떨어졌다. 검정 띠가 반사 면적을 가려 고반사 점이 30~31개, 조건 값이 19~20이다.
- `gate_tape_r2_min=12.0`으로 노드 재생: `agent 1 acquired at x=0.84 y=0.35`, `agent 2 acquired at x=0.90 y=-0.16`. agent 1은 띠 간격 26 mm로 판정 1, agent 2는 53~55 mm로 판정 2.
- 띠 깊이 기준 `tape_strip_depth` 0.15로 녹화했다. 0.045에서는 다른 거리(1.4 m)에서 agent 2가 1로 읽혔다.

## 기대 결과

launch 값(12, 0.15)으로 노드 재생 시 A1이 (0.84, 0.35), A2가 (0.90, -0.16), `reject tape count` 없음.

