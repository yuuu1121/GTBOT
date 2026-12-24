# 2026-12-22_static-two-agents-black-tape-narrow-strips

## 장면

static two-agents black-tape-narrow-strips

녹화 2026-12-22 11:15:00, 6.1초, `/ouster/points` 35장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 36건 (스캔 35장 중).

## 장면 설명

검정 가림 띠의 폭을 좁힌 뒤의 케이스. 두 에이전트가 약 2.1 m에 정지: agent 1(20도 무늬)이 (2.09, 0.49), agent 2(45도 무늬)가 (2.09, -0.06).

## 분석

launch 값(`tape_strip_depth` 0.15, `gate_tape_r2_min` 12)으로 녹화했다.
- 번호: A1, A2가 처음부터 맞게 잡혔고 번호 변경과 탈락 기록 없음.
- 고반사 점: agent 1이 10~14개(띠를 좁히기 전 같은 거리에서 4~5개), agent 2가 21~24개(전 12~14개).
- agent 1: 상태 줄 11개 중 10개가 판정 1. 띠 간격은 25~29 mm가 7개, 41 mm가 3개이고, 1개는 57 mm로 판정 2. 41 mm는 기준 45 mm에 가깝다.
- agent 2: 3개 모두 판정 2, 간격 62 mm.

## 기대 결과

노드 재생에서 A1이 (2.09, 0.49), A2가 (2.09, -0.06), `swapped`나 `renumbered` 없음.

