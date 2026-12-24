# 2026-12-22_static-two-agents-2m-black-tape

## 장면

static two-agents-2m black-tape

녹화 2026-12-22 10:58:52, 6.2초, `/ouster/points` 34장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 37건 (스캔 34장 중).

## 장면 설명

검정 절연테이프로 가린 두 에이전트가 약 2.1 m에 정지: agent 1(20도 무늬)이 (2.03, 0.45), agent 2(45도 무늬)가 (2.09, -0.06).

## 분석

launch 값(`tape_strip_depth` 0.15, `gate_tape_r2_min` 12)으로 녹화했다.
- 번호: `agent 1 acquired at x=2.03 y=0.45`, `agent 2 acquired at x=2.09 y=-0.06`. 번호 변경과 탈락 기록 없음.
- agent 2: 상태 줄 4개 모두 판정 2, 띠 간격 62 mm, 고반사 점 12~14개.
- agent 1: 상태 줄 10개 중 9개가 판정 1(간격 18~40 mm, 대부분 28~31), 1개가 판정 2(55 mm). 표 누적으로 번호는 유지됐다.
- agent 1의 고반사 점이 4~5개뿐이다(후보를 만드는 최소가 3개, 점 수 조건 값 16~21). 검정 띠가 반사 면적을 가린 탓이고, 조금만 더 멀거나 어둡게 읽히면 후보 자체가 안 생긴다.

## 기대 결과

노드 재생에서 A1이 (2.03, 0.45), A2가 (2.09, -0.06), `swapped`나 `renumbered` 없음.

