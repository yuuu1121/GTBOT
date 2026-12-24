# 2026-12-21_static-two-agents-2.1m-id-tape-20deg-right-front-34deg-45deg-right-front-48deg

## 장면

static two-agents-2.1m id-tape-20deg-right-front-34deg 45deg-right-front-48deg

녹화 2026-12-21 18:07:34, 7.1초, `/ouster/points` 63장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 66건 (스캔 63장 중).

## 장면 설명

타깃 두 대가 약 2.1 m에 정지. 로봇 기준 -34도에 20도 간격 무늬(agent 1), -48도에 45도 간격 무늬(agent 2).
테이프에 걸리는 라이다 줄은 2줄, 1열은 6.3 mm다. 격리 도메인(77)에서 드라이버와 검출기를 직접 띄워 녹화했다.

## 분석

무늬로 두 에이전트를 가리는 기능(`tape_pitch_split`)의 기준 케이스다.
- agent 1 쪽: 가는 띠(14 mm)가 2열 남짓이라 5~10%만 패인다. 띠 간격 29~32 mm로 읽혀 agent 1. 평가기 63/63.
- agent 2 쪽: 굵은 띠(30 mm)가 깊게 패이고 간격 65 mm로 읽혀 agent 2.
- 같은 자리에서 12분 뒤 찍은 녹화는 반사율이 전체적으로 15~25 높았다. 고정 기준 150으로는 그때 agent 1의 띠가 전부 사라졌다. 그 녹화는 같은 결과라 지웠다.
- 노드 재생: `agent 1 acquired at x=1.76 y=-1.19`, `agent 2 acquired at x=1.47 y=-1.61`. `tape_pitch_split=0.02`로 억지로 뒤집으면 `agent 1 and agent 2 swapped by their tape`가 나오고 가는 띠 쪽이 agent 2가 된다(번호가 순서가 아니라 판정을 따른다는 확인).

## 기대 결과

평가기 63/63 검출. 노드 재생에서 A1이 (1.76, -1.19), A2가 (1.47, -1.61), 맞바꿈 없음.
