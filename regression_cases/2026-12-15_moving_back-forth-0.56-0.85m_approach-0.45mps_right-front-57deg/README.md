# 2026-12-15_moving_back-forth-0.56-0.85m_approach-0.45mps_right-front-57deg

## 장면

메인봇은 정지. 대상 블록이 오른쪽 앞(-57도) 0.56 m와 0.85 m 사이를 두 번 오간다. 다가올 때 약 0.45 m/s다. 웹 버튼으로 `case1`이라는 이름으로 녹화했고(원래 폴더 `2026-12-15_case1`), 분석 뒤 장면 이름으로 바꿨다.

녹화 2026-12-15 16:29:46, 13.9초, `/ouster/points` 134장. 코드 `0b218ab-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 136건 (스캔 134장 중).

## 장면과 기대 결과 (2026-12-15 추가)

메인봇은 정지, 대상 블록이 0.56 m에서 0.85 m로 멀어졌다가 약 0.45 m/s로 다가온다(두 번).
녹화 당시(`kf_accel_std` 0.7)에는 다가오는 순간 KF가 측정을 거부해 같은 블록에 A2 트랙이 생겼다.
`replay_args.txt`는 수정 뒤 값(`kf_accel_std=2.0`)이다. 녹화 당시 값은 `step_block_node.params.yaml`에 있다.

- 평가 도구 재생: 검출 132/134, KF 거부 0.
- 노드 재생(격리 도메인에서 `step_block.launch.py` + `ros2 bag play`): 로그에 "agent 1 acquired" 한 번만, "agent 2 acquired" 없음.
- 2026-12-15 트랙 위치 수정 뒤: `../node_replay.sh bag kf_accel_std=0.7`(녹화 당시 값)에서도 "agent 2 acquired"가 없다. 고치기 전에는 A2로 갈렸다. 그 조건에서 `pose_kf`는 여전히 ICP와 최대 0.55 m, 9스캔 연속 어긋난다.
