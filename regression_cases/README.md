# 탐지 회귀 테스트케이스

스텝블록 탐지(`ouster_cluster`)의 코드나 파라미터를 고치기 전후에, 여기 저장된 장면에서 탐지가 되는지 확인한다.
케이스 하나가 폴더 하나다. 폴더 이름은 `날짜_장면`으로 짓고, 증상이 아니라 장면(움직임, 거리, 방향)을 적는다.
증상과 원인은 고치면 사라지지만 장면은 계속 통과해야 하는 조건이기 때문이다.

케이스 목록은 따로 두지 않는다. 폴더 이름이 장면이고, 저장 당시 결과와 수정 이력은 각 폴더의 `README.md`에 있다.

## 폴더 구성

- `bag/` : 전체 토픽 녹화. 원본 `/ouster/points`가 들어 있어 10초에 약 1.5 GiB다. git에는 올리지 않는다(`.gitignore`).
- `bag.log` : 녹화기(`ros2 bag record`)가 찍은 줄. 토픽이 빠졌거나 bag이 안 닫혔을 때 본다.
- `step_block_node.params.yaml` : 녹화 시점의 노드 파라미터(`ros2 param dump`). 고치지 않는다.
- `replay_args.txt` : 위 파라미터를 `step_block_bag_eval` 인자로 옮긴 것. launch 값이 바뀌면 같이 고쳐서 현재 launch 값과 맞춰 둔다. 평가 도구가 받지 않는 노드 전용 파라미터(`max_targets`, `track_*`, `output_*` 등)는 빠져 있다.
- `README.md` : 장면, 기대 결과, 저장 당시 결과와 원인.

## 새 케이스 녹화

웹 페이지의 "테스트케이스 녹화"에서 장면 이름과 초를 넣고 녹화를 누르거나, 터미널에서 같은 스크립트를 실행한다.

```bash
~/hero_ws/src/gtbot_web/scripts/record_case.py -s 10 static close 0.6m
```

`bag/`, 파라미터, 재생 인자, 저장 당시 탐지 건수를 적은 `README.md`가 한 폴더에 생긴다. 시간은 1~120초다(원본 점군이 초당 약 120 MB). 녹화가 끝난 뒤 파라미터 저장까지 15초쯤 더 걸린다. 장면 설명과 기대 결과는 그 `README.md`에 직접 덧붙인다.

노드들은 `gtbot_web`의 공유메모리 DDS 프로필로 뜬다. 스크립트는 이를 맞춰 준다. 손으로 `ros2 bag record`나 `ros2 topic list`를 칠 때는 `FASTRTPS_DEFAULT_PROFILES_FILE`을 `gtbot_web`의 `config/fastdds_shm.xml`로 지정해야 토픽이 다 보이고 점군이 유실되지 않는다.

## 재생해서 확인

DDS 없이 bag만 읽으므로 실행 중인 로봇에 영향이 없다.

```bash
C=~/hero_ws/regression_cases/<케이스>
ros2 run ouster_cluster step_block_bag_eval $C/bag --icp --kf $(cat $C/replay_args.txt)
```

`Detector summary` 바로 아래 `input frames=N poses=M`의 M이 탐지된 프레임 수다.
`--param debug_gate_log=true`를 붙이면 프레임마다 탈락 사유가 stderr로 나온다.
파라미터 변경안은 뒤에 `--param 키=값`을 덧붙여 시험한다(뒤에 온 값이 이긴다).
코드 변경은 `colcon build --packages-select ouster_cluster` 뒤 같은 명령으로 확인한다.
평가 도구는 launch 파일을 읽지 않는다. launch 값을 바꾸면 모든 케이스의 `replay_args.txt`에서 같은 키를 같이 고친다.

## 노드로 재생 (트랙·슬롯까지)

평가 도구에는 트랙·슬롯 로직이 없어서 "A1이 A2로 바뀐다" 같은 증상은 보이지 않는다. 그럴 때는 실제 노드를 격리된 DDS 도메인(77)에서 띄워 bag을 재생한다. 실행 중인 로봇의 도메인과 섞이지 않는다.

```bash
~/hero_ws/regression_cases/node_replay.sh $C/bag                      # 지금 launch 값 그대로
~/hero_ws/regression_cases/node_replay.sh $C/bag kf_gate_chi2=10.0    # 값을 바꿔서
```

`agent N acquired`, `agent N lost` 줄이 나온다. 녹화 당시 실제로 어땠는지(검출기 로그, 스캔별 검출 위치와 KF 위치)는 `case_timeline.py $C/bag`으로 본다.

## 이름 없이 찍힌 케이스

웹 버튼으로 이름 없이 찍으면 폴더가 `날짜_시각`으로 생긴다. 분석한 뒤 폴더를 `날짜_moving|static_움직임과 거리_방향` 꼴의 장면 이름으로 바꾸고, 그 폴더 `README.md`에 장면, 분석, 재생 결과, 기대 결과를 적는다.

2026-12-21 전의 케이스는 무늬 없는 옛 테이프라서 에이전트 판정이 1이나 2로 섞여 읽힌다. 노드 재생은 `./node_replay.sh <bag> tape_pitch_split=0.0`으로 한다(검출 수를 보는 평가기는 그대로 둔다).

2026-12-21의 두 에이전트 케이스는 이전 가림 테이프로 찍었다. 그 무늬는 `tape_strip_depth=0.045`에서만 맞게 읽히므로 `replay_args.txt`에 그 값을 넣어 두었고, 노드 재생도 `./node_replay.sh <bag> tape_strip_depth=0.045`로 한다. 2026-12-22부터의 검정 절연테이프는 launch 값(0.15)을 쓴다.
