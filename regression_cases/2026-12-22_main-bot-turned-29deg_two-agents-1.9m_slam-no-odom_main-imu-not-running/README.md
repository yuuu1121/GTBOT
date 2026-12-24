# 2026-12-22_main-bot-turned-29deg_two-agents-1.9m_slam-no-odom_main-imu-not-running

## 장면

main-bot turned 29deg, two agents 1.9m, slam no odom, main imu not running

녹화 2026-12-22 13:59:11, 9.9초, `/ouster/points` 92장. 코드 `240fae2-dirty`.

## 저장 당시 결과

`/step_block/pose_kf` 91건 (스캔 92장 중).

## 장면 설명

사용자가 메인봇을 제자리에서 돌린 녹화. 두 에이전트는 약 1.9 m에 정지. 웹 화면에서 장면 전체가 메인봇과 같이 돌아 보였다.

## 분석

- 메인봇 회전: 라이다 자이로 z를 적분하면 9.9초 동안 29도.
- 검출 결과(라이다 기준): agent 1이 (1.84, 0.37) -> (1.91, -0.41), 방위 11 -> -12도. agent 2가 (1.91, -0.30) -> (1.64, -1.00), 방위 -9 -> -31도. 거리는 1.88~1.95 m로 그대로. 두 물체가 같은 방향으로 22~23도 돌았으므로 움직인 것은 메인봇이다.
- SLAM: `/rko_lio/odom`이 0건. `rko_lio_online_node` 로그는 `Registration lidar buffer limit reached. Dropping oldest buffered frame.`만 192번. rko_lio는 `/imu/slam`(메인봇의 HWT9053, `gtbot_slam/rko_lio.yaml`)을 받아야 위치를 내는데 그 토픽의 발행자가 없었다(녹화에도 `/imu/slam`, `/imu/data_raw`가 없고, 웹의 IMU 프로세스가 돌고 있지 않았다).
- 웹 서버는 SLAM 위치가 하나도 없으면 점군과 표적을 라이다 기준 그대로 보낸다(`web_server.py`의 `if self.slam_poses:`). 그래서 메인봇을 돌리면 화면 전체가 돈다.
- `/tf`에는 `base_link -> imu_link`만 1766건(에이전트 두 대의 IMU 필터가 낸 것으로 보임). `odom -> base_link`는 없다.
- 이 녹화에는 `/agent1/imu/data_filtered`가 877건 들어 있다(같은 날 앞서는 발행자가 없었다).

## 기대 결과

메인봇의 IMU를 켠 상태에서 같은 동작을 하면 `/rko_lio/odom`이 나오고 웹의 장면은 돌지 않아야 한다. 이 bag에는 `/imu/slam`이 없어 재생으로는 SLAM을 확인할 수 없다. 검출기 노드 재생은 돌리지 않았다.

## IMU가 켜지지 않은 이유 (같은 날 추가 확인)

웹이 IMU 프로그램을 `external`(터미널에서 실행됨)로 판정해 전부 켜기에서 건너뛰었다. 에이전트 로봇의 IMU 드라이버가 네임스페이스 없이 `/hwt9053_node`로 떠 있어 메인봇 것으로 착각한 것이다. `web_server.py`가 `/imu/data_raw` 발행자가 있을 때만 메인봇 IMU를 켜진 것으로 보도록 고쳤다.
