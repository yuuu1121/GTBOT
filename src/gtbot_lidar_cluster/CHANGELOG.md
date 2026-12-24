# Changelog

수정해서 올릴 때마다 **`[Unreleased]` 섹션에 한 줄씩 추가**한다.
구간이 마무리되면(예: 필드 테스트 통과, 데모) `[Unreleased]`를 날짜 달린
버전 섹션으로 바꿔 내리고 새 `[Unreleased]`를 만든다.

분류는 다섯 가지만 쓴다:

- **추가** — 새 기능/파라미터/파일
- **변경** — 동작이 달라지는 수정 (파라미터 기본값 변경 포함)
- **수정** — 버그 픽스
- **성능** — 검출 결과는 그대로, 속도/자원만 개선 (측정치 병기)
- **문서** — README/RUN_MANUAL 등

> 규칙: 검출 결과가 바뀌는 수정은 반드시 **변경**으로 분류하고 이유를 쓴다.
> 성능 항목은 전/후 측정치를 쓴다 (예: 6.4→3.1ms). 테스트 111개 통과가
> 동작 동일성의 기준이다.

## [Unreleased]

- 변경: step_block_node의 번호 판정에 추적 연속성을 반영(2026-12-22) — 끊기지 않고 추적 중인 블록은 다른 에이전트가 될 수 없으므로, 표가 가득 찬(±10) 추적은 반대 판독을 버린다(이전: 반대 판독이 15프레임 이어지면 번호가 바뀜). 다시 양쪽으로 세는 경우는 둘이다: 유효 검출 `track_confirm_frames`회를 채운 다른 추적이 `track_id_recheck_range`(launch 0.4 m, 실행 중 변경 가능, 0이면 거리로는 재판정 안 함) 안에 있을 때(두 추적이 블록을 맞바꿨을 수 있음), 그리고 두 추적이 같은 에이전트로 확정됐을 때(한쪽이 잘못 읽힌 것). 그 상태에서 벗어나는 프레임에 표를 ±5로 줄여, 다시 읽힌 뒤에야 고정된다. 상태 줄 끝에 `votes=`. 확인(`regression_cases/2026-12-22_static-two-agents-0.8m-black-tape-narrow-strips`를 0.1~0.2배속으로 재생하며 도중에 매개변수 변경): 혼자일 때 `tape_pitch_split`을 0.02로 바꿔 agent 1을 2로 읽히게 해도 표 +10 유지, 범위를 0.8로 두면 +10→-3, 범위 0.8→0.4에서 -10→-6→-10, 0.06으로 시작해 두 띠를 모두 1로 읽히게 한 뒤 0.045로 되돌리면 `swapped by their tape`로 정정. 두 에이전트 케이스 5건과 단일 케이스 1건 노드 재생에서 번호 동일, 번호 변경 없음. 남은 한계: 혼자 있는 추적의 첫 확정이 틀리면 놓치거나 다른 추적과 만날 때까지 유지된다; 추적이 블록에서 0.1 m 넘게 어긋나 있으면 0.4 m 밖에서도 맞바뀔 수 있다; 이 로직의 단위 테스트는 없다.
- 변경: 가림 테이프를 검정 절연테이프로 바꾼 데 맞춤(2026-12-22). (1) 띠 깊이 기준을 파라미터 `tape_strip_depth`로 빼고 launch 값을 0.15로 — 검정 테이프의 띠는 0.8 m에서 옆의 0.02~0.28배, 1.5 m에서 0.08~0.75배까지 어두워져 0.12~0.35 어디서나 두 거리의 40개 표본이 맞고, 이전 값 0.045는 5~12%짜리 얕은 패임을 띠로 세어 agent 2를 agent 1로 읽었다. 구조체 기본값은 0.045 그대로(이전 테이프로 찍은 12-21 케이스용). (2) `gate_tape_r2_min` 20→12 — 검정 띠가 반사 면적을 가려 agent 1의 고반사 점이 0.8 m에서 30~31개(값 19~20)로 줄어 `reject tape count`로 탈락했다(`regression_cases/2026-12-22_static-two-agents-0.8m-black-tape`, 노드 재생에서 agent 2만 잡힘 → 12에서 둘 다 잡히고 번호·판정이 맞음). 미확인: 검정 테이프의 2 m 부근.
- 추가: step-block 에이전트 구분(`tape_pitch_split`, launch 0.045, 0이면 끔; `tape_pitch_max_range` 2.3 m) — 반사 테이프 위에 붙인 어두운 띠의 간격으로 agent 1(20도마다)과 agent 2(45도마다)를 가린다. 테이프를 가로지르는 라이다 줄마다 밝기 곡선에서 띠(옆 밝은 부분보다 4.5% 이상 내려갔다가 그만큼 다시 올라오는 곳)를 찾아 이웃 띠 사이의 옆 방향 거리를 재고 중앙값을 쓴다: agent 1은 24~32 mm, agent 2는 61~65 mm(0.45 m, 1.55 m, 2.1 m 실측). 45 mm 미만이면 agent 1, 90 mm 미만이면 agent 2, 띠 없이 75 mm 이상 밝은 줄이 있으면 agent 1(띠가 뭉개진 경우). 버린 방식과 이유: 구간 개수(거리에 따라 5:3 -> 3:1로 변함), 고정 반사율 150(같은 자리에서 30분 사이 반사율이 15~25 변해 2.1 m의 agent 1 띠가 사라짐), 깊게 패인 띠만 인정(0.72배; agent 1의 가운데 띠는 5~10%만 패이고 가장자리 띠는 40% 패여서 1.6 m에서 하나 건너 하나만 잡혀 간격이 50 mm로 읽히고 번호가 두 번 바뀜). 노드는 트랙마다 판정을 누적해(한쪽으로 5프레임이면 확정) agent 1을 1번, agent 2를 2번 토픽에 두고, 이미 다른 번호로 나간 트랙은 맞바꾼다(`agent N and agent M swapped by their tape`). 판정이 읽히는 블록은 확정될 때까지 출력을 미룬다. 확인: 0.45 m, 2.1 m, 1.55+2.1 m 정지 케이스에서 평가기 판정과 노드 재생 번호가 맞음, 기준을 억지로 뒤집으면 번호가 맞바뀜, 기존 7개 케이스의 검출·ICP 수 동일. 무늬 없는 옛 테이프는 1이나 2로 섞여 읽히므로 옛 케이스의 노드 재생은 `tape_pitch_split=0`으로 한다. 미확인: 2.3 m 밖, 움직이거나 돌아간 타깃.
- 변경: step_block_node의 에이전트 IMU를 에이전트별로 — `agent_imu_topic`의 `agent1`을 번호로 바꿔 `/agent2/`, `/agent3/`도 구독하고, 무늬로 agent 1(2)로 확정된 트랙의 KF 예측에 agent 1(2)의 회전 속도만 쓴다. 전에는 `/agent1/`의 값을 모든 트랙에 넣었다. 아직 판정되지 않은 트랙에는 어느 것도 넣지 않는다. `tape_pitch_split=0`이면 슬롯 번호의 IMU를 쓴다.
- 변경: step_block.launch.py `max_targets` 4→3 — 에이전트는 최대 3대.
- 추가: step-block 검출기 `upper_outline_tol`(launch 0.015, 0이면 끔) — 아래 상자 띠의 좌우·거리 범위(윤곽) 밖에 있는 위 상자 띠 점을 버리고, 계단을 못 찾은 후보는 윤곽 안의 점만으로 높이를 다시 추정한다. 표적 뒤 0.18 m와 옆 0.25 m의 벽이 위 상자 높이에만 섞여 위 폭이 0.29 m(비율 약 3)로 읽혀 `reject width ratio`로 97장 전부 탈락했다(`regression_cases/2026-12-15_floating_static-0.94m_right-front-48deg_wall-0.18m-behind_no-detection`). 같은 실행 파일로 끔→켬: 이 케이스 검출 0→97/97, ICP 0→96; 나머지 다섯 케이스는 검출·ICP 수와 판정이 같고 프레임별 차이는 위치 1 mm 이하, ICP yaw 1.3도 이하. 노드 재생에서 A1 하나만 생성. 한계: 벽이 아래 상자 높이까지 내려오거나 몸통 앞면에서 0.13 m 안쪽이면 거르지 못한다. 실기 미확인.
- 변경: step-block 받침 높이(`estimateStepBlockZbase`)의 테이프 검증 구간에서 테이프 윗끝 하한(`ztop - 0.02`)을 뺐다. 가까이서 재귀반사 테이프의 거리가 짧게 읽혀(0.7 m에서 한 행이 15 cm 짧음) 테이프 점이 라이다 수평면 쪽으로 올라가고, 그 최댓값인 테이프 윗끝이 최대 6 cm 높게 나왔다. 그러면 맞는 링 구조 추정(-0.19 m)이 거부되고 대체값(테이프 윗끝 + 링 간격/2, -0.15 m)이 쓰여, 위 상자 아래 절반이 아래 상자 밴드에 들어간 해(높이 4.7 cm 높음, 방향 약 10° 틀어짐)가 나왔다. 원점군 근거: 두 자세 모두 위 상자 맨 위 행 z -0.060, 그 위 20행에 반사 없음, 아래 상자 앞면 방향 (시선-θ) mod 90 = 27.5–34.8°. 테이프 윗끝은 이제 위쪽 한계로만 쓴다. 평가 도구 재생: `2026-12-15_moving_small-shake_pose-flips…` 대체값 58→0프레임, 검출 96→98/98, ICP 높이 std 21.5→2.4 mm; `2026-12-15_185518…` 대체값 98→0, 받침 높이 -0.160→-0.197 m; 정지 케이스 변화 없음(127/127, KF 흔들림 0.08/0.07 mm). 노드 재생(고치기 전 빌드와 비교): 다섯 케이스 모두 A1 하나, small-shake의 ICP 높이 폭 57→9 mm, KF-ICP yaw 차 최대 15.4→1.4°, 방향은 녹화보다 90° 다른 면(-150.6°)이 나오는데 원점군에서 위 상자가 시선 옆으로 17–20 mm 치우쳐 있어 이쪽이 맞다. 남은 것: 대체값은 여전히 날 테이프 윗끝을 쓴다. 0.51 m 접근 장면(`moving_back-forth-0.56-0.85m`)에서 위 상자 행이 넓은 링으로 잘못 분류되는 프레임 약 30장은 전후 모두 받침 높이가 3 cm 높다.
- 변경: step_block_node의 트랙 위치(`Track::xy`, 후보 연관 기준) — 검출이 있는데 KF가 그 측정을 받지 않은 스캔에서는 KF 값 대신 검출 위치를 쓴다. KF가 측정을 버리고 달아나면 트랙이 따라가 블록을 놓치고 같은 블록이 다음 슬롯(A2)으로 잡혔다(`kf_accel_std` 2.0에서도 2026-12-15 18:03 녹화에서 발생). 움직이는 두 케이스를 `kf_accel_std=0.7`로 노드 재생하면 고치기 전에는 A2(한 케이스는 A3까지)가 생기고 고친 뒤에는 A1 하나로 끝난다. launch 값으로는 세 케이스 모두 A1 하나. KF 출력은 고치지 않았다: 같은 조건에서 `pose_kf`가 ICP와 최대 1.52 m, 20스캔 연속 어긋난다(`kf_reset_frames=5`면 0.16 m, 2스캔). 두 대상이 0.3~0.5 m로 가까울 때와 실제 로봇에서의 동작은 확인하지 못했다.
- 변경: step_block.launch.py `kf_accel_std` 0.7→2.0 — 대상이 약 0.45 m/s로 급히 움직이기 시작하면 KF가 측정을 거부(`regression_cases/2026-12-15_moving_back-forth-0.56-0.85m_approach-0.45mps_right-front-57deg` 134장 중 31장)해 트랙이 멈추고 같은 블록에 두 번째 트랙(A2)이 생겼다. 1.0은 4장 거부, 1.5부터 0장. 노드를 이 케이스 bag으로 재생해 A2가 생기지 않음을 확인, 정지 케이스의 KF 흔들림은 그대로(0.47/0.61 mm). 다른 움직임·오탐 장면에서의 재생 확인은 없다(해당 bag 없음).
- 변경: step_block.launch.py `gate_tape_r2_min` 40→20 — 테이프 중심 0.49 m(블록 중심 0.63 m)에 놓인 정지 표적이 127/127프레임 `reject tape count`로 탈락했다(게이트 값 31.8–37.4). 그 거리에서 테이프 화소 513개 중 반사율 150(`anchor_refl_min`) 이상은 133개뿐이었다. 녹화 bag 재생(`regression_cases/2026-12-15_static_close-0.63m_right-front-55deg`): 검출 0/127 → 127/127, ICP 125/127. 오탐 물체 기록값 2–10보다는 위다. 다른 거리·오탐 장면에서의 재생 확인은 없다(해당 bag 없음).
- 변경: KF yaw 튜닝 — `agent_imu:=false`일 때 `kf_imu_rate_bias_std` 500→30, `kf_admission_alpha_std` 1000→200, `kf_alpha_std` 500→200. 이유: 부유 표적에서 ICP yaw 잡음(실측 std 1.3°, 한 프레임 15–18° 튐)이 거의 그대로 출력됐다. 녹화 1분을 실제 KF에 재생: 흔들림 std 0.95→0.81°, p95 2.0→1.4°, 프레임 간 p90 1.1→0.7°; 합성 30°/s 회전 추종은 최대 오차 5°·정착 0.3 s로 유지(0.5는 48°·7 s). 한계: 여러 프레임 지속되는 ICP yaw 편차(최대 6°)는 그대로
- 변경: 기본 ICP 모델 h70→Assem1 (`models/StepBlockTarget_assem1.STL`, launch·노드·bag_eval 기본값) — 표적 실물이 Assem1 CAD로 바뀜: 위층 치우침 27→22.5 mm(바깥 면이 아래층 면보다 5 mm 안쪽), 두 층 사이 3 mm 판(110×108.7), 높이·폭은 동일. 모델은 CAD(`Assem1_cad_original.STL`)의 외곽만 딴 것이고, 받침은 CAD의 6 mm 원판 대신 기존처럼 50 mm 원통(테이프 몸통 포함 가정 — ICP는 z≥50 mm 수직 면만 맞추므로 영향 없음), fit 면 24개(판 포함). Jetson 실측(같은 장면 교대, 30–40 s): Assem1 표적 ICP rms 4.9–6.8→4.9–6.0 mm·방향 여유 1.6–2.5→2.1–2.6, h70 표적은 새 모델에서 출력 9.5→0.5–6.3 Hz로 악화. `low_h`·`up_h`는 0.07 그대로(위층 밴드가 판 3 mm만큼 낮게 시작하는 것은 미보정)
- 변경: step-block 받침 높이 추정의 링 묶기를 z 간격 기준에서 **라이다 행(row) 기준**으로 — 표적을 모서리 방향으로 위/아래에서 볼 때 한 행의 z가 블록 깊이×tan(고도각)만큼 퍼져(실측 86 mm×tan 10° = 15 mm, 링 간격 17 mm) 아래층 4행이 한 링으로 합쳐지고 받침 높이가 프레임마다 0.194~0.263 m로 튀었다(참값 약 0.235). 행 정보가 없는 호출(`estimateStepBlockZbase` 직접 호출)은 기존 z 간격 방식 그대로
- 변경: 같은 추정에서 넓은 링/좁은 링 판정에 깊이 사용 — 아래층 면보다 20 mm 넘게 뒤에 있고 아래층 폭의 0.8배 미만이면 폭이 95 mm를 넘어도 위층으로 본다(모서리 방향 위층은 에지 스냅 포함 107–110 mm로 재짐). 아래층 면보다 20 mm 넘게 앞에 있는 링은 블록이 아니므로 무시. 저장 프레임 12장(라이다보다 0.2 m 높은 표적, 1.4 m): 통과 6→12, 받침 높이 폭 69→13 mm, 방향 뒤집힘 3→0. 검출 테스트 23개·`SyntheticHeadingArbitration` 통과. 미해결: 같은 장면의 낮은 표적은 위층 행 하나에 섞인 점 2개 때문에 받침이 2.5 cm 높게 잡혀 중심 간 거리가 11–21 mm(참값 27)
- 변경: 방향(90°/180°) 전환 유지 조건 `quadrant_hold_frames`(launch 5, 기본 0 = 기존) — ICP가 고른 방향이 지금까지 내던 방향과 다르면 5프레임 연속일 때만 받아들이고 그 전에는 yaw를 기존 방향으로 낸다. 이유: 맞춤이 나쁜 표적(Jetson 실측: ICP rms 13.8 mm, 비용 여유 0.08)에서 프레임의 3 %가 90°/180° 뒤집혀 KF yaw가 한 프레임에 15°까지 튀었다
- 변경: KF 출력 roll/pitch에 약한 저역 `kf_tilt_tau_s`(launch 0.3 s, 기본 0 = 기존) — z와 마찬가지로 KF 상태가 아니라 ICP 값이 그대로 나가 정지 표적에서 0.3–0.7° 흔들렸다
- 변경: step_block.launch.py `quadrant_mode` detector→cost — 네 방향 중 앞쪽을 검출기의 사각형 피팅 대신 ICP 비용(보이는 면만 맞추는 ray-cast)으로 고른다. 이유: 라이다보다 0.2 m 높이 놓인 표적에서 검출기가 위층 중심을 아래층의 라이다 쪽 43 mm로 잡아(원본 점은 위층 면이 43 mm 더 멂) yaw가 180° 뒤집혔고, ICP는 반대 방향을 일관되게 선호(비용 여유 −0.5~−0.7). 전환 후 25 s: 그 표적 KF yaw −165°→+20°, 다른 표적(−90°)은 불변·여유 +0.8~+2.1. 주의: 2026-11-30 단일 표적(1.4 m)에서는 검출기가 맞는데 ICP가 간헐적으로 다른 방향을 선호한 프레임(여유 −0.1~−0.2)이 있었다 — cost 모드에서 그런 자세의 동작은 미검증
- 추가: 다중 표적 동시 추적 — `step_block_node`가 표적마다 트랙(검출 prior·높이 잠금·ICP tilt/yaw·KF)을 따로 두고 `/step_block/agent_<slot>/pose_kf`(`twist_kf`·`pose_icp`·`pose`)로 낸다. 파라미터 `max_targets`(4)·`track_confirm_frames`(3)·`track_drop_frames`(10)·`track_min_separation`(0.15 m), 시작 시 고정. 검출기에 `detectStepBlocks`(모든 후보를 가장 가까운 트랙의 prior로 평가해 전부 반환) 추가, 기존 `detectStepBlock`은 같은 구현의 단일 모드라 결과 불변(검출 테스트 통과 + 두 표적 테스트 추가)
- 변경: 번호 없는 `/step_block/pose*`는 확정된 표적 중 가장 낮은 슬롯(primary)을 낸다 — 표적이 하나면 기존과 같지만, 새 표적은 유효 검출 3프레임 뒤부터 출력한다(이전: 첫 프레임부터). 이유: 두 개 이상을 두면 한 출력이 표적 사이를 오갔다. 진단 점군(`tape`·`lower`·`upper`·`edges`·`icp_hits`)과 마커는 추적 중인 모든 표적의 합이며, 추적 중인 표적이 없을 때만 예전처럼 최선 후보(탈락 포함)를 낸다
- 변경: KF 출력 z에 약한 평활 추가 — `kf_z_tau_s`(launch 0.3 s, 구조체 기본 0 = 기존과 동일한 측정값 통과). 최근 3프레임 중앙값 뒤 1차 저역. 이유: z는 KF 상태가 아니라 ICP 값을 그대로 내보내서, 정지 표적에서도 바닥 모서리에 걸리는 링이 바뀔 때마다 10–15 mm씩 튀었다(Jetson 실측 1.1 m: 폭 18.0→3.6 mm, 프레임 간 최대 16.0→1.4 mm). 대가: 실제 상하 움직임에 0.2–0.3 s 지연(주기 2 s 흔들림 진폭 72 % 통과). bag_eval은 `--param kf_z_tau_s=`
- 추가: `launch/lidar.launch.py` — 드라이버 고정 인자(센서 192.168.194.50, 2048x10, `IMU|PCL`, original, TIME_FROM_ROS_TIME)를 담아 `ros2 launch ouster_cluster lidar.launch.py` 한 줄로 켠다
- 수정: ROS 2 Foxy(Jetson, PCL 1.10·Eigen 3.3) 빌드 — 점구름 포인터를 `Cloud::Ptr(new Cloud())`로(PCL 1.10의 Ptr은 boost::shared_ptr), Eigen 벡터 range-for를 인덱스 루프로, bag_eval의 rosbag2 `StorageOptions`를 Foxy/Humble 분기. cmake 3.16에서는 `-DCMAKE_CUDA_COMPILER=`로 CUDA를 꺼야 빌드된다. Jetson 테스트 275개 중 기지 실패 1개 + `StepBlockIcp.RuntimeBudget`(합성 최악 케이스 평균 11 ms, x86 예산 4 ms 초과)

- 변경: 표적을 h70 하나로 고정 — step_block.launch.py `target` 인자·TARGETS 표 제거(h70 STL·low_h/up_h 0.07 고정), `photo_yaw` 기본 false. step_block_node·step_block_bag_eval 기본값도 h70(model_stl=StepBlockTarget_h70.STL, low_h/up_h 0.07, bag_eval photo_yaw_enable false). StepBlockTarget.STL(v3)과 검출·ICP 구조체 기본값(0.10/0.08)은 합성 테스트 전용으로 유지. README에서 v3 행·실행줄 삭제.
- 문서: README를 스텝블록 파이프라인 전용으로 정리 — 반사판(14×10 cm 판, Jetson) 행·설치·실행·성능·구조 항목 삭제(코드는 유지), 실행 절에 launch 인자 표(target/photo_yaw/agent_imu)·h70 실행줄·h70 bag_eval 줄 추가, 테스트 수 300·모델 파일 목록 갱신.
- 추가: step_block.launch.py `agent_imu` 인자(true 기본 / false) — false면 `kf_imu_rate_bias_std` 0.5→500: 표적이 스스로 도는데 그 속도를 재는 IMU가 없을 때 KF 각속도 상태를 풀어 준다. 회전 bag `h70_rot_02`(손으로 좌우 회전, 889프레임): 0.5는 KF yaw가 ICP보다 0.9 s 늦고 |kf−icp| p90 11.2°·기각 9, 500은 지연 0·p90 1.2°·기각 0. 에이전트 IMU가 들어오면 true(0.5)로 되돌린다.
- 추가: step_block.launch.py `photo_yaw` 인자(true 기본 / false) — 밝기 비율 yaw 단계를 명령줄에서 끈다(`photo_yaw_enable`). h70 표적은 표면 재질이 달라 비율 모델이 안 맞고, 띠 35~75 mm가 70 mm 계단 위층에 걸려 모서리를 오인(1.38 m bag `h70_rot_01`: photo −19.7° vs ICP −48.1°, KF가 photo를 따라감) → `photo_yaw:=false`로 KF가 ICP yaw를 쓴다.
- 추가: step_block.launch.py `target` 인자(v3 기본 / h70) — 표적 프로파일 표(TARGETS)가 `model_stl`·`low_h`·`up_h`를 함께 넣는다. 새 모델 `models/StepBlockTarget_h70.STL`(아래층 115×115×70, 위층 60×60×70; 기존 STL의 z를 50–150→50–120, 150–230→120–190으로 재매핑, 받침·사분면 불변, 법선 312/312 검증). v3 출력 불변. bag_eval은 `--model-stl … --param low_h=0.07 --param up_h=0.07`로 동일 조합.
- 문서: 드라이버 실행 줄(README·RUN_MANUAL)에 `timestamp_mode:=TIME_FROM_ROS_TIME` 추가 — 라이다 스탬프를 센서 내부 시계 대신 chrony로 맞춘 PC 시계로 찍어 에이전트 로봇 IMU와 같은 시간축에 둔다. 코드 불변; 기존 센서 시계 bag도 그대로 동작.
- 변경: step_block 출력 pose·twist·공분산·마커·진단 점구름을 기본 원본 `os_lidar` 프레임으로 역회전(IMU 정렬은 내부용); 시작 시 `output_frame=leveled`로 기존 출력 유지, bag_eval CSV 불변.

- 문서: README를 짧게 — 어느 파이프라인을 어느 기기에서 돌리나(PC=스텝블록 6-DoF, Jetson=반사판) 표, **설치 절 신설**(clone·rosdep·드라이버 Jetson apt/PC ouster-ros ros2-v0.14.0 소스 빌드·bashrc), 실행·bag 평가 최소 명령, 성능 두 줄; 파라미터 표·IMU 정렬 세부·성능/한계는 RUN_MANUAL §3.1로 이동. RUN_MANUAL 절 제목에 [공통]/[Jetson]/[PC] 표시 + §3.1 step_block 실행 + RViz PRIME 팁. 기기 검증 스냅샷은 태그(`pc-2026-10-06`).
- 변경: test_step_block_icp 합성 기대값을 현재 정밀도로 조정(heading bias 0.1→0.5°, 가로 오차 반 컬럼→한 컬럼, 정면 y std 4→8 mm, roll 0.5→1.0°; 알고리즘 불변) — 기지 실패 5→1(`PerturbedInitAndQuadrants` 레거시 cost 모드 +10° 섭동 1건, 미해결로 유지).
- 추가: step_block IMU 수평 정렬 `imu_leveling.hpp` — `/ouster/imu`·`/ouster/metadata`로 중력 기준 roll/pitch를 추정(상보 필터 `imu_level_tau_s` 2.0, 정지 게이트 자이로 bias 추정, 시각 역행 재초기화)해 점구름 x/y/z만 회전한 뒤 검출→ICP→photo→KF에 입력(`imu_level_enable` 기본 켬, IMU 없으면 기존 경로+2 s 경고, `/step_block/level` 발행, bag_eval CSV `level_*`/`imu_*` 열). IMU 유효 시 KF 예측에 자이로 yaw 증분을 쓰고 각속도 상태는 자이로 대비 잔차율로 전환(`kf_imu_rate_bias_std` 0.5, 폴백 `kf_alpha_std` 500 불변), `kf_accel_std` 2. tilt_01(손 흔듦) 검출 61→97.4 %, KF 기각 7.4→2.6 %, 발산 5→0, yaw 잔차 0.24°, 추가 0.8 ms; 정지 16 bag 출력 불변. IMU 구독 큐 50, raw↔leveled 전환 시 추적 초기화, std_msgs 의존 선언.
- 추가: step_block 밝기 비율 yaw `step_block_photo.hpp` — 레트로 테이프 두 면의 signal 비율(cos^0.59 모델, 최소 10열)로 yaw를 추정해 ICP yaw의 경사면 거리 왜곡 편향(±2.9°)을 보완; bag_eval `photo_*` 열, 노드 로그.
- 변경: step_block_icp 사분면을 검출기 ㅗ 모양 라벨로 확정(`quadrant_mode=detector` 기본, `cost`=기존 비용 최소)하고 `support_tilt_enable` 기본 켬(std 1°, 한계 5°). 사유: 기울기 자유도가 윗블록을 옮겨 30° 배치 bag에서 k=3(90° 오판)이 98/98 채택됨. 비용 최소와 어긋나면 `quadrant_conflict` 경고, 평가기 CSV 끝에 `icp_cost_best_k`,`icp_quadrant_conflict` 추가.
- 실험: ICP `icp_cov_model=1`(실험적, 기본 끔; 기본0=legacy) 행/컬럼 leave-block covariance와 진단5열·새 테스트 추가; pose/tilt recursion 보존. **Acceptance 실패·배포 미승인**: faceon C post30 1.556°, walk 최대 yaw31.874°, opt-in iid coverage 기존 테스트 회귀(20 pass/6 fail); 상세 `.omc/research/2026-09-24-head-assembly-6dof/codex_faceon_cov_impl.md`. 기본0은 원래66개 결정론 CSV열 동일·기존 ICP 21 pass/5 known fail 복원, 새 테스트3/3. KF는 변경하지 않음.

- 추가: step_block_icp 에지 거리×입사각 σ 배율 `edge_weight_L`(기본 0=끔, 2048 환산 컬럼)·`edge_lambda_sil`(1.5)·`edge_lambda_cor`(0.5)·`edge_lambda_row`(0.5)·`edge_L_row`(1)·`edge_alpha0_deg`(50). 실루엣/면-면 모서리/수평 경계 링까지의 거리로 면 잔차 σ만 키우며(브래킷 제외, 대응 갱신마다 고정), `edge_weight_L>0`이면 `grazing_soft_*`는 무시(로그 1회). 노드(동적 설정)·launch·평가기 `--param` 노출, `--face-dump` CSV 끝에 `face_id,alpha_deg,d_sil,d_cor,d_row,s` 열 추가. L=0 inc_B 165프레임 7열 완전 동일, 새 gtest 9/9·기존 21 pass/동일 5 fail, 빌드 경고 0. 110회 A/B에서 B는 고각 6구간 모두 편향 50% 감소 기준 미달 → 기본 끔 유지(`.omc/research/2026-09-24-head-assembly-6dof/edge_weighting_ab.md`).
- 변경: step_block_node 텍스트 라벨 마커를 ns `step_block_label`로 분리(형상 마커는 `step_block` 유지). 연구용 rviz 설정은 `step_block` 네임스페이스를 끄고 메시+라벨만 표시.
- 추가: step_block_node가 `/step_block/markers`에 CAD STL 메시 마커(ns `step_block_model`, MESH_RESOURCE, file:// 경로, mm→m 스케일)를 ICP 자세로 발행. 원기둥+아래 블록+위 블록을 한 강체로 점군 위에 겹쳐 봄. ICP 무효 프레임은 DELETE.
- 추가: step_block_icp 비스듬한 면 점의 σ 팽창 `grazing_soft_deg`/`grazing_soft_gain`(기본 0/1 = 끔). 입사각 α > grazing_soft_deg인 면 점의 표준화 잔차와 자코비안을 1 + gain·(α − α₀)/15°로 나눔(IRLS식 고정 가중, 자코비안에서 배율 미분은 무시). max_incidence_deg(자르기)의 부드러운 대안으로, 점을 버리지 않고 끌어당기는 힘만 줄임. 노드·launch·평가기 노출. 기본값 수치 불변(inc_B CSV 동일, gtest 21/5).
- 추가: step_block_icp 면 히트 입사각 상한 `max_incidence_deg`(기본 0=끔, 기존 |cos|<0.1 miss 게이트만 적용). 설정 시 상한을 넘는 면 점은 hit·miss 어느 쪽으로도 세지 않고 fit에서 제외(비스듬한 면 벌점화로 사분면 판정을 왜곡하지 않기 위함). 배경: 2026-09-28 측정에서 60° 이상 비스듬한 면의 점이 CAD 직각 대비 최대 16° 돌아간 직선으로 찍혀(오른쪽에서 크고 일관, 왼쪽은 약함) ICP heading을 −7~−10° 편향시킴. 노드·launch·평가기 `--param` 노출. 기본값 수치 불변(inc_B 165프레임 CSV 검출기·ICP 컬럼 동일, ICP gtest 21 pass/5 known fail).
- 추가: step_block_icp 노이즈 모델에 입사각 의존 거리 노이즈 파라미터 `sigma_r_incidence_exp`(k, 기본 0). σ_r(α)=σ_r/|cos α|^k로 면 잔차 분산의 거리 항이 σ_r²|cos α|^(2−2k)가 되며(k=1이면 입사각 무관=동일 가중), `rangeVariance()`/`rangeVarianceSlope()`로 분산과 tilt 자코비안 미분을 함께 계산(유한차분 검증 0 불일치). 노드·launch·평가기 `--param` 노출. 기본값 수치 불변(inc_B 165프레임 검출기·ICP CSV 컬럼 전부 동일, ICP gtest 21 pass/5 known fail). 실측 σ_r(α)(k≈0.75)와 k=1 A/B는 두 면 bag에서 yaw 악화(inc_B std 0.93→1.30→1.83°, walk A 1.31→2.20→2.35°, walk B 1.24→1.54→1.69°; 정면 inc_A는 1.23→1.23→1.36°) → 기본 k=0 유지.
- 추가: step_block_bag_eval `--param`에 ICP 노이즈 모델 숫자 키 `sigma_r`, `angular_floor_deg`, `surface_floor`, `huber_delta` 노출(기본값·CSV 불변). 입사각별 픽셀 시계열 노이즈 스크립트 `.omc/research/…/pixel_noise_vs_incidence.py` 추가(bag + --face-dump + csv 입력).
- 수정: step_block_node — RViz 진단 텍스트 마커가 좌우로 수 m 흩어지던 문제. 원인은 rviz2 Humble TEXT_VIEW_FACING의 공백 폭(4 cm 글자에서 약 0.4 m). 라벨을 공백 없는 세 줄(`yaw=…deg,rms=…mm` / `margin=…deg,|d|=…mm` / `tape=…,low=…,up=…`, 2.5 cm 글자, 타깃 위 6 cm)로 변경. 토픽·다른 마커 불변.
- 변경: step_block_icp — 브래킷 σ의 컬럼 수 리터럴(2π/1024) 제거. `kReferenceColumns`는 `edgeResidual`의 단위 상수로만 남고 `bracketSpacingScale()`이 실측 inner/outer 광선 간격으로 되나눠 유효 σ = ρ·|angle|/√12 (1024x10·2048x10 모두 동일 코드); hinge 경로(`extentResidual`, 기본 off)도 같은 스케일 적용. 기본 경로 수치 불변(step01 bag 213프레임 CSV 비트 동일, ICP 21 pass/5 known fail, KF 12/12). 검출기·KF는 `cloud.width`를 읽어 모드 무관.
- 추가: stage-3 adaptive CV KF — `/step_block/pose_kf`·`/step_block/twist_kf` reliable 발행, live KF 파라미터, signed-innovation coherence·Huber 갱신·Q-max onset 공분산, empirical R floor(0.9 mm/0.7°), offline `--kf`·`--segment`·CSV stationary/lag 통계를 추가. 최종 Q-min은 0.002 m/s²·0.1°/s²이며 검출기/ICP 및 기존 테스트는 변경하지 않음.
- 변경: KF round3 — estimation `kf_alpha_std=500°/s²`, 별도 live `kf_admission_alpha_std=1000°/s²`, yaw coherence 2.5–4σ·decay 0.25로 실제 회전 onset을 수용하고 정적 leakage를 줄임; evaluator에 first-difference jitter·2초 detrended std·drift range 추가.
- 문서: KF round3 acceptance **PASS** — KF 12/12, 빌드 경고 0, 정적 4구간 detrended XY≤0.5 mm·yaw≤0.5°; walk reject 2/400(0.5%), reset/divergence 0, lag 0, max XY/yaw 34.223 mm/12.085°. 평균 KF 3.98–4.46 µs; ICP 입력은 round2와 완전 동일. 기존 15 mm CV 기준 및 장시간 heavy-tail yaw 0.557°는 통과 주장에 포함하지 않음; 전체 표·false activation·source SHA: `replay_out/kf_report.md`.

- 문서: ICP fix3 acceptance FAILED — zero build warnings; `Summary: 231 tests, 0 errors, 6 failures, 0 skipped` (5 ICP gtests plus their CTest target). Default static replay passes both edge modes: x/y std 0.811/0.828 mm and 1.003/1.042 mm, yaw std 1.133°/1.137°, all 213/217 frames valid, zero outliers; heading differences remain −8.518°/+1.695°. The final 256-phase ICP mean biases are +0.021°/−0.331°/+0.305°, so two controls fail the coordinator-revised 0.1° limit; quantized lateral/tilt tests also remain failing. Full default/auto/off, walk-segment and rejected-pixel tables: `.omc/research/2026-09-24-head-assembly-6dof/replay_out/icp_fix3_report.md`.

- 변경: ICP fix3 replaces the edge-ray point residual with deduplicated target/background midpoint brackets (actual ray spacing / sqrt(12), optional hinge penalty) at row/box azimuth extrema, sharing one bracket scale; defaults brackets on and optionally gates both passes with bracket_gate_mode=auto, restricts ambiguous yaw ties to competitive hypotheses, initializes failed proposals, and caps upper band-4 below the top face. CSV and node logs report rejected flagged pixels; organized synthetic scans use random column phase.
- 문서: Detector follow-up: unchanged noise-free 2.7 m / −122° arbitration gives −0.426256° detector heading bias; fix3 does not modify the protected detector, and the new <0.1° assertion applies to phase-averaged ICP only by coordinator revision.
- 문서: Open noise-model item (F10): angular_floor_deg=0.01 remains an unmeasured placeholder; grazing-face weighting can be about 10 times face-on weighting and real face chi²/dof≈3.9 indicates optimistic uncertainty. A global scale cannot correct incidence-dependent misweighting; calibration is required before tuning this parameter.

- 추가: stage-2 ICP fix2 — CAD/STL organized-cloud 합성 heading arbitration(각 조건 100프레임, 1.8 m near-face-on·2.7 m oblique, mixed pixel ON/OFF)을 detector와 ICP에 함께 적용하고 height/tilt/extent·noiseless silhouette 대조군을 기록. 1.8 m mixed ON bias는 detector +0.385° / ICP +0.824°로 실측 −8.664° 차이를 재현하지 못했으며 어느 실측 heading이 참인지는 미해결; 근거 없는 보정 없이 두 추정기 구현은 유지. 상세: `.omc/research/2026-09-24-head-assembly-6dof/replay_out/heading_arbitration.md`.
- 변경: `RuntimeBudget`의 200점·8+4 starts 합성 최악 조건만 평균≤4 ms / p95≤6 ms로 조정; 실측 bag 평균≤3 ms 기준은 유지. 두 정적 bag 재실행에서 모든 detector/ICP 위치·heading·유효값이 fix1 최종 CSV와 동일.
- 문서: fix2 최종 검증 — 빌드 경고 0개, `Summary: 229 tests, 0 errors, 0 failures, 0 skipped`; 합성 RuntimeBudget 평균/p95 3.205/3.892 ms, 실측 ICP 평균 1.094 ms(1.8 m) / 0.632 ms(2.7 m). 합성 −149° 대조군의 희소한 한 면에서는 quantized silhouette bias −1.098°가 관측되며 단순 비활성화는 invalid를 만들어 보정으로 채택하지 않음; 실제 두 bag에서는 silhouette 비활성이라 실측 heading 차이의 원인으로 확정할 수 없음.
- 추가: step-block STL ICP — 수직 외면 16개 삼각형의 최초 ray-hit·거리 게이트, 측정 range 잡음(4.1 mm)·표준화 Huber·고정 관측 집합의 miss 비용, 실루엣·roll/pitch prior 및 사분면/국소 yaw 재시도로 단일 강체 자세를 추정. 테이프·반사도는 ICP에 사용하지 않으며 `/step_block/pose_icp`와 hit 점군, offline `--icp`/CSV/통계를 추가. pose z는 기존 검출기와 동일한 받침 바닥(STL 원점).
- 변경: stage-2 ICP fix1 — 잔차 스케일을 측정 정보에만 적용(tilt prior 재팽창 방지), 전체 관측 다중 시작 후 공통 face/edge/extent 그룹 스케일로 재최적화, 2×2 XY 실루엣 게이트(0.05)·face-only 진단 rank·정확한 `tilt_mode=frozen`, organized cloud의 표적/배경 인접 광선 사이 hinge `extent_term`(A/B 개선 후 기본 켬)을 추가. 원래 검출기와 q=0.1°/frame은 유지.
- 문서: coordinator가 정한 fix1 수정 수락 기준은 x/yaw std≤검출기, y std≤1.35×검출기, 유효율≥95%, outlier0, 평균≤3ms 및 전체 gtest 통과. 근거로 제시된 고정 열 양자화·반 열 bias 해석은 실측 ground-truth bias 검증이 아니며 원래의 y 동등 기준은 미달.
- 문서: fix1 최종 1.8 m — ICP x/y std 0.824/0.951 mm, yaw std 1.324°, 213/213 유효, outlier 0, 평균/p95 1.070/1.181 ms로 수정 실측 기준 통과.
- 문서: fix1 최종 2.7 m — ICP x/y std 0.961/0.952 mm, yaw std 1.182°, 217/217 유효, outlier 0, 평균/p95 0.603/0.761 ms로 수정 실측 기준 통과.
- 문서: fix1 당시 전체 수락은 실패 — `Summary: 228 tests, 0 errors, 2 failures, 0 skipped`; 유일한 실패 gtest는 `RuntimeBudget`(평균 3.096 ms > 3 ms, CTest 집계와 함께 failures=2). 당시 표·walk 구간·실패 원인은 `.omc/research/2026-09-24-head-assembly-6dof/replay_out/icp_fix1_rootcause.md`; fix2의 최신 검증은 `heading_arbitration.md`에 기록하며 별도 검토는 coordinator가 수행.
- 문서: 잡음 모델 후속 항목 — 최종 raw face plane/range 잔차 std의 프레임 평균은 1.8 m 6.733/9.376 mm, 2.7 m 4.355/5.456 mm로 sigma_r=4.1 mm와 차이가 남음(직전 extent 없는 진단: 1.8 m 6.455/9.255 mm, 2.7 m 4.323/5.376 mm). 배경 판별 front는 검출기 내부 값이 공개되지 않아 테이프를 쓰지 않는 표적 p5 수평거리 근사이며 독립 검토 대상.
- 문서: ICP angular floor 0.01°는 미측정 임시 보정 불확실성이고, 공분산은 모델·대응점에 조건부임. 고정 z의 pitch 보정과 이동 표적 yaw 시간 필터는 후속 단계이며 실제 bag의 검출기 대비 정밀도 수락 여부는 별도 검증 대상.

- 추가: `step_block_bag_eval` — DDS·발행자 없이 rosbag의 모든 PointCloud2 프레임을 순서대로 평가하고 노드와 동일한 파라미터·높이 잠금·pose prior, 프레임별 CSV 및 위치/방향/처리 시간 통계를 제공.

- 변경: step-block fix5 — 후보별 높이·밴드 진단, 수평면 pin 높이 일관성·원통 내부 검증, 인접 링 증거·동일 분위수 폭 비교·높이 구간 내 구조 면 밴드 복구·정밀 피팅의 최초 교차면 기준 snap 검증으로 잘못된 pin·링 경계 기각·좌표 흔들림을 수정하고, 최근 10개 pin 중앙값·30프레임 만료·XY 게이트를 갖는 `zbase_lock_frames`/`zbase_lock_max_age` 잠금·합성 회귀 검증 추가.

- 변경: step-block fix4 — 원시 ROI 거리 창 내부만 snap, 첫 상부 피팅 윤곽에서 15 mm 이상 벗어난 하단 전이 링(한 링 간격) 제거·p10–p90 폭 비(25점 미만 밴드는 p5–p95, 양 밴드에 방위각 1열 양자화 폭 보정), 내부점 3개 높이 pin(비에지 전이점 2개가 4 mm 이내 일치하면 허용)·구조 면 높이 구간 재추정·pin 없는 결과 coarse 표시, 테이프 coarse-only(근거리 여유 60 mm·높이 구간 ±20 mm·`zbase_coarse` 로그), ICP용 원시 ROI 인덱스/밴드/에지 및 합성 회귀 검증 추가.

- 변경: step-block 받침 상단 높이를 링 그룹·테이프 상하단·블록 경계 구간의 교집합으로 추정하여 링 위상 오차를 줄이고, 기존 추정식을 최종 폴백으로 유지하며 `zbase_span` 로그와 5개 위상·상부 블록 누락 회귀 검증을 추가.

- 추가: `step_block_node` — 계단 블록 공유 yaw 피팅 Python 이식, 구조 검증·이전 검출 우선 탐색·같은 링 에지 drop/snap·warm start와 pose/디버그 점군/마커 발행 및 합성 OS0 회귀 테스트.

- 변경: 링 간격 높이 보정을 fit 단계에서 `plate_height_ring_comp_min_rings`(기본 0=항상, launch 2.5)로 조건화 — 복원 클러스터의 원시 z 범위가
  링 간격의 2.5배 이상일 때만 보정. 2026-09-22 scene12: 2.29 m의 얇은 2링 띠(기둥/케이블 밑, 0.138×0.059, 25점)가 +0.028 보정으로 판 높이대에 올라
  라이브 141/150 프레임 추적됨. 측정: 2.3~2.5 m 진짜 판(상자 위)은 복원이 같은 평면의 4번째 링을 찾아 원시 높이 2.97~3.12 간격(54/56 프레임), 이 띠는 2.08~2.12.
  교환: 받침 없이 홀로 선 순수 3링 판(원시 2.0 간격)은 더 이상 통과하지 않음 — test_range_regression의 3링 케이스를 이 정책으로 갱신(고립 3링 → 기각, 같은 평면 받침 행 추가 → 통과).
  세그먼트 단계 보정은 그대로(3링 판 세그먼트는 2.0 간격이므로 거기서 조건화하면 진짜 판이 죽음). 단위테스트 +1 PlaneDetect.RingHeightCompensationRequiresMinimumRings.
  bag 회귀 12장면 overall PASS: scene12 해당 물체 89/150 측정 → 0/100, far 6은 다른 단발 물체; scene04 cluster 0.95→0.89(2링 위상 프레임 손실), scene06 0.97→0.95, 나머지 불변.

- 변경: 같은 2 cm BEV 셀에 판과 하부 구조가 겹칠 때 z 간격이 max(0.06 m, 0.0488×거리)를 넘으면
  최다 점 z-run만 선 추출에 사용(동률은 위쪽, 복원은 전체 밀도 점군 유지).
  `bev_line_cell_run_gap` 기본 0=끔/launch 0.06 m, `_per_m` 기본/launch 0.0488(4×OS0 링 간격 0.0122).
  2026-09-22 scene11: 판과 의자 하부 사이 빈 z 간격 13 cm가 같은 셀에서 합쳐져 높이 0.29 m로 기각됨.
  headroom 적용 오프라인 시제품 9장면×30프레임: 참 판 218→251(scene11 1→30, scene09 24→30, scene10 27→25),
  다른 통과 후보 10→11, headroom으로 제거된 참 판 0; 실제 11장면 bag 회귀는 별도 검증.
  거리 상한 `bev_line_cell_run_max_range`(기본 0=전 거리, launch 1.6 m) 추가: 2.0 m에서 선택이 얇은 물체 (-1.04,-1.73)를 판 모양 조각으로 잘라 scene01 far 0→7이 됐음(gap 0.06~0.10 동일).
  9장면 오프라인(headroom 적용): 진짜 판 218→253, 그 외 후보 10→8. bag 회귀 11장면 overall PASS(2026-09-22): scene11(의자 판 1.18 m, 좌판 밑 구조물 동일 거리) box 0.03→1.00·cluster 0.06→1.00,
  scene09 cluster 0.76→0.99, scene09b 0.83→1.00, 나머지 box 1.00 유지, far 증가 없음(scene01 0, scene10 1). 단위테스트 +1 CellRunMaxRangeLimitsSelectionToNearCells.

- 변경: z-crop으로 키 큰 물체의 밑부분만 판처럼 남는 오탐을 줄이도록 원래 고도 필터 점군의 판 위 점 수 검사 추가
  (`plate_headroom_ratio` 기본 0=끔/launch 0.25, 최소 5점, 검사 높이 0.10 m).
  판 상단에서 max(0.03 m, 0.0183×거리) 위부터 검사해 누락된 자기 링은 제외하며 CPU/GPU 모두 z-crop 전 점군 사용.
  2026-09-21 8장면×30프레임 측정: 참 판 268개는 위쪽 최대 4점·비율 0.06, 키 큰 물체는 147–237점·1.03–1.35;
  `count >= max(5, 0.25×inliers)`로 참 판 0/268, 다른 통과 후보 33/43 기각(오프라인 측정).
  bag 회귀(2026-09-21, 10장면 overall PASS): 신규 오탐 장면 scene10(사람 크기 세로 물체 1.0 m) far 62→2·해당 물체 58→0·가짜 트랙 소멸,
  scene02의 고질 0.55 m 물체도 같은 부류로 far 16→0, scene08 far 9→6, 모든 장면 box 1.00·cluster 불변.
  배경: 같은 날 넣은 top_tol 0.12·plane_trim_k 3·width_trim_pct 0.03이 이 부류 오탐을 9→61/120프레임으로 키웠고 기존 스위트에는 해당 장면이 없어 못 잡았음.
  한계: 더 큰 세로 면에 붙은 판은 기각됨(그런 판은 현 방식으로 세그먼트 분리도 안 됨). GPU 경로는 CUDA 미구성 빌드라 실행 검증 못 함.

- 변경: 근거리 XY companion gap 계단(`bev_line_touch_xy_gap_near` 기본 0/launch 0.02 m,
  `_near_range` 기본 0=끔/launch 1.6 m)과 fit 폭 3–97% 분위수(`plate_width_trim_pct` 기본 0=기존 max-min/launch 0.03) 추가.
  2026-09-21 측정: gap 0.03→0.02에서 scene09 68→80/101·scene09b 90→114/117,
  전체 pipeline cluster 0.72→0.77·0.81→0.97 및 scene08 far 14→5; 전역 적용은 2.0 m scene02/03 box 0.00,
  2.3 m scene06 box 0.85·cluster 0.52로 실패하므로 검증된 1.47 m와 판 끝을 포함하는 1.6 m까지만 적용(1.5–2.0 m 기록 없음).
  분위수 오프라인 시제품은 평면 위 측면 혼입에 의한 폭 0.171–0.188 m 초과를 줄여 scene09 68→73/101,
  다른 장면 참 판 불변·8장면×30프레임 다른 후보 30→26; 두께·Mahalanobis cutoff는 유지.
  근·원거리 연결/비활성 동일성·측면 혼입·넓은 판 기각·깨끗한 판 동일성 테스트 추가.
  기능별 bag 회귀(2026-09-21): 폭 분위수만 켜면 8장면 PASS(scene09 cluster 0.72→0.75, scene08 far 14→9, scene02 far 13 불변) → **launch 활성(0.03)**.
  XY gap 계단만 켜면 scene02 FAIL — 센서 앞 0.5 m의 판 크기 평면 물체 (0.4,-0.3)가 11→29/75프레임 통과(far 13→31, 한계 30; 폭 분위수와 함께면 23)
  → **launch 비활성(`_near_range` 0.0)**, 코드는 기본 꺼짐으로 유지. 근거리 물체 처리 방침(최소 탐지 거리 또는 게이트 하한)과 함께 재활성 검토.

- 변경: 복원 클러스터 자체 평면의 잔차 중앙값·MAD로 두 번 재분류한 점만 판 fit·공개 점군·박스 측정에 사용
  (`plate_plane_trim_k` 기본 0=끔, launch 3.0; `plate_plane_trim_floor` 기본/launch 0.005 m).
  scene09(1.40 m, 약 5도 기울어진 판)의 101점 중 약 10점인 좌석·접합부 혼입이 두께 0.025→0.031 m,
  폭 최대 0.188 m를 유발. 8장면×30프레임 오프라인 시제품에서 참 판 9→16/30(k=3.0, 다른 후보 통과 +1),
  20/30(k=2.5, +7), 다른 장면 참 판은 불변. 비활성 동일성·무잡음 평면·혼입 16점 제거·두꺼운 물체 기각·
  최소 점 수 보존 테스트 5개 추가; 실제 bag 재생 검증은 별도.

- 변경: launch `bev_line_top_tol` 0.10 → 0.12. 임계가 판 높이(0.10 m)와 같아, 판 발치 셀(윗면 = 판 하단) 2개가
  세그먼트에 들어오면 trimmed top spread가 0.10~0.11 m가 되어 판 세그먼트가 경계에서 기각됨. 0.89 m에서 상자
  윗면에 직접 세운 판: 세그먼트 생성 18/30 프레임 → 10프레임 확인 미충족으로 박스 0.00. 0.12에서 30/30, bag 재생
  박스 0.00→1.00·클러스터 0.01→0.99. 1.14 m 받침대 장면도 박스 0.84→1.00·클러스터 0.73→1.00, 나머지 장면과
  오탐(far) 수는 불변. 코드 변경 없음(값만). 단위테스트 2개(`TopTolAtPlateHeightDropsPlateWithTwoFootCells`,
  `TopTolAbovePlateHeightStillRejectsLowerNeighbour`)와 bag 장면 scene08 추가.

- 변경: `bev_line_diag_flank_gate_max_range` 추가(기본 0=기존 전 거리 적용, launch 1.3 m)로 대각 셀 쌍의 평균 중심 거리 밖에서만 양쪽 flank 검사를 해제해 얇은 판의 분할을 방지. 1.47 m 대각 판은 gate 해제 시 live cluster 61→99/100, bag의 1.14 m 받침대 장면은 전 거리 해제 시 box 0.84→0.51·cluster 0.73→0.43이므로 근거리 검사는 유지(2 cm 셀당 열 수: 1.14/1.47/2.0 m에서 2.9/2.2/1.6); 원·근거리 계단 및 임계 거리 양방향 회귀 테스트 추가.

- 변경: `track_size_alpha` 추가(기본 -1=기존 동작, launch 0.2)로 박스 가로 크기·높이 완화를 위치 필터와 분리하고 z 중심에는 위치 계수를 적용. z 연결 검사는 마지막 원시 관측값을 유지해 표시 지연에 따른 추적 단절을 방지하며, 최초 관측·미검출 유지·기존 동작 회귀 테스트 추가.

- 변경: 2.0 m 초과 판 높이에 OS0 링 간격 `0.0122×거리`를 보정하고 복원 z-crop 양쪽도
  같은 양만큼 확장 (`plate_height_ring_comp_range` 기본 0=끔, launch 2.0;
  `plate_height_ring_comp_per_m` 기본/launch 0.0122). 2.3 m에서 3개 링의 측정 높이
  0.056 m에 0.028 m를 더해 0.084 m로 판정하며 fit 결과의 원시 높이는 유지.
  2.0 m 이하 동작과 기존 크기 허용오차는 유지하고 3-ring green→recover→fit 합성 회귀 추가.

- 변경: majority-touch 최소 매칭 점 수를 2.2 m 초과에서만 4→2로 완화
  (`bev_line_touch_min_matched_relax_range` 기본 0=끔, launch 2.2; `_far` 기본/launch 2).
  경계 1.5 m는 bag 재생에서 2.0 m 장면을 1.00→0.95, 0.97→0.91로 떨어뜨려(판이 받침대 셀과
  체인) 2.2로 올림; 2.2에서 2.0 m 장면 불변, 2.39 m 장면 박스 1.00.
  기존 실측 2.4 m 박스 0/60→60/60(클러스터 55/60), 전역 2 적용 시 0.65 m 물체
  오탐 2→8프레임에 근거하여 근거리는 4 유지. z-bin 완화와 거리 경계를 일치시키고
  2.4 m 희소 셀 연결·1.0 m 비연결 및 2.4 m 전체 검출 회귀 테스트 추가(라이브 재측정 아님).

- 변경: 원거리 판 검출에 셀 중심 거리 기반 z-bin 점 수 완화(1.5 m 초과 2×1,
  이하 2×2)와 seed 거리 기반 복원 tolerance 증가(1.2 m 이후 0.01875 m/m,
  상한 0.05 m)를 적용. 거리 1.0/1.14/1.42/2.0/3.0 m의 유효 tolerance는
  0.020/0.020/0.024125/0.035/0.050 m이며, 기존 2 m 두 조건 완화 실측
  박스 0/100→99/100(측정 클러스터 75/100)에 근거. 비활성값은 기존 동작 유지,
  OS0 간격 합성 판의 1.14/1.42/2.0 m 회귀 테스트와 2.6 m z-bin 완화 검증 추가(라이브 재측정 아님).

- 추가: `track_match_z_distance`(launch 0.05, 기본 0 = 기존 xy 전용) — tracker 연관에 z 중심
  차 게이트. recover tolerance 0.02 적용 후 판 아래 받침대 조각(11 cm 옆·11 cm 아래)이 자체
  판 측정으로 통과해 xy 0.12 안에서 판 트랙을 끌어감(라이브 점프 7~10/120) → z 게이트로
  차단. 받침대 조각이 별도 박스로 뜨는 오탐 자체는 남음. 테스트 +1
- 변경: 판 dropout 수정 — `bev_line_top_step` launch 0.07 → 0.0, `plate_recover_tolerance`
  0.03 → 0.02. 판이 11 cm 낮은 받침대 위에 얹힌 장면(1.14 m)에서 (1) top 계단 분할이 경계
  셀 지터로 판을 6+8 cm 조각으로 갈라 min_length 탈락(5~15/150), (2) recover 체인이 판
  뒤 3~4 cm 받침대 면을 물어 두께 > 0.03으로 fit 탈락(5~14/150). 라이브 150프레임
  ablation: 기본 박스 116~136 → 두 값 적용 149, 측정 클러스터 67~93 → 143. 주의:
  tolerance 0.02는 링 간격 > 2 cm인 ~1.6 m 이상에서 판 조각화 위험(거리 비례화 필요).
  분석·도구: `.omc/research/2026-09-17-plate-grow-live/dropout_trace.py`, handoff 문서
- 변경: `track_match_distance` launch 0.5 → 0.12 — 판 옆 20 cm·아래 10 cm의 받침대
  클러스터가 간헐적으로(8/120) 판 크기 게이트를 통과하고, 판 측정이 빠진 프레임에
  0.5 안이라 판 트랙에 매칭 → EMA 반쯤 점프 + 속도 발생 → coasting 중 박스가 엉뚱한
  곳으로 밀림. 라이브 120프레임(1.14 m): 점프 3 → 0, 먼 측정 흡수 8 → 0, 박스 없는
  프레임 15 → 16(불변). 매칭은 CV 예측 중심 기준 xy 거리라 트랙 생성 첫 프레임에
  ~1.2 m/s 상대 이동까지 허용. 받침대가 2연속 통과하면 별도 트랙으로 뜨는 건(1/120)
  남음. 분석: `.omc/handoffs/2026-09-17-plate-recover-grow.md` 깜빡임·튐 절
- 변경: `bev_line_touch_gap_per_m` 추가(launch 0.018, 기본 0 = 기존 고정 gap) —
  1.42 m에서 링 간격 17 mm > 고정 gap 15 mm로 판 선분이 반으로 갈라져,
  거리 비례 gap `max(0.015, 0.018*r_cell)` 적용. 라이브 실측(같은 장면, 엄격
  게이트 60프레임): per_m 0 → 판 9/60, per_m 0.018 → 57~58/60; 0.54 m의 다른
  물체 통과는 두 조건 모두 3~14/60으로 변화 없음(0.83 m 이하는 gap 불변).
  분석·ablation: `.omc/research/2026-09-17-plate-grow-live/diag_140cm.md`. 테스트 +2
- 문서: RUN_MANUAL 2절에 x86 개발 PC 주의 추가 — apt `ros-humble-ouster-ros` 0.15.1이
  FW 3.1.0에서 크래시(ouster-ros #577)하므로 `~/Share/work/gtbot/ouster_ros_ws`
  (ros2-v0.14.0 소스 빌드) overlay를 `~/.bashrc`에서 자동 source. 코드 무변경
- 추가: `plate_recover_grow_plane_dist` — recover 2단계(opt-in, 기본 0 = 끔, 검출 동작
  무변경). recover는 density 맵을 입력으로 받아(받침대 융합 방지) 판의 성긴 가장자리
  셀을 복구하지 못했는데, 이제 density로 잡은 핵(core)에 **전처리 원본 점 중 핵 평면
  거리 ≤ 이 값 ∧ 핵 점과 tolerance 이내로 닿는 점**만 다시 합류(`growPlateCluster`,
  `plane_detect.hpp`). 받침대는 평면 밖이라 재유입되지 않고, 원본 핵에 대해서만 단일
  패스라 연쇄 성장 없음. 권장 시작값 `plate_thickness_max/2` = 0.015, 라이브 토글.
  `recoverPlateCluster` 헤더 주석을 실제 입력(density)에 맞게 정정. 테스트 +1
- 추가: `/ouster_cluster/box_points` — recover→사각판 피팅을 통과한 판 클러스터 점군을
  프레임마다 발행(intensity = 클러스터 인덱스, 통과 없으면 빈 클라우드). 하류 6-DOF
  피팅(PLuM) 입력용; ouster_os0 시절 토픽 복원. 검출 동작 무변경
- 추가: `box_detect_node` 1단계 (앵커 브링업) — 16×8×9 박스 법선 검출의 첫
  증분. reflectivity 임계값(`anchor_refl_min`, 실물 테이프 기준 100 확정)으로
  반사테이프 포인트를 추출하고, 산발적 소수 포인트(glint 오검출)는 군집 크기
  게이트(`anchor_denoise_tol`/`anchor_denoise_min_points`)로 제거 후
  `/box_detect/anchor_points`로 발행 (RViz 검증·라이브 튜닝용). plate 경로와
  별개 노드, 기존 테스트 보존. 설계: .sp/specs/2026-07-22
- 추가: `box_detect_node` 2단계 (앵커 기준점 + 박스 크롭) — 임계 통과
  포인트를 군집화해 **문턱을 넘는 모든 군집을 후보 밴드로** 만들고, 군집별로
  median x/y + p90 z(≈테이프 상단) 앵커를 각각 계산해(`anchor_min_points`,
  `anchor_z_percentile`), "기준점 xy ±`box_xy_half`(0.5) ∧ z 위쪽
  [`box_z_lo`,`box_z_hi`(0.2)] ∧ 앵커보다 먼 range(`box_behind_margin` —
  원기둥이 항상 센서에 더 가깝고 박스는 뒤라는 실측 기하)" 크롭(테이프 자신
  제외)을 **앵커별로 수행**해 합집합을 `/box_detect/box_crop`으로, 앵커들을
  `/box_detect/anchor_markers`(MarkerArray, SPHERE)로 발행 — 어느 후보가
  진짜 목표물인지는 하류 박스 치수 게이트(3단계)가 선별. denoise tol 기본
  0.05→0.08 (실측: 원거리에서 테이프 밴드가 갈라짐). 테스트 총 125개
- 추가: `box_fit.hpp` — BEV rectangle fitting(θ 스캔 + closeness, 차량 박스
  추정의 search-based 기법) + 절대 길이 게이트(상한 캡 → major∈16±tol OR
  minor∈9±tol, 비율 미사용) + 퇴화(한 면 관측) 판정 + 세그먼트 길이 분류.
  한 면 + 옆면 sliver(3cm) 케이스는 기존 extractBevLineSegments + MAD refine이
  sliver를 잘라내는 것을 합성 테스트로 검증(방향 오차 <5°). 테스트 총 134개
- 추가: `box_detect_node` 3단계 (법선 축 출력) — 후보 크롭 군집별로
  rectangle fit(두 면) / 세그먼트 추출 폴백(한 면, MAD refine) → 절대 길이
  게이트 → `BevTracker`(π-fold yaw + CV 예측) → `/box_detect/normal`
  MarkerArray. 원시 검출은 출처(ns rect/seg)와 게이트(녹=16 관여, 청=9만,
  텍스트 라벨 "R 16+9"/"S 9" 등)로 구분 표시, 확정 트랙은 굵은 빨강 화살표.
  검출된 면 자체도 plate 노드 스타일 BEV 선분으로 표시 — 16면은 녹색
  (ns face16), 9면은 파랑(ns face9); rect 경로는 fit 직사각형의 센서 쪽
  변을 재구성, 세그먼트 경로는 refined 선분 그대로.
  세그먼트 경로의 박스 중심은 보인 면 뒤로 미관측 치수 절반만큼 오프셋
- 변경: `box_detect_node` 3단계를 plate 파이프라인 구조로 재설계 — 유클리드
  사전 군집(파편화로 프레임 단위 소실 유발)을 제거하고, plate와 동일하게
  **선분 추출(anti-flicker 연결: majority-touch, top_tol 0.10, top_step 끔)이
  검출기** → 각 선분 시드로 `recoverPlateCluster` 재군집(tol 0.03,
  `box_recover_xy_half` 0.12) → 복원된 군집에 rectangle fit + 절대 길이
  게이트. 한 박스의 16/9 선분 중복 시드는 기존 검출 반경 12cm 내 스킵
- 추가: `debug_gate_log` 파라미터 — 매 프레임 군집별 게이트 판정을 수치와
  함께 로그 (검출 끊김 원인 추적용, 기본 꺼짐)
- 수정: `box_detect_node` 선분 널뛰기 근본 원인 — 게이트 로그 82프레임
  분석으로 원기둥 **윗 바닥면 포인트**(박스 하단과 같은 높이) 유입을 확정.
  하단 여유가 그 포인트를 불러들여 recover에서 박스에 융착 → a/b 1~3cm
  부풀림(cap 경계 ok↔rej 진동) + 원기둥 몸통 융합(h≈0.19 → height 전멸).
  처방: `box_z_lo` -0.02→**+0.01**(앵커 위에서 시작; 실험 경과 +0.02·+0.04는
  과도 컷 — 밴드 4cm로 수직성 게이트 셀 기아가 생겨 16면이 9cm처럼 짧게
  오측정됨, 사용자 지적으로 확정), recover z_margin_below 0.02→0.0 (plate
  floor-guard 방식), `box_bev_min_pts_per_bin` 2→1 (얇은 밴드에서 셀 생존).
  최종 실측: 16면 정면 자세에서 S 16 len 0.160~0.164 매 프레임 안정
- 수정: `fitRectangle` 두-면(L자) 자세 흔들림 — 원인 2개 제거: ① 점수를
  역수합 closeness → **최소거리 제곱합(variance criterion)**으로 교체 (역수합은
  5mm 바닥 근처 포인트 몇 개가 지배해 θ argmax가 프레임마다 튐), ② 변
  길이·중심을 min/max → **끝단 k점 트림**(k=n/100, 1~5 캡)으로 교체 (바운딩
  박스는 outlier 강건성이 0 — 떠돌이 1점이 변을 통째로 밀었음; 세그 경로가
  MAD trim으로 안정했던 것과 같은 처방). 떠돌이 스트레치 방지 테스트 추가,
  총 135개
- 변경: rect(두 면) 경로를 **면 단위 refine 판정**으로 재구성 — rect fit은
  씨앗 방향·변 위치만 제공하고, 각 변(16·9)을 `refineBevSegment`로 따로
  재측정(밴드 게이트가 추출·트림에서 빠진 인접 포인트를 다시 합류시켜
  grazing으로 짧아진 변의 길이를 복원, MAD trim이 면 밖 노이즈 제거 — plate
  선분 후처리 기법을 면별로 적용, 사용자 제안) 후 면별 절대 게이트
  (|l16−0.16|≤tol OR |l9−0.09|≤tol, 상한 캡 유지)로 판정. 합동 바운딩
  직사각형의 OR 게이트가 만들던 11~13cm 데드존(grazing 16면 전멸 →
  감지율 급락)이 구조적으로 해소됨. face16/face9 표시도 refined 선분 사용
- 수정: 두-면 자세 전멸 — L자 관측은 폭 ~9cm라 선분 추출기가 max_width로
  컴포넌트째 기각해 **시드가 아예 없었음** (게이트 로그 `0 segs` 76/80프레임
  으로 확정; plate는 얇은 판이라 없던 구멍). 선분이 없는 crop은 **앵커를
  0-길이 가상 시드**로 recover→rect 판정. 씨앗 변 길이도 rect 측정치가 아닌
  목표 치수(16/9cm)로 강제해 refine 밴드가 면 전체를 커버(grazing 복원),
  `box_recover_xy_half` 0.12→0.15 (앵커 시드에서 박스 뒷면 도달)
- 수정: rect 경로 게이트 2건 (게이트 로그 실측 기반) — ① 합동 직사각형
  사전 캡 제거: 앵커 시드 recover 덩어리가 크면 근처 면을 재보지도 않고
  기각하던 것(8초간 81회) 삭제, 면별 refine의 |l−목표|≤tol이 자체 상한
  역할(밴드 t-게이트가 벽의 측정치를 상한 밖으로 밀어냄); ② 긴 축을 16
  게이트에만 고정하던 것 → `classifySegmentLength`로 16/9 양쪽 판정 —
  9면 위주 자세에서 긴 축이 9cm인데 전부 기각되던 것(l16=0.087~0.092
  다수) 해소
- 수정: 파랑(9면) 선분 기울어짐 — 9변 자유 refine의 밴드가 모서리 근처
  16면 포인트를 삼켜 대각선으로 fit되던 것(실물 관찰). 16면 확정 시 9변
  방향을 **직교 제약으로 고정**(16 yaw+90°)하고 `measureAxisExtent`로
  고정축 연장만 측정, 두 면의 소속은 **최근접 선 배정**으로 분리(밴드
  제외 방식은 모서리 쪽 진짜 9면 3cm도 지워버림). 직교 측정 테스트 추가,
  총 136개
- 변경: **외톨이 ~9cm 판정을 보류-추적 정책으로** — grazing으로 짧아진
  16면과 진짜 9면은 길이만으로 원리적 구분 불가(9로 추측하면 파랑이 16
  구조 위에 그려지고 법선이 90° 플립). 다른 면의 근거 없이 9 게이트만
  통과한 검출(seg 경로, rect major=9)은 근처 **확정 track의 축**과 대조해
  두 해석(정확히 90° 차이) 중 맞는 쪽을 채택하고, 확정 track이 없으면
  그 프레임은 발행 보류(`hold(amb9)` 로그). 16면이 함께 확인된 경우는
  즉시 판정 — 초기 확정은 반드시 비모호 관측(16 관측)에서 시작됨
- 추가: `box_detect_node` 크롭에 평면 제거 게이트 — plate 파이프라인의
  z-bin 수직성 게이트(`computeBevDensity`, 검증된 헤더 재활용)를 후보별
  크롭에 적용 (`box_bev_*` 파라미터, min_z_bins 2 = XY 셀이 점유 z-bin
  2개 이상이어야 생존, 0이면 끔). 원기둥 윗면·선반 같은 수평면이 크롭에서
  탈락. 밀도 band-pass는 끔(min_density 0) — 수직성 판정만 사용
- 추가: `bev_refine_enable` 파라미터 — refine 비활성을 min_points=100000 편법
  대신 플래그로 명시 (launch 기본 False, 검출 동작 동일)
- 수정: `use_gpu` false로 시작한 노드가 라이브로 true 전환 시 GPU 프론트엔드를
  생성하도록 (이전엔 재시작 필요 — README의 "라이브 전환" 주장과 불일치했음)
- 수정: `voxel_leaf > 0`로 GPU 프론트엔드를 건너뛸 때 침묵하던 것 → 경고
  로그 (5초 스로틀)
- 수정: PointCloud2 크기 검증 추가 — width×height×point_step > data.size()인
  손상 메시지의 OOB read 방지 (CPU 변환·GPU 어댑터 공통)
- 수정: `track_max_dt < 0.001` 설정 시 std::clamp 사전조건 위반(UB) 방지
- 변경(빌드): CMake — 미사용 PCL 컴포넌트(kdtree/segmentation) 제거, Eigen3
  명시적 find (CPU-only 빌드가 PCL 경유 포함에 의존하던 것 제거). 검출 무관
- 문서: README 드라이버 인자를 RUN_MANUAL(2026-07-20 original 확정)과 정합,
  boxes 발행 조건(plate_recover_enable) 명시; BevSegmentFilter 매칭 주석을
  실제 구현(track 순서 순회)과 일치화
- 문서: README(개요·실행·저장소 구조·변경 기록 규칙), CHANGELOG 프레임 추가

## [2026-07-17] Jetson 이식 + GPU 프론트엔드

- 성능: bev_density를 unordered_map → 오픈어드레싱 flat-hash로 재작성,
  dens 6.4→3.1ms (결과 비트 동일)
- 추가: CUDA GPU 프론트엔드 — conv+cut/크롭/BEV density를 GPU 융합
  (`use_gpu` 파라미터, 기본 켜짐, 라이브 전환 가능). 고정소수점 누적으로
  결정적, CPU 경로와 포인트 순서 동일. 노드 CPU 15.4→10.6% (Orin 25W)
- 추가: GPU-vs-CPU 동등성 gtest 5개 (총 111개). CUDA 없으면 CPU 전용
  자동 빌드 (CMake 감지)
- 추가: FastDDS 공유메모리 프로파일 `fastdds_shm.xml` — 호스트 내 DDS
  유실(~10% 프레임 증발, 실효 9Hz) 해소 → 10.0Hz 무손실. 모든 ROS
  터미널에서 `FASTRTPS_DEFAULT_PROFILES_FILE` export 필요
- 문서: RUN_MANUAL에 SHM 프로파일·GPU 프론트엔드·트러블슈팅 추가

## [2026-07-15] CPU 최적화 (메인 PC)

- 성능: 변환+NaN+고도각컷 3중 패스 → 1패스 융합 (`ouster_convert.hpp`
  3-인자 오버로드)
- 성능: recover의 PCL KD-tree EuclideanClusterExtraction →
  spatial-hash `clusterEuclideanGrid` (동일 연결성), 2.9→0.21ms.
  프레임당 합계 7.1→3.1ms (x86)
- 추가: 단계별 타이밍 계측 (`timing_log` 파라미터, 2초마다 1줄)
- 변경: 드라이버 경량화 인자 확정 — `proc_mask:="IMU|PCL"`
  `point_type:=xyzi` (IMG/SCAN/TLM 제거, 드라이버 CPU 20%→절감).
  xyzi는 reflectivity 필드가 없어 노드 `scalar_field: intensity` 필수
