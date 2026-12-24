"""ouster_cluster 반사판 검출(boxes) → gtbot별 상대위치·헤딩 추정 → /gtbotN/state_est.
rel_*는 platform 기준·월드축 정렬(IMU yaw 회전), yaw는 월드 기준.

검출 스테이지는 실물 랩 파이프라인(gtbot_lidar_cluster의 ouster_cluster_node,
OS0 클라우드 → BEV 라인 → 14×10cm plate 판정 → EMA 트래커 → /ouster_cluster/boxes)이
담당하고, 이 노드는 boxes를 platform 상대·월드 정렬로 변환해 트랙 배정·KF·발행만
한다(연관/재획득/KF 로직은 마스트 캠페인에서 검증된 것을 그대로 재사용).

프레임 규약: boxes는 입력 클라우드 프레임(FLU, z 위) — 중심 변환은
`perception_core.lidar_to_world`(y 미러 + R(+yaw_p)) 재사용, 방향각은 FLU y 미러로
θ→−θ이므로 world = yaw_p − θ_flu. z_water_offset = 라이다의 수면 위 높이
(마운트 0.36 m − platform 흘수 0.162 m = 0.198 m) — 흘수가 바뀌면 여기만 다시 잰다.

plate yaw는 π-대칭(mod 180°)이라 로봇 헤딩은 `fold_heading`이 베어링 사전정보
(팔로워는 platform 지향)로 접어 해소한다 — 기대 헤딩에서 90° 넘게 벗어난 자세는
원리적으로 복원 불가(마커 체계의 구조적 성질, S4 이탈로 문서화)."""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import Float64MultiArray
from .mixer import yaw_of, wrap, world_to_body
from .relative_state import OFFSETS
from .perception_core import (lidar_to_world, decode_wirebox, fold_heading,
                              kf_step, assign_tracks)

ROBOTS = ['gtbot', 'gtbot2', 'gtbot3']

SPAWN_REL = [(1.5, 0.0), (-0.75, 1.3), (-0.75, -1.3)]  # 스폰 상대 위치 — 트랙 초기값·재획득 앵커

class _Tap:
    """발행한 state_est 를 기억해 두는 래퍼 — 같은 값을 라이다 프레임으로 다시 내보내는 데 쓴다."""
    def __init__(self, pub):
        self.pub, self.last = pub, None

    def publish(self, msg):
        self.last = msg.data
        self.pub.publish(msg)


class PlatformPerception(Node):
    def __init__(self):
        super().__init__('platform_perception')
        for n, d in [('z_water_offset', 0.198),
                     ('track_gate', 0.6),
                     ('kf_q', 0.5), ('kf_r', 0.025),
                     # marker_offset(2026-08-11): 판 중심의 body 좌표. 라이다는 판을
                     # 보는데 제어·평가는 로봇 원점 기준이라, 이 값을 빼지 않으면 판까지의
                     # 거리가 그대로 위치 오차가 된다. 판이 충돌체로 들어온 뒤 실측 위치
                     # RMSE가 세 대 모두 0.138 m로 나왔고, 이는 판 중심 오프셋
                     # |(0.0014, -0.1386)| = 0.1386 m와 일치한다(S4 임계 0.1 m 초과의 원인).
                     # 값은 GTBOT.obj 원본 메시에서 실측한 판 중심(몸체 프레임).
                     ('marker_offset', [0.0014, -0.1386]),
                     ('track_reset', 4.0),
                     ('input_mode', 'boxes'), ('intensity_min', 100.0),
                     # yaw_se_max(2026-08-10, 프로브 D): 라인피팅 기울기 표준오차(rad)가
                     # 이 값을 넘는 프레임은 헤딩 EMA 갱신 보류(위치·KF는 정상). est 체제
                     # 실측: 헤딩 오차가 요레이트 상관(+0.25~0.41) — 요동으로 판이
                     # 비스듬해진 순간 교차-거리 스팬이 줄어 기울기 분산이 폭발하는
                     # 아스펙트 붕괴 프레임의 선별 차단. 0=게이트 없음.
                     # 0.12(프로브 D): S4 첫 통과(7.7/7.8/10.0°). 0.08(프로브 E)은
                     # 역효과(S4 여유 축소·S6 열화) — 0.12 확정. S5는 GT 물리 정렬
                     # 지표라 이 게이트와 무관(gate_s5.py).
                     ('yaw_se_max', 0.12),
                     # --- 저하 시나리오 주입(2026-08-12, 기본값 0 = 종전 동작) ---
                     # lidar_yaw_bias: 라이다 0° 방위와 플랫폼 body 프레임의 정합 오차
                     # [rad]. 실기 장착·캘리브레이션에서 0.5~1°는 흔하고, 이 값은
                     # 모든 검출의 월드 변환에 공통으로 실려 로봇 3대에 같이 전파된다.
                     ('lidar_yaw_bias', 0.0),
                     # imu_yaw_sign: 플랫폼 IMU yaw 가 z-아래 규약과 반대면 -1
                     ('imu_yaw_sign', 1.0),
                     # solo: 실물 1대 시험. 검출은 agent1 트랙에만 붙이고(번호가 바뀌지 않는다),
                     # agent2·3 은 자기 목표 자리에 정지해 있는 가상 로봇으로 발행한다.
                     ('solo', False),
                     # real_agents: 실물 번호('12' = agent1·2, 나머지는 가상). 빈 값이면 solo 가 정한다(true='1', false='123').
                     ('real_agents', ''),
                     # step_yaw_offset(input_mode='step'): 스텝블록 yaw 0° 와 로봇 전방의 장착 각 [rad] — 캘리브레이션
                     ('step_yaw_offset', 0.0),
                     # step_yaw_offset_2: agent2 에만 더하는 장착 각 [rad]. agent2 는 추진기 축 배정이 agent1 과 달라
                     # (surge=ch3·4) 선체 전방이 블록 기준으로 돌아가 있을 수 있다. 0 = agent1 과 같음.
                     ('step_yaw_offset_2', 0.0),
                     # step_meas_max_age: 실측(pose_icp)이 이 시간[s] 넘게 없으면 pose_kf 를 버린다. 0 = 끔(종전 동작).
                     # 검출기는 블록을 놓쳐도 track_drop_frames 동안 등속 예측을 pose_kf 로 계속 내는데, 그걸 실측으로
                     # 받으면 로봇이 타겟을 지나쳐 달아나는 허상을 쫓는다(2026-12-23 실측: 9 s 간 0.36 m/s 로 외삽).
                     ('step_meas_max_age', 0.0),
                     # det_dropout: 프레임별 검출 누락 확률. 젖은 판·수면 반사·큰
                     # 입사각으로 재귀반사가 죽는 실기 현상의 대리. 검출 자체를 버리므로
                     # 하류(트랙 재획득·KF 외삽·valid)가 실제와 같은 경로로 반응한다.
                     ('det_dropout', 0.0), ('dropout_seed', 0),
                     # dropout_mode(2026-08-14): 'uniform'은 균일 확률(종전),
                     # 'incidence'는 **입사각 의존**이다. 실물 bag 분석에서 미검출의
                     # 원인이 속도가 아니라 시선-판 각 φ임이 드러났다 — 정지(φ85°)
                     # 531프레임 미검출 0%, 손으로 눕힌 bag(φ중앙 74°) 41%.
                     # φ = 90° − |조준 이탈|이다(로봇이 플랫폼을 정확히 향하면 판이 정면).
                     # 모델: φ ≥ phi_full이면 0%, φ ≤ phi_zero면 100%, 사이는 선형.
                     # **주의 — 이 곡선은 가정이다.** 실측이 고정하는 것은 φ85°에서 0%뿐이고,
                     # 실물 bag의 φ 통계는 '검출된 프레임'만 모은 것이라 편향돼 있어
                     # 기울기를 고정하지 못한다. 되먹임 유무(정성)를 보는 용도다.
                     ('dropout_mode', 'uniform'),
                     # phi_log: 입사각 진단용 CSV 경로. 빈 문자열이면 끈다(기본).
                     # 녹화 도구가 점군에서 따로 재는 φ와 대조하기 위한 것.
                     ('phi_log', ''),
                     ('inc_phi_full', 80.0), ('inc_phi_zero', 50.0)]:
            self.declare_parameter(n, d)
        p = lambda n: self.get_parameter(n).value
        self.z_off = p('z_water_offset')
        self.gate = p('track_gate')
        self.lidar_yaw_bias = float(p('lidar_yaw_bias'))
        self.imu_yaw_sign = float(p('imu_yaw_sign'))
        real = str(p('real_agents')) or ('1' if p('solo') else '123')
        if not set(real) <= set('123'):
            raise ValueError(f"real_agents='{real}': 1~3 숫자만 이어 쓴다(예: 12)")
        self.real = sorted({int(c) - 1 for c in real})   # 실물 로봇 인덱스
        self.n_trk = len(self.real)
        # boxes·points 연관은 앞에서부터 n_trk 대만 다룬다. 건너뛰어 고르는 것은 번호가 붙어 나오는 step 만.
        if p('input_mode') != 'step' and self.real != list(range(self.n_trk)):
            raise ValueError(f"real_agents='{real}' 는 input_mode:=step 에서만 된다")
        self.hold = False                               # solo 에서 한 번 잡은 뒤: 먼 검출로 건너뛰지 않음
        self.det_dropout = float(p('det_dropout'))
        self.drop_rng = np.random.default_rng(int(p('dropout_seed')))
        self.dropout_mode = str(p('dropout_mode'))
        self.phi_full = float(p('inc_phi_full'))
        self.phi_zero = float(p('inc_phi_zero'))
        self.phi_log = open(str(p('phi_log')), 'w') if str(p('phi_log')) else None
        if self.phi_log:
            # yaw_p를 같이 남긴다 — origin은 이미 월드축 정렬이라, 점군 FLU 좌표로 재는
            # 쪽과 짝지으려면 R(+yaw_p)·(x,−y) 변환을 되돌릴 수 있어야 한다.
            self.phi_log.write('t,ox,oy,phi,kept,yaw_p,px,py,phi_robot\n')
        self.yaw_p = self.lidar_yaw_bias                 # IMU 가 안 와도 bias 는 적용(LiDAR 고정 기준)
        # 초기 트랙 = 스폰 상대 위치(로봇들은 편대 밖에서 출발 — Task 1 실측 반영)
        self.tracks = [np.array(o) for o in SPAWN_REL]
        self.kf_q, self.kf_r = p('kf_q'), p('kf_r')
        self.marker_offset = np.array(p('marker_offset'))  # 판 중심의 body 위치(캘리브레이션)
        self.track_reset = p('track_reset')              # 트랙별 재획득 대기(초)
        self.invalid_since = [None] * 3                 # k -> 그 트랙이 무효로 들어간 시각
        self.kf = [None] * 3                            # k -> (x=[px,py,vx,vy], P, t) 트랙별 KF
        self.yaw_ema = [None] * 3                       # k -> 평활 헤딩(코스팅 발행에도 사용)
        self.all_invalid_since = None                   # 전 트랙 invalid 5s 지속 → 스폰 리셋
        self.create_subscription(Imu, '/platform/imu', self.on_imu, 10)
        # input_mode(2026-08-10): 'boxes' = 실물 랩 검출기(ouster_cluster) 출력 소비
        # (실기 경로). 'points' = 반사강도 클러스터링 직접 검출(sim 경로) — sim
        # RotatingLidar의 판=255 강도 모델 위에서 클러스터+PCA로 중심·장축을 얻는다.
        # 실물도 레트로리플렉터 강도 컷 기반이라 검출 원리는 동일하고, 하류(연관·
        # KF·발행)는 두 모드가 완전히 공유한다.
        self.input_mode = p('input_mode')
        self.intensity_min = float(p('intensity_min'))
        self.yaw_se_max = float(p('yaw_se_max'))
        if self.input_mode == 'step':
            # 스텝블록 검출기(/step_block/agent_N/pose_kf)를 그대로 쓴다: 번호가 붙어 나오므로 연관이 필요 없고
            # yaw 에 180° 모호성이 없다. 반사판 상자는 주변 반사체와 섞이고 실물 로봇에서 자주 끊긴다.
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from rclpy.qos import qos_profile_sensor_data
            self.step_yaw_offset = [float(p('step_yaw_offset'))] * 3   # 로봇별
            self.step_yaw_offset[1] += float(p('step_yaw_offset_2'))
            self.step = [None] * 3                      # k -> (msg, 수신 시각)
            self.step_meas_max_age = float(p('step_meas_max_age'))
            self.step_icp_t = [-1e9] * 3                # k -> 마지막 실측(pose_icp) 수신 시각
            for k in self.real:
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/step_block/agent_{k + 1}/pose_kf',
                    lambda m, k=k: self.step.__setitem__(k, (m, self.get_clock().now().nanoseconds * 1e-9)),
                    qos_profile_sensor_data)
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/step_block/agent_{k + 1}/pose_icp',
                    lambda m, k=k: self.step_icp_t.__setitem__(k, self.get_clock().now().nanoseconds * 1e-9),
                    qos_profile_sensor_data)
            self.create_timer(0.1, self.on_step)
        elif self.input_mode == 'points':
            from sensor_msgs.msg import PointCloud2
            self.create_subscription(PointCloud2, '/ouster/points', self.on_points, 5)
        else:
            self.create_subscription(MarkerArray, '/ouster_cluster/boxes', self.on_boxes, 5)
        self.pubs = [_Tap(self.create_publisher(Float64MultiArray, f'/{r}/state_est', 10))
                     for r in ROBOTS]
        self.pub_est = self.create_publisher(Float64MultiArray, '/formation/est_lidar', 1)
        self.pub_phi = self.create_publisher(Float64MultiArray, '/platform/det_phi', 10)
        self.pub_slots = self.create_publisher(Float64MultiArray, '/formation/slots_lidar', 1)
        self.create_timer(0.5, self.publish_slots)

    def publish_slots(self):
        # 편대 목표 자리(relative_state.OFFSETS)를 입력 클라우드 프레임(FLU) xy 로 — lidar_to_world 의
        # 역변환. 표시용(gtbot_web)이며 제어에는 쓰이지 않는다.
        out = []
        for x, y in OFFSETS:
            b = world_to_body(x, y, self.yaw_p)
            out += [float(b[0]), float(-b[1])]
        self.pub_slots.publish(Float64MultiArray(data=out))

    def on_imu(self, msg):
        q = msg.orientation
        # lidar_yaw_bias: 라이다-플랫폼 프레임 정합 오차(저하 시나리오 축 2). 0이면 무영향.
        self.yaw_p = self.imu_yaw_sign * yaw_of(q.x, q.y, q.z, q.w) + self.lidar_yaw_bias

    def _det_from_flu(self, center_flu, line_yaw_flu, yaw_ok=True):
        """라이다 FLU (중심, 장축각) -> world (마커오프셋 보정 원점, 접힌 헤딩, 헤딩 신뢰)."""
        xy_w, _h = lidar_to_world(np.array([center_flu]), self.yaw_p, self.z_off)
        xy = xy_w[0]
        line_yaw_w = self.yaw_p - line_yaw_flu           # FLU y 미러: θ→−θ, 이후 R(+yaw_p)
        expected = np.arctan2(-xy[1], -xy[0])            # 베어링 사전정보: platform 지향
        heading = fold_heading(line_yaw_w, expected)
        c, s = np.cos(heading), np.sin(heading)
        origin = xy - np.array([[c, -s], [s, c]]) @ self.marker_offset
        return (origin, heading, yaw_ok)

    def on_step(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        out = [None] * 3
        for k in self.real:
            if self.step[k] is None or t - self.step[k][1] > 0.5:
                continue
            if self.step_meas_max_age > 0.0 and t - self.step_icp_t[k] > self.step_meas_max_age:
                continue                                # 실측 없는 예측값 — 무효로 내보내 로봇이 멈추게 한다
            ps = self.step[k][0].pose.pose
            # pose_kf 는 base_link = os_lidar 를 z 로 180° 돌린 프레임(gtbot_web lidar_to_robot_180 과 같은 관계)
            xy, _h = lidar_to_world(np.array([[-ps.position.x, -ps.position.y, 0.0]]), self.yaw_p, self.z_off)
            q = ps.orientation
            yaw_flu = yaw_of(q.x, q.y, q.z, q.w) + np.pi + self.step_yaw_offset[k]
            out[k] = (xy[0], wrap(self.yaw_p - yaw_flu), True)   # FLU y 미러: θ→−θ
        self._publish(out, t)

    def on_boxes(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        dets = []
        for m in msg.markers:
            if m.id < 0 or len(m.points) != 24:          # DELETEALL 클리어 마커 등 제외
                continue
            pts = [(q.x, q.y, q.z) for q in m.points]
            center_flu, line_yaw_flu = decode_wirebox(pts)
            dets.append(self._det_from_flu(center_flu, line_yaw_flu))
        self._process(dets, t)

    def on_points(self, msg):
        import sensor_msgs_py.point_cloud2 as pc2
        t = self.get_clock().now().nanoseconds * 1e-9
        arr = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z', 'intensity'),
                                    skip_nans=True)
        hi = arr[arr[:, 3] >= self.intensity_min]
        dets = []
        if len(hi) >= 5:
            xy = hi[:, :2].astype(float)
            # 탐욕 클러스터링: 판 간 최소 간격(스폰 1.1 m+) >> 판 폭(0.14 m)이라
            # 반경 0.35 m 단순 배정으로 충분하다.
            centers, members = [], []
            for q in xy:
                for i, c in enumerate(centers):
                    if np.hypot(q[0] - c[0], q[1] - c[1]) < 0.35:
                        members[i].append(q)
                        centers[i] = np.mean(members[i], axis=0)
                        break
                else:
                    centers.append(q.copy())
                    members.append([q])
            for c, m in zip(centers, members):
                if len(m) < 5:                            # 잡음 클러스터 배제
                    continue
                pts2 = np.array(m) - c
                # 광선-회귀 적합(2026-08-10): 라이다 거리 노이즈는 광선 방향에만
                # 있고 방위각은 무잡음이다. 원시 PCA는 노이즈 분산(광선 방향)이 판
                # 길이 분산과 비슷해 주축이 광선 쪽으로 회전(S4 실측 15° 계통 편향).
                # 교차-거리(x, 무잡음)에 대한 광선-거리(y)의 OLS 회귀는 이 편향이
                # 없다(y-잡음만 가정하는 회귀의 기본 성질). 2σ 트림 1회로 모서리
                # 리턴 지렛대 억제. 오프라인 실측: 중앙값 15°→8.8°.
                u_ray = c / max(float(np.hypot(c[0], c[1])), 1e-6)
                u_perp = np.array([-u_ray[1], u_ray[0]])
                x = pts2 @ u_perp
                y = pts2 @ u_ray
                s = float(np.polyfit(x, y, 1)[0])
                res = y - s * x
                keep = np.abs(res - np.median(res)) < 2 * np.std(res) + 1e-9
                if keep.sum() >= 5:
                    s = float(np.polyfit(x[keep], y[keep], 1)[0])
                    x, y = x[keep], y[keep]
                # 기울기 표준오차(rad 근사) — 아스펙트 붕괴 프레임 선별(yaw_se_max 주석)
                sx = float(np.std(x))
                se = float(np.std(y - s * x)) / max(sx * np.sqrt(len(x)), 1e-6)
                yaw_ok = self.yaw_se_max <= 0.0 or se <= self.yaw_se_max
                dvec = u_perp + s * u_ray
                line_yaw_flu = float(np.arctan2(dvec[1], dvec[0]))
                z_mid = float(np.median(hi[:, 2]))    # 판 높이는 전 로봇 공통
                dets.append(self._det_from_flu((float(c[0]), float(c[1]), z_mid),
                                               line_yaw_flu, yaw_ok))
        self._process(dets, t)

    def _process(self, dets, t):
        # det_dropout(저하 시나리오 축 3): 검출을 프레임별로 독립 기각한다. 배정 전에
        # 버려야 트랙 재획득·KF 외삽·valid 하강이 실기와 같은 경로로 일어난다.
        if self.dropout_mode == 'incidence' and dets:
            keep = []
            # 진단 발행: [yaw_p, (ox, oy, phi, kept) × N]. 검출 생존을 실제로 결정한 φ를
            # 그대로 내보내, 시각화가 점군에서 φ를 다시 재다 편의를 얹는 일을 없앤다.
            phi_msg = [self.yaw_p]
            for d in dets:
                origin, heading = d[0], d[1]
                # 기준점 정정(2026-08-15): 입사각은 **판**의 성질이므로 베어링도 판
                # 중심에서 재야 한다. origin은 _det_from_flu가 판 중심 xy에서
                # marker_offset을 빼 만든 **로봇 중심**이라, 그대로 쓰면 시차
                # γ = atan(0.1386/r)만큼(1 m에서 7.8°) 낙관적으로 판정해 검출이
                # 실제보다 늦게 죽는다. 실측 확인: 판 기준 φ는 점군에서 직접 잰 값과
                # 0.79°(산포 2.34°)로 붙고, 로봇 기준은 8.17° 벌어진다.
                cc, ss = np.cos(heading), np.sin(heading)
                plate = origin + np.array([[cc, -ss], [ss, cc]]) @ self.marker_offset
                expected = np.arctan2(-plate[1], -plate[0])    # 판→플랫폼 베어링
                phi = np.degrees(np.pi / 2 - abs(wrap(heading - expected)))
                # 진단용으로 옛 기준(로봇 중심)도 남긴다 — 정정 전후 대조에 쓴다.
                phi_robot = np.degrees(np.pi / 2 - abs(wrap(
                    heading - np.arctan2(-origin[1], -origin[0]))))
                pd = np.clip((self.phi_full - phi) / (self.phi_full - self.phi_zero), 0.0, 1.0)
                ok = self.drop_rng.random() >= pd
                if ok:
                    keep.append(d)
                phi_msg += [float(origin[0]), float(origin[1]), phi, float(ok)]
                if self.phi_log:
                    self.phi_log.write(f'{time.time():.3f},{origin[0]:.4f},'
                                       f'{origin[1]:.4f},{phi:.2f},{int(ok)},'
                                       f'{self.yaw_p:.5f},{plate[0]:.4f},'
                                       f'{plate[1]:.4f},{phi_robot:.2f}\n')
            if self.phi_log:
                self.phi_log.flush()
            self.pub_phi.publish(Float64MultiArray(data=phi_msg))
            dets = keep
        elif self.det_dropout > 0.0 and dets:
            dets = [d for d in dets
                    if self.drop_rng.random() >= self.det_dropout]
        out = [None] * 3
        # 전역 최적 배정(탐욕 선점 기아 제거, round 12). 게이트 0.6은 그대로 강제된다.
        asg = assign_tracks([d[0] for d in dets], self.tracks[:self.n_trk], self.gate) \
            + [None] * (3 - self.n_trk)
        for k, j in enumerate(asg):
            if j is not None:
                out[k] = dets[j]
        # 트랙별 재획득: 어떤 트랙이 track_reset초 연속 무효면 그 트랙만 되살린다. 미배정
        # 검출이 있으면 그쪽으로 앵커를 스냅하고(고착 해제의 근본), 없으면 스폰 규약으로.
        free = [j for j in range(len(dets)) if j not in asg]
        self.hold = self.hold or (self.n_trk == 1 and out[0] is not None)
        for k in range(self.n_trk):
            if out[k] is not None:
                self.invalid_since[k] = None
                continue
            if self.invalid_since[k] is None:
                self.invalid_since[k] = t
            elif t - self.invalid_since[k] > self.track_reset:
                # shortcut: solo 는 잡은 뒤 2×gate 밖 검출(주변 반사체)로 안 넘어간다 — 그보다 멀리
                # 놓친 로봇은 노드 재시작으로 다시 잡는다. 움직임으로 구분하게 되면 이 제한을 푼다.
                near = [q for q in free if not self.hold
                        or np.linalg.norm(dets[q][0] - self.tracks[k]) < 2 * self.gate]
                if near:
                    j = min(near, key=lambda q: np.linalg.norm(dets[q][0] - self.tracks[k]))
                    free.remove(j)
                    self.tracks[k] = dets[j][0]
                elif not self.hold:
                    self.tracks[k] = np.array(SPAWN_REL[k])
                self.invalid_since[k] = None
        # 전 트랙이 동시에 5s 넘게 invalid면 스폰 상대위치로 리셋(드리프트로 트랙이
        # 영구 미아가 되는 것을 막는 재획득 앵커).
        if all(o is None for o in out):
            if self.all_invalid_since is None:
                self.all_invalid_since = t
            elif t - self.all_invalid_since > 5.0 and not self.hold:
                self.tracks = [np.array(o) for o in SPAWN_REL]
        else:
            self.all_invalid_since = None
        self._publish(out, t)

    def _publish(self, out, t):
        for k, pub in enumerate(self.pubs):
            if k not in self.real:                      # 가상 로봇: 자리에 서서 플랫폼을 향함
                x, y = OFFSETS[k]
                pub.publish(Float64MultiArray(
                    data=[float(x), float(y), 0.0, 0.0, float(np.arctan2(-y, -x)), 1.0]))
                continue
            if out[k] is None:
                # 코스팅(2026-08-10): 짧은 검출 공백(<0.8 s)은 상수속도 KF 예측을
                # 유효로 발행해 잇는다 — sim의 록킹 유도 프레임별 명멸(per-frame
                # 30~50%)이 est 유효율을 붕괴시키는 것을 추정기 표준 설계로 흡수.
                # 헤딩은 마지막 평활값 유지. 긴 공백은 기존대로 무효.
                if self.kf[k] is not None and 0.0 < t - self.kf[k][2] < 0.8 \
                        and self.yaw_ema[k] is not None:
                    x = self.kf[k][0]
                    dtc = t - self.kf[k][2]
                    pub.publish(Float64MultiArray(
                        data=[float(x[0] + x[2] * dtc), float(x[1] + x[3] * dtc),
                              float(x[2]), float(x[3]), float(self.yaw_ema[k]), 1.0]))
                else:
                    pub.publish(Float64MultiArray(data=[0.0] * 5 + [0.0]))
                continue
            rel_w, yaw_w, yaw_ok = out[k]
            # 트랙별 상수속도 KF — 발행 위치·속도는 필터 상태다. 실종 구간에는 전파하지
            # 않고(무효 발행), 재획득 시 실제 경과 dt로 한 스텝 돌려 자연히 이어붙인다.
            dt = t - self.kf[k][2] if self.kf[k] is not None else None
            if dt is None or not (0.0 < dt < 1.0):              # 초기화·긴 공백 -> 재초기화
                x = np.array([rel_w[0], rel_w[1], 0.0, 0.0])
                P = np.diag([self.kf_r ** 2, self.kf_r ** 2, 0.5 ** 2, 0.5 ** 2])
            else:
                x, P = kf_step(self.kf[k][0], self.kf[k][1], rel_w, dt, self.kf_q, self.kf_r)
            self.kf[k] = (x, P, t)
            self.tracks[k] = rel_w                              # 게이트 앵커는 생측정 유지(트래킹 시맨틱 불변)
            # 헤딩 EMA(2026-08-10): 희소 링(셀 3~7개) 라인피팅 yaw는 잡음이 커
            # (S4 실측 중앙값 32~43°) 원측정 대신 각도 EMA(α=0.65)를 발행 — PCA 프레임 잡음 ~2°라 강평활 불필요; α 0.25의 랙(τ~0.4s)이 요동 중 12~20° 오차 주인(S4 실측 15°). 공백
            # 2 s 넘으면 리셋해 오래된 값에 안 끌린다.
            if self.yaw_ema[k] is None or (dt is not None and dt > 2.0):
                self.yaw_ema[k] = yaw_w                 # 부트스트랩·리셋은 게이트 무관(발행 연속성)
            elif yaw_ok:                                # 아스펙트 붕괴 프레임은 EMA 보류(프로브 D)
                # α 0.65→0.5(프로브 G): 랙 우려는 kpsi 0.15로 요동이 줄어(S5 6~7°) 약화 —
                # 게이트 통과 프레임 위 평활 강화로 S4 잔여 잡음(gtbot3 10.2° 경계) 마감.
                e = np.arctan2(np.sin(yaw_w - self.yaw_ema[k]),
                               np.cos(yaw_w - self.yaw_ema[k]))
                self.yaw_ema[k] = float(np.arctan2(
                    np.sin(self.yaw_ema[k] + 0.5 * e),
                    np.cos(self.yaw_ema[k] + 0.5 * e)))
            pub.publish(Float64MultiArray(
                data=[float(x[0]), float(x[1]), float(x[2]), float(x[3]),
                      float(self.yaw_ema[k]), 1.0]))
        # 방금 발행한 state_est 위치를 입력 클라우드 프레임(FLU)으로: [x, y, valid] × 3. 표시용(gtbot_web).
        est = []
        for pub in self.pubs:
            b = world_to_body(pub.last[0], pub.last[1], self.yaw_p)
            est += [float(b[0]), float(-b[1]), float(pub.last[5])]
        self.pub_est.publish(Float64MultiArray(data=est))

def main():
    rclpy.init()
    rclpy.spin(PlatformPerception())
