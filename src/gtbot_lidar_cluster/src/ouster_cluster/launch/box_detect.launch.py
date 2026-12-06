from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ouster_cluster',
            executable='box_detect_node',
            name='box_detect_node',
            output='screen',
            parameters=[{
                # stage 1 (anchor bring-up) — deliberately WIDE gates so the
                # tape is visible first; tighten after checking in RViz.
                'preprocess_max_range': 3.0,
                'preprocess_z_min': -1.5,   # cylinder/tape height unknown yet
                'preprocess_z_max': 0.5,
                'preprocess_voxel_leaf': 0.0,
                'elev_filter_enable': False,  # off until tape elevation is known
                # anchor: reflectivity (distance-corrected 0-255) threshold.
                # 100 confirmed on the real tape (2026-07-22); tune live:
                #   ros2 param set /box_detect_node anchor_refl_min 150.0
                'anchor_refl_min': 100.0,
                # sparse-hit denoise: scattered few-point groups passing the
                # threshold (edge glints) are dropped — only clusters with
                # >= min_points survive (0 disables either).
                # tol 0.08 confirmed live (2026-07-22): 0.05 split the tape
                # band at range as the point spacing grew
                'anchor_denoise_tol': 0.08,
                'anchor_denoise_min_points': 10,
                # anchor reference point: median x/y of the tape points,
                # z at the 0.9 percentile (~tape top = box bottom)
                'anchor_min_points': 5,
                'anchor_z_percentile': 0.9,
                # box-candidate crop relative to the anchor: XY window around
                # it, z ABOVE it only (cylinder/floor drop out), range BEHIND
                # the tape only (the cylinder is always nearer the sensor than
                # the box — anything in front cannot be the box), tape points
                # themselves excluded. Stage-2 check: /box_detect/box_crop
                # should contain the box and nothing else.
                'box_xy_half': 0.3,    # 2026-07-22 실측: 0.18은 박스를 놓치고 0.5는 과함
                'box_z_lo': 0.01,      # 앵커 위 1cm부터 (2026-07-22 실측 확정).
                                       # -0.02: 원기둥 윗 바닥면 고리 유입 → 길이
                                       # +3cm 부풀림·cap 경계 진동. +0.04: 과도 컷
                                       # → 밴드 4cm로 셀 기아, 16면이 9cm처럼 짧게
                                       # 오측정. +0.01이면 S 16이 len 0.160~0.164로
                                       # 매 프레임 안정 (recover z_margin_below 0.0
                                       # + min_pts_per_bin 1과 세트로 성립)
                'box_z_hi': 0.2,       # box height 0.08 + top margin
                'box_behind_margin': 0.0,  # point range >= anchor range + this
                # planar-point removal inside the crop — plate 파이프라인의
                # z-bin 수직성 게이트 재활용: XY 셀이 점유 z-bin(min_pts_per_bin
                # 이상 든 5cm 구간)을 min_z_bins개 이상 가져야 생존. 평면(원기둥
                # 윗면·선반)은 1개 bin뿐이라 탈락. min_z_bins 0 = 게이트 끔.
                'box_bev_cell_size': 0.03,  # 0.02는 원거리에서 셀당 포인트가
                                            # 모자라 과도삭제 (2026-07-22 실측)
                'box_bev_z_bin': 0.05,
                'box_bev_min_pts_per_bin': 1,  # 크롭 밴드가 얇아 셀당 포인트가 적음 —
                                               # 2면 박스 셀이 굶어 죽음 (2026-07-22 실측)
                'box_bev_min_z_bins': 2,
                'box_bev_dual_grid': True,   # 셀 경계에 걸린 구조 구제
                'box_bev_drop_lonely': True,  # 8-이웃 없는 고립 셀 제거
                # stage 3 (plate 구조 계승): 선분 추출이 검출기 → 선분 시드
                # 주변 recover 재군집으로 박스 전체 복원 → rectangle fit +
                # 절대 길이 게이트(상한 캡 후 16±tol OR 9±tol, 비율 없음)
                'box_cluster_tol': 0.03,      # recover 재군집 tol (plate와 동일)
                'box_cluster_min_points': 10,
                'box_recover_xy_half': 0.15,  # 시드 주변 recover 크롭 반경
                                              # (앵커 가상 시드에서 박스 뒷면까지 도달)
                'box_len_a': 0.16,
                'box_tol_a': 0.03,
                'box_len_b': 0.09,
                'box_tol_b': 0.02,
                'box_height': 0.08,  # z_lo 0.01이면 박스 높이가 온전히 재짐 (실측 h 0.08~0.09)
                'box_tol_h': 0.03,
                'box_degenerate_b': 0.04,   # fit된 짧은 변이 이보다 얇으면 한 면 관측
                'box_seg_max_width': 0.07,  # 세그먼트 경로의 sliver 허용 폭
                # 법선 축 tracker (π-fold yaw EMA + CV 예측). RViz:
                # /box_detect/normal — ns rect/seg=프레임 원시 검출(녹=16 관여,
                # 청=9만, 라벨 텍스트), ns tracked=확정 트랙(굵은 빨강)
                'track_match_distance': 0.5,
                'track_pos_alpha': 0.5,
                'track_vel_alpha': 0.5,
                'track_yaw_alpha': 0.2,
                'track_confirm_frames': 2,
                'track_max_missed': 3,
                'track_max_dt': 0.3,
                # 검출 끊김 원인 추적: 켜면 매 프레임 군집별 게이트 판정을
                # 수치와 함께 로그 (예: [n=182 RECT rej(height) a=.. b=.. h=..])
                'debug_gate_log': False,
                # needs driver point_type:=original (has reflectivity field)
                'scalar_field': 'reflectivity',
                'input_topic': '/ouster/points',
            }],
        ),
    ])
