from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Target in use: the Assem1 print (lower 115x115x70, 3 mm plate, upper 60x60x70 mm shifted 22.5 mm;
# models/StepBlockTarget_assem1.STL is its outer shell). The h70 print (27 mm shift, no plate;
# models/StepBlockTarget_h70.STL) was retired 2026-12-01: pass that file as model_stl to use one.
# The v3 print (100/80 mm, models/StepBlockTarget.STL) is kept only as the fixture of the synthetic tests.
def _target(context):
    return {
        'model_stl': get_package_share_directory('ouster_cluster') + '/models/StepBlockTarget_assem1.STL',
        'low_h': 0.070,
        'up_h': 0.070,
        # photo_yaw:=true — brightness-ratio yaw on. Off by default: the h70 surface and band
        # geometry do not fit the tape model (h70_rot_01: photo -19.7 deg vs ICP -48.1 deg).
        'photo_yaw_enable': LaunchConfiguration('photo_yaw').perform(context).lower() == 'true',
        # agent_imu:=false — the target may rotate on its own with nothing measuring it, so the
        # KF residual yaw-rate must be free (500, same as the no-IMU fallback). true keeps the
        # tight 0.5 deg/s^2 tuned for a target whose rotation the agent IMU reports (h70_rot_02:
        # 0.5 → 0.9 s lag, p90 11°; 500 → no lag, p90 1.2°).
        # false -> 30 (was 500 until 2026-12-01): on a recorded minute of a floating target the yaw
        # shake fell from 0.95 to 0.81 deg (p95 2.0 -> 1.4) while a 30 deg/s turn is still followed
        # within 0.3 s; 0.5 trails that turn by 48 deg.
        'kf_imu_rate_bias_std': 0.5 if LaunchConfiguration('agent_imu').perform(context).lower() == 'true' else 30.0,
    }


def _node(context):
    return [
        Node(
            package='ouster_cluster',
            executable='step_block_node',
            name='step_block_node',
            output='screen',
            parameters=[{
                # Requires driver point_type:=original (UINT16 reflectivity).
                'input_topic': '/ouster/points',
                # Pose frame_id is retained; valid IMU yields a gravity-leveled frame.
                'imu_level_enable': True,
                'imu_level_tau_s': 2.0,  # approved complementary-filter time constant [s]
                'imu_level_time_offset_s': 0.05,  # midpoint of a 10 Hz scan
                # only when leveling is valid. 2.0 until 2026-12-03. Not below 0.5: at 0.2 the
                # filter's admission gate threw away real motion (150 mm/s) and trailed by 0.5-1 s.
                'imu_level_kf_accel_std': 0.7,
                'imu_level_max_age_s': 0.5,
                'imu_topic': '/ouster/imu',
                # The target robot's IMU; its yaw rate drives the KF prediction. '' = not used.
                # Results are published in the robot's frame: x forward, y left. The Ouster's lidar frame has
                # +x towards its cable (the robot's back), so everything is turned 180 deg about z on output.
                # Detection itself, its parameters and its debug log stay in the lidar frame.
                'output_yaw_deg': 180.0,
                'output_frame_id': 'base_link',
                'agent_imu_topic': LaunchConfiguration('agent_imu_topic').perform(context),
                # 0: off. The 4 deg check against the gyro-carried heading made the KF heading spin at
                # 100 deg/s on 2026-12-02 17:28 (refused yaws left the rate unobserved, and the ICP was
                # restarted from the spinning heading). Do not re-enable before that is fixed.
                'agent_yaw_outlier_deg': 0.0,
                # Which quarter turn an ICP yaw is reported in comes from the heading the gyros (lidar +
                # agent IMU) carry. Replay of 8 snapshots with the KF, 2026-12-02: filtered heading within
                # 10 deg of the IMU-carried truth in 2073 of 2095 frames (1792 without); 2.4 m snapshot
                # 18:45: 222 of 237 (58 without), worst error 11 deg (119 without).
                'agent_quadrant_anchor': True,
                # Turn the tracked position with the robot's own rotation (its gyro). Measured 2026-12-03 with
                # the robot turned by hand and the agent still: the raw ICP position stayed within 12 mm in
                # the SLAM frame, the filtered one wandered 160 mm without this.
                'kf_ego_rotation': True,
                # The robot's own motion (translation and rotation) from SLAM, so that a target standing
                # still stays still in the filter while the robot moves. Without messages on this topic
                # the filter falls back to kf_ego_rotation.
                # Off since 2026-12-03 ('/rko_lio/odom' to switch on): on a 60 s log of both robots
                # afloat the target shift predicted from the odometry did not follow the shift the
                # lidar saw (corr -0.03), and feeding it in bent the filter path by up to 23 mm a frame.
                'ego_odom_topic': '',
                # With the robot's own motion known the target itself accelerates little. At the
                # default (2.0) the KF ran ahead on frames without an ICP result: steps of 5-12 cm
                # on a floating block at 1-1.6 m, 5 mm at 0.2 (2026-12-03).
                'kf_ego_accel_std': 0.2,
                'kf_agent_rate_bias_std': 0.5,   # residual yaw-rate noise while that IMU is received
                'preprocess_max_range': 4.0,
                # Water surface in the leveled lidar frame, this boat: about -0.31 m. Points below it are
                # mirror images in the water (2026-12-02: the block's tape at -0.18..-0.26 m showed again
                # at -0.36..-0.44 m and the detector took the copy's height on ~30 % of frames).
                # Use -1.5 on land if the target can be lower than this.
                'preprocess_z_min': -0.31,
                'preprocess_z_max': 0.5,
                'preprocess_voxel_leaf': 0.0,  # organized indices: unused
                # Tape >=150; body approximately 40–50 (reflectivity).
                'anchor_refl_min': 150.0,
                'anchor_cluster_tol': 0.08,
                'anchor_min_points': 3,
                'anchor_z_percentile': 0.95,
                # Up close the tape's returns come out nearer than the block (snapshot 2026-12-02 17:04:
                # block body at 0.76-0.79 m, tape at 0.58-0.65 m, 14-18 cm), so the tape centre is not
                # the block centre. With 0.15 / 0.20 the upper step fell outside the region: accepted
                # 46 % at 0.78 m and 68 % at 1.14 m; with 0.25 / 0.45: 93 % and 91 % (1.7 m unchanged).
                # 0.20, not 0.25: with 0.25 an object 25 cm beside the block entered the region and the
                # block was rejected in every frame (snapshot 2026-12-02 18:48, 2.3 m: 0/285 found, 285/285
                # with 0.20). Close-range results are the same for 0.20 and 0.25 (0.52/0.78/1.14 m snapshots).
                # 0.10 beyond roi_near_range (user's request 2026-12-02; keeps neighbouring objects out),
                # 0.20 nearer than that: with 0.10 everywhere the 0.78 m snapshot gave 0/285 detections
                # (tape centroid pulled off the block). 8 snapshots, heading checked against the block
                # IMU: 1574 correct frames with this split, 1354 with 0.25 everywhere, 889 with 0.10.
                'roi_half': 0.10,
                'roi_half_near': 0.20,
                'roi_near_range': 1.4,
                'roi_range_behind': 0.06,
                'roi_range_depth': 0.45,
                'roi_z_cap': 0.25,
                # Same-ring mixed pixels: 0 keep, 1 drop, 2 snap.
                'edge_tau': 0.05,
                'edge_mode': 2,
                'prior_gate_xy': 0.30,
                'prior_max_age': 5,
                'zbase_pin_enable': False,   # floating block: step tops are not level (see step_block_detect.hpp)
                # OFF: it puts the upper step's points in the lower band (snapshot 2026-12-02 17:47, 1.7 m:
                # lower/upper 155/13 with it, 85/46 without). The earlier "accepted 65->80 %" counted
                # frames that passed the gates with that wrong split.
                'band_split_rings': False,
                # Recorded snapshots 2026-12-02: 17:04 accepted 22->46 %, 16:59 63->68 %, others unchanged.
                'ring_narrow_ratio': 0.75,
                # Score card over 8 recorded snapshots (0.5-2.1 m, heading checked against the block IMU),
                # 2026-12-02: wide region + ring_narrow_ratio + this = 60 % correct, 0 position jumps;
                # original settings 45 %, 35 jumps; wide region without this is worse below 0.6 m.
                'lower_footprint_tol': 0.02,
                'upper_outline_tol': 0.015,   # a wall 0.18 m behind the block read as a wide upper box (2026-12-15, floating)
                # Agent 1 or 2 by the dark strips on the reflective band (2026-12-21): the strips lie 24-32 mm
                # apart on agent 1 (one every 20 deg) and 61-65 mm on agent 2 (every 45 deg). 0: off.
                'tape_pitch_split': 0.045,
                'tape_pitch_max_range': 3.5,   # [m] to the block centre; measured with the band 0.45 m and 2.1 m away, and in one recorded scene at 2.9 m
                # A strip is a fall of this share below the band beside it. It goes with the tape the strips are
                # made of: black insulating tape (2026-12-22) reads right from 0.12 to 0.35 at 0.8 m and 1.5 m;
                # the dark tape before it needed 0.045 and read agent 2 as agent 1 with the black one.
                'tape_strip_depth': 0.15,
                'zbase_lock_frames': 10,
                'zbase_lock_max_age': 30,
                'warm_rms_ok': 0.012,
                # CAD: base diameter 165 mm, height 50 mm; upper key +27 mm.
                # low_h / up_h / model_stl: set in _target().
                'low_side': 0.115,
                'up_side': 0.060,
                'trim': 0.01,
                'fit_cap': 0.02,
                'min_above_pts': 10,
                'min_low_pts': 8,
                'min_up_pts': 3,
                'max_fit_rms': 0.012,
                # Width step rejects broad boxes with small reflective stickers.
                # 0.09 (was 0.10): the width is the 5-95 % span of the lower band, so the 115 mm face
                # seen square-on measures about 0.100 and half the frames fell just under 0.10
                # (0.0994-0.1001 at 0.8 m, 2026-12-02); the target was dropped every few seconds.
                'gate_low_width_min': 0.09,
                'gate_low_width_max': 0.175,
                # 20 (was 40 until 2026-12-15): a still block with its tape 0.49 m away gave 32-37 and was
                # rejected in 127/127 frames; only 133 of its 513 tape pixels read >= anchor_refl_min there.
                'gate_tape_r2_min': 12.0,   # tape points x range^2; false object 2-10. 20 until 2026-12-22: with black strips agent 1 reads 19-20 at 0.8 m
                'gate_width_ratio_min': 0.35,
                'gate_width_ratio_max': 0.75,
                # Horizontal-face rings pin the base top after the first fit.
                'pin_inside': 0.012,
                'label_min_margin_deg': 10.0,
                # Accepted distance between the fitted upper and lower centres. The print has 22.5 mm, but
                # seen corner-on from 1.57 m with the lidar above the block the fit gives about 9 mm
                # (snapshot 2026-12-03 12:16): with the old 10 mm limit 23/285 frames passed, with 5 mm
                # 275/285 (position std under 1 mm). Why the fit comes out that small is not understood yet.
                'gate_offset_min': 0.005,
                # Python bag measurements at 1.75 / 2.7 m: upper 36 / 15 pts,
                # centre repeatability 1–2 mm, correct label 200/200 frames.
                # OS0 vertical ring gap is approximately 0.0122 * range.
                # Signal ratio yaw requires two faces at least ten columns wide.
                # photo_yaw_enable comes from launch arg `photo_yaw` (default false).
                'photo_min_face_cols': 10,
                'photo_power': 0.5897309991087957,
                'photo_sigma_col': 0.5,
                'photo_noise': 20.2398852090747,
                'photo_contrast_sigma': 5.0,
                'photo_trim_cols': 2,
                'photo_band_lo_mm': 35.0,
                'photo_band_hi_mm': 75.0,
                'photo_yaw_sigma_deg': 0.5,
                # Several targets at once: each keeps its own detector prior, ICP and KF and is
                # published on /step_block/agent_<number from 1>/pose_kf (also twist_kf, pose_icp, pose).
                # /step_block/pose_kf carries the lowest confirmed slot. Fixed at start-up.
                'max_targets': 3,   # three agents at most
                'track_confirm_frames': 3,   # valid detections before a new target is output
                # Missed frames before a target is given up. 3 s: on the water the gates fail in runs of
                # 1-2 s (upper step seen by one lidar row at 1.7 m); every give-up restarts the heading.
                'track_drop_frames': 30,
                'track_min_separation': 0.15,  # [m] detections closer than this are one block
                # A track followed without a break keeps its number whatever its band reads later. Tracks
                # closer together than this [m] may have changed places and are read again (so are two
                # tracks that both read as the same agent). A detection goes to the nearest track within
                # prior_gate_xy (0.3 m): tracks further apart than 0.4 change places only when one is
                # more than 0.1 m off its block. 0: never by distance. The agents stood 0.51-0.62 m apart
                # in the 2026-12-22 cases, so a larger value would leave them unlocked there.
                'track_id_recheck_range': 0.4,
                # ICP hypothesis solves side by side: same results for any count, 1 = the serial path.
                'icp_threads': 4,
                'kf_enable': True,
                # 2.0 (was 0.7 until 2026-12-15, 1.0 until 2026-12-03): at 0.7 a target that set off at
                # 0.45 m/s had 31 of 134 measurements thrown out, the track froze and a second one (A2) was
                # started for the same block. 1.0 still threw out 4, 1.5 none. The node uses the larger of
                # this and imu_level_kf_accel_std.
                'kf_accel_std': 2.0,
                'kf_alpha_std': 200.0,   # no-IMU fallback; must not exceed kf_admission_alpha_std
                # kf_imu_rate_bias_std comes from launch arg `agent_imu` (true→0.5, false→500).
                # Measurement gate: a yaw step needing more angular acceleration than this is an
                # outlier (was 1000; single-frame ICP yaw spikes of 15-18 deg got through).
                'kf_admission_alpha_std': 200.0,
                'kf_accel_std_min': 0.002,
                'kf_alpha_std_min': 0.1,
                # [m] 0.0009 until 2026-12-03. The ICP position jitters 1-2 mm a frame; trusted to
                # 0.9 mm the filter passed that on as velocity changes no floating block can make.
                # Not 5 mm: the filter then notices a real start too late (error 70 mm against 22).
                'kf_position_floor': 0.002,
                'kf_yaw_floor_deg': 0.7,
                # Light height smoothing: removes the 10-15 mm ring-step jumps of a still target,
                # still follows real heave (waves) within ~0.4 s. 0.0 = raw measured z.
                'kf_z_tau_s': 0.3,
                # Same light smoothing for roll/pitch, which the KF also passes straight from the ICP.
                'kf_tilt_tau_s': 0.3,
                # A change of facing (90/180 deg) must win this many frames in a row (0.5 s) before
                # it is reported; single-frame flips of a poorly fitted target are held back.
                'quadrant_hold_frames': 5,
                'kf_gate_chi2': 11.3,
                'kf_reset_frames': 30,
                'icp_enable': True,
                'beam_origin_offset': 0.027116,
                'sigma_r': 0.0041,
                'angular_floor_deg': 0.01,
                'surface_floor': 0.0005,
                'gate_range': 0.03,
                'huber_delta': 2.5,
                'sigma_r_incidence_exp': 0.0,
                'max_incidence_deg': 0.0,
                'grazing_soft_deg': 0.0,
                'grazing_soft_gain': 1.0,
                'icp_cov_model': 0,  # 0: legacy; 1: experimental row/column covariance
                'edge_weight_L': 0.0,
                'edge_lambda_sil': 1.5,
                'edge_lambda_cor': 0.5,
                'edge_lambda_row': 0.5,
                'edge_L_row': 1.0,
                'edge_alpha0_deg': 50.0,
                'tilt_process_std_deg': 0.1,
                'tilt_mode': 'estimate',
                # Which of the four facings: 'cost' lets the ICP pick the one whose ray-cast model fits
                # best (only faces the lidar can see count); 'detector' takes it from the detector's
                # square fit, which may match points to a far side of the block the lidar cannot see
                # and came out 180 deg wrong on a target above the lidar (2026-12-01, Jetson).
                'quadrant_mode': 'cost',
                'support_tilt_enable': True,
                'support_tilt_std_deg': 1.0,
                'support_tilt_limit_deg': 5.0,
                'silhouette_gate': 0.05,
                'yaw_info_min': 196.68352171326595,
                'icp_silhouette': True,
                'icp_silhouette_always_on': False,
                'extent_term': True,
                'bracket_gate_mode': 'off',
                'bracket_hinge_penalty': False,
                'ambiguity_margin': 0.15,
                'min_hits': 12,
                'max_iter': 12,
                'timing_log': False,
                'debug_gate_log': False,
                **_target(context),
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('agent_imu', default_value='true', choices=['true', 'false'],
                              description='target-side IMU present (true) or target rotates unmeasured (false)'),
        DeclareLaunchArgument('agent_imu_topic', default_value='',
                              description="target robot's filtered IMU, e.g. /agent1/imu/data_filtered (empty: none)"),
        DeclareLaunchArgument('photo_yaw', default_value='false', choices=['true', 'false'],
                              description='brightness-ratio yaw stage on/off (off for the h70 print)'),
        OpaqueFunction(function=_node),
    ])
