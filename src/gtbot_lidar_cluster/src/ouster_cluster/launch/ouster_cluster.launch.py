from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ouster_cluster',
            executable='ouster_cluster_node',
            name='ouster_cluster_node',
            output='screen',
            parameters=[{
                # front-of-pipeline cull (keeps the BEV stages real-time)
                'preprocess_max_range': 3.0,
                'preprocess_z_min': -0.5,
                'preprocess_z_max': 0.0,  # target sits below sensor height; cut
                                          # overhead clutter (false positives)
                'preprocess_voxel_leaf': 0.0,  # 0 = voxel downsample off (keep full plate density)
                # ray-elevation band cut (firmware cannot mask vertical beams):
                # keep -30..+15 deg -> drop floor cone + overhead clutter.
                # toggle live: ros2 param set /ouster_cluster_node elev_filter_enable false
                'elev_filter_enable': True,
                'elev_min_deg': -30.0,
                'elev_max_deg': 15.0,
                # BEV density map (intensity = per-cell count x dist^2, distance-invariant)
                # band-pass [min, max]: cut lone noise below, big face-on walls above
                # (values tuned live 2026-07-09 with the 14x10cm plate at ~1m)
                'bev_density_cell_size': 0.02,
                'bev_density_min': 7.0,  # kills weak flicker cells; plate cells
                                          # measure 30-300 so 3x margin remains
                                          # (measured 2026-07-13: 5->10 drops
                                          # surviving points 20.6k -> 18.5k)
                'bev_density_max': 0.0,  # 0 = cap off; a cap cut plate centers at
                                         # normal incidence (length gate handles walls)
                # verticality: a cell must span several occupied z-bins to survive
                # (floor = 1 bin -> dropped; a bin is occupied with >= 2 points)
                'bev_density_z_bin': 0.05,
                'bev_density_min_pts_per_bin': 2,
                # Relax only beyond 1.5 m, using each grid's physical cell centre.
                'bev_density_min_pts_per_bin_relax_range': 1.5,
                'bev_density_min_pts_per_bin_far': 1,
                'bev_density_min_z_bins': 2,
                # second grid shifted half a cell, OR-combined: a structure
                # split by a cell edge of one grid is whole in the other
                'bev_density_dual_grid': True,
                # isolated cells (no surviving cell in the 8-neighbourhood)
                # are noise — a real structure spans several adjacent cells
                'bev_density_drop_lonely': True,
                # BEV line segments: connected components of surviving cells that
                # are line-shaped (long along one axis, thin across it)
                'bev_line_min_cells': 5,
                'bev_line_max_width': 0.09,  # dual-grid fattens the plate to ~0.072;
                                             # 0.07 cut it by 2mm (measured 2026-07-14)
                'bev_line_min_length': 0.05,
                'bev_line_max_length': 0.25,  # 0 = no cap; target plate is 0.14
                'bev_line_z_gap': 0.10,  # neighbours connect only within this height gap
                # Same-cell z runs: max(0.06 m, 4 x 0.0122 x range); separate the
                # 13 cm empty gap below the plate, keeping only the dominant run.
                'bev_line_cell_run_gap': 0.06,
                'bev_line_cell_run_gap_per_m': 0.0488,
                # Near only: stacking (plate on a chair, 1.2-1.4 m) is a near-range problem; at
                # 2.0 m the selection split a thin object (-1.04,-1.73) into a plate-shaped
                # slice (scene01 far 0 -> 7, gap 0.06-0.10 alike). 1.6 m: 9-scene offline true
                # plates 218 -> 253, other candidates 10 -> 8; 1.8 m: 251 / 8.
                'bev_line_cell_run_max_range': 1.6,
                'bev_line_diag_flank_gate': True,  # diagonal joins need BOTH
                                                   # flanking orthogonal cells to
                                                   # exist and pass — corner-only
                                                   # touches cannot leak in
                # 1.47 m diagonal plate: live clusters 61 -> 99/100 with gate off.
                # Bag: gate off everywhere breaks the 1.14 m stand scene
                # (box 0.84 -> 0.51, cluster 0.73 -> 0.43), so keep it within 1.3 m.
                # Columns per 2 cm cell: 2.9 / 2.2 / 1.6 at 1.14 / 1.47 / 2.0 m.
                'bev_line_diag_flank_gate_max_range': 1.3,
                # point-level majority-touch connectivity: neighbours connect
                # when, in at least one direction, more than 0.6 of a cell's
                # points find a companion within touch_gap in z in the other
                # cell. Fixes the median rule cutting one object in two where
                # its visible height changes (occlusion), and one stray pair
                # cannot glue two structures (majority required).
                # Toggle live: ros2 param set ... bev_line_touch_connect false
                # (falls back to the z_med_gap / z_gap rules below)
                'bev_line_touch_connect': True,
                'bev_line_touch_gap': 0.015,
                # range-scaled z gap: max(0.015, 0.018*r); unchanged below 0.83m,
                # 0.026 at 1.42m (live: 0.025 restored plate detection to 40/40),
                # 0.054 at 3m. OS0 ring spacing is ~0.0122 m/m.
                'bev_line_touch_gap_per_m': 0.018,
                # companion also needs this XY (horizontal) proximity; a
                # point 5cm+ away in XY within the same z-band no longer
                # counts as touching. 0 = disabled (z alone decides)
                'bev_line_touch_xy_gap': 0.03,
                # 0.02: scene09 68→80/101, scene09b 90→114/117; cluster 0.72→0.77 / 0.81→0.97.
                # scene08 far 14→5; global 0.02 fails scene02/03 (2.0 m) box 0.00, scene06
                # (2.3 m) box 0.85 / cluster 0.52. Step: 0.025 only 75/101 and 95/117.
                'bev_line_touch_xy_gap_near': 0.02,
                # 1.6 m covers verified scenes through 1.47 m plus the plate far edge;
                # no recorded scene in 1.5–2.0 m, so retain 0.03 beyond this boundary.
                # DISABLED (0.0) 2026-09-21: at 1.6 the bag suite FAILS scene02 — the
                # plate-sized planar object 0.5 m in front of the sensor (0.4,-0.3) passes
                # 11 -> 29 of 75 frames (far 13 -> 31, limit 30; with width trim 23). The
                # tighter gap isolates that object as cleanly as it isolates the plate.
                # Re-enable (1.6) only together with a decision on near-range objects
                # (minimum detection range, or a lower range bound for this gate).
                # UPDATE same day: with plate_headroom_ratio 0.25 that object is rejected (it was the
                # z-cropped slice of a tall object), and the 10-scene suite PASSES at 1.6: scene09
                # cluster 0.76 -> 0.84, scene09b 0.83 -> 0.98, scene08 far 6 -> 1; scene10's plate at
                # 1.59 m (on the 1.6 m boundary) 0.89 -> 0.85. Left OFF pending a live check.
                'bev_line_touch_xy_gap_near_range': 0.0,
                # a direction also needs >=4 matched points: a 1-point cell
                # passes "majority" trivially (1/1) and chained the plate to
                # neighbours as a stepping stone (measured 2026-07-14: 21/50
                # frames fused into a 56-cell blob through such cells)
                'bev_line_touch_min_matched': 4,
                # 2.4m measured: matched 4 -> box 0/60, matched 2 -> 60/60
                # (clusters 55/60). Global 2 raised the 0.65m object FP 2 -> 8
                # frames, so gate by range; 1.5m matches density's
                # bev_density_min_pts_per_bin_relax_range.
                # 2.2 (not 1.5): relaxing already at 2.0 m chained the plate to stand
                # cells (bag replay 2.0 m: box 1.00 -> 0.95, 0.97 -> 0.91); at 2.2
                # both 2.0 m scenes are unchanged and the 2.39 m plate is 1.00.
                'bev_line_touch_min_matched_relax_range': 2.2,
                'bev_line_touch_min_matched_far': 2,
                # fraction of a cell's points needing a companion (strictly
                # greater than) — 0.5 = old "more than half" rule; lower to
                # allow thinner overlap between adjacent cells
                'bev_line_touch_min_ratio': 0.6,
                'bev_line_z_med_gap': 0.04,  # >0: connect on MEDIAN cell height
                                             # instead of z-range overlap — one stray
                                             # point can't glue cells any more.
                                             # 0.0 = fall back to the range rule
                # per-cell top heights must agree along the line. Must stay ABOVE the
                # plate height (0.10): a foot cell's top is the plate's bottom edge, so
                # two foot cells (the trim drops only one) give spread == plate height.
                # Measured 2026-09-21, plate 0.89 m standing on a box top: spread
                # 0.10-0.11, segment formed 18/30 frames at 0.10 (9/30 at 0.08) and
                # 30/30 at >= 0.11; with the 10-frame segment confirm that was box 0.00.
                # Bag suite at 0.12: that scene 0.00 -> 1.00, 1.14 m stand scene box
                # 0.84 -> 1.00 / cluster 0.73 -> 1.00, other scenes unchanged, no far rise.
                'bev_line_top_tol': 0.12,
                # split a component at persistent top-height steps. OFF: the
                # plate sits on a stand whose top is 11 cm lower, and the split
                # jittered one cell into the plate, leaving 6+8 cm fragments
                # (< min_length) in 5-15/150 frames. majority-touch already
                # separates plate from stand; a fused plate+taller neighbour
                # is dropped by max_length (a miss, not a false box).
                # Measured 2026-09-17 at 1.14 m: box frames 116-136 -> 139/150.
                'bev_line_top_step': 0.0,
                # target plate shape check: segments matching 14cm(len) x 10cm(z-band)
                # are drawn GREEN on /ouster_cluster/bev_lines (ns "bev_plates")
                'bev_plate_width': 0.14,
                'bev_plate_height': 0.10,
                # independent tolerances: length drifts more than the z-band
                'bev_plate_tol_width': 0.05,   # +/- on BEV segment length
                'bev_plate_tol_height': 0.04,  # +/- on z-band height
                # the plate sheet is <= 3cm thick; anything wider across the
                # line is a box/blob (0 = disable)
                'bev_plate_thickness_max': 0.0,
                'bev_line_max_segments': 50,
                # point-level refit: robust line fit on raw points near the coarse
                # segment (MAD trimming + percentile endpoints) — sub-cell accuracy.
                # OFF: the tuned pipeline uses the coarse cell segments as-is
                # (bev_plate_thickness_max above is 0 to match — re-tune both
                # together when enabling; was previously disabled via the
                # min_points=100000 workaround)
                'bev_refine_enable': False,
                'bev_refine_band': 0.02,
                'bev_refine_mad_k': 2.5,
                'bev_refine_end_percentile': 0.05,
                'bev_refine_min_points': 10,
                # one-material gate: points supporting a segment must have
                # uniform scalar (p90-p10 <= spread) and median in [min, max].
                # Uses whatever scalar_field carries (reflectivity/signal) —
                # switch live to A/B: ros2 param set ... scalar_field signal
                'bev_refl_enable': False,  # off: the target plate's bottom strip
                                           # has very different reflectivity, so
                                           # the one-material check rejects it
                'bev_refl_band': 0.05,
                'bev_refl_spread_max': 255.0,  # if re-enabled, keep uniformity
                                               # loose for the two-tone plate
                'bev_refl_min': 5.0,   # cable-splash ghosts measure ~1 uniformly
                'bev_refl_max': 255.0,
                'bev_refl_min_points': 10,
                # temporal segment filter: publish after N consecutive frames,
                # hold a confirmed segment through short dropouts
                'bev_seg_match_distance': 0.15,
                'bev_seg_confirm_frames': 10,
                'bev_seg_max_missed': 2,
                # final precision stage: seed-grown clustering on each GREEN
                # segment's RAW points (z-cropped against the floor) + shape
                # check -> EMA-tracked boxes on /ouster_cluster/boxes. Recovers
                # the full plate when the density gates shortened the segment.
                'plate_recover_enable': True,
                'plate_recover_xy_half': 0.12,        # plate half-width + margin
                'plate_recover_z_margin_below': 0.0,  # floor guard: keep tight
                'plate_recover_z_margin_above': 0.02,
                # seed-grow chain distance. 0.03 chained the stand surface 3-4 cm
                # behind the plate into the cluster -> thickness > 0.03 -> fit
                # rejected 5-14/150 frames. 0.02 stops the chain (with top_step
                # 0: 149/150). Range adaptation reconnects sparse OS0 rings.
                # Effective bins x pts / tolerance (m):
                # r=1.0/1.14: 2x2 / 0.020; 1.42: 2x2 / 0.024125;
                # r=2.0: 2x1 / 0.035; 3.0: 2x1 / 0.050.
                # Prior 2 m measurement with these two relaxations:
                # boxes 0/100 -> 99/100, measurement clusters 75/100.
                'plate_recover_tolerance': 0.02,
                'plate_recover_tolerance_start_range': 1.2,
                'plate_recover_tolerance_per_m': 0.01875,
                'plate_recover_tolerance_max': 0.05,
                'plate_recover_min_points': 10,
                # final shape trim on the picked cluster: strays chained in
                # within tolerance but off the cluster's mean+covariance shape
                # are dropped (squared Mahalanobis, chi^2 dof=3 95%; 0 = off)
                'plate_recover_maha_threshold': 7.815,
                # accumulate the last N preprocessed frames for the recovery
                # input only: at range one frame's scan rings are too sparse to
                # cluster at a tight tolerance, but successive frames interleave
                # and fill the gaps. 1 = off. Assumes a static target (a moving
                # one smears). 0.1s latency per extra frame at 10Hz.
                'plate_recover_accum_frames': 1,
                # opt-in 2nd recover stage: grow the density-seeded core with
                # RAW preprocessed points that lie within this distance of the
                # core's plane AND within tolerance of a core point. Brings back
                # the sparse rim cells the density gate dropped (width read
                # short) without re-admitting the stand, which is off-plane.
                # 0 = off. Start at plate_thickness_max/2 = 0.015. Live-tunable:
                #   ros2 param set /ouster_cluster_node plate_recover_grow_plane_dist 0.015
                'plate_recover_grow_plane_dist': 0.0,
                'plate_thickness_max': 0.03,
                'plate_width': 0.14,
                'plate_height': 0.10,
                # OS0: 3 rings at 2.3 m -> 0.056 m sampled height;
                # + one 0.028 m ring spacing -> 0.084 m; scenes <= 2.0 m unchanged.
                'plate_height_ring_comp_range': 2.0,
                'plate_height_ring_comp_per_m': 0.0122,
                # FIT stage only (the segment of a real 3-ring plate spans 2.0 spacings; the
                # recovered cluster spans 3.0 once the widened crop admits the 4th ring).
                # Lift only genuine 3-ring plates: beyond 2 m a real plate's RAW z extent is
                # 3.0-3.1 ring spacings (2.3 m: 0.084, 2.4 m: 0.090; 2 of 56 frames 2.0). A thin
                # 2-ring sliver (pole/cable base at 2.29 m, 0.059 = 2.1 spacings) was lifted
                # into the plate band and tracked 141/150 frames (2026-09-22, scene12).
                'plate_height_ring_comp_min_rings': 2.5,
                'plate_size_tol': 0.03,
                # scene09 (1.40 m, ~5 deg lean): ~10/101 off-plane points/frame
                # inflate thickness 0.025 -> 0.031 m, width up to 0.188 m.
                # 8 scenes x 30 frames offline: k=3 gives true plate 9 -> 16/30,
                # other passes +1; k=2.5 gives 20/30, +7; other true plates unchanged.
                'plate_plane_trim_k': 3.0,
                'plate_plane_trim_floor': 0.005,
                # 3rd–97th percentile: on-plane edge points cause width 0.171–0.188 > 0.17
                # in 5–7/101 frames; prototype scene09 68→73/101, other true plates unchanged,
                # other passing candidates 30→26 over 8 scenes × 30 frames.
                'plate_width_trim_pct': 0.03,
                # 8 scenes x 30 frames: true plates max 4 above (ratio 0.06),
                # tall objects 147–237 (1.03–1.35); max(5, 0.25 * inliers)
                # rejects 0/268 true plates and 33/43 other candidates.
                # Check 10 cm above max(3 cm, 1.5 OS0 ring spacings) past the top.
                'plate_headroom_ratio': 0.25,
                'plate_headroom_min_points': 5,
                'plate_headroom_band': 0.10,
                'plate_min_points': 10,
                # association gate (xy, against the CV-predicted centre).
                # 0.5 let a stand/holder cluster 20 cm beside the plate
                # capture the plate track on a dropout frame (EMA jump +
                # velocity kick -> box drifts while coasting). 0.12 rejects
                # it: measured 2026-09-17, 120 frames, jumps 3 -> 0.
                # Still admits ~1.2 m/s relative motion at track birth.
                'track_match_distance': 0.12,
                # z gate on association (|z-centre gap|, 0 = off). The stand slab
                # under the plate passes the plate fit on its own once recover
                # tolerance stops chaining it, 11 cm beside in xy but 11 cm
                # lower: xy alone (0.12) re-admitted it (jumps 7-10/120).
                'track_match_z_distance': 0.05,
                'track_pos_alpha': 0.5,
                # Smooth box size independently; z centre follows position alpha.
                # Negative restores legacy XY size and unfiltered z bounds.
                'track_size_alpha': 0.2,
                'track_vel_alpha': 0.5,
                'track_yaw_alpha': 0.2,
                'track_confirm_frames': 2,
                'track_max_missed': 3,
                'track_max_dt': 0.3,
                'input_topic': '/ouster/points',
                # driver runs with point_type:=original (proc_mask:=IMU|PCL) —
                # Point-LIO needs the per-point `t` field, which xyzi lacks.
                # `intensity` (signal, float32) is still present, so behavior is
                # unchanged; `reflectivity` (uint16) is also available now for
                # A/B: ros2 param set ... scalar_field reflectivity.
                # Only used by the refl gate (bev_refl_enable), currently off.
                'scalar_field': 'intensity',
            }],
        ),
    ])
