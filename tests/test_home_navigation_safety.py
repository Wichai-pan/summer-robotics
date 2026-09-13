import unittest
from pathlib import Path

from tools.base_emergency_stop import disable_each_wheel
from tools.nav2_supervised_base_execute import (
    LiveRgbdOdom,
    WheelPoseTracker,
    dock_heading_phase,
    final_yaw_progress_baseline,
    holonomic_path_command,
    require_dock_arrival_yaw,
    validate_stationary_visual_agreement,
    validate_route_envelope,
)
from tools.resolve_home_workspace_pose import resolve_pose
from tools.resolve_home_navigation_route import resolve_route
from tools.base_relative_pose_execute import relative_pose_command
from tools.base_relative_pose_execute import validate_args as validate_relative_pose_args


class StopAttemptsTest(unittest.TestCase):
    def test_one_exception_does_not_skip_other_wheels(self):
        class Packet:
            def __init__(self):
                self.ids = []

            def write1ByteTxRx(self, _port, motor_id, address, value):
                self.ids.append(motor_id)
                self.assertions = (address, value)
                if motor_id == 7:
                    raise RuntimeError("bus timeout")
                return 0, 0

        packet = Packet()
        errors = disable_each_wheel(packet, object(), [7, 8, 9], 40, 0)
        self.assertEqual(packet.ids, [7, 8, 9])
        self.assertEqual(packet.assertions, (40, 0))
        self.assertEqual(len(errors), 1)

    def test_transport_error_does_not_skip_other_wheels(self):
        class Packet:
            def __init__(self):
                self.ids = []

            def write1ByteTxRx(self, _port, motor_id, _address, _value):
                self.ids.append(motor_id)
                return (-6, 0) if motor_id == 8 else (0, 0)

        packet = Packet()
        errors = disable_each_wheel(packet, object(), [7, 8, 9], 40, 0)
        self.assertEqual(packet.ids, [7, 8, 9])
        self.assertEqual(len(errors), 1)
        self.assertIn("ID 8", errors[0])


class LatestVisualPoseTest(unittest.TestCase):
    def test_rgbd_subscription_retains_only_latest_pose(self):
        class Node:
            def create_subscription(self, message_type, topic, callback, depth):
                self.arguments = (message_type, topic, callback, depth)
                return object()

        node = Node()
        LiveRgbdOdom(node, object())
        self.assertEqual(node.arguments[1], "/rtabmap/odom")
        self.assertEqual(node.arguments[3], 1)


class RouteStartupPriorTest(unittest.TestCase):
    def test_both_continuous_routes_supply_direction_specific_start_prior(self):
        root = Path(__file__).resolve().parents[1]
        for script_name, pose_id in (
            ("jetson_home_navigate_table_to_sofa_continuous.sh", "right_a.work_pose"),
            ("jetson_home_navigate_sofa_to_table_continuous.sh", "right_c.work_pose"),
        ):
            text = (root / "scripts" / script_name).read_text(encoding="utf-8")
            self.assertIn(f"--pose-id {pose_id} --tsv", text)
            self.assertIn('--initial-map-pose-x "$start_x"', text)
            self.assertIn('--initial-map-pose-y "$start_y"', text)
            self.assertIn('--initial-map-pose-yaw-deg "$start_yaw"', text)
            self.assertIn('--expected-start-x "$start_x"', text)


class CarryRouteBrokerWiringTest(unittest.TestCase):
    def test_shared_camera_route_forwards_white_board_mission_without_raw_white_device(self):
        root = Path(__file__).resolve().parents[1]
        route = (root / "scripts" / "jetson_home_route_broker.sh").read_text(encoding="utf-8")
        wrapper = (root / "scripts" / "jetson_slam_nav2_broker_execute.sh").read_text(encoding="utf-8")
        nav = (root / "scripts" / "slam_nav2_supervised_execute_container.sh").read_text(encoding="utf-8")
        static = (root / "scripts" / "slam_static_odom_container.sh").read_text(encoding="utf-8")

        self.assertIn('direction="$1"', route)
        self.assertIn('"$@"', route)
        self.assertIn('using_white_board_broker=true', wrapper)
        self.assertIn('bash scripts/slam_nav2_supervised_execute_container.sh', wrapper)
        self.assertIn('--external-camera "$@"', wrapper)
        self.assertIn('broker_args+=(--nav2-execute-white-board-socket', nav)
        self.assertIn('camera_source_args+=(--external-camera)', nav)
        self.assertIn('broker_execute_args+=(--white-board-socket', static)
        self.assertIn('if [[ "$external_camera" == true ]]', static)
        self.assertEqual(static.count('--minimum-rate-hz 3.0'), 2)
        self.assertEqual(static.count('--minimum-info-rate-hz 3.0'), 2)
        self.assertEqual(static.count('--maximum-gap-s 0.75'), 2)

    def test_mission_id_helper_uses_container_status_and_emits_shell_safe_value(self):
        root = Path(__file__).resolve().parents[1]
        helper = (root / "scripts" / "jetson_white_board_mission_id.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("jetson_white_board_status.sh", helper)
        self.assertIn("JSONDecoder().raw_decode", helper)
        self.assertIn("print(mission_id)", helper)
        self.assertNotIn("/home/jetsonl7/robot-data/runtime/forestbridge-white-board.sock status", helper)

    def test_small_cup_workflow_wrappers_share_live_mission_and_auto_authorize(self):
        root = Path(__file__).resolve().parents[1]
        names = (
            "jetson_small_cup_prepare_pick.sh",
            "jetson_small_cup_to_sofa.sh",
            "jetson_small_cup_to_table.sh",
            "jetson_small_cup_place.sh",
        )
        sources = {
            name: (root / "scripts" / name).read_text(encoding="utf-8")
            for name in names
        }
        for source in sources.values():
            self.assertIn("FORESTBRIDGE_DEMO_ARMED=1", source)
            self.assertIn("gemini_gimbal_pose.py", source)
            self.assertNotIn(" check ", source)
            self.assertIn("--final-tolerance-deg 0.75", source)
        self.assertIn("--broker-phase pick", sources[names[0]])
        self.assertIn("jetson_white_board_mission_id.sh", sources[names[0]])
        self.assertIn("table-to-sofa", sources[names[1]])
        self.assertIn("--skip-gimbal-check", sources[names[1]])
        self.assertIn("sofa-to-table", sources[names[2]])
        self.assertIn("--skip-gimbal-check", sources[names[2]])
        self.assertIn("--broker-phase place", sources[names[3]])
        self.assertIn('--mission-id "$mission_id"', sources[names[3]])
        for source in sources.values():
            self.assertNotIn("--interactive", source)

    def test_torque_reset_preserves_gemini_broker(self):
        root = Path(__file__).resolve().parents[1]
        reset = (root / "scripts" / "jetson_small_cup_reset_torque.sh").read_text(
            encoding="utf-8"
        )
        stop = (root / "scripts" / "jetson_home_navigation_stop.sh").read_text(
            encoding="utf-8"
        )
        camera = (root / "scripts" / "jetson_gemini_rgbd_broker.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("stop-base-active", reset)
        self.assertIn("emergency-release-all", reset)
        self.assertNotIn("docker stop", reset)
        self.assertIn("gemini_rgbd_broker_container.sh", stop)
        self.assertIn("gemini_broker_sessions", stop)
        self.assertIn("--session-role gemini-rgbd-broker", camera)

    def test_small_cup_system_prepare_starts_both_brokers_idempotently(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "scripts" / "jetson_small_cup_system_prepare.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("jetson_white_board_broker.sh", source)
        self.assertIn("jetson_gemini_rgbd_broker.sh", source)
        self.assertIn("white_ready", source)
        self.assertIn("gemini_ready", source)
        self.assertIn("container_exists", source)
        self.assertIn("SMALL_CUP_SYSTEM_READY", source)

    def test_armed_small_cup_pipeline_can_run_without_a_tty(self):
        root = Path(__file__).resolve().parents[1]
        for relative in (
            "tools/gemini_gimbal_pose.py",
            "tools/act_white_short_rollout.py",
        ):
            source = (root / relative).read_text(encoding="utf-8")
            self.assertIn('os.environ.get("FORESTBRIDGE_DEMO_ARMED") != "1"', source)

    def test_small_cup_broker_restart_refuses_active_arm(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "scripts" / "jetson_small_cup_system_restart.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('"$state" != "IDLE"', source)
        self.assertIn('"$holding" != "false"', source)
        self.assertIn('"$arm_enabled" != "false"', source)
        self.assertIn("docker stop --time 10", source)
        self.assertIn("jetson_small_cup_system_prepare.sh", source)
        self.assertIn("SMALL_CUP_SYSTEM_RESTARTED", source)

    def test_small_cup_full_cycle_stops_on_failure_and_runs_four_wrappers_in_order(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "scripts" / "jetson_small_cup_full_cycle.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("set -euo pipefail", source)
        ordered = (
            "./scripts/jetson_small_cup_prepare_pick.sh",
            "./scripts/jetson_small_cup_to_sofa.sh",
            "./scripts/jetson_small_cup_to_table.sh",
            "./scripts/jetson_small_cup_place.sh",
        )
        offsets = [source.index(command) for command in ordered]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("SMALL_CUP_FULL_CYCLE_COMPLETE", source)

    def test_small_cup_dual_video_wrapper_preserves_full_cycle_order(self):
        root = Path(__file__).resolve().parents[1]
        source = (
            root / "scripts" / "jetson_small_cup_full_cycle_dual_video.sh"
        ).read_text(encoding="utf-8")
        ordered = (
            "./scripts/jetson_small_cup_prepare_pick.sh",
            "./scripts/jetson_small_cup_to_sofa.sh",
            "./scripts/jetson_small_cup_to_table.sh",
            "./scripts/jetson_small_cup_place.sh",
        )
        offsets = [source.index(command) for command in ordered]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("record_shared_gemini_video.py", source)
        self.assertEqual(source.count("record_shared_gemini_video.py"), 2)
        self.assertIn("share_opencv_rgb_camera.py", source)
        self.assertIn("--session-role white-wrist-rgb-broker", source)
        self.assertIn("FORESTBRIDGE_WHITE_WRIST_SHARED_DIR=", source)
        self.assertIn("GEMINI_TASK_VIDEO=", source)
        self.assertIn("WHITE_WRIST_TASK_VIDEO=", source)
        self.assertIn("trap finish_video_recording EXIT", source)
        self.assertIn("SMALL_CUP_FULL_CYCLE_DUAL_VIDEO_COMPLETE", source)

    def test_small_cup_sofa_waiting_place_stops_at_staging_then_places(self):
        root = Path(__file__).resolve().parents[1]
        source = (
            root / "scripts" / "jetson_small_cup_table_to_sofa_waiting_place.sh"
        ).read_text(encoding="utf-8")
        route = (
            root / "configs" / "nav2" / "table_to_sofa_waiting_20260902T194820Z.yaml"
        ).read_text(encoding="utf-8")
        broker = (root / "scripts" / "jetson_home_route_broker.sh").read_text(
            encoding="utf-8"
        )

        ordered = (
            "./scripts/jetson_small_cup_prepare_pick.sh",
            "gemini_gimbal_mapping_down_20deg_v1.json",
            "./scripts/jetson_home_route_broker.sh table-to-sofa-waiting",
            "./scripts/jetson_small_cup_place.sh",
        )
        offsets = [source.index(command) for command in ordered]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("FORESTBRIDGE_PICK_STEPS=600", source)
        self.assertNotIn("FORESTBRIDGE_SOFT_OBJECT_GRASP=1", source)
        self.assertIn("FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON=", source)
        self.assertIn("paper_tissue_fixed_post_grasp_lift_v1.json", source)
        self.assertIn("FORESTBRIDGE_SKIP_PLACE_GIMBAL=1", source)
        self.assertIn("FORESTBRIDGE_FIXED_PLACE_JSON=", source)
        self.assertIn("paper_tissue_sofa_waiting_fixed_place_v1.json", source)
        self.assertIn("record_shared_gemini_video.py", source)
        self.assertIn("GEMINI_TASK_VIDEO=", source)
        self.assertIn("share_opencv_rgb_camera.py", source)
        self.assertIn("WHITE_WRIST_TASK_VIDEO=", source)
        self.assertIn("FORESTBRIDGE_WHITE_WRIST_SHARED_DIR=", source)
        self.assertIn("--session-role white-wrist-rgb-broker", source)
        self.assertIn("trap finish_video_recording EXIT", source)
        self.assertIn("table-to-sofa-waiting", broker)
        self.assertIn("table_to_sofa_waiting_20260902T194820Z.yaml", broker)
        self.assertIn("right_c.staging_pose", route)
        self.assertNotIn("right_c.work_pose", route)
        self.assertNotIn("sofa-to-table", source)

        pick = (root / "scripts" / "jetson_small_cup_prepare_pick.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("FORESTBRIDGE_SOFT_OBJECT_GRASP", pick)
        self.assertIn("--grasp-supervisor", pick)
        self.assertIn("--require-endpoint", pick)
        self.assertIn('--steps "$pick_steps"', pick)
        self.assertIn("FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON", pick)
        self.assertIn("--fixed-post-grasp-lift-json", pick)
        self.assertIn("wrist_device_args", pick)
        self.assertIn("FORESTBRIDGE_WHITE_WRIST_SHARED_DIR", pick)

        place = (root / "scripts" / "jetson_small_cup_place.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("FORESTBRIDGE_SKIP_PLACE_GIMBAL", place)
        self.assertIn("FORESTBRIDGE_FIXED_PLACE_JSON", place)
        self.assertIn("--fixed-place-json", place)
        self.assertIn("wrist_device_args", place)
        self.assertIn("FORESTBRIDGE_WHITE_WRIST_SHARED_DIR", place)

        adapter = (root / "tools" / "run_with_shared_gemini.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("SharedWhiteWristRGBSource", adapter)
        self.assertIn("recorder.OpenCVRGBSource = SharedWhiteWristRGBSource", adapter)

    def test_paper_tissue_pick_lift_video_wrapper_stops_after_pick(self):
        root = Path(__file__).resolve().parents[1]
        source = (
            root / "scripts" / "jetson_paper_tissue_pick_lift_dual_video.sh"
        ).read_text(encoding="utf-8")

        self.assertEqual(source.count("./scripts/jetson_small_cup_prepare_pick.sh"), 1)
        self.assertIn("FORESTBRIDGE_PICK_STEPS=600", source)
        self.assertIn("paper_tissue_fixed_post_grasp_lift_v1.json", source)
        self.assertNotIn("FORESTBRIDGE_SOFT_OBJECT_GRASP=1", source)
        self.assertNotIn("jetson_small_cup_to_sofa.sh", source)
        self.assertNotIn("jetson_small_cup_to_table.sh", source)
        self.assertNotIn("jetson_small_cup_place.sh", source)
        self.assertNotIn("jetson_home_route_broker.sh", source)
        self.assertEqual(source.count("record_shared_gemini_video.py"), 2)
        self.assertIn("share_opencv_rgb_camera.py", source)
        self.assertIn("FORESTBRIDGE_WHITE_WRIST_SHARED_DIR=", source)
        self.assertIn("GEMINI_TASK_VIDEO=", source)
        self.assertIn("WHITE_WRIST_TASK_VIDEO=", source)
        self.assertIn("white_arm_hold=active", source)
        self.assertIn("trap finish_video_recording EXIT", source)

    def test_paper_tissue_sofa_work_video_wrapper_uses_work_route_then_fixed_place(self):
        root = Path(__file__).resolve().parents[1]
        source = (
            root
            / "scripts"
            / "jetson_paper_tissue_table_to_sofa_work_place_dual_video.sh"
        ).read_text(encoding="utf-8")
        work_route = (
            root / "configs" / "nav2" / "table_to_sofa_continuous_20260902T194820Z.yaml"
        ).read_text(encoding="utf-8")

        ordered = (
            "./scripts/jetson_small_cup_prepare_pick.sh",
            "./scripts/jetson_small_cup_to_sofa.sh",
            "./scripts/jetson_small_cup_place.sh",
        )
        offsets = [source.index(command) for command in ordered]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("FORESTBRIDGE_PICK_STEPS=600", source)
        self.assertIn("paper_tissue_fixed_post_grasp_lift_v1.json", source)
        self.assertIn("FORESTBRIDGE_SKIP_PLACE_GIMBAL=1", source)
        self.assertIn("paper_tissue_sofa_waiting_fixed_place_v1.json", source)
        self.assertNotIn("table-to-sofa-waiting", source)
        self.assertNotIn("jetson_small_cup_to_table.sh", source)
        self.assertIn("right_c.work_pose", work_route)
        self.assertEqual(source.count("record_shared_gemini_video.py"), 2)
        self.assertIn("share_opencv_rgb_camera.py", source)
        self.assertIn("wrist_session_role=", source)
        self.assertIn('docker stop --time 10 "${containers[@]}"', source)
        self.assertIn('kill -TERM -- "-$wrist_broker_pid"', source)
        self.assertIn("GEMINI_TASK_VIDEO=", source)
        self.assertIn("WHITE_WRIST_TASK_VIDEO=", source)
        self.assertIn("PAPER_TISSUE_SOFA_WORK_PLACE_COMPLETE", source)

    def test_paper_tissue_sofa_work_round_trip_starts_with_empty_route(self):
        root = Path(__file__).resolve().parents[1]
        source = (
            root
            / "scripts"
            / "jetson_paper_tissue_sofa_work_round_trip_dual_video.sh"
        ).read_text(encoding="utf-8")
        empty_route = (
            root / "configs" / "nav2" / "sofa_to_table_continuous_20260902T194820Z.yaml"
        ).read_text(encoding="utf-8")

        ordered = (
            "stop_idle_white_broker\n",
            "./scripts/jetson_slam_nav2_broker_execute.sh",
            "restore_white_broker\n",
            "./scripts/jetson_small_cup_prepare_pick.sh",
            "./scripts/jetson_small_cup_to_sofa.sh",
            "./scripts/jetson_small_cup_place.sh",
        )
        offsets = [source.index(command, source.index('echo "[2/5]')) for command in ordered]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("--pose-id right_c.work_pose", source)
        self.assertIn("right_a.work_pose", empty_route)
        self.assertIn("sofa_to_table_continuous_20260902T194820Z.yaml", source)
        self.assertIn('"$state" != "IDLE"', source)
        self.assertIn('"$holding" != "false"', source)
        self.assertIn('"$arm_enabled" != "false"', source)
        self.assertIn("white_broker_restart_needed=true", source)
        self.assertIn("jetson_small_cup_system_prepare.sh", source)
        self.assertIn("FORESTBRIDGE_PICK_STEPS=600", source)
        self.assertIn("paper_tissue_fixed_post_grasp_lift_v1.json", source)
        self.assertIn("FORESTBRIDGE_SKIP_PLACE_GIMBAL=1", source)
        self.assertIn("paper_tissue_sofa_waiting_fixed_place_v1.json", source)
        self.assertNotIn("table-to-sofa-waiting", source)
        self.assertEqual(source.count("record_shared_gemini_video.py"), 2)
        self.assertIn("PAPER_TISSUE_SOFA_WORK_ROUND_TRIP_COMPLETE", source)

    def test_navigation_stop_does_not_claim_hold_when_broker_is_idle(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "scripts" / "jetson_home_navigation_stop.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('"holding": true', source)
        self.assertIn('"state": "IDLE"', source)
        self.assertIn("white arm torque is already released", source)


class DockHeadingHysteresisTest(unittest.TestCase):
    def test_recorded_arrival_outside_two_degrees_reenters_alignment(self):
        self.assertEqual(dock_heading_phase("translate", -2.49, 2.0, 5.0), "translate")
        self.assertEqual(
            dock_heading_phase(
                "translate", -3.437, 2.0, 5.0,
                position_reached=True, arrival_tolerance_deg=2.0,
            ),
            "align",
        )

    def test_arrival_inside_two_degrees_can_complete_without_realign(self):
        self.assertEqual(
            dock_heading_phase(
                "translate", -1.9, 2.0, 5.0,
                position_reached=True, arrival_tolerance_deg=2.0,
            ),
            "translate",
        )

    def test_arrival_boundary_and_invalid_yaw(self):
        for yaw in (-2.0, 0.0, 2.0):
            require_dock_arrival_yaw(yaw, 2.0)
        for yaw in (-2.001, 2.001, float("nan"), float("inf")):
            with self.assertRaises(RuntimeError):
                require_dock_arrival_yaw(yaw, 2.0)

    def test_visual_yaw_noise_does_not_toggle_translation_at_entry_threshold(self):
        self.assertEqual(dock_heading_phase("align", 1.9, 2.0, 5.0), "translate")
        self.assertEqual(dock_heading_phase("translate", 2.1, 2.0, 5.0), "translate")
        self.assertEqual(dock_heading_phase("translate", 4.9, 2.0, 5.0), "translate")
        self.assertEqual(dock_heading_phase("translate", 5.1, 2.0, 5.0), "align")


class HolonomicPathCommandTest(unittest.TestCase):
    def test_sideways_map_motion_does_not_turn_chassis_to_path_tangent(self):
        vx, vy, angular = holonomic_path_command(0.0, 1.0, 0.0, 0.0, 0.04, 12.0, 5.0)
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, 0.04, places=6)
        self.assertAlmostEqual(angular, 0.0, places=6)

    def test_small_heading_error_is_corrected_while_translating(self):
        vx, vy, angular = holonomic_path_command(0.0, 1.0, 2.0, 0.0, 0.04, 12.0, 5.0)
        self.assertGreater(abs(vx) + abs(vy), 0.0)
        self.assertAlmostEqual(angular, -1.2, places=6)

    def test_large_heading_error_pauses_translation(self):
        vx, vy, angular = holonomic_path_command(0.0, 1.0, 10.0, 0.0, 0.04, 12.0, 5.0)
        self.assertEqual((vx, vy), (0.0, 0.0))
        self.assertAlmostEqual(angular, -6.0, places=6)


class RelativePoseCommandTest(unittest.TestCase):
    def test_sofa_exit_starts_with_backward_and_lateral_motion(self):
        vx, vy, angular, distance, yaw_error = relative_pose_command(
            0.0, 0.0, 0.0, -0.1835, 0.0330, -3.786, 0.04, 8.0, 0.015
        )
        self.assertLess(vx, 0.0)
        self.assertGreater(vy, 0.0)
        self.assertLess(angular, 0.0)
        self.assertAlmostEqual(distance, 0.1864, places=3)
        self.assertAlmostEqual(yaw_error, -3.786, places=3)

    def test_cross_workspace_relative_envelope_accepts_sub_meter_move(self):
        class Args:
            x_m = -0.0866
            y_m = 0.8830
            yaw_deg = 0.574
            max_linear_mps = 0.04
            max_angular_deg_s = 8.0
            max_runtime_s = 35.0
            position_tolerance_m = 0.02
            yaw_tolerance_deg = 1.0
            max_travel_m = 1.10

        validate_relative_pose_args(Args())


class ContinuousRouteEnvelopeTest(unittest.TestCase):
    def test_three_meter_route_is_allowed(self):
        validate_route_envelope(3.0, 3.25, 180.0)

    def test_route_limits_fail_closed(self):
        for limits in ((3.001, 3.25, 180.0), (3.0, 3.251, 180.0), (3.0, 3.25, 180.1)):
            with self.assertRaises(ValueError):
                validate_route_envelope(*limits)


class PostRotationVisualGateTest(unittest.TestCase):
    def test_accepts_stable_agreement_without_changing_wheel_pose(self):
        wheel = (0.04, -1.48, 90.0)
        disagreement = validate_stationary_visual_agreement(
            wheel, (0.06, -1.49, 94.0), 0.12, 15.0
        )
        self.assertAlmostEqual(disagreement[0], (0.0005) ** 0.5)
        self.assertEqual(disagreement[1], 4.0)
        self.assertEqual(wheel, (0.04, -1.48, 90.0))

    def test_rejects_false_xy_reanchor_after_rotation(self):
        with self.assertRaisesRegex(RuntimeError, "refusing visual XY re-anchor"):
            validate_stationary_visual_agreement(
                (0.04, -1.48, 90.0), (0.14, -1.686, 106.0), 0.12, 15.0
            )

    def test_intentional_settle_resets_timebase_without_changing_pose(self):
        tracker = WheelPoseTracker((0.04, -1.48, 90.0))
        tracker.update({7: 0, 8: 0, 9: 0}, 1.0)
        tracker.reset_stopped_timebase({7: 0, 8: 0, 9: 0}, 4.0)
        self.assertEqual(tracker.update({7: 0, 8: 0, 9: 0}, 4.2), (0.04, -1.48, 90.0))

    def test_timebase_reset_rejects_moving_wheel(self):
        tracker = WheelPoseTracker((0.0, 0.0, 0.0))
        with self.assertRaisesRegex(RuntimeError, "not stationary"):
            tracker.reset_stopped_timebase({7: 101, 8: 0, 9: 0}, 4.0)


class FinalYawProgressTest(unittest.TestCase):
    def test_entering_goal_radius_resets_large_final_yaw_error(self):
        best, reset = final_yaw_progress_baseline(False, True, -86.0, 4.0)
        self.assertEqual(best, 86.0)
        self.assertTrue(reset)

    def test_remaining_inside_does_not_reset_each_loop(self):
        best, reset = final_yaw_progress_baseline(True, True, -70.0, 72.0)
        self.assertEqual(best, 72.0)
        self.assertFalse(reset)


class NamedWorkspacePoseTest(unittest.TestCase):
    def test_resolves_recorded_sofa_predock(self):
        pose = resolve_pose(Path("configs/nav2/home_workspaces_20260902T194820Z.yaml"), "right_c.predock_pose")
        self.assertEqual(pose, {"x": 0.044, "y": -1.482, "yaw_deg": -0.689})


class ContinuousNamedRouteTest(unittest.TestCase):
    def test_sofa_to_table_route_preserves_direct_and_guarded_modes(self):
        legs = resolve_route(
            Path("configs/nav2/sofa_to_table_continuous_20260902T194820Z.yaml"),
            Path("configs/nav2/home_workspaces_20260902T194820Z.yaml"),
        )
        self.assertEqual([leg["pose_id"] for leg in legs], [
            "right_c.predock_pose", "right_a.predock_pose",
            "right_a.predock_pose", "right_a.work_pose", "right_a.work_pose"
        ])
        self.assertEqual([leg["wheel_visual_policy"] for leg in legs], [
            "bounded", "liveness", "bounded", "bounded", "bounded"
        ])
        self.assertEqual([leg["dock_entry_distance_m"] for leg in legs], [0.5, 0.0, 0.5, 0.5, 0.5])
        self.assertEqual([leg["append_exact_goal"] for leg in legs], [False, False, False, True, True])
        self.assertEqual([leg["motion_mode"] for leg in legs], [
            "forward_path", "holonomic_path", "holonomic_path",
            "forward_path", "holonomic_path"
        ])
        self.assertEqual([leg["preplan_localization_s"] for leg in legs], [0, 0, 30, 0, 30])

    def test_table_to_sofa_route_preserves_direct_and_guarded_modes(self):
        legs = resolve_route(
            Path("configs/nav2/table_to_sofa_continuous_20260902T194820Z.yaml"),
            Path("configs/nav2/home_workspaces_20260902T194820Z.yaml"),
        )
        self.assertEqual([leg["pose_id"] for leg in legs], [
            "right_a.predock_pose", "right_c.predock_pose",
            "right_c.predock_pose", "right_c.work_pose", "right_c.work_pose"
        ])
        self.assertEqual([leg["wheel_visual_policy"] for leg in legs], [
            "bounded", "liveness", "bounded", "bounded", "bounded"
        ])
        self.assertEqual([leg["dock_entry_distance_m"] for leg in legs], [0.5, 0.0, 0.5, 0.5, 0.5])
        self.assertEqual([leg["append_exact_goal"] for leg in legs], [False, False, False, True, True])
        self.assertEqual([leg["motion_mode"] for leg in legs], [
            "forward_path", "holonomic_path", "holonomic_path",
            "forward_path", "holonomic_path"
        ])
        self.assertEqual([leg["preplan_localization_s"] for leg in legs], [0, 0, 30, 0, 30])


if __name__ == "__main__":
    unittest.main()
