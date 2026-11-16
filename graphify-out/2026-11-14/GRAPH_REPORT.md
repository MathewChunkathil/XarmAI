# Graph Report - XarmAI  (2026-11-14)

## Corpus Check
- 186 files · ~171,348 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 64 file(s) not represented in the graph (top: .log 40, .stl 14, .csv 3)

## Summary
- 2440 nodes · 5525 edges · 156 communities (109 shown, 47 thin omitted)
- Extraction: 91% EXTRACTED · 9% INFERRED · 0% AMBIGUOUS · INFERRED: 477 edges (avg confidence: 0.86)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `bcf173a9`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- rank
- numpy
- SimWorld
- intent.py
- kin_log.py
- Project Rules & Core Decisions
- Hand-Eye Calibration & Kabsch
- Cube Model YAML Configuration
- AprilTag Fiducial Assets
- Simulated C270 Camera Config
- workspace.yaml
- Candidate Ranking Cost Config
- Robot Hardware & Digital Twin
- Project Specs & 16-Week Roadmap
- Simulation Camera Visual Views
- Gripper YAML Configuration
- 5-DoF Grasp Candidate Planning
- Execution, Safety & Recovery
- Motion Planning YAML Config
- Layered Architecture & AI Supervisor
- Vision & Camera Calibration
- Sim Demo Results & Plans
- Experiments, Logging & Metrics
- Motion Planning & Kinematics
- AI Supervisor & Task Packages
- PyBullet Demo Honesty & Logs
- ROS 2 Interfaces & State Flow
- C++ MTC & 5-DoF IK Decisions
- AprilTag Detector & Axes
- Sim Camera Intrinsics Calibration
- xArm 5 & Gripper URDF Joints
- Experiment SQLite & MCAP Logging
- Gripper Interface Package (WP4)
- Python Dependencies (requirements.txt)
- Sim Frame & Ground-Truth Rules
- xarm_app_interfaces Package
- ui_build.py
- sys
- TaskRunner
- Conveyor
- generate
- parse
- report_pdf.py
- numpy
- App
- Pipeline
- test_click_act.py
- VoiceInput
- commands.py
- sim_demo.py
- belt_task.py
- .handle
- ai.yaml
- .calibrated
- Tutorial
- conveyor
- cube_perception/__init__.py
- pyb_world.py
- candidate_evaluator/__init__.py
- belt_ctl.py
- belt_task.py
- test_recorder.py
- MapView
- .__init__
- .run_logged
- test_candidates.py
- Task
- .pump
- test_learn.py
- test_commands_conveyor.py
- xArm 5 AI-Assisted Autonomous Manipulation
- cubes
- place_zones
- Chat
- BeltCtl
- health.py
- re
- install.ps1
- sim_app.py
- test_pnp.py
- PyBulletIK
- pytest
- GUI v2 plan — DRAFT, waiting for user OK
- load_csv
- place_target
- test_cube_set.py
- test_ui_scene_belt.py
- test_commands_reset.py
- lane_box
- cube_workspace_box
- place_zone
- table_box
- Tint measurement (SIMULATION ONLY)
- zones.py
- .run_calibrations
- edge_pose_gate.md
- conveyor_summary.md
- sim_conveyor/summary.md
- test_reset_stop.py
- .__init__
- BeltHints
- ScenePainter
- json
- test_commands_belt2.py
- report_pages.py
- test_qa_explain.py
- test_belt_ctl.py
- test_cube_model.py
- run.sh
- run_both.sh
- test_missions.py
- session_fixture.py
- evaluate
- phase4/run.sh
- work3/run.sh
- .calibrate_extrinsics
- GhostArm
- json
- Learn
- belt_task.py
- safety
- test_multi_cube.py
- dataclasses
- _Doc
- extract_speed
- test_session_stats.py
- safety.py
- Tour
- calib_wizard.py
- tutorial.py
- generate.py
- par_s
- build_report
- .undo_task
- Results
- finger_rects
- phase5/run.sh
- _tokenize_clause
- phase6/run.sh
- .pick_feed_cube
- min_cube_spacing
- all.sh

## God Nodes (most connected - your core abstractions)
1. `App` - 199 edges
2. `SimWorld` - 58 edges
3. `parse()` - 51 edges
4. `TaskRunner` - 46 edges
5. `Pipeline` - 43 edges
6. `Task` - 39 edges
7. `build_report()` - 29 edges
8. `Tutorial` - 27 edges
9. `BeltOps` - 25 edges
10. `BeltCtl` - 24 edges

## Surprising Connections (you probably didn't know these)
- `Demo Seed 0 Results (10/10)` --semantically_similar_to--> `10-Run Sim Trials Summary (10/10, 0.32 mm mean place err)`  [INFERRED] [semantically similar]
  docs/DEMO_SCRIPT.md → results/sim_demo/summary.md
- `main()` --indirect_call--> `f()`  [INFERRED]
  scripts/make_report.py → sim/calib_wizard.py
- `App` --uses--> `TaskRunner`  [INFERRED]
  scripts/sim_app.py → sim/task_runner.py
- `work()` --indirect_call--> `text()`  [INFERRED]
  scripts/sim_app.py → sim/ui_build.py
- `on_status()` --indirect_call--> `tasks()`  [INFERRED]
  scripts/sim_app.py → tests/unit/test_belt_ctl.py

## Import Cycles
- 2-file cycle: `sim/report_pages.py -> sim/report_pdf.py -> sim/report_pages.py`

## Hyperedges (group relationships)
- **Deterministic Safety and Verification Guardrails** — 02_system_architecture_ai_supervisor, 04_robot_and_tool_integration_robot_state_contract, 08_execution_safety_and_recovery_pre_execution_gate, 08_execution_safety_and_recovery_mandatory_stop_conditions, 08_execution_safety_and_recovery_grasp_verification, 08_execution_safety_and_recovery_bounded_recovery [EXTRACTED 1.00]
- **Perception-to-Ranked-Candidate Pipeline** — 05_vision_and_calibration_runtime_pose_estimation, 06_grasp_and_motion_planning_constrained_grasp_family, 06_grasp_and_motion_planning_kinematic_evaluation, 06_grasp_and_motion_planning_moveit_2, 07_digital_twin_and_simulation_in_the_loop, 06_grasp_and_motion_planning_candidate_ranking_cost [EXTRACTED 1.00]
- **Port-Ready Pure-Python Sim Demo Modules** — src_cube_perception_readme_pnp, src_calibration_tools_readme_kabsch, src_calibration_tools_readme_handeye, src_calibration_tools_readme_intrinsics, src_candidate_evaluator_readme_generate, src_candidate_evaluator_readme_evaluate, src_candidate_evaluator_readme_rank [EXTRACTED 1.00]
- **ROS 2 Autonomous Manipulation Pipeline** — implementation_plan_cube_perception_pkg, implementation_plan_calibration_tools_pkg, implementation_plan_candidate_evaluator_pkg, implementation_plan_grasp_planner_mtc_pkg, implementation_plan_sim_validator_pkg, implementation_plan_execution_manager_pkg, implementation_plan_task_orchestrator_pkg, implementation_plan_ai_supervisor_pkg [EXTRACTED 1.00]
- **ROS 2 Modular Manipulation Packages** — 03_software_and_repository_camera_perception, 03_software_and_repository_calibration_manager, 03_software_and_repository_scene_manager, 03_software_and_repository_grasp_planning, 03_software_and_repository_kinematics_evaluation, 03_software_and_repository_motion_planning_interface, 03_software_and_repository_digital_twin_interface, 03_software_and_repository_candidate_evaluator, 03_software_and_repository_execution_manager, 03_software_and_repository_verification_recovery, 03_software_and_repository_experiment_logger [EXTRACTED 1.00]
- **tag36h11 Fiducial Marker Suite (Physical, Phone, Simulation)** — results_tags_tag36h11_40mm_apriltag_tag36h11_family, results_tags_tag36h11_40mm_physical_40mm_cube_markers, results_tags_sim_tag_0_simulation_fiducial_markers, results_tags_phone_id0_phone_screen_fiducial_markers, results_tags_tag36h11_40mm_sheet [EXTRACTED 1.00]
- **Sim Demo Verification & Results Artifacts** — docs_demo_script_seed0_results, results_sim_demo_summary_intrinsics, results_sim_demo_summary_extrinsics_a, results_sim_demo_summary_trials [INFERRED 0.95]

## Communities (156 total, 47 thin omitted)

### Community 0 - "rank"
Cohesion: 0.26
Nodes (11): FakeIK, rank(), make(), _q_fn(), test_deterministic_and_tiebreak(), test_format_table(), test_missing_terms_zero_with_note(), test_norm_in_unit_interval_and_total() (+3 more)

### Community 1 - "numpy"
Cohesion: 0.10
Nodes (25): flange_target(), ik(), move(), set_grip(), box(), detect(), detect_all(), ee_T() (+17 more)

### Community 2 - "SimWorld"
Cohesion: 0.07
Nodes (16): SimWorld, T_from(), runner(), world(), world(), pipe(), prunner(), runner() (+8 more)

### Community 3 - "intent.py"
Cohesion: 0.06
Nodes (38): work(), normalize(), _as_cube(), _as_int(), build_system_prompt(), classify_reply(), Context, fuzzy_correct() (+30 more)

### Community 4 - "kin_log.py"
Cohesion: 0.10
Nodes (9): axis_R(), _f(), _f3(), git_short(), IndepFK, parse_urdf(), rpy_of(), rpy_to_R() (+1 more)

### Community 5 - "Project Rules & Core Decisions"
Cohesion: 0.08
Nodes (26): Caveman Communication Rule, CLAUDE.md Project Rules, Model Ladder & Graphify Update Policy, Sim-First Work Rule, calibration_tools Package (WP3), candidate_evaluator Package (WP5/WP6), cube_perception Package (WP3), Decision D4: Dual Extrinsic Calibration (A & B) (+18 more)

### Community 6 - "Hand-Eye Calibration & Kabsch"
Cohesion: 0.11
Nodes (14): calibrate_eye_to_hand(), _project_so3(), calibrate_checkerboard(), rigid_error(), _rotvec(), umeyama(), umeyama_ransac(), _handeye_data() (+6 more)

### Community 7 - "Cube Model YAML Configuration"
Cohesion: 0.09
Nodes (22): calib_tag, family, id, R_tcp_tag, t_tcp_tag, tag_size_m, cube_id, edge_m (+14 more)

### Community 8 - "AprilTag Fiducial Assets"
Cohesion: 0.18
Nodes (20): Phone Screen tag36h11 ID 0 Marker, Phone Screen AprilTag Fiducial Markers, Phone Screen tag36h11 ID 1 Marker, Simulation tag36h11 ID 0 Marker, Simulation AprilTag Fiducial Markers, Simulation tag36h11 ID 11 Marker, Simulation tag36h11 ID 12 Marker, Simulation tag36h11 ID 13 Marker (+12 more)

### Community 9 - "Simulated C270 Camera Config"
Cohesion: 0.11
Nodes (18): blur_sigma_px, brightness_jitter, diag_fov_deg, distortion, far_m, focus, height, mjpeg_quality (+10 more)

### Community 10 - "workspace.yaml"
Cohesion: 0.22
Nodes (8): forbidden_zones, max_stack_height, place_slot_spacing_m, place_tol_m, ready_joint_state_rad, schema_version, stack_release_gap_m, table_top_z_m

### Community 11 - "Candidate Ranking Cost Config"
Cohesion: 0.13
Nodes (14): clearance_d_ref_m, grasp_angle_ref_rad, grasp_cov_trace_gain, kinematic_margin_max, motion_joint_weights, profile, profile_a_k, schema_version (+6 more)

### Community 12 - "Robot Hardware & Digital Twin"
Cohesion: 0.19
Nodes (13): Version 1 Pick-and-Place Task, digital_twin_interface, xarm_app_bringup, Official UFACTORY xarm_ros2 Driver, UFACTORY AG1010 Gripper, 04 Robot and Tool Integration, Physical Commissioning Sequence, Robot State Contract (+5 more)

### Community 13 - "Project Specs & 16-Week Roadmap"
Cohesion: 0.16
Nodes (10): 01 Project Specification, 03 Software Stack and Repository Layout, Ubuntu 24.04 and ROS 2 Jazzy Stack, 10 Development Roadmap, 16-Week Phased Development Roadmap (Phases 0-8), Confirmed Version 1 Decisions, 11 Decisions and Open Engineering Questions, Pre-Implementation Verification Backlog (+2 more)

### Community 14 - "Simulation Camera Visual Views"
Cohesion: 0.19
Nodes (11): AprilTag-marked cube, Green-outlined detected cube AprilTag, Six floor-mounted AprilTag markers (2x3 grid), Two-finger parallel robot gripper, SIM camera | detected cube tag overlay, Blue-grey and white two-tone simulation floor, AprilTag-marked cube (close-up), Brown textured workspace surface (+3 more)

### Community 15 - "Gripper YAML Configuration"
Cohesion: 0.12
Nodes (16): backend, command_timeout_s, feedback_available, finger_footprint, finger_bottom_above_tcp_m, finger_half_width_m, finger_outer_half_m, open_inner_half_gap_m (+8 more)

### Community 16 - "5-DoF Grasp Candidate Planning"
Cohesion: 0.22
Nodes (7): candidate_evaluator, grasp_planning, Candidate Ranking Cost Function, Constrained Top-Down Grasp Family, 06 Grasp and Motion Planning, Grasp Candidate Record, Simulation-in-the-Loop Validation

### Community 17 - "Execution, Safety & Recovery"
Cohesion: 0.25
Nodes (8): execution_manager, verification_recovery, 08 Execution, Safety and Recovery, 12-Stage Physical Execution Sequence, Independent Grasp and Placement Verification, Mandatory Stop Conditions, System Operating Modes, Deterministic Pre-Execution Gate

### Community 18 - "Motion Planning YAML Config"
Cohesion: 0.14
Nodes (13): approach_distance_m, grasp_height_offset_m, lift_distance_m, max_acceleration_scaling, max_velocity_scaling, schema_version, sim_cartesian_peak_speed_m_s, sim_gripper_time_s (+5 more)

### Community 19 - "Layered Architecture & AI Supervisor"
Cohesion: 0.25
Nodes (6): AI Supervisor, 02 System Architecture, Task Orchestrator, ai_supervisor, Architecture Overview, 10-Step End-to-End Operating Sequence

### Community 20 - "Vision & Camera Calibration"
Cohesion: 0.29
Nodes (7): calibration_manager, camera_perception, 05 Vision and Calibration, Camera-to-Robot Extrinsic Calibration, Camera Intrinsic Calibration, Logitech C270 Camera, Runtime Cube Pose Estimation Pipeline

### Community 21 - "Sim Demo Results & Plans"
Cohesion: 0.25
Nodes (7): DEMO_SCRIPT.md (13 Nov 2026), Demo Seed 0 Results (10/10), IMPLEMENTATION_PLAN.md (v1.0), Sim Extrinsics A Result (0.4 mm / 0.08 deg), Sim Intrinsics Result (0.192 px RMS), 10-Run Sim Trials Summary (10/10, 0.32 mm mean place err), SIM_DEMO_PLAN.md (v2)

### Community 22 - "Experiments, Logging & Metrics"
Cohesion: 0.29
Nodes (6): dashboard, experiment_logger, Dependent Evaluation Metrics, 09 Experiments and Metrics, Experimental Configurations A-D, Trial Logging Schema

### Community 23 - "Motion Planning & Kinematics"
Cohesion: 0.29
Nodes (7): kinematics_evaluation, motion_planning_interface, scene_manager, 10-Step Pick-and-Place Motion Sequence, 5-DoF Kinematic Evaluation, MoveIt 2 Motion Planning, Four-Scene Synchronisation

### Community 24 - "AI Supervisor & Task Packages"
Cohesion: 0.33
Nodes (6): ai_supervisor Package (WP9), Decision D10: YASMIN Task FSM, Decision D11: Foxglove & RViz Dashboard, Decision D3: Pluggable LLM Provider, Experiment Profiles A-D (WP10), task_orchestrator Package (WP8)

### Community 25 - "PyBullet Demo Honesty & Logs"
Cohesion: 0.40
Nodes (5): Demo Proven vs Not Proven Claims, pybullet==3.2.7, xArm6 Stand-in Pick-Place Log (1.9 mm error), Simulation Honesty Labels, PyBullet All-Sim Demo Pipeline

### Community 26 - "ROS 2 Interfaces & State Flow"
Cohesion: 0.67
Nodes (3): Core ROS 2 Data Flow, Task State Machine, xarm_app_interfaces

### Community 27 - "C++ MTC & 5-DoF IK Decisions"
Cohesion: 0.67
Nodes (3): Decision D6: Python Nodes + C++ MTC Planner, Decision D9: pick_ik 5-DoF IK, grasp_planner_mtc C++ Package (WP6)

### Community 29 - "Sim Camera Intrinsics Calibration"
Cohesion: 0.67
Nodes (3): Fake Logitech C270 Camera Model (c270_sim.yaml), Sim Checkerboard Intrinsics Calibration, intrinsics.calibrate_checkerboard

### Community 38 - "ui_build.py"
Cohesion: 0.09
Nodes (37): apply_layout(), _banner(), _belt(), _bottom(), btn(), build_all(), _cam(), catch_labels() (+29 more)

### Community 43 - "sys"
Cohesion: 0.10
Nodes (13): main(), main(), main(), C270SimCamera, load_cfg(), test_lane_visible_with_margin_in_the_true_camera(), cam(), _tag_R_world() (+5 more)

### Community 46 - "generate"
Cohesion: 0.19
Nodes (15): generate(), cube_rect(), filter_neighbors(), neighbor_hit(), Obstacle, reasons(), test_evaluate_skips_neighbor_rejected(), test_extra_boxes_allow_zone_pick() (+7 more)

### Community 47 - "parse"
Cohesion: 0.19
Nodes (14): parse(), test_ambiguous_colour_words_need_context(), test_circular_stacking_error(), test_cube_two_vs_to(), test_custom_names(), test_echo_and_names(), test_errors(), test_phrasings() (+6 more)

### Community 48 - "report_pdf.py"
Cohesion: 0.15
Nodes (15): _fmt(), git_short(), load_workspace(), _mono_text(), page_appendix(), page_cover(), page_scatter(), page_summary() (+7 more)

### Community 49 - "numpy"
Cohesion: 0.07
Nodes (30): rot_angle(), analytic_cartesian(), analytic_twist(), _central(), dds_q(), ds_q(), Is_q(), joint_steps() (+22 more)

### Community 50 - "App"
Cohesion: 0.05
Nodes (3): App, main(), clamp_speed()

### Community 51 - "Pipeline"
Cohesion: 0.12
Nodes (3): Pipeline, UserStop, wrap90()

### Community 52 - "test_click_act.py"
Cohesion: 0.12
Nodes (18): build_tasks(), _cube(), hit_cam(), menu_items(), menu_title(), MenuItem, project_cubes(), project_point() (+10 more)

### Community 53 - "VoiceInput"
Cohesion: 0.08
Nodes (10): add_cuda_dll_dirs(), model_present(), read_wav_16k(), VoiceInput, work(), test_no_microphone_is_handled(), test_read_wav_resamples_to_16k(), test_status_text_before_load() (+2 more)

### Community 54 - "commands.py"
Cohesion: 0.15
Nodes (12): belt_cube_word(), _belt_modes(), extract_inline(), finalize(), _interpret(), _is_reset(), _order(), ParseResult (+4 more)

### Community 55 - "sim_demo.py"
Cohesion: 0.19
Nodes (14): fmt(), log(), main(), parse_cubes_arg(), parse_layout_arg(), print_task_table(), run_conveyor(), run_conveyor_batch() (+6 more)

### Community 58 - "ai.yaml"
Cohesion: 0.29
Nodes (6): confirm_text_rules, confirm_voice, model, provider, timeout, url

### Community 59 - ".calibrated"
Cohesion: 0.07
Nodes (3): work(), work(), work()

### Community 60 - "Tutorial"
Cohesion: 0.17
Nodes (10): Tutorial, test_belt_step_is_ticked_at_once_when_the_belt_already_runs(), test_exit_and_events_when_inactive_do_nothing(), test_failed_run_does_not_tick_and_says_so(), test_mission_one_needs_say_confirm_finish_in_order(), test_mission_one_run_without_card_skips_ahead(), test_mission_two_belt_then_catch_via_task_events(), test_missions_are_the_three_from_the_plan() (+2 more)

### Community 61 - "conveyor"
Cohesion: 0.11
Nodes (18): conveyor, belt_height_m, cleat_pitch_m, direction, end_stop_thickness_m, feed_cross_m, feed_s_m, hover_s (+10 more)

### Community 62 - "cube_perception/__init__.py"
Cohesion: 0.11
Nodes (16): measure(), identify_cubes(), corners_from_pupil(), cube_yaw(), CubePoseResult, estimate_cube_pose(), estimate_cubes(), fold_yaw() (+8 more)

### Community 63 - "pyb_world.py"
Cohesion: 0.08
Nodes (9): quat_from_R(), box(), zone(), _tag_tile(), _tint_tile(), Tinv(), _write_obj(), _yaml() (+1 more)

### Community 64 - "candidate_evaluator/__init__.py"
Cohesion: 0.30
Nodes (7): _clip01(), format_table(), motion_raw(), RankResult, _raw_terms(), GraspCandidate, ScoreBreakdown

### Community 65 - "belt_ctl.py"
Cohesion: 0.18
Nodes (7): belt_cubes(), fmt_cube_line(), fmt_plan_line(), fmt_speed_line(), time_to_stop(), test_belt_cubes_and_time_to_stop(), test_readout_text()

### Community 66 - "belt_task.py"
Cohesion: 0.11
Nodes (12): _ests(), plan_preview(), add(), Preview, Wp, rz(), T_of(), tool_yaw_of() (+4 more)

### Community 67 - "test_recorder.py"
Cohesion: 0.16
Nodes (12): compose(), Recorder, stamp_name(), _tile(), Clock, _frames(), test_compose_shape_and_odd_inputs(), test_expires_after_max_seconds_and_names_do_not_clash() (+4 more)

### Community 68 - "MapView"
Cohesion: 0.21
Nodes (7): hit_map(), MapView, test_hit_map_centre_and_miss(), test_hit_map_min_target_size_on_tiny_map(), test_hit_map_stack_prefers_top_cube(), test_roundtrip_and_orientation(), test_square_px_is_a_square()

### Community 72 - "test_candidates.py"
Cohesion: 0.28
Nodes (11): gen(), test_evaluate_no_ik_and_joint_limit(), test_gripper_width_rejected(), test_ids_and_count(), test_ok_cube_generated_with_widths(), test_out_of_workspace_rejected(), test_pregrasp_above_grasp(), test_pregrasp_below_table_rejected() (+3 more)

### Community 73 - "Task"
Cohesion: 0.18
Nodes (11): Task, check_plan(), test_each_refused_step_is_listed(), test_pick_outside_is_refused_with_reason(), test_place_outside_is_refused(), test_plan_inside_passes(), test_reset_is_never_refused(), test_settings_speed_cap_and_limits_flag() (+3 more)

### Community 74 - ".pump"
Cohesion: 0.08
Nodes (5): refine(), solve(), _pb_hwnds(), cb(), place_pybullet_window()

### Community 75 - "test_learn.py"
Cohesion: 0.17
Nodes (13): candidates(), Hint, pick(), _zone(), cube(), test_already_in_zone_hint(), test_bad_calibration_hint_comes_first_and_hints_rotate(), test_belt_off_with_cube_on_belt() (+5 more)

### Community 76 - "test_commands_conveyor.py"
Cohesion: 0.21
Nodes (7): full(), key(), test_conveyor_errors(), test_conveyor_ok(), test_describe_and_short(), test_feed_and_pick_do_not_need_the_cube_in_the_scene(), test_static_commands_unchanged_by_conveyor_words()

### Community 77 - "xArm 5 AI-Assisted Autonomous Manipulation"
Cohesion: 0.17
Nodes (11): 1. Project in one paragraph, 2. Version 1 boundaries, 3. Important coordinate and calibration distinction, 4. Documentation map, 5. Engineering rules, 6. Suggested first milestone, 7. Simulation app quick start, Conveyor (moving-cube pick, simulation only) (+3 more)

### Community 78 - "cubes"
Cohesion: 0.20
Nodes (9): cubes, color_rgb, face_ids, name, number, schema_version, tint, edge_band_frac (+1 more)

### Community 79 - "place_zones"
Cohesion: 0.20
Nodes (10): place_zones, color_rgb, name, number, target, x_m, y_m, x_m (+2 more)

### Community 81 - "BeltCtl"
Cohesion: 0.18
Nodes (5): BeltCtl, test_due_catch_skips_cubes_past_the_window_and_handles_cube_targets(), test_due_catch_tries_each_fed_cube_once_and_prefers_the_one_furthest_along(), test_start_auto_feed_with_a_named_cube(), test_stop_all_switches_both_modes_off_and_clears_the_live_plan()

### Community 82 - "health.py"
Cohesion: 0.10
Nodes (18): Check, check_calibration(), check_gpu(), check_mic(), check_ollama(), check_voice_model(), cuda_device_count(), find_ollama() (+10 more)

### Community 83 - "re"
Cohesion: 0.16
Nodes (9): _floats(), _grab(), _num(), parse_txt(), test_headless_command_run(), test_unknown_cube_in_command_exits_2(), test_sim_demo_disconnect_partial(), test_sim_demo_headless_two_runs() (+1 more)

### Community 87 - "test_pnp.py"
Cohesion: 0.27
Nodes (15): _check_n(), make_T(), pose_err(), project(), rot(), test_high_reproj_rejected(), test_median_pose(), test_no_tags_and_unknown_id() (+7 more)

### Community 89 - "pytest"
Cohesion: 0.10
Nodes (22): circ_mean_yaw(), fit_track(), ray_plane_xy(), rot_err_rad(), run(), run_simple(), test_cube_on_belt_needs_a_cube(), test_feed_at_a_start_point_next_free_cube_and_busy_start() (+14 more)

### Community 90 - "GUI v2 plan — DRAFT, waiting for user OK"
Cohesion: 0.18
Nodes (10): 0. Layout: one screen, no tabs, no scroll, 1. Conveyor: full control, voice too, 2. Talk (commands + voice), 3. PDF report: "what happened" + calculations, 4. Click to act, 5. Extra features (pick), 6. Work rules / skills (needs discussion), 7. More features (proposed, waiting for OK) (+2 more)

### Community 92 - "place_target"
Cohesion: 0.50
Nodes (4): place_target, x_m, y_m, yaw_rad

### Community 93 - "test_cube_set.py"
Cohesion: 0.31
Nodes (7): make_T(), project(), rot(), test_estimate_cubes_per_cube_pose(), test_missing_cube_not_reported(), test_random_layout_spacing(), test_to_base_stack_level_snapping()

### Community 94 - "test_ui_scene_belt.py"
Cohesion: 0.23
Nodes (7): belt_cfg(), FakeDpg, painter(), test_dynamic_belt_arrows_speed_label_and_grab_marker(), test_dynamic_layer_is_not_redrawn_when_nothing_changed(), test_static_belt_labels_and_no_static_arrows(), test_time_left_tag_is_drawn_next_to_the_cube()

### Community 95 - "test_commands_reset.py"
Cohesion: 0.31
Nodes (7): keys(), test_bare_reset_is_still_home(), test_describe_short(), test_reset_all(), test_reset_does_not_steal_other_commands(), test_reset_in_a_sequence(), test_reset_one_or_two_cubes()

### Community 96 - "lane_box"
Cohesion: 0.67
Nodes (3): lane_box, x_m, y_m

### Community 97 - "cube_workspace_box"
Cohesion: 0.67
Nodes (3): cube_workspace_box, x_m, y_m

### Community 98 - "place_zone"
Cohesion: 0.67
Nodes (3): place_zone, x_m, y_m

### Community 99 - "table_box"
Cohesion: 0.67
Nodes (3): table_box, center_xyz_m, size_xyz_m

### Community 101 - "zones.py"
Cohesion: 0.12
Nodes (11): where(), boxes_overlap(), get_zone(), place_zones(), zone_of_point(), zone_slots(), test_config_lane_is_separate_from_all_zones(), test_zone_slots() (+3 more)

### Community 102 - ".run_calibrations"
Cohesion: 0.14
Nodes (4): config_hash(), load(), save(), _ser()

### Community 106 - "test_reset_stop.py"
Cohesion: 0.18
Nodes (7): EmergencyStop, test_emergency_stop_unwinds_through_except_exception(), hook(), test_reset_all_returns_every_cube(), test_reset_one_cube_only(), test_reset_task_through_execute(), xy()

### Community 107 - ".__init__"
Cohesion: 0.09
Nodes (8): mk(), sc(), make_themes(), child(), ui_scale(), button_theme(), make_theme(), palette()

### Community 110 - "json"
Cohesion: 0.12
Nodes (16): f(), load_thresholds(), load_calib(), clean(), list_sessions(), load_session(), save_session(), session_path() (+8 more)

### Community 111 - "test_commands_belt2.py"
Cohesion: 0.22
Nodes (8): full(), test_describe_and_short_new_tasks(), test_old_conveyor_and_static_commands_unchanged(), test_phase2_errors(), test_phase2_ok(), test_stack_on_a_cube_is_ordered_after_the_cube_it_stands_on(), test_stack_target_must_be_in_the_scene(), test_tower_height_counts_belt_stacks()

### Community 112 - "report_pages.py"
Cohesion: 0.16
Nodes (16): _catch_head(), _entry_lines(), _f(), is_task_sheet(), _mat(), _mm(), _mono(), page_catch_fit() (+8 more)

### Community 113 - "test_qa_explain.py"
Cohesion: 0.07
Nodes (23): available(), beep(), _cap(), explain(), Explanation, _precondition(), _reasons(), answer() (+15 more)

### Community 115 - "test_belt_ctl.py"
Cohesion: 0.18
Nodes (8): cfg(), Fake, tasks(), test_due_feed_waits_for_the_interval_and_a_clear_start(), test_intent_accepts_the_new_actions(), test_intent_prompt_lists_the_new_actions(), test_intent_rejects_bad_new_actions(), test_settings_keep_the_new_belt_keys_and_repair_bad_values()

### Community 116 - "test_cube_model.py"
Cohesion: 0.43
Nodes (5): load(), test_corners_lie_on_face(), test_ids_unique_and_five_faces(), test_rotations_and_offsets(), test_tag_fits_face()

### Community 119 - "run_both.sh"
Cohesion: 0.33
Nodes (5): run_both.sh script, XARM_APP_CUBES, XARM_APP_SCALE, XARM_APP_SCENARIO, XARM_APP_TEST

### Community 120 - "test_missions.py"
Cohesion: 0.13
Nodes (14): card_lines(), evaluate(), load_config(), Mission, _num(), update_best(), _rec(), test_accuracy_time_and_failures_change_the_score() (+6 more)

### Community 121 - "session_fixture.py"
Cohesion: 0.13
Nodes (12): build_story(), replay_items(), SessionLog, make_calc(), make_catches(), make_record(), make_session(), _T() (+4 more)

### Community 122 - "evaluate"
Cohesion: 0.22
Nodes (3): evaluate(), IKBackend, joint_margin()

### Community 124 - "phase4/run.sh"
Cohesion: 0.33
Nodes (5): run.sh script, XARM_APP_CUBES, XARM_APP_SCALE, XARM_APP_SCENARIO, XARM_APP_TEST

### Community 125 - "work3/run.sh"
Cohesion: 0.33
Nodes (5): run.sh script, XARM_APP_CUBES, XARM_APP_SCALE, XARM_APP_SCENARIO, XARM_APP_TEST

### Community 126 - ".calibrate_extrinsics"
Cohesion: 0.25
Nodes (3): rot_axis(), rot_deg(), T_of()

### Community 128 - "json"
Cohesion: 0.19
Nodes (13): _bool(), clean(), load(), _num(), save(), step_text_scale(), test_settings_keep_and_repair_best_scores(), test_bad_values_repaired() (+5 more)

### Community 130 - "belt_task.py"
Cohesion: 0.22
Nodes (5): step_speed_cm_s(), _jsonable(), lim_dt(), wrap90(), test_step_speed_slower_and_faster_stay_in_range()

### Community 131 - "safety"
Cohesion: 0.40
Nodes (5): safety, max_reach_m, min_reach_m, x_m, y_m

### Community 132 - "test_multi_cube.py"
Cohesion: 0.14
Nodes (8): test_attached_cube_is_not_carried_by_the_belt(), test_each_cube_shows_only_its_own_ids(), test_legacy_single_cube_unchanged(), test_stack_rests_on_lower_cube(), test_three_cubes_coexist_and_rest_on_table(), runner(), cube_frame(), test_checkerboard_found()

### Community 133 - "dataclasses"
Cohesion: 0.20
Nodes (6): CubeModel, load_cube_model(), load_cube_set(), load_cubes_cfg(), tag_corners_in_tag_frame(), test_geometry_shared_across_cubes()

### Community 136 - "test_session_stats.py"
Cohesion: 0.17
Nodes (8): format_lines(), format_short(), format_strip(), is_arm_task(), _num(), summarize(), test_stats_empty_and_missing_numbers(), test_stats_summary_counts_only_arm_tasks()

### Community 137 - "safety.py"
Cohesion: 0.12
Nodes (13): nm(), test(), Limits, load_limits(), problem(), _pt(), Refusal, refusal_message() (+5 more)

### Community 138 - "Tour"
Cohesion: 0.28
Nodes (4): Tour, test_tour_covers_all_panels_and_ends_with_a_card(), test_tour_skip_and_restart(), test_tour_walks_forward_and_back()

### Community 139 - "calib_wizard.py"
Cohesion: 0.24
Nodes (6): grade(), interpret(), Verdict, test_grade_thresholds(), test_interpret_good_ok_bad_in_words(), test_interpret_missing_numbers_count_as_bad()

### Community 140 - "tutorial.py"
Cohesion: 0.13
Nodes (10): dim_rects(), Mission, MStep, _ok(), place_box(), TourStep, _area(), test_box_without_target_is_centred_and_oversized_box_is_clamped() (+2 more)

### Community 141 - "generate.py"
Cohesion: 0.22
Nodes (8): _in_zone(), load_yaml(), pose_to_matrix(), quat_xyzw_to_rot(), rot_to_quat_xyzw(), tool_down_rotation(), wrap_pi(), Pose

### Community 142 - "par_s"
Cohesion: 0.18
Nodes (10): par_s, belt3, mixed, sort, tower, score, accuracy_bonus, accuracy_ref_mm (+2 more)

### Community 143 - "build_report"
Cohesion: 0.42
Nodes (8): build_report(), _session(), test_empty_and_odd_sessions_do_not_raise(), test_full_session_pdf_pages_and_text(), test_long_story_flows_over_pages(), test_story_is_before_kinematics_pages(), test_two_reports_same_second_do_not_overwrite(), _text()

### Community 144 - ".undo_task"
Cohesion: 0.24
Nodes (6): test_nothing_to_undo(), test_reset_and_remove_forget_the_moves(), test_stack_order_and_pop_on_success(), test_undo_is_a_moveto_back_to_the_from_pose(), test_undo_of_a_stack_is_a_stack_back_onto_the_old_support(), test_undo_stack_is_capped()

### Community 147 - "finger_rects"
Cohesion: 0.29
Nodes (5): _axes(), finger_rects(), rects_overlap(), test_finger_boxes_follow_closing_axis(), test_rects_overlap_basic()

### Community 148 - "phase5/run.sh"
Cohesion: 0.33
Nodes (5): run.sh script, XARM_APP_CUBES, XARM_APP_SCALE, XARM_APP_SCENARIO, XARM_APP_TEST

### Community 149 - "_tokenize_clause"
Cohesion: 0.25
Nodes (5): _cube_list_join(), is_cube_end(), _is_num(), _split_clauses(), _tokenize_clause()

### Community 150 - "phase6/run.sh"
Cohesion: 0.33
Nodes (5): run.sh script, XARM_APP_CUBES, XARM_APP_SCALE, XARM_APP_SCENARIO, XARM_APP_TEST

## Knowledge Gaps
- **81 isolated node(s):** `XARM_APP_TEST`, `XARM_APP_SCALE`, `XARM_APP_SCENARIO`, `XARM_APP_CUBES`, `XARM_APP_CUBES` (+76 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 896 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **47 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `App` connect `App` to `.__init__`, `.tee`, `.pump`, `.__init__`, `TaskRunner`, `sim_app.py`, `.chat_say`, `.handle`, `.calibrated`?**
  _High betweenness centrality (0.137) - this node is a cross-community bridge._
- **Are the 4 inferred relationships involving `SimWorld` (e.g. with `Conveyor` and `ConveyorCfg`) actually correct?**
  _`SimWorld` has 4 INFERRED edges - model-reasoned connections that need verification._
- **What connects `XARM_APP_TEST`, `XARM_APP_SCALE`, `XARM_APP_SCENARIO` to the rest of the system?**
  _81 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `numpy` be split into smaller, more focused modules?**
  _Cohesion score 0.10252100840336134 - nodes in this community are weakly interconnected._
- **Why does `SimWorld` connect `SimWorld` to `test_multi_cube.py`, `test_reset_stop.py`, `sys`, `Conveyor`, `numpy`, `sim_demo.py`, `pytest`, `pyb_world.py`?**
  _High betweenness centrality (0.037) - this node is a cross-community bridge._
- **Should `SimWorld` be split into smaller, more focused modules?**
  _Cohesion score 0.07092198581560284 - nodes in this community are weakly interconnected._
- **Why does `TaskRunner` connect `TaskRunner` to `pytest`, `belt_task.py`, `min_cube_spacing`, `SimWorld`, `.__init__`, `.tee`, `zones.py`, `test_multi_cube.py`, `test_reset_stop.py`, `json`, `parse`, `.undo_task`, `task_runner.py`, `App`, `sim_app.py`, `sim_demo.py`, `.handle`, `cube_perception/__init__.py`?**
  _High betweenness centrality (0.035) - this node is a cross-community bridge._