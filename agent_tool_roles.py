"""Explicit robot plugin tool budgets. No robot, model or Hermes imports."""

PLUGIN_NAMES = (
    "rover_control", "robot_power", "pi_supervisor",
    "robot_development", "robot_memory", "robot_firmware", "pi_diagnostics",
)

def names(value):
    return tuple(value.split())

# Preserve the original function names, schemas and approval gates.
# These are role/task surfaces, not security principals.
LEASE = "robot_acquire_control robot_release_control"
STOP = "robot_stop platform_stop"

ROLES = {
    "operator": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_get_world_state platform_get_status
            platform_check_clearance platform_drive platform_drive_timed
            platform_set_precision mission_get_progress mission_pause mission_cancel
            robot_list_skills robot_validate_skill robot_execute_skill
            robot_get_skill_progress robot_cancel_skill
        """),
        "robot_power": names("robot_get_power_status robot_get_fault_history"),
    },
    "navigation": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_localize robot_navigation_readiness
            robot_get_local_map platform_goto_pose robot_auto_approve
            robot_get_task_progress robot_cancel_task robot_plan_task
            robot_execute_task robot_get_safe_distance robot_mapping_status
        """),
    },
    "manipulation": {
        "rover_control": names(f"""
            robot_stop arm_stop {LEASE} arm_get_status arm_get_pose arm_get_joints
            arm_get_ext_axes arm_initialize arm_detect_objects arm_locate_object
            arm_plan_grasp arm_task_pick arm_task_place arm_pick_and_place
            arm_task_step arm_get_task_status arm_task_cancel
            arm_get_tcp_pose arm_verify_grasp
        """),
    },
    "vision": {
        "rover_control": names("""
            platform_capture_image platform_get_depth platform_describe_image
            arm_detect_objects arm_locate_object robot_scan_coverage
            robot_scan_changes robot_scan_for_object
        """),
    },
    "thinker": {
        "pi_supervisor": names("""
            robot_self_check robot_where_am_i robot_restore_context
            robot_daily_plan robot_diagnose robot_review_experience
        """),
        "robot_development": names("""
            robot_identify_capability_gap robot_analyze_failure_patterns
            robot_generate_hypothesis robot_research_solution
        """),
        "robot_power": names("robot_get_fault_history robot_get_power_status"),
    },
    "developer": {
        "robot_development": names("""
            robot_inspect_self robot_identify_capability_gap robot_research_solution
            robot_develop_tool robot_test_tool robot_create_skill robot_evaluate_skill
            robot_capture_failure_context robot_find_similar_failures
            robot_create_experiment robot_compare_experiment_results
            robot_record_lesson robot_list_development_records
        """),
        "robot_power": names("robot_get_fault_history"),
    },
    "mapping": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_mapping_status robot_mapping_create
            robot_mapping_stop robot_mapping_save robot_mapping_load
            robot_mapping_extend robot_first_map_readiness robot_plan_first_map
            robot_execute_first_map robot_get_first_map_progress robot_cancel_first_map
        """),
    },
    "exploration": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_navigation_readiness robot_start_exploration
            robot_plan_continuous_exploration robot_execute_task robot_get_task_progress
            robot_cancel_task robot_get_exploration_status robot_pause_exploration
            robot_resume_exploration robot_cancel_exploration robot_get_exploration_report
        """),
    },
    "arm_scanning": {
        "rover_control": names(f"""
            robot_stop arm_stop {LEASE}
            arm_scan_teach_position arm_scan_create_pattern arm_scan_preview
            arm_scan_surroundings arm_return_to_navigation_pose arm_scan_execute
            arm_scan_stop arm_scan_status arm_scan_release robot_scan_to_memory
        """),
    },
    "memory": {
        "robot_memory": names("""
            memory_store_observation memory_search memory_search_image memory_find_object
            memory_get_history memory_store_experience memory_search_failures
            memory_find_solution memory_sync memory_status
        """),
    },
    "supervisor": {
        "pi_supervisor": names("""
            robot_wakeup robot_self_check robot_where_am_i robot_restore_context
            robot_daily_plan robot_select_next_task robot_diagnose robot_recover_service
            robot_review_experience robot_self_improve robot_sleep
        """),
    },
    "training": {
        "rover_control": names("""
            training_start_episode training_finish_episode training_record_action
            training_record_demonstration training_record_feedback training_mark_success
            training_mark_failure training_label_observation training_dataset_status
            training_find_missing_examples training_review_candidates
            training_export_dataset training_compare_models
        """),
    },
    "maintenance": {
        "rover_control": names(f"""
            {STOP} arm_stop {LEASE} arm_enter_maintenance arm_exit_maintenance
            platform_enter_maintenance platform_exit_maintenance
        """),
        "robot_firmware": names("""
            firmware_list_targets firmware_get_version firmware_build firmware_get_build_log
            firmware_upload firmware_verify firmware_restore
        """),
    },
}

# Full original packages remain available in hermes_plugin/ and in install backups.
# A separate commissioning workflow can use them under direct human supervision.

# Less frequent functions are separate commissioning or review roles, not
# permanently loaded into the routine Operator.
ROLES.update({
    "mission": {
        "rover_control": names(f"""
            {STOP} {LEASE} mission_create mission_start mission_pause mission_resume
            mission_cancel mission_get_progress mission_start_current_task
            mission_complete_task mission_reset robot_log_event
        """),
    },
    "arm_commissioning": {
        "rover_control": names(f"""
            robot_stop arm_stop {LEASE} arm_get_status arm_get_joints
            arm_get_ext_axes arm_initialize arm_home arm_home_ordered arm_move_joints
            arm_move_joint_absolute arm_move_joint_relative arm_move_ext_axes
            arm_move_cartesian arm_move_relative_xyz arm_save_position
            arm_move_to_saved_position arm_gripper_open arm_gripper_close
        """),
    },
    "arm_planning": {
        "rover_control": names(f"""
            robot_stop arm_stop {LEASE} arm_get_status
            arm_check_movement arm_get_object_relative_pose arm_generate_grasp_candidates
            arm_solve_ik arm_validate_trajectory arm_execute_sequence arm_move_cartesian_line
            arm_approach_object arm_pick_object arm_place_object
        """),
    },
    "metric_motion": {
        "rover_control": names(f"""
            {STOP} {LEASE} platform_get_gps platform_check_clearance
            robot_get_safe_distance platform_calibrate_motion robot_calibrate_motion
            robot_move_distance robot_rotate_angle robot_verify_movement robot_get_position
            platform_move_distance platform_rotate_degrees platform_navigate_to_location
            platform_approach_object platform_explore_area
        """),
    },
    "map_admin": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_mapping_status robot_mapping_start robot_mapping_stop
            robot_mapping_load robot_relocalize robot_mapping_backup robot_mapping_restore
            robot_mapping_merge robot_mapping_sessions robot_mapping_changes
            robot_compare_environment
        """),
    },
    "survey_reporting": {
        "rover_control": names(f"""
            {STOP} {LEASE} robot_find_frontiers robot_select_exploration_target
            robot_get_map_coverage robot_scan_surroundings robot_record_discovery
            robot_return_home robot_estimate_return_energy robot_get_exploration_status
            robot_find_object robot_remember_location robot_remember_object robot_get_state
        """),
    },
    "auxiliary": {
        "rover_control": names(f"""
            {STOP} {LEASE} platform_get_status platform_third_motor platform_set_third_speed
        """),
        "robot_power": names("""
            robot_get_battery_status robot_get_energy_usage robot_estimate_runtime
            robot_get_motion_health robot_get_power_status robot_get_fault_history
        """),
    },
    "rover_memory": {
        "rover_control": names("""
            memory_find_object memory_find_solution memory_get_history memory_import_discovery
            memory_nearby memory_search memory_search_failures memory_search_image memory_status
            memory_store_experience memory_store_mapped_observation memory_store_observation
            memory_sync robot_memory_recognize_place robot_memory_search robot_memory_stats
            robot_memory_store robot_memory_sync
        """),
    },
    "rover_learning": {
        "rover_control": names("""
            robot_compare_models robot_evaluate_performance robot_learn_from_failure
            robot_suggest_improvement robot_test_skill
        """),
    },
    "developer_review": {
        "robot_development": names("""
            robot_after_task robot_before_task robot_compare_models robot_discover_tasks
            robot_evaluate_task_cost robot_find_business_opportunity robot_get_experience_record
            robot_learn_from_failure robot_list_open_tasks robot_manage_budget robot_on_idle
            robot_prioritize_improvements robot_propose_upgrade robot_record_success
            robot_request_approval robot_retrieve_experience
        """),
    },
    "memory_mapped": {
        "robot_memory": names("""
            memory_import_discovery memory_nearby memory_store_mapped_observation memory_status
        """),
    },
})

# Special non-digger commissioning only; original human gate retained.
ROLES["non_digger_homing"] = {"rover_control": names(
    f"robot_stop arm_stop {LEASE} arm_get_status arm_initialize arm_home_joints"
)}

# Evidence-only profiles. Diagnostic agents do not own hardware or execute motion.
ROLES["systems_engineer"] = {
    "pi_supervisor": names("robot_self_check robot_where_am_i robot_diagnose"),
    "robot_power": names("robot_get_power_status robot_get_fault_history"),
    "pi_diagnostics": names("pi_probe agent_discover agent_call"),
}
ROLES["vision_evidence"] = {
    "rover_control": names("platform_capture_image platform_get_depth platform_describe_image"),
}
