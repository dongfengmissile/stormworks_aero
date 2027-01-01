//! Runtime-resolved `stormworks64.exe` RVAs and volatile offsets shared across all workspace crates.
//!
//! Resolves everything once at startup from RTTI vtables, a single-pass masked AOB batch scan,
//! and call-site / RIP-relative extraction. Individual missing symbols degrade only their own
//! feature instead of breaking the whole plugin.

use std::time::Instant;

use crate::resolve::{parse_sig, PeImage};

#[derive(Debug, Default)]
pub struct Resolved {
    pub resolve_ms: u64,
    pub total: usize,
    pub found: usize,
    pub missing: Vec<&'static str>,

    // Vtables & RTTI-resolved methods
    pub sim_state_vtable: Option<usize>,
    pub sim_render_slot7: Option<usize>,
    pub editor_update: Option<usize>,
    pub editor_mouse_button: Option<usize>,
    pub editor_event: Option<usize>,
    pub toolbar_vtable: Option<usize>,
    pub toolbar_init: Option<usize>,
    pub set_colours: Option<usize>,
    pub prop_panel: Option<usize>,
    pub surface_at: Option<usize>,
    pub force_emitter_editor_draw: Option<usize>,
    pub prop_tick: Option<usize>,
    pub jet_tick_slot: Option<usize>,
    pub jet_tick: Option<usize>,
    pub rudder_tick: Option<usize>,
    pub rocket_tick: Option<usize>,
    pub joint_panel: Option<usize>,
    pub multibody_create_constraint: Option<usize>,
    pub multibody_physics_tick: Option<usize>,
    pub rcs_tick: Option<usize>,
    pub wheel_tick: Option<usize>,
    pub connector_vtable: Option<usize>,
    pub lua_editor_draw: Option<usize>,

    // Core / flight / render / physics functions
    pub editor_render_scene: Option<usize>,
    pub force_emitter_draw: Option<usize>,
    pub draw_def_mesh0: Option<usize>,
    pub draw_def_mesh1: Option<usize>,
    pub draw_def_surfaces: Option<usize>,
    pub push_232: Option<usize>,
    pub push_shadow_a: Option<usize>,
    pub push_shadow_b: Option<usize>,
    pub dither_draw: Option<usize>,
    pub render_scene: Option<usize>,
    pub push_dither: Option<usize>,
    pub particle_emitter_create: Option<usize>,
    pub particle_emitter_update: Option<usize>,
    pub particle_emitter_handle_release: Option<usize>,
    pub explosion_push: Option<usize>,
    pub post_step_sync: Option<usize>,
    pub set_damping: Option<usize>,
    pub air_node_forces: Option<usize>,
    pub vehicle_repair_event: Option<usize>,
    pub body_fire_extinguish: Option<usize>,
    pub apply_force: Option<usize>,
    pub matrix_interp: Option<usize>,
    pub apply_force_threshold: Option<usize>,
    pub apply_force_clamped: Option<usize>,
    pub raycast_closest: Option<usize>,
    pub physics_queue_hinge_angular_limits: Option<usize>,
    pub water_height: Option<usize>,
    pub weather_sample: Option<usize>,
    pub gl_set_depth_test_mask: Option<usize>,
    pub chunk_draw: Option<usize>,
    pub solid_rocket_draw: Option<usize>,
    pub rudder_draw: Option<usize>,
    pub body_draw_dynamic: Option<usize>,
    pub body_draw_pipes: Option<usize>,
    pub lua_world_draw: Option<usize>,
    pub editor_rope_compat: Option<usize>,
    pub depth_chunk_draw_item: Option<usize>,
    pub net_client_connect: Option<usize>,
    pub queue_activate: Option<usize>,
    pub ui_root_draw: Option<usize>,

    // Markhooks
    pub body_ser_xml: Option<usize>,
    pub def_ref_ser: Option<usize>,
    pub create_by_class: Option<usize>,
    pub body_ser_bin: Option<usize>,
    pub factory: Option<usize>,
    pub clone_state: Option<usize>,
    pub ser_string_field: Option<usize>,
    pub attr_find: Option<usize>,
    pub undo_from_comp: Option<usize>,
    pub undo_copy: Option<usize>,
    pub undo_apply: Option<usize>,
    pub vehicle_ser: Option<usize>,
    pub player_spawn: Option<usize>,

    // Toolbar UI helpers
    pub op_new: Option<usize>,
    pub gstr_reserve: Option<usize>,
    pub make_toggle: Option<usize>,
    pub add_child: Option<usize>,
    pub separator: Option<usize>,
    pub capsule_tooltip: Option<usize>,
    pub set_tooltip_holder: Option<usize>,
    pub basic_tooltip: Option<usize>,
    pub set_tooltip_content: Option<usize>,
    pub set_tool_mode: Option<usize>,
    pub slide_shelf_ctor: Option<usize>,
    pub slide_shelf_init_bg: Option<usize>,
    pub rounded_rect_ctor: Option<usize>,
    pub rounded_rect_set_size: Option<usize>,
    pub make_action: Option<usize>,
    pub icon_find: Option<usize>,
    pub icon_add_region: Option<usize>,
    pub dialog_ctor: Option<usize>,
    pub group_select: Option<usize>,
    pub add_slider_row: Option<usize>,
    pub add_dropdown_row: Option<usize>,
    pub add_checkbox_row: Option<usize>,
    pub dropdown_add_option: Option<usize>,
    pub dropdown_select: Option<usize>,
    pub panel_reset: Option<usize>,
    pub panel_show: Option<usize>,
    pub ui_text_element_ctor: Option<usize>,
    pub category_name: Option<usize>,
    pub chooser_sort_layout: Option<usize>,
    pub chooser_cat_layout: Option<usize>,
    pub help_popup_add: Option<usize>,
    pub help_popup_set_shown: Option<usize>,

    // Watch / camera / input
    pub camera_step: Option<usize>,
    pub camera_status: Option<usize>,
    pub set_cursor_disabled: Option<usize>,
    pub camera_sync: Option<usize>,
    pub mouse_look_allowed: Option<usize>,
    pub build_frame: Option<usize>,

    // Pilot / g-force
    pub apply_seat_input: Option<usize>,
    pub detach_from_seat: Option<usize>,
    pub key_event: Option<usize>,
    pub player_health: Option<usize>,
    pub view_publish: Option<usize>,

    // Rotor / paint / pass-through
    pub finalize: Option<usize>,
    pub mesh_ctor: Option<usize>,
    pub mesh_load: Option<usize>,
    pub rebuild: Option<usize>,
    pub raycast: Option<usize>,
    pub voxels: Option<usize>,
    pub ring_grow: Option<usize>,
    pub place: Option<usize>,
    pub read_text: Option<usize>,
    pub networks: Option<usize>,
    pub find_port: Option<usize>,

    // Mechanisms audio
    pub sfx_bank_play: Option<usize>,
    // Shared mm_audio instance release for mechanisms and rotor loops.
    pub sound_handle_release: Option<usize>,

    // Rotor audio
    pub mm_audio_add_descriptor_b: Option<usize>,
    pub mm_audio_buffer_resize: Option<usize>,
    pub mm_audio_play_3d: Option<usize>,
    pub mm_audio_update_3d: Option<usize>,
    pub mm_audio_engine: Option<usize>,
    pub mm_audio_set_spatial_3d: Option<usize>,
    pub mm_audio_stop_3d: Option<usize>,
    pub sfx_emitter_3d_create: Option<usize>,
    pub sfx_emitter_3d_update: Option<usize>,

    // Component-mod Lua API (the `aero` table)
    pub component_lua_registrar: Option<usize>,
    pub lua_arg_slot: Option<usize>,
    pub lua_string_alloc: Option<usize>,
    pub lua_string_fill: Option<usize>,
    pub lua_register_table: Option<usize>,

    // Derived globals
    pub game_settings: Option<usize>,
    pub net_is_multiplayer: Option<usize>,
    pub net_is_authoritative: Option<usize>,

    // Derived volatile offsets on force_emitter
    pub off_prop_reverse: Option<usize>,
    pub off_prop_force_acc: Option<usize>,

    // Derived volatile offsets on solid_rocket (type 47)
    pub off_rocket_fin_angle: Option<usize>,
    pub off_rocket_fin_invert: Option<usize>,

    // Serialized component setting offsets
    pub off_wheel_size: Option<usize>,
    pub off_wheel_double: Option<usize>,
    pub off_joint_power: Option<usize>,
    pub off_joint_invert: Option<usize>,

    // Derived return addresses & mid-function sites
    pub prop_thrust_return: Option<usize>,
    pub prop_couple_returns: Vec<usize>,
    pub jet_nozzle_return: Option<usize>,
    pub jet_fan_return: Option<usize>,
    pub game_air_force_returns: Vec<usize>,
    pub threshold_thrust_returns: Vec<(usize, u8)>,
    pub clamped_thrust_returns: Vec<(usize, u8)>,
    /// Advanced wheel tick's suspension / ground-contact force calls (threshold and clamped wrappers).
    pub wheel_threshold_returns: Vec<usize>,
    pub wheel_clamped_returns: Vec<usize>,
    /// Pre-glass and post-glass `gl_set_depth_test_mask` calls in the scene renderer.
    pub fx_call_site: Option<usize>,
    pub fx_call_site_post: Option<usize>,
    pub pass_a: Option<(usize, usize, usize)>,
    pub pass_b: Option<(usize, usize, usize)>,
    pub pass_b_cmp: Option<usize>,
    pub ret_mesh0: Option<usize>,
    pub ret_paint: Option<usize>,
    pub blade_row_test: Option<usize>,
    pub pitch_row_test: Option<usize>,
}

/// Ordered masked AOB table scanned in a single pass over `.text`.
const AOB_SPECS: &[(&str, &str)] = &[
    ("particle_emitter_create", "48 89 5C 24 18 48 89 6C 24 20 48 89 54 24 10 56 57 41 56 48 83 EC 30 49 63 F0 4C 8B F2 48 8B F9"),
    ("particle_emitter_update", "48 8B C4 48 89 58 18 4C 89 48 20 55 56 57 41 54 41 55 41 56 41 57 48 81 EC E0 00 00 00 0F 29 70"),
    ("particle_release_call", "48 8D 8F 70 04 00 00 E8 ?? ?? ?? ?? 48 8B 87 70 04 00 00 48 85 C0 74 0E 48 8B 00 48 85 C0 74 06 83 78 48 00 75 29"),
    ("explosion_push", "40 57 48 83 EC 40 80 3D ?? ?? ?? ?? 00 48 8B FA 0F 29 74 24 30 0F 28 F3 0F 29 7C 24 20 0F 28 FA"),
    ("add_checkbox_row", "48 89 5C 24 10 48 89 6C 24 18 56 57 41 56 48 83 EC 40 49 8B F1 49 8B D8 48 8B EA 4C 8B F1 B9 90 00 00 00 E8 ?? ?? ?? ?? 48 8B F8 48 89 44 24 60 48 8D 44 24 28 48 89 44 24 20"),
    ("add_child", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 20 48 8B F1 49 8B F8 8B 49 40 48 8B EA 44 8B 4E 38 41 3B C9 75 ?? 43 8D 14 09 B8 20 00 00 00 3B D0 48 8D 4E 30 0F 42 D0 E8 ?? ?? ?? ?? 8B 4E 40 44 8B 4E 38 8B 46 3C FF C1 FF C8 89 4E 40 03 C1 33 D2 41 F7 F1 48 8B 46 30 48 8B CF 48 89 3C D0 48 8B D5 48 8B 07 FF 50 08 48 8B 07"),
    ("add_dropdown_row", "48 89 5C 24 10 48 89 6C 24 18 56 57 41 56 48 83 EC 40 49 8B F1 49 8B D8 48 8B EA 4C 8B F1 B9 A0 00 00 00 E8 ?? ?? ?? ?? 48 8B F8 48 89 44 24 60 48 8D 44 24 28 48 89 44 24 20 33 C0 48 89 44 24 28 89 44 24 34 8B 53 08 89 54 24 30 FF C2 48 8D 4C 24 28 E8 ?? ?? ?? ?? 44 8B 44 24 30 49 FF C0 48 8B 13 48 8B 4C 24 28 E8 ?? ?? ?? ?? 90 4C 8B C6 48 8D 54 24 28 48 8B CF E8 ?? ?? ?? ?? 48 8B D8 49 8B 4E 28 4C 8B 09 4C 8B C0 48 8B D5 41 FF 11 41 8B 4E 18 45 8B 46 10 41 3B C8 75 ?? 43 8D 14 00 B8 20 00 00 00 3B D0 0F 42 D0 49 8D 4E 08 E8 ?? ?? ?? ?? 41 8B 4E 18 45 8B 46 10 FF C1 41 89 4E 18 41 8B 46 14 FF C8 03 C1 33 D2 41 F7 F0 49 8B 46 08 48 89 1C D0"),
    ("add_slider_row", "48 89 5C 24 10 4C 89 4C 24 20 55 56 57 41 56 41 57 48 83 EC 70 4D 8B F1 49 8B D8 48 8B F2 48 8B E9 B9 B0 00 00 00 E8 ?? ?? ?? ?? 48 8B F8 48 89 84 24 A0 00 00 00 48 8D 44 24 50 48 89 44 24 40 45 33 FF 4C 89 7C 24 50 44 89 7C 24 5C 41 8B 56 08 89 54 24 58 FF C2 48 8D 4C 24 50 E8 ?? ?? ?? ?? 44 8B 44 24 58 49 FF C0 49 8B 16 48 8B 4C 24 50 E8 ?? ?? ?? ?? 90 48 8D 44 24 60 48 89 44 24 48 4C 89 7C 24 60 44 89 7C 24 6C 8B 53 08 89 54 24 68 FF C2 48 8D 4C 24 60 E8 ?? ?? ?? ?? 44 8B 44 24 68 49 FF C0 48 8B 13 48 8B 4C 24 60 E8 ?? ?? ?? ?? 90 F3 0F 10 84 24 D0 00 00 00 F3 0F 11 44 24 38 F3 0F 10 8C 24 C8 00 00 00 F3 0F 11 4C 24 30 F3 0F 10 84 24 C0 00 00 00"),
    ("air_node_forces", "48 8B C4 55 41 56 41 57 48 81 EC 00 01 00 00 80 B9 9C 00 00 00 00"),
    ("apply_force", "48 83 EC 48 F2 0F 10 4A 08 F2 0F 10 5A 10 F2 0F 10 A1 F0 03 00 00"),
    ("apply_force_clamped", "48 89 5C 24 10 48 89 74 24 18 57 48 83 EC 60 0F 29 74 24 50"),
    ("apply_force_threshold", "48 89 5C 24 10 48 89 6C 24 18 48 89 74 24 20 57 48 83 EC 60 0F 29 74 24 50"),
    ("apply_seat_input", "48 85 D2 0F 84 ?? ?? ?? ?? 4C 8B DC 49 89 5B 18 57 48 81 EC D0 00 00 00"),
    ("attr_find", "48 83 EC 08 4C 8B DA 48 85 D2 0F 84 ?? ?? ?? ?? 80 3A 00 4C 8B D2 74 ?? 0F 1F 84 00 00 00 00 00 49 FF C2 41 80 3A 00 75 ?? 48 8B 51 40"),
    ("basic_tooltip", "4C 89 44 24 18 48 89 54 24 10 48 89 4C 24 08 53 55 56 57 41 56 48 83 EC 30 49 8B F0 4C 8B F2 48 8B F9 C7 44 24 78 00 00 00 00 48 8D 05 ?? ?? ?? ?? 48 89 01 33 ED 48 89 69 08 F3 0F 11 59 10"),
    ("body_draw_dynamic", "48 8B C4 55 53 56 41 54 41 55 41 56 41 57 48 8D A8 48 FE FF FF 48 81 EC 80 02 00 00"),
    ("body_fire_extinguish", "44 89 44 24 18 48 89 54 24 10 48 89 4C 24 08 55 53 56 57 41 54 41 55 41"),
    ("body_ser_bin", "4C 89 4C 24 20 48 89 54 24 10 48 89 4C 24 08 55 53 56 57 41 54 41 55 41 56 41 57 48 8B EC"),
    ("body_ser_xml", "48 89 5C 24 20 4C 89 44 24 18 48 89 54 24 10 48 89 4C 24 08 55 56 57 41 54 41 55 41 56 41 57 48 8B EC 48 81 EC 80 00 00 00"),
    ("build_frame", "48 8B C4 48 89 58 10 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 18 FB FF FF 48 81 EC B0 05 00 00 0F 29 70 B8 0F 29 78 A8 44 0F 29 40 98 44 0F 29 48 88 44 0F 29 90 78 FF FF FF 44 0F 29 98 68 FF FF FF 44 0F 29 A0 58 FF FF FF 44 0F 29 A8 48 FF FF FF 44 0F 29 B0 38 FF FF FF 44 0F 29 B8 28 FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 00 04 00 00 4C 89 4D A8"),
    ("camera_status", "48 8B C4 48 89 58 18 48 89 70 20 55 57 41 56 48 8D 68 A1 48 81 EC C0 00 00 00"),
    ("camera_step", "48 8B C4 F3 0F 11 50 18 53 57 41 56 48 81 EC E0 00 00 00"),
    ("camera_sync", "4C 8B DC 55 56 57 41 54 49 8D 6B A1 48 81 EC C8 00 00 00"),
    ("capsule_tooltip", "48 89 4C 24 08 48 83 EC 18 0F 28 E3 48 8B D1 C7 44 24 28 00 00 00 00"),
    ("category_name", "48 89 4C 24 08 53 48 83 EC 30 48 8B D9 45 33 C0 44 89 44 24 20 83 FA 0F 0F 87 ?? ?? 00 00 48 63"),
    ("chooser_cat_layout", "48 8B C4 48 89 58 10 44 88 40 18 55 56 57 41 54 41 55 41 56 41 57 48 8D 68 A1 48 81 EC A0 00 00"),
    ("chooser_sort_layout", "48 89 5C 24 10 48 89 74 24 18 48 89 7C 24 20 55 48 8B EC 48 83 EC 70 41 0F B6 F8 48 8B F2 48 8B"),
    ("component_lua_registrar", "48 89 5C 24 10 48 89 74 24 18 55 57 41 56 48 8D AC 24 50 FC FF FF 48 81 EC B0 04 00 00 48 8B 05"),
    ("chunk_draw", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 40 48 8B 41 40"),
    ("chunk_pass_a_fn", "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D A8 48 FE FF FF 48 81 EC 78 02 00 00 0F 29 70 A8 0F 29 78 98 44 0F 29 40 88 44 0F 29 88 78 FF FF FF 44 0F 29 90 68 FF FF FF"),
    ("chunk_pass_b_fn", "48 8B C4 48 89 58 20 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 F8 FE FF FF 48 81 EC D0 01 00 00 0F 29 70 B8 0F 29 78 A8 44 0F 29 40 98"),
    ("clone_state", "48 89 5C 24 10 48 89 6C 24 18 56 57 41 56 48 83 EC 30 F2 0F 10 41 18"),
    ("create_by_class", "48 89 5C 24 10 48 89 4C 24 08 55 48 8B EC 48 83 EC 20"),
    ("def_ref_ser", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 40 49 8B E9 49 8B D8 48 8B F1 41 80 78 24 00"),
    ("depth_chunk_draw_item", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 30 48 8B 41 20 41 8B F9 4C 8B 4C 24 60 48 8B F2 41 8B E8 48 8B D9 45 33 C0 8B 48 08 41 8D 50 01 FF 15 ?? ?? ?? ?? 8B 56 60 B9 92 88 00 00 FF 15 ?? ?? ?? ?? 8B 56 64 B9 93 88 00 00 FF 15 ?? ?? ?? ??"),
    ("detach_from_seat", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 41 54 41 55 41 56 41 57 48 83 EC 30 45 8B D9"),
    ("dialog_ctor", "48 89 5C 24 18 48 89 4C 24 08 55 56 57 41 56 41 57 48 83 EC 20 41 0F B6 E9"),
    ("dither_draw", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 30 48 8B 41 40 41 8B F9 4C 8B 4C 24 60 48 8B F2 41 8B E8 48 8B D9 45 33 C0 8B 48 08 41 8D 50 01 FF 15 ?? ?? ?? ??"),
    ("draw_def_mesh0", "40 55 53 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 08 FF FF FF 48 81 EC F8 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 E0 00 00 00 F3 0F 10 81 B0 07 00 00 4D 8B E8 F3 0F 10 89 B4 07 00 00 4C 8D 44 24 60 48 8B 01 4C 8B E1 44 0F B6 B9 F0 07 00 00 48 05 E0 04 00 00"),
    ("draw_def_mesh1", "40 55 53 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 08 FF FF FF 48 81 EC F8 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 E0 00 00 00 F3 0F 10 81 B0 07 00 00 4D 8B E8 F3 0F 10 89 B4 07 00 00 4C 8D 44 24 60 48 8B 01 4C 8B E1 44 0F B6 B9 F0 07 00 00 48 05 80 05 00 00"),
    ("draw_def_surfaces", "4C 8B DC 55 41 54 41 57 48 81 EC B0 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 84 24 80 01 00 00 4C 89 4C 24 28 B8 48 00 00 00"),
    ("dropdown_add_option", "48 89 5C 24 10 4C 89 4C 24 20 55 56 57 41 54 41 55 41 56 41 57 48 81 EC 90 00 00 00 0F 29 B4 24 80 00 00 00 4D 8B F1 45 8B E0"),
    ("dropdown_select", "48 89 5C 24 18 55 8B 59 70 45 33 DB 8B EA 4C 8B C9 45 8B C3"),
    ("editor_render_scene", "48 89 5C 24 18 55 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 D0 E6 FF FF"),
    ("factory", "48 89 5C 24 10 55 56 57 41 56 41 57 48 8B EC 48 83 EC 20"),
    ("finalize", "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D 68 B1 48 81 EC A8 00 00 00"),
    ("find_port", "44 89 44 24 18 55 56 57 48 83 EC 30 41 8D 41 FE 41 8B F9"),
    ("force_emitter_draw", "40 55 53 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 08 F9 FF FF"),
    ("fx_call_fn", "41 80 BC 24 D9 00 00 00 00 74 ?? BA 06 00 00 00 49 8B CE"),
    ("fx_call_site", "B2 01 49 8B CE E8 ?? ?? ?? ?? 45 33 C0 B2 01 49 8B CE E8 ?? ?? ?? ?? B2 01 49 8B CE E8 ?? ?? ?? ?? BA 01 00 00 00 49 8B CE E8"),
    ("game_settings_ctor", "40 53 48 83 EC 20 48 8D 1D ?? ?? ?? ?? 48 89 5C 24 38"),
    ("gl_set_depth_test_mask", "40 53 48 83 EC 20 41 0F B6 D8 B9 71 0B 00 00 84 D2 74 ??"),
    ("group_select", "48 89 5C 24 20 41 56 48 83 EC 20 48 89 6C 24 30 4D 8B F0"),
    ("gstr_reserve", "48 89 5C 24 18 56 48 83 EC 20 BB 20 00 00 00 48 8B F1"),
    ("help_popup_add", "48 89 5C 24 10 48 89 6C 24 20 4C 89 44 24 18 56 57 41 54 41 56 41 57 48 83 EC 60 4D 8B F0 48 8B"),
    ("help_popup_set_shown", "48 83 EC 28 4D 8B D0 4D 85 C0 0F 84 83 00 00 00 41 0F B6 80 E8 00 00 00 45 84 C9 74 11 84 C0 75"),
    ("icon_add_region", "48 89 5C 24 18 48 89 54 24 10 55 56 57 41 56 41 57 48 83 EC 20 45 8B F1 41 8B E8"),
    ("icon_find", "48 89 5C 24 08 48 89 6C 24 18 48 89 74 24 20 48 89 54 24 10 57 41 54 41 55 41 56 41 57 48 83 EC 20 48 8B FA 33 DB 8B A9 70 01 00 00"),
    ("key_event", "48 8B C4 4C 89 48 20 4C 89 40 18 48 89 50 10 55 53 56 57 41 54 41 55 41 56 41 57 48 8D 6C 24 98"),
    ("lua_arg_slot", "4C 8B 49 20 4C 8B C1 85 D2 7E 18 48 63 C2 48 C1 E0 04 49 03 01 48 3B 41 10 72 07 48 8D 05 ?? ?? ?? ?? C3 B9 D8 B9 F0 FF"),
    ("lua_world_draw", "48 89 5C 24 10 48 89 7C 24 18 55 41 56 41 57 48 8B EC 48 83 EC 50 48 8B D9 48 89 91 40 03 00 00"),
    ("editor_rope_compat", "48 89 6C 24 18 48 89 74 24 20 57 41 54 41 55 41 56 41 57 48 83 EC 20 4C 8B F2 4C 8B F9 48 85 C9"),
    ("make_action", "48 89 5C 24 08 48 89 74 24 10 57 48 81 EC 80 00 00 00 0F 29 74 24 70 0F 29 7C 24 60"),
    ("make_toggle", "48 8B C4 48 89 58 08 48 89 68 10 48 89 70 18 57 48 81 EC 90 00 00 00 0F 29 70 E8 0F 29 78 D8"),
    ("matrix_interp", "4C 8B DC 53 56 57 48 81 EC F0 00 00 00 41 0F 29 73 D8"),
    ("mesh_ctor", "48 89 4C 24 08 53 56 57 41 56 48 83 EC 28 48 8B F1 C6 01 00"),
    ("mesh_load", "48 89 5C 24 10 55 56 57 41 54 41 55 41 56 41 57 48 8B EC 48 81 EC 80 00 00 00 4D 8B E8"),
    ("mouse_look_allowed", "0F B6 91 80 3C 00 00 84 D2 74 ?? 80 B9 08 1B 00 00 00"),
    ("networks", "48 89 5C 24 18 55 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 40 FF FF FF 48 81 EC C0 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 B8 00 00 00 48 89 54 24 40"),
    ("net_client_connect", "48 89 5C 24 18 55 56 57 48 83 EC 20 48 8B DA 48 8B F9"),
    ("net_flags_fn", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 48 89 7C 24 20 41 56 48 83 EC 60 49 8B F1"),
    ("op_new", "40 53 48 83 EC 20 48 8B D9 EB ?? 48 8B CB E8 ?? ?? ?? ??"),
    ("panel_reset", "48 89 5C 24 08 57 48 83 EC 20 48 8B D9 33 FF 48 89 39"),
    ("panel_show", "48 8B 41 20 84 D2 74 ?? 80 78 60 00 74 ?? F3 0F 10 40 10"),
    ("place", "48 89 5C 24 10 48 89 6C 24 18 48 89 74 24 20 57 48 83 EC 50 49 8B E8"),
    ("player_health", "48 8B C4 48 89 58 10 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 98 FE FF FF 48 81 EC 30 02 00 00 0F 29 70 B8 0F 29 78 A8 44 0F 29 40 98 44 0F 29 48 88 44 0F 29 90 78 FF FF FF 44 0F 29 98 68 FF FF FF 44 0F 29 A0 58 FF FF FF 44 0F 29 A8 48 FF FF FF 44 0F 29 B0 38 FF FF FF 44 0F 29 B8 28 FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 80 00 00 00 49 8B D9"),
    ("player_spawn", "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D A8 18 FF FF FF"),
    ("post_step_sync", "48 89 5C 24 18 56 48 83 EC 20 48 8D 51 48 48 89 7C 24 38"),
    ("push_232", "48 89 5C 24 10 48 89 74 24 18 48 89 7C 24 20 55 41 54 41 55 41 56 41 57 48 8D 6C 24 F9 48 81 EC F0 00 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 F7 4C 8B 75 67 48 8D B9 B0 01 00 00"),
    ("push_dither", "48 89 5C 24 10 48 89 74 24 18 48 89 7C 24 20 55 41 56 41 57 48 8D 6C 24 F9"),
    ("push_shadow_a", "48 89 5C 24 10 48 89 74 24 18 48 89 7C 24 20 55 41 54 41 55 41 56 41 57 48 8D 6C 24 F1"),
    ("push_shadow_b", "48 89 5C 24 10 48 89 74 24 18 48 89 7C 24 20 55 41 54 41 55 41 56 41 57 48 8D 6C 24 E9 48 81 EC F0 00 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 07 4C 8B 75 77 48 8D B9 60 03 00 00"),
    ("queue_activate", "48 89 5C 24 10 48 89 74 24 18 57 48 83 EC 20 48 8B DA 48 8D 79 30 B9 18 00 00 00"),
    ("raycast", "48 8B C4 48 89 58 08 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 18 FF FF FF"),
    ("raycast_closest", "48 8B C4 48 89 58 10 55 56 57 48 8D 68 A8 48 81 EC 40 01 00 00"),
    ("read_text", "4C 8B DC 49 89 5B 08 49 89 6B 10 4D 89 43 18 56 57 41 56"),
    ("rebuild", "48 89 5C 24 10 48 89 74 24 18 55 57 41 54 41 56 41 57 48 8B EC 48 83 EC 60 33 C0"),
    ("render_scene", "40 55 53 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 18 D6 FF FF"),
    ("ring_grow", "40 56 57 48 83 EC 28 48 8B F9 8B F2 3B 51 08 0F 84 ?? ?? ?? ?? 48 89 6C 24 48 85 D2 0F 84 ?? ?? ?? ?? 48 89 5C 24 40 BA 10 00 00 00 48 8D 1C F6 48 C1 E3 03"),
    ("rounded_rect_ctor", "4C 8B DC 49 89 5B 18 49 89 4B 08 55 56 57 48 83 EC 30 48 8B F9 C7 44 24 58 00 00 00 00 48 8D 05 ?? ?? ?? ?? 48 89 01 F3 0F 11 49 08 F3 0F 11 51 0C F3 0F 11 59 10 F3 0F 10 4C 24 70 F3 0F 11 49 14 8B 44 24 78 89 41 18 66 C7 41 1C 01 00 C6 41 1E 00 33 ED 48 89 69 20 C7 41 28 00 00 80 3F 48 8D 05 ?? ?? ?? ?? 48 89 01 48 8D 41 30 49 89 43 D8 48 89 28 48 89 68 08 89 68 10 66 89 69 48 8B 44 24 58 89 41 4A 40 0F B6 C5 B9 01 00 00 00 0F 57 C0 0F 2F C3 0F 47 C1 88 47 48 0F B6 47 49 0F 2F C1 0F 47 C1 88 47 49 48 8D 05 ?? ?? ?? ?? 48 89 07 48 89 6F 50 48 8D 05 ?? ?? ?? ?? 48 89 07 48 8D 47 58"),
    ("rounded_rect_set_size", "48 83 EC 28 F3 0F 10 61 10 4C 8B D2 0F 2E E2 4C 8B C9"),
    ("rudder_draw", "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D A8 A8 FD FF FF 48 81 EC 18 03 00 00 0F 29 70 A8 0F 29 78 98 44 0F 29 40 88 44 0F 29 88 78 FF FF FF 44 0F 29 90 68 FF FF FF 44 0F 29 98 58 FF FF FF 48 8B 05 ?? ?? ?? ??"),
    ("separator", "40 53 56 57 48 83 EC 40 0F 29 74 24 30 0F 28 F2 48 8B FA"),
    ("ser_string_field", "48 89 5C 24 10 48 89 6C 24 18 48 89 7C 24 20 41 56 48 83 EC 30 8B 41 20"),
    ("set_cursor_disabled", "48 89 5C 24 08 57 48 83 EC 20 83 3D ?? ?? ?? ?? 00 48 8B 99 80 07 00 00"),
    ("set_damping", "48 89 5C 24 08 48 89 74 24 18 57 48 83 EC 20 48 8B FA"),
    ("set_tooltip_content", "48 89 5C 24 08 48 89 74 24 10 57 48 83 EC 20 48 8B FA 48 8B F1"),
    ("set_tooltip_holder", "48 89 5C 24 08 48 89 74 24 10 57 48 83 EC 20 48 8B D9 49 8B F0 48 8B 89 88 00 00 00"),
    ("set_tool_mode", "48 89 5C 24 10 55 56 57 41 54 41 55 41 56 41 57 48 8D 6C 24 D9 48 81 EC E0 00 00 00 48 63 FA"),
    ("sfx_bank_play", "48 89 54 24 10 53 48 83 EC 50 48 8B DA 33 D2 89 54 24 40"),
    ("slide_shelf_ctor", "48 89 4C 24 08 48 83 EC 18 C7 44 24 28 00 00 00 00 48 8D 05 ?? ?? ?? ?? 48 89 01 F3 0F 11 49 08 F3 0F 11 51 0C F3 0F 11 59 10 F3 0F 10 4C 24 40 F3 0F 11 49 14 8B 44 24 48 89 41 18 66 C7 41 1C 01 00 C6 41 1E 00 45 33 C0 4C 89 41 20 C7 41 28 00 00 80 3F 48 8D 05 ?? ?? ?? ?? 48 89 01 48 8D 41 30 48 89 04 24 4C 89 00 4C 89 40 08 44 89 40 10 66 44 89 41 48 8B 44 24 28 89 41 4A 41 0F B6 C0 BA 01 00 00 00 0F 57 C0 0F 2F C3 0F 47 C2 88 41 48 0F B6 41 49 0F 2F C1 0F 47 C2 88 41 49 48 8D 05 ?? ?? ?? ?? 48 89 01 4C 89 41 50 48 8D 05 ?? ?? ?? ?? 48 89 01 48 C7 41 60 00 00 80 3F"),
    ("slide_shelf_init_bg", "40 53 56 57 48 83 EC 30 48 8B F2 48 8B F9 B9 60 00 00 00 E8 ?? ?? ?? ?? 48 8B D8 48 89 44 24 68 C7 44 24 60 16 16 14 EB"),
    ("solid_rocket_draw", "4C 8B DC 55 53 41 55 49 8D AB 48 FB FF FF 48 81 EC A0 05 00 00"),
    ("sound_handle_release", "48 89 4C 24 08 53 48 83 EC 20 48 8B D9 48 89 4C 24 38 48 8B 01"),
    ("mm_audio_add_descriptor_b", "48 89 5C 24 08 48 89 6C 24 10 56 57 41 54 41 56 41 57 48 83 EC 40 4C 8B FA"),
    ("mm_audio_buffer_resize", "48 89 5C 24 20 56 48 83 EC 20 48 8B D9 8B F2 39 51 08"),
    ("mm_audio_play_3d", "48 89 4C 24 08 55 53 56 57 41 54 41 56 41 57 48 8B EC 48 83 EC 30"),
    ("mm_audio_update_3d", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 48 89 7C 24 20 41 56 48 83 EC 50 0F 29 74 24 40 0F 28 F3"),
    ("mm_audio_set_spatial_3d", "48 89 5C 24 08 48 89 74 24 10 48 89 7C 24 18 41 56 48 83 EC 70 0F 29 74 24 60"),
    ("mm_audio_stop_3d", "48 89 5C 24 08 48 89 74 24 18 57 48 83 EC 40 48 8B F1 E8 D9 C1 FF FF"),
    ("sfx_emitter_3d_create", "48 8B C4 48 89 58 20 48 89 50 10 48 89 48 08 55"),
    ("sfx_emitter_3d_update", "48 89 5C 24 08 57 48 83 EC 70 0F 29 74 24 60 0F 57 C0"),
    ("ui_root_draw", "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 57 48 83 EC 50 F3 0F 10 8A ?? ?? 00 00 48 8B EA 0F"),
    ("ui_text_element_ctor_call", "F3 0F 10 5F 10 C6 44 24 58 01 F3 0F 10 05 ?? ?? ?? ?? F3 0F 11 44 24 50 F3 0F 11 74 24 48"),
    ("undo_apply", "48 89 5C 24 08 48 89 74 24 10 48 89 7C 24 18 55 41 54 41 55 41 56 41 57 48 8D 6C 24 F0"),
    ("undo_copy", "48 89 5C 24 18 48 89 4C 24 08 55 56 57 41 54 41 55 41 56 41 57 48 83 EC 30 48 8B FA"),
    ("undo_from_comp", "48 89 5C 24 18 48 89 4C 24 08 55 56 57 41 54 41 55 41 56 41 57 48 83 EC 50 49 8B E8"),
    ("vehicle_repair_event", "4C 89 44 24 18 48 89 4C 24 08 53 41 54 48 81 EC 98 00 00 00 48 8B 19 45"),
    ("vehicle_ser", "48 89 5C 24 08 48 89 6C 24 18 48 89 74 24 20 57 41 54 41 55 41 56 41 57 48 83 EC 40 4D 8B E9"),
    ("view_publish", "40 53 55 56 57 41 56 48 83 EC 20 48 8B EA 48 8B F1 48 8B 19"),
    ("voxels", "48 8B C4 48 89 58 10 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 98 FD FF FF 48 81 EC 30 03 00 00 0F 29 70 B8 0F 29 78 A8 44 0F 29 40 98 44 0F 29 48 88 44 0F 29 90 78 FF FF FF 44 0F 29 98 68 FF FF FF 44 0F 29 A0 58 FF FF FF 44 0F 29 A8 48 FF FF FF 44 0F 29 B0 38 FF FF FF 44 0F 29 B8 28 FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 80 01 00 00 49 8B F0"),
    ("water_height", "4C 8B DC 48 83 EC 68 0F 57 C0 49 8D 43 18 4C 8B C2 F3 41 0F 11 43 18"),
    ("weather_sample", "48 8B C4 53 56 57 41 56 48 81 EC D8 00 00 00 F2 41 0F 10 00"),
];

/// Resolves every game address and volatile offset from `pe` (live module or raw file).
pub fn resolve_all(pe: &PeImage) -> Resolved {
    let t0 = Instant::now();
    let mut r = Resolved::default();
    let mut record = |name: &'static str, v: Option<usize>| -> Option<usize> {
        r.total += 1;
        if v.is_some() {
            r.found += 1;
        } else {
            r.missing.push(name);
        }
        v
    };

    // 1. RTTI vtables and virtual methods
    let vt_sim = pe.find_vtable(b".?AUc_game_state_simulation@@", 0);
    r.sim_state_vtable = record("sim_state_vtable", vt_sim);
    r.sim_render_slot7 = record("sim_render_slot7", vt_sim.and_then(|v| pe.vtable_slot(v, 7)));

    let vt_ed = pe.find_vtable(b".?AUc_game_state_vehicle_editor@@", 0);
    r.editor_update = record("editor_update", vt_ed.and_then(|v| pe.vtable_slot(v, 6)));
    r.editor_mouse_button = record("editor_mouse_button", vt_ed.and_then(|v| pe.vtable_slot(v, 12)));
    r.editor_event = record("editor_event", vt_ed.and_then(|v| pe.vtable_slot(v, 20)));

    let vt_tb = pe.find_vtable(b".?AUc_ui_vehicle_editor_top_toolbar@@", 0);
    r.toolbar_vtable = record("toolbar_vtable", vt_tb);
    r.toolbar_init = record("toolbar_init", vt_tb.and_then(|v| pe.vtable_slot(v, 1)));

    let vt_fe = pe.find_vtable(b".?AUc_scene_vehicle_component_force_emitter@@", 0);
    r.set_colours = record("set_colours", vt_fe.and_then(|v| pe.vtable_slot(v, 2)));
    r.prop_panel = record("prop_panel", vt_fe.and_then(|v| pe.vtable_slot(v, 67)));
    r.surface_at = record("surface_at", vt_fe.and_then(|v| pe.vtable_slot(v, 77)));
    r.force_emitter_editor_draw = record("force_emitter_editor_draw", vt_fe.and_then(|v| pe.vtable_slot(v, 87)));
    r.prop_tick = record("prop_tick", vt_fe.and_then(|v| pe.vtable_slot(v, 106)));

    let vt_jet = pe.find_vtable(b".?AUc_scene_vehicle_component_jet_engine@@", 0);
    r.jet_tick_slot = record("jet_tick_slot", vt_jet.map(|v| v + 105 * 8));
    r.jet_tick = record("jet_tick", vt_jet.and_then(|v| pe.vtable_slot(v, 105)));

    let vt_rud = pe.find_vtable(b".?AUc_scene_vehicle_component_rudder@@", 0);
    r.rudder_tick = record("rudder_tick", vt_rud.and_then(|v| pe.vtable_slot(v, 105)));

    let vt_roc = pe.find_vtable(b".?AUc_scene_vehicle_component_solid_rocket@@", 0);
    r.rocket_tick = record("rocket_tick", vt_roc.and_then(|v| pe.vtable_slot(v, 105)));

    let vt_mb = pe.find_vtable(b".?AUc_scene_vehicle_component_multibody@@", 0);
    r.joint_panel = record("joint_panel", vt_mb.and_then(|v| pe.vtable_slot(v, 67)));
    r.multibody_create_constraint = record("multibody_create_constraint", vt_mb.and_then(|v| pe.vtable_slot(v, 93)));
    r.multibody_physics_tick = record("multibody_physics_tick", vt_mb.and_then(|v| pe.vtable_slot(v, 106)));

    let vt_wat = pe.find_vtable(b".?AUc_scene_vehicle_component_water@@", 0);
    r.rcs_tick = record("rcs_tick", vt_wat.and_then(|v| pe.vtable_slot(v, 105)));

    let vt_wheel = pe.find_vtable(b".?AUc_scene_vehicle_component_wheel_advanced@@", 0);
    r.wheel_tick = record("wheel_tick", vt_wheel.and_then(|v| pe.vtable_slot(v, 105)));
    r.connector_vtable = record("connector_vtable", pe.find_vtable(b".?AUc_scene_vehicle_component_connector@@", 0));
    let vt_lua = pe.find_vtable(b".?AUc_scene_vehicle_component_lua@@", 0);
    r.lua_editor_draw = record("lua_editor_draw", vt_lua.and_then(|v| pe.vtable_slot(v, 87)));
    // The screen Lua initializer registers its tables with the same string and table helpers.
    let lua_screen_init = pe.find_vtable(b".?AUc_microprocessor_lua_script@@", 0).and_then(|v| pe.vtable_slot(v, 3));

    // 2. Single-pass masked AOB batch scan across `.text`
    let parsed: Vec<Vec<Option<u8>>> = AOB_SPECS.iter().map(|(_, s)| parse_sig(s)).collect();
    let hits = pe.find_batch(&parsed);
    let idx_of = |name: &str| AOB_SPECS.iter().position(|(n, _)| *n == name).unwrap();
    let uniq = |name: &'static str, record: &mut dyn FnMut(&'static str, Option<usize>) -> Option<usize>| -> Option<usize> {
        let h = &hits[idx_of(name)];
        let v = (h.len() == 1).then(|| h[0]);
        record(name, v)
    };

    r.add_child = uniq("add_child", &mut record);
    // Disambiguate `add_dropdown_row` & `add_slider_row` by being called from `prop_panel`.
    let called_by_prop = |cands: &[usize]| -> Option<usize> {
        let pp = r.prop_panel?;
        let matched: Vec<usize> = cands.iter().copied().filter(|&t| !pe.find_calls_to(pp, 0x1400, t).is_empty()).collect();
        (matched.len() == 1).then(|| matched[0])
    };
    r.add_dropdown_row = record("add_dropdown_row", called_by_prop(&hits[idx_of("add_dropdown_row")]));
    r.add_slider_row = record("add_slider_row", called_by_prop(&hits[idx_of("add_slider_row")]));
    // Several rows share the checkbox row's prologue: the advanced wheel panel's (double wheel) is it.
    let checkbox = &hits[idx_of("add_checkbox_row")];
    let checkbox = if checkbox.len() == 1 {
        Some(checkbox[0])
    } else {
        let wp = vt_wheel.and_then(|v| pe.vtable_slot(v, 67));
        let matched: Vec<usize> = checkbox.iter().copied().filter(|&t| wp.is_some_and(|wp| !pe.find_calls_to(wp, 0x900, t).is_empty())).collect();
        (matched.len() == 1).then(|| matched[0])
    };
    r.add_checkbox_row = record("add_checkbox_row", checkbox);

    r.air_node_forces = uniq("air_node_forces", &mut record);
    r.apply_force = uniq("apply_force", &mut record);
    r.apply_force_clamped = uniq("apply_force_clamped", &mut record);
    r.apply_force_threshold = uniq("apply_force_threshold", &mut record);
    r.apply_seat_input = uniq("apply_seat_input", &mut record);
    r.attr_find = uniq("attr_find", &mut record);
    r.basic_tooltip = uniq("basic_tooltip", &mut record);
    r.body_draw_dynamic = uniq("body_draw_dynamic", &mut record);
    // The ropes/pipes/decals helper is the first call `body_draw_dynamic` makes.
    r.body_draw_pipes = record("body_draw_pipes", r.body_draw_dynamic.and_then(|f| pe.find_calls(f, 0x80).into_iter().next().map(|(_, target)| target)));
    r.body_fire_extinguish = uniq("body_fire_extinguish", &mut record);
    r.body_ser_bin = uniq("body_ser_bin", &mut record);
    r.body_ser_xml = uniq("body_ser_xml", &mut record);
    r.build_frame = uniq("build_frame", &mut record);
    r.camera_status = uniq("camera_status", &mut record);
    r.camera_step = uniq("camera_step", &mut record);
    r.camera_sync = uniq("camera_sync", &mut record);
    r.capsule_tooltip = uniq("capsule_tooltip", &mut record);
    r.chunk_draw = uniq("chunk_draw", &mut record);
    r.component_lua_registrar = uniq("component_lua_registrar", &mut record);
    let chunk_pass_a_fn = uniq("chunk_pass_a_fn", &mut record);
    let chunk_pass_b_fn = uniq("chunk_pass_b_fn", &mut record);
    r.clone_state = uniq("clone_state", &mut record);
    r.create_by_class = uniq("create_by_class", &mut record);
    r.def_ref_ser = uniq("def_ref_ser", &mut record);
    r.depth_chunk_draw_item = uniq("depth_chunk_draw_item", &mut record);
    r.detach_from_seat = uniq("detach_from_seat", &mut record);
    r.dialog_ctor = uniq("dialog_ctor", &mut record);

    // Disambiguate `dither_draw` by its opacity stack-arg load `movss xmm1, [rsp+0xa8]`.
    let dither_opacity = parse_sig("F3 0F 10 8C 24 A8 00 00 00");
    let dither_hits: Vec<usize> = hits[idx_of("dither_draw")]
        .iter()
        .copied()
        .filter(|&h| !pe.find_in_range(h, 0x160, &dither_opacity).is_empty())
        .collect();
    r.dither_draw = record("dither_draw", (dither_hits.len() == 1).then(|| dither_hits[0]));

    r.draw_def_mesh0 = uniq("draw_def_mesh0", &mut record);
    r.draw_def_mesh1 = uniq("draw_def_mesh1", &mut record);
    r.draw_def_surfaces = uniq("draw_def_surfaces", &mut record);
    r.dropdown_add_option = uniq("dropdown_add_option", &mut record);
    r.dropdown_select = uniq("dropdown_select", &mut record);
    r.editor_render_scene = uniq("editor_render_scene", &mut record);
    r.factory = uniq("factory", &mut record);
    r.finalize = uniq("finalize", &mut record);
    r.find_port = uniq("find_port", &mut record);
    r.force_emitter_draw = uniq("force_emitter_draw", &mut record);
    let fx_call_fn = uniq("fx_call_fn", &mut record);
    let game_settings_ctor = uniq("game_settings_ctor", &mut record);
    r.gl_set_depth_test_mask = uniq("gl_set_depth_test_mask", &mut record);
    r.group_select = uniq("group_select", &mut record);
    r.gstr_reserve = uniq("gstr_reserve", &mut record);
    // The game string reserve is also the Lua table-name allocator.
    r.lua_string_alloc = record("lua_string_alloc", r.gstr_reserve);
    // In the screen Lua initializer the fill and register calls follow the name allocation.
    let after_alloc = |k: usize| {
        let (si, sa) = (lua_screen_init?, r.lua_string_alloc?);
        let calls = pe.find_calls(si, 0x600);
        let pos = calls.iter().position(|&(_, t)| t == sa)?;
        calls.get(pos + k).map(|&(_, t)| t)
    };
    let (fill, register) = (after_alloc(1), after_alloc(2));
    r.lua_string_fill = record("lua_string_fill", fill);
    r.lua_register_table = record("lua_register_table", register);
    r.help_popup_add = uniq("help_popup_add", &mut record);
    r.help_popup_set_shown = uniq("help_popup_set_shown", &mut record);
    r.icon_add_region = uniq("icon_add_region", &mut record);
    r.icon_find = uniq("icon_find", &mut record);
    r.key_event = uniq("key_event", &mut record);
    r.lua_arg_slot = uniq("lua_arg_slot", &mut record);
    r.lua_world_draw = uniq("lua_world_draw", &mut record);
    r.editor_rope_compat = uniq("editor_rope_compat", &mut record);
    r.make_action = uniq("make_action", &mut record);
    r.make_toggle = uniq("make_toggle", &mut record);
    r.matrix_interp = uniq("matrix_interp", &mut record);
    r.mesh_ctor = uniq("mesh_ctor", &mut record);
    r.mesh_load = uniq("mesh_load", &mut record);
    r.mouse_look_allowed = uniq("mouse_look_allowed", &mut record);
    r.networks = uniq("networks", &mut record);
    r.net_client_connect = uniq("net_client_connect", &mut record);
    let net_flags_fn = uniq("net_flags_fn", &mut record);
    r.op_new = uniq("op_new", &mut record);
    r.panel_reset = uniq("panel_reset", &mut record);
    r.panel_show = uniq("panel_show", &mut record);
    r.category_name = uniq("category_name", &mut record);
    r.chooser_cat_layout = uniq("chooser_cat_layout", &mut record);
    r.chooser_sort_layout = uniq("chooser_sort_layout", &mut record);
    r.place = uniq("place", &mut record);
    r.player_health = uniq("player_health", &mut record);
    r.player_spawn = uniq("player_spawn", &mut record);
    r.particle_emitter_create = uniq("particle_emitter_create", &mut record);
    r.particle_emitter_update = uniq("particle_emitter_update", &mut record);
    let call_target = |site: usize| pe.rip_target(site + 1).filter(|&target| pe.in_section(b".text", target));
    let release = match hits[idx_of("particle_release_call")].as_slice() {
        &[site] => call_target(site + 7),
        _ => None,
    };
    r.particle_emitter_handle_release = record("particle_emitter_handle_release", release);
    // The text element constructor shares its prologue with others; the heading's init calls it.
    let text_ctor = match hits[idx_of("ui_text_element_ctor_call")].as_slice() {
        &[site] if pe.rva_bytes(site + 0x55, 1) == Some(&[0xE8]) => call_target(site + 0x55),
        _ => None,
    };
    r.ui_text_element_ctor = record("ui_text_element_ctor", text_ctor);
    r.explosion_push = uniq("explosion_push", &mut record);
    r.post_step_sync = uniq("post_step_sync", &mut record);
    r.push_232 = uniq("push_232", &mut record);
    r.push_dither = uniq("push_dither", &mut record);
    r.push_shadow_a = uniq("push_shadow_a", &mut record);
    r.push_shadow_b = uniq("push_shadow_b", &mut record);
    r.queue_activate = uniq("queue_activate", &mut record);
    r.raycast = uniq("raycast", &mut record);
    r.raycast_closest = uniq("raycast_closest", &mut record);
    r.read_text = uniq("read_text", &mut record);
    r.rebuild = uniq("rebuild", &mut record);
    r.render_scene = uniq("render_scene", &mut record);
    r.ring_grow = uniq("ring_grow", &mut record);
    r.rounded_rect_ctor = uniq("rounded_rect_ctor", &mut record);
    r.rounded_rect_set_size = uniq("rounded_rect_set_size", &mut record);
    r.rudder_draw = uniq("rudder_draw", &mut record);
    r.separator = uniq("separator", &mut record);
    r.ser_string_field = uniq("ser_string_field", &mut record);
    r.set_cursor_disabled = uniq("set_cursor_disabled", &mut record);
    r.set_damping = uniq("set_damping", &mut record);
    r.set_tooltip_content = uniq("set_tooltip_content", &mut record);
    r.set_tooltip_holder = uniq("set_tooltip_holder", &mut record);
    r.set_tool_mode = uniq("set_tool_mode", &mut record);
    r.sfx_bank_play = uniq("sfx_bank_play", &mut record);
    r.slide_shelf_ctor = uniq("slide_shelf_ctor", &mut record);
    r.slide_shelf_init_bg = uniq("slide_shelf_init_bg", &mut record);
    r.solid_rocket_draw = uniq("solid_rocket_draw", &mut record);
    r.sound_handle_release = uniq("sound_handle_release", &mut record);
    r.mm_audio_add_descriptor_b = uniq("mm_audio_add_descriptor_b", &mut record);
    r.mm_audio_buffer_resize = uniq("mm_audio_buffer_resize", &mut record);
    r.mm_audio_play_3d = uniq("mm_audio_play_3d", &mut record);
    r.mm_audio_update_3d = uniq("mm_audio_update_3d", &mut record);
    // The first call gets the engine singleton. Require a unique return sequence in the getter.
    r.mm_audio_engine = record("mm_audio_engine", r.mm_audio_update_3d.and_then(|f| {
        let getter = pe.find_calls(f, 0x40).first()?.1;
        let returns = pe.find_in_range(getter, 0x80, &parse_sig("48 8D 05 ?? ?? ?? ?? 48 83 C4 28 C3"));
        let [lea] = returns.as_slice() else { return None };
        pe.rip_target(lea + 3).filter(|&p| pe.in_section(b".data", p) && pe.in_section(b".data", p + 0x19e3))
    }));
    r.mm_audio_set_spatial_3d = uniq("mm_audio_set_spatial_3d", &mut record);
    r.mm_audio_stop_3d = uniq("mm_audio_stop_3d", &mut record);
    r.sfx_emitter_3d_create = uniq("sfx_emitter_3d_create", &mut record);
    r.sfx_emitter_3d_update = uniq("sfx_emitter_3d_update", &mut record);
    r.ui_root_draw = uniq("ui_root_draw", &mut record);
    r.undo_apply = uniq("undo_apply", &mut record);
    r.undo_copy = uniq("undo_copy", &mut record);
    r.undo_from_comp = uniq("undo_from_comp", &mut record);
    r.vehicle_repair_event = uniq("vehicle_repair_event", &mut record);
    r.vehicle_ser = uniq("vehicle_ser", &mut record);
    r.view_publish = uniq("view_publish", &mut record);
    r.voxels = uniq("voxels", &mut record);
    r.water_height = uniq("water_height", &mut record);
    r.weather_sample = uniq("weather_sample", &mut record);

    // 3. Derived globals (RIP-relative)
    let gs = game_settings_ctor.and_then(|f| {
        (pe.rva_bytes(f + 6, 3) == Some(&[0x48, 0x8D, 0x1D]))
            .then(|| pe.rip_target(f + 9))
            .flatten()
            .filter(|&a| pe.in_section(b".data", a))
    });
    r.game_settings = record("game_settings", gs);

    let net_mp = net_flags_fn.and_then(|f| {
        let p = parse_sig("80 3D ?? ?? ?? ?? 00");
        let h = pe.find_in_range(f, 0x60, &p);
        // `cmp byte [rip+disp32], 0` has a 1-byte immediate after disp32, so RIP is disp_rva + 5.
        (h.len() == 1).then(|| pe.rip_target(h[0] + 2).map(|a| a + 1)).flatten().filter(|&a| pe.in_section(b".data", a))
    });
    r.net_is_multiplayer = record("net_is_multiplayer", net_mp);
    r.net_is_authoritative = record("net_is_authoritative", net_mp.map(|a| a + 1));

    // 4. Derived force_emitter offsets and return addresses
    if let (Some(pt), Some(aft), Some(afc)) = (r.prop_tick, r.apply_force_threshold, r.apply_force_clamped) {
        let thr_calls = pe.find_calls_to(pt, 0x1600, aft);
        let prop_thr = (thr_calls.len() == 1).then(|| thr_calls[0] + 5);
        r.prop_thrust_return = record("prop_thrust_return", prop_thr);

        let rev_pat = parse_sig("80 BF ?? ?? ?? ?? 00");
        let rev_hits = pe.find_in_range(pt, 0x400, &rev_pat);
        let off_rev = (rev_hits.len() == 1).then(|| pe.read_u32(rev_hits[0] + 2)).flatten().map(|v| v as usize);
        r.off_prop_reverse = record("off_prop_reverse", off_rev);

        let acc_pat = parse_sig("4C 8D 8F ?? ?? ?? ??");
        let off_acc = prop_thr.and_then(|ret| {
            let h = pe.find_in_range(ret.saturating_sub(0x80), 0x80, &acc_pat);
            (h.len() == 1).then(|| pe.read_u32(h[0] + 3)).flatten().map(|v| v as usize)
        });
        r.off_prop_force_acc = record("off_prop_force_acc", off_acc);

        let cpl_calls = pe.find_calls_to(pt, 0x1600, afc);
        if cpl_calls.len() == 2 {
            r.prop_couple_returns = cpl_calls.into_iter().map(|c| c + 5).collect();
            record("prop_couple_returns", Some(r.prop_couple_returns[0]));
        } else {
            record("prop_couple_returns", None);
        }
    } else {
        for n in ["prop_thrust_return", "off_prop_reverse", "off_prop_force_acc", "prop_couple_returns"] {
            record(n, None);
        }
    }

    r.off_wheel_size = record("off_wheel_size", pe.find_serialized_field_offset(b"wheel_size"));
    r.off_wheel_double = record("off_wheel_double", pe.find_serialized_field_offset(b"double_wheel"));
    r.off_joint_power = record("off_joint_power", pe.find_serialized_field_offset(b"max_force_scalar"));
    // The hinge limits call follows the `test rcx, 0x20000` (lower stop at 0) flag test.
    let hinge_limits = r.multibody_create_constraint.and_then(|f| {
        let h = pe.find_in_range(f, 0xA00, &parse_sig("48 F7 C1 00 00 02 00"));
        (h.len() == 1).then(|| pe.find_calls(h[0], 32).into_iter().next().map(|(_, target)| target)).flatten()
    });
    r.physics_queue_hinge_angular_limits = record("physics_queue_hinge_angular_limits", hinge_limits);
    // The tick's invert byte test: `cmp byte ptr [rcx+disp32], r12b`.
    let invert = r.multibody_physics_tick.and_then(|f| {
        let h = pe.find_in_range(f, 0x160, &parse_sig("44 38 A1 ?? ?? ?? ??"));
        (h.len() == 1).then(|| pe.read_u32(h[0] + 3)).flatten().map(|v| v as usize).filter(|&v| v < 0x4000)
    });
    r.off_joint_invert = record("off_joint_invert", invert);

    // Solid rocket fin invert byte [1] and angle float [0] read back-to-back in `solid_rocket_draw`:
    // `cmp byte ptr [r13+inv1], 0` (41 80 BD disp32 00) followed by `movss xmm11, [r13+ang0]` (F3 45 0F 10 9D disp32).
    let rocket_fin_offs = r.solid_rocket_draw.and_then(|f| {
        let h = pe.find_in_range(f, 0x500, &parse_sig("41 80 BD ?? ?? ?? ?? 00 F3 45 0F 10 9D ?? ?? ?? ??"));
        if h.len() != 1 {
            return None;
        }
        let inv1 = pe.read_u32(h[0] + 3)? as usize;
        let ang0 = pe.read_u32(h[0] + 13)? as usize;
        (inv1 > 0 && ang0 > inv1 && ang0 < 0x4000).then_some((ang0, inv1 - 1))
    });
    r.off_rocket_fin_angle = record("off_rocket_fin_angle", rocket_fin_offs.map(|x| x.0));
    r.off_rocket_fin_invert = record("off_rocket_fin_invert", rocket_fin_offs.map(|x| x.1));

    // 5. Derived jet / rudder / rocket / RCS thrust & air-force return addresses
    if let (Some(jt), Some(aft)) = (r.jet_tick, r.apply_force_threshold) {
        let calls = pe.find_calls_to(jt, 0x3500, aft);
        if calls.len() == 2 {
            r.jet_nozzle_return = record("jet_nozzle_return", Some(calls[0] + 5));
            r.jet_fan_return = record("jet_fan_return", Some(calls[1] + 5));
        } else {
            record("jet_nozzle_return", None);
            record("jet_fan_return", None);
        }
    } else {
        record("jet_nozzle_return", None);
        record("jet_fan_return", None);
    }

    let rudder_air = r.rudder_tick.zip(r.apply_force_clamped).and_then(|(rt, afc)| {
        let calls = pe.find_calls_to(rt, 0x1800, afc);
        (calls.len() >= 2).then(|| calls[calls.len() - 1] + 5)
    });
    let rocket_clamped = r.rocket_tick.zip(r.apply_force_clamped).map(|(rt, afc)| {
        pe.find_calls_to(rt, 0x3500, afc).into_iter().map(|c| c + 5).collect::<Vec<_>>()
    });
    let rocket_air = rocket_clamped.as_ref().and_then(|c| (c.len() == 4).then(|| c[2]));
    if let (Some(a), Some(b)) = (rudder_air, rocket_air) {
        r.game_air_force_returns = vec![a, b];
        record("game_air_force_returns", Some(a));
    } else {
        record("game_air_force_returns", None);
    }

    let rcs_thresh = r.rcs_tick.zip(r.apply_force_threshold).and_then(|(rt, aft)| {
        let c = pe.find_calls_to(rt, 0x5c00, aft);
        (c.len() == 1).then(|| c[0] + 5)
    });
    let rcs_clamped = r.rcs_tick.zip(r.apply_force_clamped).map(|(rt, afc)| {
        pe.find_calls_to(rt, 0x5c00, afc).into_iter().map(|c| c + 5).collect::<Vec<_>>()
    });

    if let Some(a) = r.jet_nozzle_return {
        r.threshold_thrust_returns.push((a, 1));
    }
    if let Some(a) = r.jet_fan_return {
        r.threshold_thrust_returns.push((a, 1));
    }
    if let Some(a) = r.prop_thrust_return {
        r.threshold_thrust_returns.push((a, 4));
    }
    if let Some(a) = rcs_thresh {
        r.threshold_thrust_returns.push((a, 16));
    }
    if let Some(rc) = rocket_clamped.filter(|c| c.len() == 4) {
        r.clamped_thrust_returns.push((rc[0], 2));
        r.clamped_thrust_returns.push((rc[1], 2));
        r.clamped_thrust_returns.push((rc[3], 2));
    }
    if let Some(rc) = rcs_clamped.filter(|c| c.len() == 2) {
        r.clamped_thrust_returns.push((rc[1], 8));
        r.clamped_thrust_returns.push((rc[0], 16));
    }

    // Advanced wheel suspension / ground-contact forces (wing-flex local loads); the tick is 0x2B33 bytes.
    for (name, wrapper, out) in [
        ("wheel_threshold_returns", r.apply_force_threshold, &mut r.wheel_threshold_returns),
        ("wheel_clamped_returns", r.apply_force_clamped, &mut r.wheel_clamped_returns),
    ] {
        *out = r.wheel_tick.zip(wrapper).map(|(wt, w)| pe.find_calls_to(wt, 0x2C00, w).into_iter().map(|c| c + 5).collect()).unwrap_or_default();
        record(name, out.first().copied());
    }

    // 6. Derived mid-function hook/patch sites
    // The scene renderer's `gl_set_depth_test_mask` call right before the glass pass.
    let fx_site = r.gl_set_depth_test_mask.and_then(|gl| {
        let h = &hits[idx_of("fx_call_site")];
        (h.len() == 1 && pe.rip_target(h[0] + 19) == Some(gl)).then(|| h[0] + 10)
    });
    r.fx_call_site = record("fx_call_site", fx_site);
    // The same call right after the glass pass.
    let fx_site_post = fx_call_fn.zip(r.gl_set_depth_test_mask).and_then(|(f, gl)| {
        let p = parse_sig("45 33 C0 B2 01 49 8B CE E8");
        pe.find_in_range(f, 0x200, &p).into_iter().find(|&at| pe.rip_target(at + 9) == Some(gl))
    });
    r.fx_call_site_post = record("fx_call_site_post", fx_site_post);

    let pass_a = chunk_pass_a_fn.and_then(|f| {
        let p = parse_sig("83 7E 38 00 0F 84");
        let h = pe.find_in_range(f, 0x1800, &p);
        if h.len() != 1 {
            return None;
        }
        let site = h[0];
        let next = pe.rip_target(site + 6)?;
        Some((site, next, site + 10))
    });
    r.pass_a = pass_a;
    record("pass_a", pass_a.map(|x| x.0));

    let pass_b = chunk_pass_b_fn.and_then(|f| {
        let p = parse_sig("48 8B 34 D0 44 8B 46 08");
        let h = pe.find_in_range(f, 0x1800, &p);
        if h.len() != 1 {
            return None;
        }
        let site = h[0];
        let inc_pat = parse_sig("8B 4C 24 38 FF C1 89 4C 24 38");
        let nh = pe.find_in_range(site + 8, 0x1000, &inc_pat);
        if nh.len() != 1 {
            return None;
        }
        Some((site, nh[0], site + 8))
    });
    r.pass_b = pass_b;
    record("pass_b", pass_b.map(|x| x.0));
    let pass_b_cmp = pass_b.and_then(|(site, _, _)| {
        let p = parse_sig("41 03 C9 41 03 4F 18 41 3B 0C 24");
        let h = pe.find_in_range(site, 0x100, &p);
        (h.len() == 1).then(|| h[0])
    });
    r.pass_b_cmp = record("pass_b_cmp", pass_b_cmp);

    let ret_mesh0 = r.editor_update.zip(r.raycast).and_then(|(eu, rc)| {
        let c = pe.find_calls_to(eu, 0x2800, rc);
        (c.len() == 4).then(|| c[1] + 5)
    });
    r.ret_mesh0 = record("ret_mesh0", ret_mesh0);

    let ret_paint = r.editor_update.zip(r.voxels).and_then(|(eu, vx)| {
        let c = pe.find_calls_to(eu, 0x2800, vx);
        (c.len() == 2).then(|| c[1] + 5)
    });
    r.ret_paint = record("ret_paint", ret_paint);

    let blade_row_test = r.prop_panel.and_then(|pp| {
        let p = parse_sig("44 38 A0 80 05 00 00");
        let h = pe.find_in_range(pp, 0x600, &p);
        (h.len() == 1).then(|| h[0])
    });
    r.blade_row_test = record("blade_row_test", blade_row_test);

    let pitch_row_test = r.prop_panel.and_then(|pp| {
        let p = parse_sig("F6 80 B8 02 00 00 02 0F 87");
        let h = pe.find_in_range(pp, 0x600, &p);
        h.first().copied()
    });
    r.pitch_row_test = record("pitch_row_test", pitch_row_test);

    r.resolve_ms = t0.elapsed().as_millis() as u64;
    r
}

#[cfg(windows)]
pub fn get() -> &'static Resolved {
    static CACHE: std::sync::OnceLock<Resolved> = std::sync::OnceLock::new();
    CACHE.get_or_init(|| {
        // Read the clean on-disk executable image first so hooks placed by sibling plugins
        // (e.g. MinHook `E9` jumps) never obscure function prologues during AOB scanning.
        let r = std::env::current_exe()
            .ok()
            .and_then(|p| std::fs::read(p).ok())
            .and_then(|bytes| PeImage::from_file(&bytes).map(|pe| resolve_all(&pe)))
            .unwrap_or_else(|| {
                let base = crate::state::MODULE_BASE.load(std::sync::atomic::Ordering::Relaxed);
                if base != 0 {
                    unsafe { PeImage::from_loaded(base) }.map(|pe| resolve_all(&pe)).unwrap_or_default()
                } else {
                    Resolved::default()
                }
            });
        if r.missing.is_empty() {
            crate::logging::log_line(&format!("resolver: {}/{} game addresses resolved in {} ms", r.found, r.total, r.resolve_ms));
        } else {
            crate::logging::log_line(&format!(
                "resolver: {}/{} game addresses resolved in {} ms; missing: {:?}",
                r.found, r.total, r.resolve_ms, r.missing
            ));
        }
        r
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolve_against_exe_if_provided() {
        let Ok(path) = std::env::var("STORMWORKS_EXE") else { return };
        let data = std::fs::read(&path).expect("read STORMWORKS_EXE");
        let pe = PeImage::from_file(&data).expect("parse PE64");
        let r = resolve_all(&pe);
        eprintln!("resolved {}/{} in {} ms, missing: {:?}", r.found, r.total, r.resolve_ms, r.missing);
        assert!(r.missing.is_empty(), "missing symbols: {:?}", r.missing);
        if r.prop_tick == Some(0x3a5300) {
            assert_eq!(r.vehicle_repair_event, Some(0x7dde70));
            assert_eq!(r.body_fire_extinguish, Some(0x4f8280));
            assert_eq!(r.particle_emitter_create, Some(0x36bc40));
            assert_eq!(r.particle_emitter_update, Some(0x368110));
            assert_eq!(r.particle_emitter_handle_release, Some(0x369c40));
            assert_eq!(r.explosion_push, Some(0x36b770));
            assert_eq!(r.sound_handle_release, Some(0x2ee400));
            assert_eq!(r.mm_audio_add_descriptor_b, Some(0x209b70));
            assert_eq!(r.mm_audio_buffer_resize, Some(0x1835d0));
            assert_eq!(r.mm_audio_play_3d, Some(0x20a7d0));
            assert_eq!(r.mm_audio_update_3d, Some(0x20bd80));
            assert_eq!(r.mm_audio_engine, Some(0xdf09f0));
            assert_eq!(r.mm_audio_set_spatial_3d, Some(0x20bf30));
            assert_eq!(r.mm_audio_stop_3d, Some(0x20bad0));
            assert_eq!(r.sfx_emitter_3d_create, Some(0x2eef20));
            assert_eq!(r.sfx_emitter_3d_update, Some(0x2ee500));
            assert_eq!(r.category_name, Some(0x388fc0));
            assert_eq!(r.ui_text_element_ctor, Some(0x2a8c70));
            assert_eq!(r.chooser_cat_layout, Some(0x6718f0));
            assert_eq!(r.chooser_sort_layout, Some(0x671370));
            assert_eq!(r.lua_world_draw, Some(0x39e1e0));
            assert_eq!(r.lua_editor_draw, Some(0x38f3b0));
            assert_eq!(r.off_rocket_fin_angle, Some(0x638));
            assert_eq!(r.off_rocket_fin_invert, Some(0x5b4));
            assert!(r.editor_rope_compat.is_some());
            return;
        }
        assert_eq!(r.sim_state_vtable, Some(0xbcb868));
        assert_eq!(r.sim_render_slot7, Some(0x8136a0));
        assert_eq!(r.editor_update, Some(0x838160));
        assert_eq!(r.editor_mouse_button, Some(0x858bd0));
        assert_eq!(r.editor_event, Some(0x860190));
        assert_eq!(r.toolbar_vtable, Some(0xc232b0));
        assert_eq!(r.toolbar_init, Some(0x67f760));
        assert_eq!(r.prop_tick, Some(0x3a38b0));
        assert_eq!(r.jet_tick, Some(0x3b53f0));
        assert_eq!(r.jet_tick_slot, Some(0xc4a3d0));
        assert_eq!(r.dither_draw, Some(0x6e2fb0));
        assert_eq!(r.draw_def_surfaces, Some(0x385530));
        assert_eq!(r.add_slider_row, Some(0x91a450));
        assert_eq!(r.add_dropdown_row, Some(0x9684b0));
        assert_eq!(r.game_settings, Some(0xdd88d0));
        assert_eq!(r.net_is_multiplayer, Some(0xdc15ce));
        assert_eq!(r.net_is_authoritative, Some(0xdc15cf));
        assert_eq!(r.off_prop_reverse, Some(0x4f8));
        assert_eq!(r.off_prop_force_acc, Some(0x500));
        assert_eq!(r.off_wheel_size, Some(0x43c));
        assert_eq!(r.off_wheel_double, Some(0x444));
        assert_eq!(r.off_joint_power, Some(0x388));
        assert_eq!(r.add_checkbox_row, Some(0x92cb60));
        assert_eq!(r.ui_text_element_ctor, Some(0x246ab0));
        assert_eq!(r.multibody_create_constraint, Some(0x3bb410));
        assert_eq!(r.multibody_physics_tick, Some(0x3bc110));
        assert_eq!(r.physics_queue_hinge_angular_limits, Some(0x1b09e0));
        assert_eq!(r.off_joint_invert, Some(0x380));
        assert_eq!(r.prop_thrust_return, Some(0x3a4289));
        assert_eq!(r.prop_couple_returns, vec![0x3a4727, 0x3a478a]);
        assert_eq!(r.jet_nozzle_return, Some(0x3b643e));
        assert_eq!(r.jet_fan_return, Some(0x3b834e));
        assert_eq!(r.game_air_force_returns, vec![0x444cb0, 0x49df4e]);
        assert_eq!(r.threshold_thrust_returns, vec![(0x3b643e, 1), (0x3b834e, 1), (0x3a4289, 4), (0x457fdc, 16)]);
        assert_eq!(r.clamped_thrust_returns, vec![(0x49b84c, 2), (0x49c210, 2), (0x49e09c, 2), (0x4573f0, 8), (0x455119, 16)]);
        assert_eq!(r.fx_call_site, Some(0x73ce6a));
        assert_eq!(r.fx_call_site_post, Some(0x73e382));
        assert_eq!(r.pass_a, Some((0x507c7b, 0x508737, 0x507c85)));
        assert_eq!(r.pass_b, Some((0x50691f, 0x5073ff, 0x506927)));
        assert_eq!(r.ret_mesh0, Some(0x839977));
        assert_eq!(r.ret_paint, Some(0x83919e));
        assert_eq!(r.blade_row_test, Some(0x3a7466));
        assert_eq!(r.pitch_row_test, Some(0x3a7607));
        assert_eq!(r.wheel_tick, Some(0x40e240));
        assert_eq!(r.body_draw_dynamic, Some(0x509f90));
        assert_eq!(r.body_draw_pipes, Some(0x50a310));
        assert_eq!(r.depth_chunk_draw_item, Some(0x98a570));
        assert_eq!(r.connector_vtable, Some(0xc099b8));
        assert_eq!(r.wheel_threshold_returns, vec![0x40f58e, 0x40f7c2, 0x410297]);
        assert_eq!(r.wheel_clamped_returns, vec![0x40f655, 0x40f88c, 0x410335]);
        assert_eq!(r.component_lua_registrar, Some(0x390880));
        assert_eq!(r.lua_arg_slot, Some(0x9de20));
        assert_eq!(r.lua_string_alloc, Some(0x184cc0));
        assert_eq!(r.lua_string_fill, Some(0xa50460));
        assert_eq!(r.lua_register_table, Some(0x244f80));
        assert_eq!(r.lua_world_draw, Some(0x33a300));
        assert_eq!(r.lua_editor_draw, Some(0x32b4b0));
        assert_eq!(r.editor_rope_compat, Some(0x51f630));
    }
}
