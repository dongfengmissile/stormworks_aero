//! Struct field offsets in `stormworks64.exe` shared across workspace crates.
//!
//! Executable RVAs, vtable slots, return addresses, and volatile offsets extracted from
//! instructions are resolved dynamically at startup in [`crate::addrs`].

pub const GAME_BUILD_LABEL: &str = "dynamic";

/// Editor state -> the vehicle being edited (0x408-byte vehicle; replaced on load/new).
pub const OFF_EDITOR_VEHICLE: usize = 0x1400;
/// Ring buffers `{T** items; u32 mod; u32 offset; u32 count}`: element i = items[(i+offset)%mod].
pub const OFF_VEHICLE_BODIES: usize = 0x00;
/// Vehicle `logic_node_links` ring `{items, mod +8, offset +0xC, count +0x10}` (stride 0x30):
/// `+0x00` i32[3] voxel_pos_0, `+0x0C` i32[3] voxel_pos_1, `+0x28` u32 type (8 = Rope).
pub const OFF_VEHICLE_LOGIC_LINKS: usize = 0x50;
pub const LOGIC_LINK_STRIDE: usize = 0x30;
pub const OFF_LOGIC_LINK_POS0: usize = 0x00;
pub const OFF_LOGIC_LINK_POS1: usize = 0x0C;
pub const OFF_LOGIC_LINK_TYPE: usize = 0x28;
pub const LOGIC_LINK_TYPE_ROPE: u32 = 8;
pub const OFF_BODY_COMPONENTS: usize = 0x398;
pub const OFF_COMP_POS: usize = 0x18; // int3 voxel position
pub const OFF_COMP_ROT: usize = 0x30; // int[9] row-major voxel rotation
pub const OFF_COMP_DEF: usize = 0x58; // c_scene_tile_definition* (a mirror variant)
/// u8 mirror mask of the definition variant = the XML `t` (1 x, 2 y, 4 z); comp+0x30 is the
/// raw `r` without it.
pub const OFF_DEF_MIRROR: usize = 0x40;
/// `extender_name` of a linear track base (string, as `OFF_DEF_NAME`).
pub const OFF_DEF_EXTENDER: usize = 0x378;
/// Definition name as written to the vehicle XML `d` attribute: `{char* data; u32 len}`.
pub const OFF_DEF_NAME: usize = 0x288;
pub const OFF_DEF_CATEGORY: usize = 0x2A8; // u32 inventory category (XML `category`)
pub const OFF_DEF_CLASS: usize = 0x2AC; // i32 component class (XML `type`)

// Type-2 force emitter (propeller / rotor) state.
pub const OFF_PROP_SPEED: usize = 0x150; // f32 shaft speed w (game units; blades turn w·rotation_speed rev/s)
/// f32 drawn hub angle rad (`fmodf 2π`), only for drawing.
pub const OFF_PROP_ANGLE: usize = 0x148;
/// Type-2 def (`comp+0x58`): `force_dir` f32[3]; `*def + OFF_DEF_MESH1` = mesh_1 object, its
/// `+0x30` -> the mesh holder the render pushes get as `a2`.
pub const OFF_DEF_FORCE_DIR: usize = 0x850;
/// Hinge constraint (`*(comp+0x2F0)`) angle f32 rad, drawn as hub angle `-angle·sy` for air props.
pub const OFF_HINGE_ANGLE: usize = 0x128;
pub const OFF_DEF_MESH1: usize = 0x580;
pub const OFF_QUEUE_DITHER_RING: usize = 0x180;
/// Type-2 def `flags` u32 (bit 2: marine prop).
pub const OFF_DEF_PROP_FLAGS: usize = 0x2B8;
pub const OFF_PROP_CYCLIC: usize = 0x258; // f32 ×2 cyclic x / y input
pub const OFF_PROP_COLLECTIVE: usize = 0x260; // f32 live pitch input
pub const OFF_MC_WIDTH: usize = 0x188; // i32 microcontroller width, then i32 length
// Fallbacks only: the next four are resolved at runtime from their serializers and code (`addrs`).
pub const OFF_WHEEL_SIZE: usize = 0x43c; // f32 advanced wheel wheel_size setting
pub const OFF_WHEEL_DOUBLE: usize = 0x444; // u8 advanced wheel double_wheel setting
pub const OFF_JOINT_POWER: usize = 0x388; // f32 type-7 driven joint max power setting (`max_force_scalar`)
pub const OFF_JOINT_INVERT: usize = 0x380; // u8 type-7 joint input invert (from the part's mirroring)
pub const OFF_PROP_BLADES: usize = 0x264; // u32 blade_count
pub const OFF_PROP_PITCH: usize = 0x268; // i32 blade_pitch setting
pub const OFF_PROP_FOLDED: usize = 0x270; // u8
pub const OFF_PROP_LENGTH: usize = 0x294; // f32 blade_length
pub const OFF_PROP_HINGE: usize = 0x2F0; // ptr: hub spun by a hinge motor
pub const OFF_PROP_ACTIVE: usize = 0x304; // u32 active_rotors mask
pub const OFF_PROP_LINK: usize = 0x1D8; // torque slot link (0 = no shaft)
pub const OFF_PROP_SHAFT: usize = 0x1E8; // f32 shaft speed from the network
pub const OFF_DEF_ROTATION_SPEED: usize = 0x864; // f32 force_emitter_rotation_speed
/// Fallback offsets if dynamic instruction extraction in `addrs` ever fails.
pub const OFF_PROP_REVERSE: usize = 0x4f8; // u8 thrust reversed
pub const OFF_PROP_FORCE_ACC: usize = 0x500; // the thrust call's 4th argument is comp + this

/// Editor camera (`mm_camera_perspective`) inside the editor state; view and projection are
/// f32 4x4 row-major, row vectors (`clip = p·V·P`, OpenGL NDC, clip.w = -z_eye).
pub const OFF_EDITOR_CAMERA: usize = 0x78;
pub const OFF_CAM_VIEW: usize = 0x88;
pub const OFF_CAM_PROJ: usize = 0xC8;
/// Vehicle world transform, f64 4x4 row-major.
pub const OFF_VEHICLE_WORLD: usize = 0x190;
/// Body transform in its vehicle, f32 4x4 row-major: world = (voxel·0.25)·Body·Vehicle.
pub const OFF_BODY_MATRIX: usize = 0x270;

// ---- In-game flight forces and physics structures.

/// Joints in game: a joint's parent half (`def+0x2B8 & 0x40`) holds its child half at `+0x148`
/// and an info record at `+0x158`, whose `+0x128` f32 is the slider position (m) or hinge angle
/// (rad). A part's body is at `+0x28`.
pub const OFF_COMP_BODY: usize = 0x28;
pub const OFF_JOINT_CHILD: usize = 0x148;
pub const OFF_JOINT_INFO: usize = 0x158;
/// Connector / hardpoint (`c_scene_vehicle_component_connector`): the mated partner connector
/// component, 0 while unmated.
pub const OFF_CONNECTOR_PARTNER: usize = 0x950;
pub const OFF_INFO_POSITION: usize = 0x128;

/// Bullet contacts: physics scene `+0x08` btCollisionDispatcher, its manifold array (`+0x14` i32
/// count, `+0x20` pointers); a manifold's points at `+0x10` (368 B each), body0/body1
/// `+0x5D0`/`+0x5D8`, count `+0x5E0`; a point's local points on A/B (f64x3) `+0x00`/`+0x20`,
/// distance `+0xA0` (f64, < 0 deep), applied impulse `+0xE8` (f64).
pub const OFF_PHYS_DISPATCHER: usize = 0x08;
pub const OFF_DISP_MANIFOLD_COUNT: usize = 0x14;
pub const OFF_DISP_MANIFOLDS: usize = 0x20;
pub const OFF_MANIFOLD_POINTS: usize = 0x10;
pub const MANIFOLD_POINT_SIZE: usize = 368;
pub const OFF_MANIFOLD_BODY0: usize = 0x5D0;
pub const OFF_MANIFOLD_BODY1: usize = 0x5D8;
pub const OFF_MANIFOLD_COUNT: usize = 0x5E0;
pub const OFF_POINT_LOCAL_A: usize = 0x00;
pub const OFF_POINT_LOCAL_B: usize = 0x20;
pub const OFF_POINT_DISTANCE: usize = 0xA0;
pub const OFF_POINT_IMPULSE: usize = 0xE8;
pub const OFF_RB_USER: usize = 0x1F8;

/// The physics scene inside c_scene.
pub const OFF_SCENE_PHYSICS: usize = 0x6568;
/// Particle registry and fire manager embedded in c_scene.
pub const OFF_SCENE_PARTICLES: usize = 0x4D80;
/// Nonzero when the registry skips emission this tick.
pub const OFF_PARTICLE_SKIP_GATE: usize = 0x1238;
/// c_scene vehicle container ring: records `{u8 removed; u32 vehicle_id @+4; vehicle* @+8; u32 type @+0x10 (5 = vehicle)}`.
pub const OFF_SCENE_VEHICLES: usize = 0x4d48;
/// Ring of every spawned vehicle, loaded or not (host / single player).
pub const OFF_SCENE_SPAWNED: usize = 0x30;
pub const OFF_BODY_AIR_RECORDS: usize = 0x1198;
/// Embedded fire octree state.
pub const OFF_BODY_FIRE_STATE: usize = 0x11C0;

/// Vanilla air-force constants inside the game settings singleton: linear/quadratic pressure drag,
/// linear/quadratic suction drag, viscous air resistance, lift. Water uses other fields.
pub const AIR_CONSTANTS: [usize; 6] = [0x60, 0x64, 0x68, 0x6C, 0xE8, 0xEC];
/// Solid rocket (type 47) component: current fin angles f32 rad and their inversion bytes.
/// Fallbacks only: resolved at runtime from `solid_rocket_draw` (`addrs`).
pub const OFF_ROCKET_FIN_ANGLE: usize = 0x638;
pub const OFF_ROCKET_FIN_INVERT: usize = 0x5B4;
/// Type-18 fin / control surface: current angle f32 rad about `dynamic_rotation_axes`.
pub const OFF_RUDDER_ANGLE: usize = 0x274;

pub const OFF_BODY_PHYS_OBJ: usize = 0x6c0; // mm_physics_scene_object*
pub const OFF_BODY_ORIGIN: usize = 0x6c8; // f32x3: world = (voxel·0.25 − origin)·M
pub const OFF_BODY_NO_FORCE: usize = 0x1420; // u8: vanilla skips force flush when set
pub const OFF_BODY_WIND: usize = 0x1478; // f32x3 wind velocity, world, this tick
pub const OFF_OBJ_MASS: usize = 0x08; // f32, without tank fluid
/// Body compartment set `{items, mod, offset, count}` (tank fluid); per item f32 capacity and
/// f32[13] amounts by fluid type.
pub const OFF_BODY_COMPARTMENTS: usize = 0xf28;
/// i32x3 voxel box min / max of a compartment item (×0.25 m: the body's grid metres, as `comp.pos`).
pub const OFF_COMPARTMENT_MIN: usize = 0x00;
pub const OFF_COMPARTMENT_MAX: usize = 0x0C;
pub const OFF_COMPARTMENT_CAPACITY: usize = 0x4c;
pub const OFF_COMPARTMENT_AMOUNTS: usize = 0x50;
pub const OFF_OBJ_WORLD: usize = 0x18; // f64[16] row-major, row vectors
pub const OFF_OBJ_RIGID_BODY: usize = 0xB8; // btRigidBody*
pub const OFF_RB_COM: usize = 0x70; // f64x3 centre of mass (worldTransform origin)
pub const OFF_RB_FLAGS: usize = 0x1A0; // u32, 0x800 = externally driven
pub const OFF_RB_ACTIVATION: usize = 0x1B0; // i32, 2 = sleeping
pub const OFF_RB_LIN_VEL: usize = 0x390; // f64x3
pub const OFF_RB_ANG_VEL: usize = 0x3B0; // f64x3
pub const OFF_RB_TOTAL_TORQUE: usize = 0x480; // f64x3
pub const OFF_RB_ANGULAR_FACTOR: usize = 0x560; // f64x3

// Main in-game camera and per-frame draw interpolation.
pub const OFF_SIM_MAIN_CAMERA: usize = 0x1020;
pub const OFF_CAM_VIEWPROJ_F64: usize = 0x1C8;
pub const OFF_BODY_VEHICLE: usize = 0x1f8; // vehicle*
pub const OFF_BODY_RENDER: usize = 0x270; // f32[16] body -> vehicle (render)
pub const OFF_SIM_FRAME: usize = 0x5C0;
pub const OFF_FRAME_ALPHA: usize = 0x89C; // f32, written each render frame by slot 7
pub const OFF_FRAME_BUILD_NS: usize = 0xED0; // u64, time of the last frame build
pub const OFF_VEHICLE_WORLD_BUILT: usize = 0x210; // f64[16]
pub const OFF_BODY_RENDER_BUILT: usize = 0x2b0; // f32[16]

pub const THRUST_SOURCE_NAMES: [&str; 5] = ["jet", "rocket", "propeller/rotor", "RCS", "water jet"];

// Modular jet component offsets.
pub const JET_THIS_FROM_ARG4: usize = 0x4f0;
pub const OFF_JET_DEF_TYPE: usize = 0xED4;
pub const OFF_JET_RPS: usize = 0x1BC;
pub const OFF_JET_UPSTREAM: usize = 0x408;
pub const OFF_JET_DOWNSTREAM: usize = 0x420;
pub const OFF_JET_THROTTLE: usize = 0x260;
pub const OFF_JET_SHAFT_NET: usize = 0x388;

// Environment fields inside c_scene.
pub const OFF_SCENE_WATER_FIELD: usize = 0x6ac0;
pub const OFF_SCENE_WEATHER: usize = 0xbb000;

// Renderer / view state offsets.
pub const OFF_RENDERER_MAIN_TARGETS: usize = 0x2628;
pub const OFF_TARGET_WIDTH: usize = 0x2C;
pub const OFF_TARGET_HEIGHT: usize = 0x30;
pub const OFF_GBUFFER_DEPTH_TEX: usize = 0x60;
// The G-buffer's colour attachments: a ring of 12-byte entries (texture id first), its size and head.
pub const OFF_GBUFFER_ATTACH_RING: usize = 0x48;
pub const OFF_GBUFFER_ATTACH_CAP: usize = 0x50;
pub const OFF_GBUFFER_ATTACH_HEAD: usize = 0x54;
pub const OFF_VIEW_FEED: usize = 0x828;
pub const OFF_VIEW_EDITOR: usize = 0x83B;
pub const OFF_VIEW_FOG_DENSITY: usize = 0x770;
pub const OFF_VIEW_SUN_COLOR: usize = 0x730;
pub const OFF_VIEW_SUN_INTENSITY: usize = 0x73C;
pub const OFF_VIEW_SUN_DIM_A: usize = 0x8E4;
pub const OFF_VIEW_SUN_DIM_B: usize = 0x8E8;
pub const OFF_VIEW_SUN_DIR: usize = 0x724;
pub const OFF_VIEW_MOON_DIR: usize = 0x740;
pub const OFF_VIEW_MOON_COLOR: usize = 0x74C;
pub const OFF_VIEW_MOON_INTENSITY: usize = 0x758;
pub const OFF_VIEW_AMBIENT_LOW: usize = 0x7B4;
pub const OFF_VIEW_AMBIENT_HIGH: usize = 0x7B8;

// 2D UI roots drawn by `ui_root_draw(ui_root, gl_ctx)` and the flags of what covers the view.
/// Workbench UI root (its UI context is `+0x50`, editor+0x448).
pub const OFF_EDITOR_UI_ROOT: usize = 0x3F8;
/// In-game HUD and dialogs UI root.
pub const OFF_SIM_UI_HUD: usize = 0x1B30;
/// Full-screen map UI root.
pub const OFF_SIM_UI_MAP: usize = 0x3678;
/// u8: 1 = 3D view, 0 = the full-screen map is open.
pub const OFF_SIM_VIEW_3D: usize = 0x3020;
/// In-game dialogs, all 0 while none is open: u8 at `*ptr1+36`, `*ptr2+36`, `b1`, `b2`,
/// `*ptr3+129`, `*ptr4+28`.
pub const OFF_SIM_MODAL_PTR1: usize = 0x3C58;
pub const OFF_SIM_MODAL_PTR2: usize = 0x3C78;
pub const OFF_SIM_MODAL_B1: usize = 0x3C50;
pub const OFF_SIM_MODAL_B2: usize = 0x3C40;
pub const OFF_SIM_MODAL_PTR3: usize = 0x3C48;
pub const OFF_SIM_MODAL_PTR4: usize = 0x3C00;
/// The application's pause / settings UI root: pause interface (u32 `+0x58` != 0 while open),
/// secondary modal (u8 `+0x80` != 0 while open), and the editor and simulation states it serves.
pub const OFF_APP_UI_PAUSE_IFACE: usize = 0x4B0;
pub const OFF_APP_UI_MODAL2: usize = 0x4C0;
pub const OFF_APP_UI_EDITOR: usize = 0x4E0;
pub const OFF_APP_UI_SIM: usize = 0x4F8;

pub const OFF_SETTINGS_AIR_DENSITY: usize = 0xC4; // f32 sea-level air density (1.225)

/// Net client: body transform-stream keyframe ring (message 0x12) and world-space drawn pose.
pub const OFF_BODY_NET_KEYS: usize = 0x80;
pub const BODY_NET_KEY_STRIDE: usize = 144;
pub const OFF_BODY_NET_DRAWN: usize = 0x140;
pub const OFF_BODY_NET_DRAWN_VALID: usize = 0x1C0;
/// The net object (`app_data + 0x280`, lives as long as the game): the host's SteamID64 while a client.
pub const OFF_NET_HOST_STEAM_ID: usize = 0x168;
