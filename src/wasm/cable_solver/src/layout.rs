//! Named slots of the packed f64 records the engine shares with its host.
//!
//! The records stay flat `[f64]` arrays (the C/Wasm ABI views them in
//! place); these constants only name their slots. A vector takes three
//! consecutive slots from its constant, a quaternion (x, y, z, w) four and a
//! 3×3 matrix nine, row-major. Booleans are 0.0 or 1.0.
//!
//! The JavaScript adapter `src/js/cable_joints_3d/rust_physics_engine.js`
//! writes the same layout: change both together.

/// One entity record, `crate::Entity`.
pub mod entity {
    /// World position (vector).
    pub const POSITION: usize = 0;
    /// World orientation (quaternion).
    pub const ORIENTATION: usize = 3;
    /// Position and orientation at the start of the step.
    pub const PREV_POSITION: usize = 7;
    pub const PREV_ORIENTATION: usize = 10;
    /// A body member's pose in its body's frame.
    pub const LOCAL_POSITION: usize = 14;
    pub const LOCAL_ORIENTATION: usize = 17;
    /// The step-start orientation, relative to the parent body when there is
    /// one, that the cable solve measures spin from (quaternion).
    pub const SPIN_REFERENCE: usize = 21;
    /// Inertia tensor and its inverse, in the local frame (3×3).
    pub const INERTIA: usize = 25;
    pub const INV_INERTIA: usize = 34;
    pub const INV_MASS: usize = 43;
    /// Cable plane normal in the local frame: a wheel's or spool's axis.
    pub const CABLE_PLANE_NORMAL_LOCAL: usize = 44;
    /// A position motor's stiffness ∂τ/∂θ, drive and losses together, as the
    /// cable solve linearizes it; and the same times dt².
    pub const MOTOR_STIFFNESS: usize = 47;
    pub const MOTOR_STIFFNESS_DT2: usize = 48;
    /// Bits: `MEMBER_HAS_LOCAL_POSITION`, `MEMBER_HAS_LOCAL_ORIENTATION`.
    pub const MEMBER_FLAGS: usize = 49;
    pub const MEMBER_HAS_LOCAL_POSITION: u32 = 1;
    pub const MEMBER_HAS_LOCAL_ORIENTATION: u32 = 2;
    /// Index of the rigid body this entity is a member of, or −1.
    pub const PARENT: usize = 50;
    pub const HAS_POSITION: usize = 51;
    pub const HAS_ORIENTATION: usize = 52;
    pub const HAS_PREV_POSITION: usize = 53;
    pub const HAS_PREV_ORIENTATION: usize = 54;
    /// Rotates freely as a rigid body in the cable solve.
    pub const ROTATES: usize = 55;
    /// Can spin about its local cable plane normal (it has inverse inertia).
    pub const SPINS: usize = 56;
    /// The motor drives a torque, not a position.
    pub const TORQUE_MODE: usize = 57;
    /// Cable load on a spool, about its axis, from the last solve: damping,
    /// torque and stiffness. `CABLE_LOAD_FLAGS` marks which a torque-mode
    /// motor observed.
    pub const CABLE_LOAD_DAMPING: usize = 58;
    pub const CABLE_LOAD_TORQUE: usize = 59;
    pub const CABLE_LOAD_STIFFNESS: usize = 60;
    /// Coulomb sliding friction coefficient μ for bed/material contact at this
    /// probe or tool (dimensionless, ≤ 0 disables tangential friction).
    pub const CONTACT_FRICTION: usize = 61;
    /// Whether `SPIN_REFERENCE` holds a step-start orientation.
    pub const HAS_SPIN_REFERENCE: usize = 62;
    /// Set when the cable solve moved, rotated or re-posed the member.
    pub const MOVED: usize = 63;
    pub const ROTATED: usize = 64;
    pub const LOCAL_UPDATED: usize = 65;
    /// Multi-turn encoder angle (rad).
    pub const ENCODER_ANGLE: usize = 66;
    pub const HAS_ENCODER: usize = 67;
    /// Bits: `LOAD_TORQUE`, `LOAD_STIFFNESS`, `LOAD_DAMPING`.
    pub const CABLE_LOAD_FLAGS: usize = 68;
    pub const LOAD_TORQUE: u32 = 1;
    pub const LOAD_STIFFNESS: u32 = 2;
    pub const LOAD_DAMPING: u32 = 4;
    pub const VELOCITY: usize = 69;
    pub const ANGULAR_VELOCITY: usize = 72;
    /// Bits of `super::component`.
    pub const COMPONENTS: usize = 75;
    pub const SPOOL_AXIS_LOCAL: usize = 76;
    pub const SPOOL_REFERENCE_ORIENTATION: usize = 79;
    /// A body's pose when its members were last synchronized.
    pub const BODY_SYNCED_POSITION: usize = 83;
    pub const BODY_SYNCED_ORIENTATION: usize = 86;
    /// A cable link's pose when the attachments were last cached.
    pub const PREV_ATTACHMENT_POSITION: usize = 90;
    pub const PREV_ATTACHMENT_ORIENTATION: usize = 93;
    pub const PREV_ATTACHMENT_LOCAL_ORIENTATION: usize = 97;
    pub const CABLE_PLANE_NORMAL: usize = 101;
    pub const RADIUS: usize = 104;
    /// Coefficient of friction μ.
    pub const FRICTION: usize = 105;
    /// Mass a member adds to its body's inertia (NaN: use `MASS`).
    pub const PHYSICAL_MASS: usize = 106;
    /// Stepper motor (rad, Nm, rad/s). The motor's target angle is
    /// `COMMANDED_ANGLE − DELTA_ANGLE`.
    pub const COMMANDED_ANGLE: usize = 107;
    pub const DELTA_ANGLE: usize = 108;
    pub const HOLDING_TORQUE: usize = 109;
    pub const POLE_PAIRS: usize = 110;
    pub const MOTOR_DAMPING: usize = 111;
    pub const MAX_SPEED: usize = 112;
    pub const CLOSED_LOOP: usize = 113;
    pub const TARGET_TORQUE: usize = 114;
    /// Rotor losses and cogging; NaN takes the engine's default.
    pub const WINDAGE: usize = 115;
    pub const COULOMB_FRICTION: usize = 116;
    pub const STICTION_TORQUE: usize = 117;
    pub const STICTION_SPEED: usize = 118;
    pub const COGGING_TORQUE: usize = 119;
    /// Cogging periods per revolution.
    pub const COGGING_PERIODS: usize = 120;
    pub const ENCODER_AXIS: usize = 121;
    pub const MASS: usize = 124;
    /// Electrical cycles the rotor slipped, in either direction, and its
    /// signed net offset now.
    pub const MISSED_STEPS: usize = 125;
    pub const CURRENT_MISSED_STEPS: usize = 126;
    /// Encoder offset: `ENCODER_ANGLE` minus it measures the rotor against
    /// its target (NaN until calibrated).
    pub const MISSED_STEP_ENCODER_OFFSET: usize = 127;
    /// The host's entity id.
    pub const ECS_ID: usize = 128;
    /// Machine index: links split only spans of their own machine.
    pub const MACHINE: usize = 129;
    pub const SERVO_INTEGRAL_TORQUE: usize = 130;
    /// Position among its body's members (negative: not synchronized).
    pub const MEMBER_ORDER: usize = 131;
    pub const SERVO_ERROR: usize = 132;
    pub const HAS_HYBRID_KNOT: usize = 133;
    pub const DRIVE_TORQUE: usize = 134;
    /// Hybrid knot angles the entity holds.
    pub const HYBRID_KNOT_COUNT: usize = 135;
    pub const SERVO_ENGAGED: usize = 136;
    pub const BEARING_TORQUE: usize = 137;
    /// A swivel pulley's fixed entry point and axis, and the entity whose
    /// line feeds it (set each step).
    pub const SWIVEL_ENTRY: usize = 138;
    pub const SWIVEL_AXIS: usize = 141;
    pub const SWIVEL_FEED: usize = 144;
    /// A position motor's loss damper as added inertia, c·dt.
    pub const PASSIVE_DAMPING_DT2: usize = 145;
    /// A position motor's drive stiffness alone, without its losses.
    pub const DRIVE_STIFFNESS: usize = 146;
    /// A position motor's speed when its step starts.
    pub const START_SPEED: usize = 147;
    /// Optional point tool. Zero disables it. The signed face code gives the
    /// outward material normal: ±1 = ±Z, ±2 = ±X, ±3 = ±Y. The default +1
    /// preserves top contact. Plane offsets are signed along that normal (m),
    /// normal compliance in m/N, output reactions in N.
    pub const NOZZLE_ACTIVE: usize = 148;
    pub const TIP_LOCAL: usize = 149;
    pub const MATERIAL_TOP: usize = 152;
    pub const MATERIAL_COMPLIANCE: usize = 153;
    pub const BED_FORCE: usize = 154;
    pub const MATERIAL_FORCE: usize = 155;
    pub const BACKING_TOP: usize = 156;
    pub const BACKING_COMPLIANCE: usize = 157;
    /// Optional spherical bed probe on a rigid member (metres, zero disables).
    pub const BED_RADIUS: usize = 158;
    /// Rigid bed load at this probe alone (BED_FORCE also includes frame probes).
    pub const CONTACT_LOAD: usize = 159;
    /// An open-loop stepper's windings and driver (M1). The chopper's RMS
    /// current setting (A), at which the motor makes `HOLDING_TORQUE`; the
    /// phase resistance (Ω) and inductance (H); and the driver's supply
    /// voltage (V), the most it can put across a phase. NaN in any of them:
    /// an ideal current source, whose torque does not fall with speed.
    pub const DRIVE_CURRENT: usize = 160;
    pub const PHASE_RESISTANCE: usize = 161;
    pub const PHASE_INDUCTANCE: usize = 162;
    pub const SUPPLY_VOLTAGE: usize = 163;
    /// An open-loop stepper's iron losses (M1): a core-loss resistance (Ω)
    /// across each winding's induced voltage. NaN: none.
    pub const CORE_LOSS_RESISTANCE: usize = 164;
    /// State: an open-loop stepper's two phase (magnetizing) currents (A) at
    /// the end of the last step, which the next step starts from. NaN: the
    /// chopper's command (a new world, torque mode, closed loop, no windings).
    pub const WINDING_CURRENT: usize = 165;
    /// A closed-loop motor's servo drive (M2): a field-oriented BLDC drive
    /// with cascaded position, velocity and current loops, as an ODrive.
    /// Motor-side quantities, geared to the spool by `SERVO_GEAR_RATIO`
    /// (motor turns per spool turn). The torque constant (N·m/A); the
    /// current limit (A); the phase resistance (Ω) and inductance (H) and
    /// pole pairs; the bus voltage (V); the current loop's bandwidth (rad/s);
    /// the velocity limit (rad/s); the position gain (1/s), velocity gain
    /// (N·m·s/rad) and velocity integrator gain (N·m/rad). NaN torque
    /// constant: the built-in servo tuned from the motor (`servo`).
    pub const SERVO_TORQUE_CONSTANT: usize = 167;
    pub const SERVO_GEAR_RATIO: usize = 168;
    pub const SERVO_CURRENT_LIMIT: usize = 169;
    pub const SERVO_PHASE_RESISTANCE: usize = 170;
    pub const SERVO_PHASE_INDUCTANCE: usize = 171;
    pub const SERVO_POLE_PAIRS: usize = 172;
    pub const SERVO_BUS_VOLTAGE: usize = 173;
    pub const SERVO_CURRENT_BANDWIDTH: usize = 174;
    pub const SERVO_VELOCITY_LIMIT: usize = 175;
    pub const SERVO_POS_GAIN: usize = 176;
    pub const SERVO_VEL_GAIN: usize = 177;
    pub const SERVO_VEL_INTEGRATOR_GAIN: usize = 178;
    /// State: the servo motor's torque (N·m at the motor) at the end of the
    /// last step, which lags its command through the current loop.
    pub const SERVO_TORQUE: usize = 179;
    /// Per step: the least and most mean drive torque (N·m at the spool) a
    /// closed-loop motor can make this step. Nonzero `SERVO_PRESCRIBED`: a
    /// perfect servo moves the rotor to its target, and the cable solve
    /// cannot turn it.
    pub const SERVO_DRIVE_MIN: usize = 180;
    pub const SERVO_DRIVE_MAX: usize = 181;
    pub const SERVO_PRESCRIBED: usize = 182;
    pub const LEN: usize = 183;
}

/// Bits of `entity::COMPONENTS`: which host components an entity has.
pub mod component {
    pub const VEL: u32 = 1;
    pub const OMEGA: u32 = 2;
    pub const GRAVITY: u32 = 4;
    pub const SPOOL: u32 = 8;
    pub const MOTOR: u32 = 16;
    pub const BODY: u32 = 32;
    pub const INERTIA: u32 = 64;
    pub const MASS: u32 = 128;
    pub const CABLE_LINK: u32 = 256;
    pub const LOCAL_AXIS: u32 = 512;
    pub const RADIUS: u32 = 1024;
    pub const BEARING: u32 = 2048;
    /// A swivel pulley: a wheel whose fork turns about a fixed entry axis
    /// (`entity::SWIVEL_AXIS`) through a fixed entry point
    /// (`entity::SWIVEL_ENTRY`), where the line from its feed
    /// (`entity::SWIVEL_FEED`) arrives along the axis. Its centre and plane
    /// follow the line leaving it.
    pub const SWIVEL: u32 = 4096;
}

/// The world options, `PhysicsWorld::options`.
pub mod options {
    pub const GRAVITY: usize = 0;
    /// Cable layering on spools and its per-step stages.
    pub const LAYERING: usize = 3;
    pub const UPDATE_ATTACHMENTS: usize = 4;
    pub const CLAMP_REST_LENGTH: usize = 5;
    pub const MERGE_JOINTS: usize = 6;
    pub const SPLIT_JOINTS: usize = 7;
    pub const HYBRID_LINK_STATES: usize = 8;
    // Slot 9 is reserved.
    /// The id the next span created by a split takes.
    pub const NEXT_ENTITY_ID: usize = 10;
    /// Retained elongation hysteresis: its fraction of the elastic strain
    /// and its recovery time (s, ≤ 0 keeps it).
    pub const HYSTERESIS_FRACTION: usize = 11;
    pub const HYSTERESIS_RECOVERY_TIME: usize = 12;
    /// Scales an open-loop stepper's holding torque.
    pub const OPEN_LOOP_TORQUE_SCALE: usize = 13;
    /// Runs every position motor closed-loop.
    pub const ALL_CLOSED_LOOP: usize = 14;
    /// The cable solve's time step (NaN: the step's).
    pub const SOLVER_DT: usize = 15;
    /// Encoder axis of entities without one.
    pub const DEFAULT_PLANE_NORMAL: usize = 16;
    /// Nozzle/bed friction override (NaN uses the tool coefficient).
    pub const BED_FRICTION: usize = 19;
    /// Closed-loop servos are this many times faster and stronger than
    /// their drive's parameters: gains, bandwidths and limits scaled
    /// (the integrator gain by its square). +∞: perfect tracking, the rotor
    /// follows its target exactly and a torque command is met exactly.
    /// NaN: 1.
    pub const SERVO_SPEEDUP: usize = 20;
    pub const LEN: usize = 21;
}

/// The header of a path record. `LEN` header slots are followed by
/// `count + 1` link records and `count` segment records.
pub mod path {
    /// Number of segments.
    pub const COUNT: usize = 0;
    pub const ID: usize = 1;
    pub const STIFFNESS_PER_LENGTH: usize = 2;
    /// Rope compliance per unit length, 1/EA (∞: no stiffness).
    pub const COMPLIANCE_PER_LENGTH: usize = 3;
    pub const DAMPING_PER_LENGTH: usize = 4;
    /// Negative for what is no line in the machine, like the spring of a mouse
    /// grab: it touches nothing. Old recordings hold an iteration count here.
    pub const TOUCHES: usize = 5;
    pub const HALF_WIDTH: usize = 6;
    pub const TOTAL_REST_LENGTH: usize = 7;
    pub const MACHINE: usize = 8;
    pub const LEN: usize = 9;
}

/// A link record: where the cable meets an entity.
pub mod link {
    /// One of `super::link_kind`.
    pub const KIND: usize = 0;
    /// Whether the cable winds clockwise.
    pub const CW: usize = 1;
    /// Material stored on the link (m).
    pub const STORED: usize = 2;
    /// A hybrid link's knot angle (NaN: none yet), and its state: 1 when
    /// the engine derived a knot this step, 2 when the host copied a
    /// default knot for the engine to check.
    pub const KNOT_ANGLE: usize = 3;
    pub const KNOT_STATE: usize = 4;
    pub const LEN: usize = 5;
}

/// Values of `link::KIND`.
pub mod link_kind {
    pub const ATTACHMENT: u32 = 0;
    pub const ROLLING: u32 = 1;
    pub const PINHOLE: u32 = 2;
    pub const HYBRID: u32 = 3;
    pub const HYBRID_ATTACHMENT: u32 = 4;
    /// Where the line bends over something it touches. The engine makes and
    /// removes these within a step; hosts never see one.
    pub const CONTACT: u32 = 5;
}

/// A segment record: one span between two links.
pub mod segment {
    /// The host's joint entity id.
    pub const ID: usize = 0;
    /// Entity indices at the two ends: `ENTITY_A + side`.
    pub const ENTITY_A: usize = 1;
    pub const ENTITY_B: usize = 2;
    pub const REST: usize = 3;
    /// World attachment points: `POINT_A + 3 * side`.
    pub const POINT_A: usize = 4;
    pub const POINT_B: usize = 7;
    /// The solve's results, copied from `super::joint`: λ share, tension,
    /// transferred force and force vector.
    pub const LAMBDA: usize = 10;
    pub const TENSION: usize = 11;
    pub const TRANSFER: usize = 12;
    pub const FORCE: usize = 13;
    pub const LEN: usize = 16;
}

/// A solver joint: one segment as the cable solve sees it, `crate::Joint`.
pub mod joint {
    pub const ENTITY_A: usize = 0;
    pub const ENTITY_B: usize = 1;
    /// The entities the ends act on (a member's body, for spans that leave
    /// it): `BODY_A + side`.
    pub const BODY_A: usize = 2;
    pub const BODY_B: usize = 3;
    /// Attachment points in the ends' frames: `LOCAL_A + 3 * side`.
    pub const LOCAL_A: usize = 4;
    pub const LOCAL_B: usize = 7;
    pub const REST: usize = 10;
    /// Spool turned by each end, or −1.
    pub const SPOOL_A: usize = 13;
    pub const SPOOL_B: usize = 18;
    /// The spool's stored winding gradient (m/rad): `STORED_GRAD_A + side`.
    pub const STORED_GRAD_A: usize = 23;
    /// Bits: `SPIN_STORED_GRAD`, `SPIN_STORED_LOAD`, `SPIN_COEFFICIENTS`;
    /// `SPIN_FLAGS_A + side`.
    pub const SPIN_FLAGS_A: usize = 25;
    pub const SPIN_STORED_GRAD: u32 = 1;
    pub const SPIN_STORED_LOAD: u32 = 2;
    pub const SPIN_COEFFICIENTS: u32 = 4;
    /// Neighbouring joints across pinholes that take this one's force, or −1.
    pub const TRANSFER_PREV: usize = 29;
    pub const TRANSFER_NEXT: usize = 30;
    /// Results: λ share, force vector, tension, transferred force and flags.
    pub const LAMBDA: usize = 31;
    pub const FORCE: usize = 32;
    pub const TENSION: usize = 35;
    pub const TRANSFER: usize = 36;
    pub const FLAGS: usize = 37;
    /// The segment's share ρ of its row's tension.
    pub const WEIGHT: usize = 38;
    pub const LEN: usize = 39;
}

/// The scratch record `engine::routing::geometry` fills for `attachment_data`: one
/// block of `END` slots per end (`side * END + field`), then the results.
pub mod attachment {
    /// The end's world centre, and its centre when the attachments were
    /// last cached.
    pub const POSITION: usize = 0;
    pub const PREV: usize = 3;
    pub const NORMAL: usize = 6;
    /// The attachment point the segment held.
    pub const OLD_POINT: usize = 9;
    /// The end's turn about `NORMAL` since the attachments were cached.
    pub const DELTA: usize = 12;
    /// Bits: `HAS_POSITION`, `HAS_PREV`, `HAS_RADIUS`.
    pub const FLAGS: usize = 13;
    pub const HAS_POSITION: u32 = 1;
    pub const HAS_PREV: u32 = 2;
    pub const HAS_RADIUS: u32 = 4;
    pub const RADIUS: usize = 14;
    pub const CW: usize = 15;
    /// Whether the link rolls, is hybrid, or is a hybrid attachment.
    pub const ROLLING: usize = 16;
    pub const HYBRID: usize = 17;
    pub const HYBRID_ATTACHMENT: usize = 18;
    pub const END: usize = 19;
    /// The new attachment points, and whether each was found.
    pub const POINT_A: usize = 38;
    pub const POINT_B: usize = 41;
    pub const HAS_POINT_A: usize = 44;
    pub const HAS_POINT_B: usize = 45;
    pub const LEN: usize = 46;
}
