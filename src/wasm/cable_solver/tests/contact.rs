use hp_sim5_cable_solver::engine::PhysicsWorld;
use hp_sim5_cable_solver::layout::{component, entity as ent, options as opt};
use hp_sim5_cable_solver::{Entity, E};

fn tool_entity(z: f64, compliance: f64, x: f64, mu: f64) -> Entity {
    let mut e = [0.0; E];
    e[ent::PARENT] = -1.0;
    e[ent::HAS_POSITION] = 1.0;
    e[ent::HAS_PREV_POSITION] = 1.0;
    e[ent::HAS_ORIENTATION] = 1.0;
    e[ent::HAS_PREV_ORIENTATION] = 1.0;
    e[ent::ROTATES] = 1.0;
    e[ent::ORIENTATION + 3] = 1.0;
    e[ent::PREV_ORIENTATION + 3] = 1.0;
    e[ent::MASS] = 1.0;
    e[ent::INV_MASS] = 1.0;
    e[ent::INERTIA] = 1.0;
    e[ent::INERTIA + 4] = 1.0;
    e[ent::INERTIA + 8] = 1.0;
    e[ent::INV_INERTIA + 4] = 1.0;
    e[ent::COMPONENTS] = (component::VEL | component::OMEGA | component::MASS | component::INERTIA) as f64;
    e[ent::NOZZLE_ACTIVE] = 1.0;
    e[ent::TIP_LOCAL] = x;
    e[ent::TIP_LOCAL + 2] = -0.1;
    e[ent::POSITION + 2] = z + 0.1;
    e[ent::PREV_POSITION + 2] = z + 0.1;
    e[ent::MATERIAL_TOP] = 0.001;
    e[ent::MATERIAL_COMPLIANCE] = compliance;
    e[ent::CONTACT_FRICTION] = mu;
    e
}

fn world_with(entities: Vec<Entity>, gz: f64) -> PhysicsWorld {
    let mut world = PhysicsWorld::new(entities, Vec::new());
    world.options[opt::GRAVITY + 2] = gz;
    world.options[opt::SOLVER_DT] = f64::NAN;
    world
}

#[test]
fn loaded_tip_opposes_sliding_without_reversing_or_damping_normal_motion() {
    let dt = 0.002;
    let mut free = tool_entity(0.002, 0.001, 0.0, 0.2);
    free[ent::VELOCITY] = 1.0;
    free[ent::VELOCITY + 2] = 0.2;
    let mut w = world_with(vec![free], 0.0);
    w.step(dt).unwrap();
    assert!((w.entities[0][ent::VELOCITY] - 1.0).abs() < 1e-12);
    assert!((w.entities[0][ent::VELOCITY + 2] - 0.2).abs() < 1e-12);

    // Loaded against a compliant bead (no rigid bed contact): sliding friction
    // opposes vx and induces pitch omega without damping vz, and respects mu.
    let mut bead_hit = tool_entity(0.0005, 0.001, 0.0, 0.2);
    bead_hit[ent::VELOCITY] = 1.0;
    bead_hit[ent::VELOCITY + 2] = 0.0;
    let mut w_fric = world_with(vec![bead_hit], 0.0);
    w_fric.step(dt).unwrap();
    let e_fric = w_fric.entities[0];
    assert!(e_fric[ent::MATERIAL_FORCE] > 0.0);
    assert_eq!(e_fric[ent::BED_FORCE], 0.0);
    assert!(e_fric[ent::VELOCITY] < 1.0);
    assert!(e_fric[ent::ANGULAR_VELOCITY + 1] > 0.0);

    // Same bead contact with mu = 0 produces identical normal response and no horizontal drag.
    let mut no_fric = tool_entity(0.0005, 0.001, 0.0, 0.0);
    no_fric[ent::VELOCITY] = 1.0;
    no_fric[ent::VELOCITY + 2] = 0.0;
    let mut w_zero = world_with(vec![no_fric], 0.0);
    w_zero.step(dt).unwrap();
    let e_zero = w_zero.entities[0];
    assert_eq!(e_zero[ent::VELOCITY], 1.0);
    assert!((e_fric[ent::VELOCITY + 2] - e_zero[ent::VELOCITY + 2]).abs() < 1e-12);

    // Slow horizontal sliding arrests cleanly without reversing.
    let mut slow = tool_entity(-0.001, 0.001, 0.0, 0.2);
    slow[ent::ROTATES] = 0.0;
    slow[ent::VELOCITY] = 0.001;
    let mut w_slow = world_with(vec![slow], 0.0);
    w_slow.step(dt).unwrap();
    assert!(w_slow.entities[0][ent::VELOCITY].abs() < 1e-12);
}

#[test]
fn unilateral_bed_and_soft_layer_share_the_load() {
    let dt = 0.002;
    let mut free = world_with(vec![tool_entity(0.002, 0.001, 0.0, 0.2)], 0.0);
    free.step(dt).unwrap();
    assert_eq!(free.entities[0][ent::BED_FORCE] + free.entities[0][ent::MATERIAL_FORCE], 0.0);

    let mut hit = world_with(vec![tool_entity(-0.001, 0.001, 0.0, 0.2)], 0.0);
    hit.step(dt).unwrap();
    let e = hit.entities[0];
    assert!((e[ent::POSITION + 2] - 0.1).abs() < 1e-10);
    assert!((e[ent::MATERIAL_FORCE] - 1.0).abs() < 1e-6);
    assert!((e[ent::BED_FORCE] - 249.0).abs() < 1e-6);
}

#[test]
fn curing_bead_with_effective_top_holds_resting_nozzle_and_resists_new_compression() {
    let dt = 0.002;
    let g = -10.0;
    let mut e = tool_entity(0.0005, 1.0 / 1000.0, 0.0, 0.2);
    e[ent::COMPONENTS] = (component::VEL | component::GRAVITY | component::MASS) as f64;
    e[ent::ROTATES] = 0.0;
    // Resting in static equilibrium at tip z = 0.0005 with F = m*|g| = 10 N -> top = 0.0105.
    e[ent::MATERIAL_TOP] = 0.0105;
    let mut w = world_with(vec![e], g);
    w.step(dt).unwrap();
    let z0 = w.entities[0][ent::POSITION + 2] - 0.1;
    let f0 = w.entities[0][ent::MATERIAL_FORCE];
    assert!((f0 - 10.0).abs() < 1e-4);

    // Stiffen the bead from 1000 to 50000 N/m while keeping the resting force unchanged
    // by moving the effective top to tip_z + F_prev / k_new.
    let k_new = 50_000.0;
    w.entities[0][ent::MATERIAL_COMPLIANCE] = 1.0 / k_new;
    w.entities[0][ent::MATERIAL_TOP] = z0 + f0 / k_new;
    for _ in 0..20 {
        w.step(dt).unwrap();
    }
    let z1 = w.entities[0][ent::POSITION + 2] - 0.1;
    assert!((z1 - z0).abs() < 1e-6, "resting nozzle rose by {} m", z1 - z0);
    assert!((w.entities[0][ent::MATERIAL_FORCE] - 10.0).abs() < 1e-3);

    // Additional downward compression experiences the full cured stiffness.
    w.entities[0][ent::POSITION + 2] -= 0.0001;
    w.entities[0][ent::PREV_POSITION + 2] = w.entities[0][ent::POSITION + 2];
    w.entities[0][ent::VELOCITY + 2] = 0.0;
    w.step(dt).unwrap();
    assert!(w.entities[0][ent::MATERIAL_FORCE] > 14.0);

    // An offset bed hit applies torque.
    let mut tilted = world_with(vec![tool_entity(-0.001, 0.0, 0.1, 0.2)], 0.0);
    tilted.step(dt).unwrap();
    assert!(tilted.entities[0][ent::ORIENTATION + 1] < 0.0);
}

#[test]
fn nozzle_starting_below_bed_settles_without_rebounding() {
    let dt = 0.002;
    let mut e = tool_entity(-0.00025, 0.0, 0.0, 0.2);
    e[ent::COMPONENTS] = (component::VEL | component::OMEGA | component::GRAVITY | component::MASS | component::INERTIA) as f64;
    let mut w = world_with(vec![e], -9.82);
    for _ in 0..20 {
        w.step(dt).unwrap();
        let tip_z = w.entities[0][ent::POSITION + 2] - 0.1;
        assert!(tip_z >= -1e-9 && tip_z < 1e-6, "unexpected tip z {tip_z}");
        assert!(w.entities[0][ent::VELOCITY + 2] <= 1e-6);
    }
}

#[test]
fn fixed_tool_below_bed_does_not_fail_to_converge() {
    let mut e = tool_entity(-0.001, 0.0, 0.0, 0.2);
    e[ent::MASS] = 0.0;
    e[ent::INV_MASS] = 0.0;
    e[ent::ROTATES] = 0.0;
    e[ent::INV_INERTIA + 4] = 0.0;
    let mut w = world_with(vec![e], 0.0);
    w.step(0.002).unwrap();
    assert_eq!(w.entities[0][ent::BED_FORCE], 0.0);
}

#[test]
fn orphan_bed_probe_without_parent_does_not_panic() {
    let mut e = tool_entity(-0.001, 0.0, 0.0, 0.2);
    e[ent::BED_RADIUS] = 0.004;
    e[ent::PARENT] = -1.0;
    e[ent::VELOCITY] = 0.5;
    let mut w = world_with(vec![e], 0.0);
    w.step(0.002).unwrap();
    assert!(w.entities[0][ent::BED_FORCE] > 0.0);
}

#[test]
fn wall_contact_uses_signed_distance_and_the_rotated_tip_lever_arm() {
    let dt = 0.002;
    for sign in [-1.0, 1.0] {
        let mut e = tool_entity(0.01, 1.0 / 50000.0, 0.0, 0.0);
        e[ent::NOZZLE_ACTIVE] = sign * 2.0;
        e[ent::MATERIAL_TOP] = -0.02;
        e[ent::POSITION] = -sign * 0.0195;
        e[ent::VELOCITY] = -sign * 0.5;
        let mut w = world_with(vec![e], 0.0);
        w.step(dt).unwrap();
        let e = &w.entities[0];
        // Predicted overlap 0.5 mm, unit mass and Iy, 100 mm below the COM.
        let force = 0.0005 / (1.0 / 50000.0 + dt * dt * (1.0 + 0.1 * 0.1));
        assert!((e[ent::MATERIAL_FORCE] - force).abs() < 1e-9);
        assert!((e[ent::VELOCITY] - sign * (force * dt - 0.5)).abs() < 1e-10);
        assert!((e[ent::ANGULAR_VELOCITY + 1] + sign * 0.1 * force * dt).abs() < 1e-10);
        assert!(e[ent::VELOCITY + 2].abs() < 1e-12);
        assert_eq!(e[ent::BED_FORCE], 0.0);
    }
}

#[test]
fn wall_friction_opposes_vertical_slip_without_damping_the_normal() {
    let dt = 0.002;
    let mut e = tool_entity(0.01, 0.001, 0.0, 0.2);
    e[ent::ROTATES] = 0.0;
    e[ent::NOZZLE_ACTIVE] = 3.0;
    e[ent::MATERIAL_TOP] = 0.0;
    e[ent::VELOCITY + 1] = -0.2;
    e[ent::VELOCITY + 2] = -0.1;
    let mut w = world_with(vec![e], 0.0);
    w.step(dt).unwrap();
    let e = &w.entities[0];
    let impulse = e[ent::MATERIAL_FORCE] * dt;
    assert!(impulse > 0.0);
    assert!((e[ent::VELOCITY + 1] + 0.2 - impulse).abs() < 1e-12);
    assert!((e[ent::VELOCITY + 2] + 0.1 - 0.2 * impulse).abs() < 1e-12);
}

#[test]
fn frame_bed_load_does_not_arrest_a_clear_nozzle() {
    let mut body = tool_entity(0.05, 0.0, 0.0, 0.0);
    body[ent::VELOCITY + 2] = 0.1;
    body[ent::ANGULAR_VELOCITY + 1] = 2.0;
    let mut probe = [0.0; E];
    probe[ent::PARENT] = 0.0;
    probe[ent::BED_RADIUS] = 0.004;
    probe[ent::LOCAL_POSITION] = 0.1;
    probe[ent::LOCAL_POSITION + 2] = -0.146;
    let mut w = world_with(vec![body, probe], 0.0);
    w.step(0.002).unwrap();
    assert!(w.entities[0][ent::BED_FORCE] > 0.0);
    assert_eq!(w.entities[0][ent::CONTACT_LOAD], 0.0);
    assert!(w.entities[0][ent::VELOCITY + 2] >= 0.1);
}

#[test]
fn simultaneous_wall_and_bed_loads_have_independent_friction_limits() {
    let dt = 0.002;
    let mut e = tool_entity(-0.0001, 0.001, 0.0, 0.2);
    e[ent::ROTATES] = 0.0;
    e[ent::NOZZLE_ACTIVE] = -2.0;
    e[ent::MATERIAL_TOP] = 0.0;
    e[ent::VELOCITY] = 0.3;
    e[ent::VELOCITY + 1] = 0.5;
    let mut w = world_with(vec![e], 0.0);
    w.options[opt::BED_FRICTION] = 0.0;
    w.step(dt).unwrap();
    let e = &w.entities[0];
    let wall = e[ent::MATERIAL_FORCE] * dt;
    assert!(wall > 0.0 && e[ent::BED_FORCE] > 0.0);
    assert!((e[ent::VELOCITY] - 0.3 + wall).abs() < 1e-12);
    assert!((e[ent::VELOCITY + 1] - 0.5 + 0.2 * wall).abs() < 1e-12);
    assert!(e[ent::VELOCITY + 2].abs() < 1e-12);
}

#[test]
fn bed_holds_below_breakaway_and_removes_only_coulomb_work_in_sliding() {
    for substeps in [1, 4, 16] {
        for (drive, speed) in [(1.0, 0.0), (3.0, 0.01), (0.0, 0.3)] {
            let mut e = tool_entity(0.0, 0.001, 0.0, 0.2);
            e[ent::COMPONENTS] += component::GRAVITY as f64;
            e[ent::ROTATES] = 0.0;
            e[ent::MATERIAL_TOP] = 0.0;
            e[ent::VELOCITY] = speed;
            let mut w = world_with(vec![e], -10.0);
            w.options[opt::GRAVITY] = drive;
            w.options[opt::BED_FRICTION] = 0.2;
            for _ in 0..50 * substeps {
                let before = w.entities[0][ent::VELOCITY];
                w.step(0.002 / substeps as f64).unwrap();
                if drive == 0.0 {
                    assert!(w.entities[0][ent::VELOCITY].abs() <= before.abs());
                }
            }
            // 1 kg, 10 N normal load, so sliding costs 2 N.
            let expected = (speed + (drive - 2.0_f64) * 0.1).max(0.0);
            assert!((w.entities[0][ent::VELOCITY] - expected).abs() < 1e-9);
            if speed == 0.0 {
                assert!(w.entities[0][ent::POSITION].abs() < 1e-12);
            }
        }
    }
}
