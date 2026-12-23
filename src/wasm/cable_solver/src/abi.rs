//! Thin ABI only. Native consumers use engine::PhysicsWorld directly.
use crate::{
    engine::{Block, PhysicsWorld, StepError, OPTIONS},
    Entity,
};

// Pointers and lengths come from this module's allocator and scene adapter.
// A world is exclusively borrowed for each call, and is never shared by worlds.
/// # Safety
/// Entity and path buffers must contain valid prepared records and indices.
#[no_mangle]
pub unsafe extern "C" fn engine_create(
    entities: *const Entity,
    count: usize,
    paths: *const f64,
    path_count: usize,
) -> *mut PhysicsWorld {
    let entities = std::slice::from_raw_parts(entities, count).to_vec();
    let mut prepared = Vec::with_capacity(path_count);
    let mut ptr = paths;
    for _ in 0..path_count {
        let len = *ptr as usize;
        ptr = ptr.add(1);
        prepared.push(std::slice::from_raw_parts(ptr, len).to_vec());
        ptr = ptr.add(len);
    }
    Box::into_raw(Box::new(PhysicsWorld::new(entities, prepared)))
}
/// # Safety
/// `world` must be a live engine_create allocation, exclusively owned by caller.
#[no_mangle]
pub unsafe extern "C" fn engine_destroy(world: *mut PhysicsWorld) {
    drop(Box::from_raw(world));
}
/// Zero on success, a positive one-based invalid position, -1 for non-finite
/// arithmetic or -2 for a cable solve that did not converge.
/// # Safety
/// `world` must be live and exclusively owned. Views must not be used during step.
#[no_mangle]
pub unsafe extern "C" fn engine_step(world: *mut PhysicsWorld, dt: f64) -> isize {
    match (*world).step(dt) {
        Ok(()) => 0,
        Err(StepError::InvalidPosition { row }) => row as isize + 1,
        Err(StepError::NonFinite) => -1,
        Err(StepError::Unconverged) => -2,
    }
}
/// Advances up to `count` identical steps, stopping immediately on an error or a
/// topology version change so the host can resynchronize path views. Writes the
/// number of completed steps to `completed` (if non-null) and returns 0 on success
/// or the same error code as `engine_step`.
/// # Safety
/// `world` must be live and exclusively owned. Views must not be used during step.
#[no_mangle]
pub unsafe extern "C" fn engine_step_n(
    world: *mut PhysicsWorld,
    dt: f64,
    count: usize,
    completed: *mut usize,
) -> isize {
    let w = &mut *world;
    let initial_topology = w.topology_version;
    let mut done = 0usize;
    let mut status = 0isize;
    while done < count {
        match w.step(dt) {
            Ok(()) => {
                done += 1;
                if w.topology_version != initial_topology {
                    break;
                }
            }
            Err(StepError::InvalidPosition { row }) => {
                status = row as isize + 1;
                break;
            }
            Err(StepError::NonFinite) => {
                status = -1;
                break;
            }
            Err(StepError::Unconverged) => {
                status = -2;
                break;
            }
        }
    }
    if !completed.is_null() {
        *completed = done;
    }
    status
}
/// # Safety
/// `world` must be live. The view lasts until engine_destroy.
#[no_mangle]
pub unsafe extern "C" fn engine_entities(world: *mut PhysicsWorld) -> *mut Entity {
    (*world).entities.as_mut_ptr()
}
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_entity_count(world: *const PhysicsWorld) -> usize {
    (*world).entities.len()
}
/// # Safety
/// `world` must be live. The view lasts until engine_destroy.
#[no_mangle]
pub unsafe extern "C" fn engine_options(world: *mut PhysicsWorld) -> *mut f64 {
    (*world).options.as_mut_ptr()
}
/// # Safety
/// `world` must be live; `index` is in 0..path_count. Refresh after topology edits.
#[no_mangle]
pub unsafe extern "C" fn engine_path(world: *mut PhysicsWorld, index: usize) -> *mut f64 {
    (*world).path_data(index).as_mut_ptr()
}
/// # Safety
/// `world` must be live; `index` is in 0..path_count.
#[no_mangle]
pub unsafe extern "C" fn engine_path_len(world: *mut PhysicsWorld, index: usize) -> usize {
    (*world).path_data(index).len()
}
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_topology_version(world: *const PhysicsWorld) -> u32 {
    (*world).topology_version
}
#[no_mangle]
pub extern "C" fn engine_options_len() -> usize {
    OPTIONS
}
/// # Safety
/// `world` must be live; `index` is in `0..path_count`.
#[no_mangle]
pub unsafe extern "C" fn engine_set_cable_spool_params(
    world: *mut PhysicsWorld,
    index: usize,
    radial_flattening: f64,
    strained_mode: f64,
    init_storage_tension: f64,
) {
    (*world).set_cable_spool_params_raw(index, radial_flattening, strained_mode, init_storage_tension);
}
/// # Safety
/// `world` must be live; `index` is in `0..path_count`.
#[no_mangle]
pub unsafe extern "C" fn engine_set_cable_series_compliance(
    world: *mut PhysicsWorld,
    index: usize,
    series_compliance: f64,
) {
    (*world).set_cable_series_compliance(index, series_compliance);
}
/// Lets lines touch a bed centred on the origin, with these half extents and
/// this top as seen by the centre of a line lying there. A half extent that is
/// not positive takes the bed away.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_set_line_contact(world: *mut PhysicsWorld, half_x: f64, half_y: f64, top: f64, friction: f64) {
    (*world).set_line_contact(bed(half_x, half_y, top), friction);
}
fn bed(half_x: f64, half_y: f64, top: f64) -> Option<Block> {
    (half_x > 0.0 && half_y > 0.0 && top.is_finite()).then_some(Block { low: [-half_x, -half_y], high: [half_x, half_y], top })
}
/// Writes up to `cap` values of `PhysicsWorld::line_contacts` and returns how
/// many there are.
/// # Safety
/// `world` must be live and `out` must point to at least `cap` writable f64s.
#[no_mangle]
pub unsafe extern "C" fn engine_line_contacts(world: *const PhysicsWorld, out: *mut f64, cap: usize) -> usize {
    let contacts = (*world).line_contacts();
    let n = contacts.len().min(cap);
    if n > 0 && !out.is_null() {
        std::ptr::copy_nonoverlapping(contacts.as_ptr(), out, n);
    }
    contacts.len()
}
/// `PhysicsWorld::bed_lines`.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_bed_lines(world: *const PhysicsWorld) -> u32 {
    (*world).bed_lines() as u32
}
/// Like `engine_set_line_contact`, for lines as they are drawn.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_show_line_contact(world: *mut PhysicsWorld, half_x: f64, half_y: f64, top: f64, friction: f64) {
    (*world).show_line_contact(bed(half_x, half_y, top), friction);
}
/// Whether a line may be inside a block: see `PhysicsWorld::lines_inside`.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_lines_inside(world: *const PhysicsWorld, low_x: f64, low_y: f64, high_x: f64, high_y: f64, top: f64) -> u32 {
    (*world).lines_inside(&Block { low: [low_x, low_y], high: [high_x, high_y], top }).into()
}
/// Raises `len` / 3 cells of the print: see `PhysicsWorld::raise_print`, or
/// `raise_shown_print` with `shown`.
/// # Safety
/// `world` must be live and `cells` must point to `len` readable f64s.
#[no_mangle]
pub unsafe extern "C" fn engine_raise_print(world: *mut PhysicsWorld, cells: *const f64, len: usize, shown: u32) {
    if len > 0 && !cells.is_null() {
        let cells = std::slice::from_raw_parts(cells, len);
        if shown != 0 { (*world).raise_shown_print(cells) } else { (*world).raise_print(cells) }
    }
}
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_clear_print(world: *mut PhysicsWorld, shown: u32) {
    if shown != 0 { (*world).clear_shown_print() } else { (*world).clear_print() }
}
/// Finds `PhysicsWorld::line_bends` and returns how many values there are.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_line_bends(world: *mut PhysicsWorld) -> usize {
    (*world).line_bends().len()
}
/// The values that `engine_line_bends` found, valid until its next call.
/// # Safety
/// `world` must be live.
#[no_mangle]
pub unsafe extern "C" fn engine_line_bends_data(world: *const PhysicsWorld) -> *const f64 {
    (*world).last_line_bends().as_ptr()
}
/// # Safety
/// `world` must be live; `index` is in `0..path_count`.
#[no_mangle]
pub unsafe extern "C" fn engine_spool_state_len(world: *const PhysicsWorld, index: usize) -> usize {
    (*world).export_spool_state(index).len()
}
/// # Safety
/// `world` must be live and `out` must point to at least `cap` writable f64s.
#[no_mangle]
pub unsafe extern "C" fn engine_export_spool_state(
    world: *const PhysicsWorld,
    index: usize,
    out: *mut f64,
    cap: usize,
) -> usize {
    let state = (*world).export_spool_state(index);
    let n = state.len().min(cap);
    if n > 0 && !out.is_null() {
        std::ptr::copy_nonoverlapping(state.as_ptr(), out, n);
    }
    n
}
/// # Safety
/// `world` must be live and `data` must point to `len` readable f64s when `len > 0`.
#[no_mangle]
pub unsafe extern "C" fn engine_import_spool_state(
    world: *mut PhysicsWorld,
    index: usize,
    data: *const f64,
    len: usize,
    reactions_restored: u32,
) -> u32 {
    if len == 0 || data.is_null() {
        return 0;
    }
    let slice = std::slice::from_raw_parts(data, len);
    u32::from((*world).import_spool_state(index, slice, reactions_restored != 0))
}
/// # Safety
/// `world` must be live; `index` is in `0..path_count`, `side` is `0` or `1`.
#[no_mangle]
pub unsafe extern "C" fn engine_spool_geom_stored(
    world: *const PhysicsWorld,
    index: usize,
    side: usize,
) -> f64 {
    (*world).spool_geom_stored(index, side)
}
/// # Safety
/// `world` must be live; `index` is in `0..path_count`, `side` is `0` or `1`.
#[no_mangle]
pub unsafe extern "C" fn engine_predict_spool_stored_after_rotation(
    world: *const PhysicsWorld,
    index: usize,
    side: usize,
    delta_angle: f64,
    layering: u32,
) -> f64 {
    (*world).predict_spool_stored_after_rotation(index, side, delta_angle, layering != 0)
}
