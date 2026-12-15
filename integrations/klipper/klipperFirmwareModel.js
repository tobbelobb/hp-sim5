export const STEP_PIN_AXIS_MAP = {
    'gpio0': 'A',
    'gpio3': 'B',
    'gpio6': 'C',
    'gpio9': 'D',
    'gpio12': 'I',
    'gpio15': 'J',
    'gpio18': 'L',
    'gpio21': 'O',
    'gpio24': 'E',
};

// Simulator spool axis of each winch anchor, in Klipper's anchor order
// (stepper_a, stepper_b, ...). This is the axis the upload path reaches through
// the step pins above. E is the extruder, never an anchor.
export const ANCHOR_SPOOL_AXES = ['A', 'B', 'C', 'D', 'I', 'J', 'L', 'O'];

export const DEFAULT_AXIS_ORDER = ['A', 'B', 'C', 'D', 'E', 'I', 'J', 'L', 'O'];
export const STEP_ANGLE_RAD = (2 * Math.PI) / (200 * 16); // 200 steps/rev, 16 microsteps
export const MCU_CLOCK_HZ_KLIPPER_HOST = 50_000_000;

const EXTRUDER_ROTATION_DISTANCE_MM = 33.5;
export const EXTRUDER_MM_PER_STEP_KLIPPER = EXTRUDER_ROTATION_DISTANCE_MM / (200 * 16);

// Klipper's winch kinematics names anchor i `stepper_<a + i>`. Returns that
// anchor index, or null for any other stepper name.
export function mapStepperNameToAnchorIndex(stepperName) {
    const match = String(stepperName || '').trim().toLowerCase().match(/^stepper_([a-z])$/);
    if (!match) return null;
    const index = match[1].charCodeAt(0) - 'a'.charCodeAt(0);
    return index < ANCHOR_SPOOL_AXES.length ? index : null;
}

// Simulator axis driven by a Klipper stepper. Anchors map by index to the
// simulator spools (stepper_e is anchor 5, spool I), as the step pins do on the
// upload path. Letters are not shared: simulator axis E is the extruder.
export function mapStepperNameToAxis(stepperName) {
    const normalized = String(stepperName || '').trim().toLowerCase();
    if (!normalized) return null;
    if (normalized === 'extruder' || normalized.startsWith('extruder_stepper')) return 'E';
    const anchorIndex = mapStepperNameToAnchorIndex(normalized);
    return anchorIndex === null ? null : ANCHOR_SPOOL_AXES[anchorIndex];
}
