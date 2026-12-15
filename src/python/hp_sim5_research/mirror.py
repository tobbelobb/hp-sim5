"""Detached observation model for the Rust physics worker.

Python never advances physics. This module only stores the latest worker state so
telemetry, recording, encoder reads and tests share one small data model.
"""
from __future__ import annotations

import re

import numpy as np


def vec(values) -> np.ndarray:
    return np.asarray(values, dtype=float)


class Quaternion:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = float(x), float(y), float(z), float(w)

    def as_xyzw(self):
        return [self.x, self.y, self.z, self.w]


class _Component:
    def __init__(self, **values):
        self.__dict__.update(values)


_COMPONENT_NAMES = (
    'PositionComponent', 'PrevFinalPosComponent', 'VelocityComponent', 'AngularVelocityComponent',
    'OrientationComponent', 'PrevFinalOrientationComponent', 'EncoderComponent', 'RigidBodyMemberComponent',
    'StepperMotorComponent', 'CableJointComponent', 'CablePathComponent', 'ExtruderComponent',
    'RadiusComponent', 'MachineTagComponent', 'SceneEntityInfoComponent', 'RenderableComponent',
    'SpoolStateComponent', 'RigidBodyComponent',
)
COMPONENTS = {name: type(name, (_Component,), {}) for name in _COMPONENT_NAMES}
globals().update(COMPONENTS)

VECTOR_FIELDS = {'pos', 'vel', 'omega', 'local_position', 'attachment_point_a_world', 'attachment_point_b_world', 'constraint_force'}
QUATERNION_FIELDS = {'quaternion', 'local_orientation'}
_MACHINE_VEC_FIELDS = {'machine_effector_centers', 'machine_centers', 'machine_tips', 'machine_cold_ends'}


def _decode(key, value):
    if value is None:
        return None
    if key in VECTOR_FIELDS:
        return vec(value)
    if key in QUATERNION_FIELDS:
        return Quaternion(*value)
    if key in _MACHINE_VEC_FIELDS:
        return {machine: vec(pos) for machine, pos in value.items()}
    if key == 'extrusions':
        return [{**record, 'pos': vec(record['pos'])} for record in value]
    return value


class World:
    def __init__(self):
        self.entities: dict = {}
        self.components: dict = {}
        self.resources: dict = {}

    def query(self, component_classes):
        stores = [self.components.get(c) for c in component_classes]
        if any(s is None for s in stores):
            return []
        stores.sort(key=len)
        return [e for e in stores[0] if all(e in s for s in stores[1:])]

    def get_component(self, entity, component_class):
        store = self.components.get(component_class)
        return None if store is None else store.get(entity)

    def has_component(self, entity, component_class):
        store = self.components.get(component_class)
        return bool(store and entity in store)

    def add_component(self, entity, component):
        self.components.setdefault(type(component), {})[entity] = component
        self.entities.setdefault(entity, set()).add(type(component))

    def get_resource(self, key):
        return self.resources.get(key)

    def set_resource(self, key, value):
        self.resources[key] = value

    def clear(self):
        self.entities.clear()
        self.components.clear()


def apply_state(world: World, state: dict, *, scene_generation=None):
    """Replace detached observations with one worker state snapshot."""
    world.set_resource('forceObservation', state.get('forceObservation'))
    seen = set()
    for name, rows in state.get('components', []):
        cls = COMPONENTS.get(name)
        if cls is None:
            continue
        store = world.components.setdefault(cls, {})
        for entity, values in rows:
            seen.add((entity, cls))
            comp = store.get(entity)
            if comp is None:
                comp = store[entity] = cls()
                world.entities.setdefault(entity, set()).add(cls)
            for key, value in values.items():
                setattr(comp, key, _decode(key, value))
    for cls, store in world.components.items():
        for entity in [e for e in store if (e, cls) not in seen]:
            del store[entity]
            world.entities.get(entity, set()).discard(cls)
    for entity in [e for e, cs in world.entities.items() if not cs]:
        del world.entities[entity]
    for key in ('enableLayering', 'layeringFrictionEffectiveRadius', 'layeringRenderWraps'):
        if key in state.get('layering_flags', {}):
            world.set_resource(key, state['layering_flags'][key])
    gen = state.get('scene_generation') if scene_generation is None else scene_generation
    if gen is not None:
        world.set_resource('sceneGeneration', gen)
    return world


class RemoteSpoolSystem:
    """Command queue mirror. The Rust worker owns execution."""

    def __init__(self):
        self.commands = []
        self.axis_to_entity = {}
        self._queue_length = 0

    def add_command(self, command):
        self.commands.append(command)
        # The queue counts physics steps. Idle holds the targets for the requested number of steps.
        self._queue_length += command['steps'] if command.get('type') == 'Idle' else 1

    def clear_command_queue(self):
        self.commands = []
        self._queue_length = 0

    def set_queue_length(self, value):
        self._queue_length = int(value)

    def get_queue_length(self):
        return self._queue_length


def entity_name(world, entity):
    info = world.get_component(entity, SceneEntityInfoComponent)
    return info.name if info is not None and info.name else f'entity {entity}'


def machine_id(world, entity):
    tag = world.get_component(entity, MachineTagComponent)
    return tag.id if tag is not None and tag.id else 'default'


def world_position(world, entity):
    pos = world.get_component(entity, PositionComponent)
    return None if pos is None else np.asarray(pos.pos, dtype=float)


def world_orientation(world, entity):
    ori = world.get_component(entity, OrientationComponent)
    return Quaternion(*ori.quaternion.as_xyzw()) if ori is not None else None


def _path_part(value):
    return re.sub(r'[^a-zA-Z0-9_.-]', '_', str(value))


def entity_key(world, entity):
    return f'{_path_part(machine_id(world, entity))}/{_path_part(entity_name(world, entity))}'


def _is_anchor(world, entity):
    info = world.get_component(entity, SceneEntityInfoComponent)
    return info is not None and 'Anchor' in (info.tags or [])


def _frame_path(world, entity):
    member = world.get_component(entity, RigidBodyMemberComponent)
    name = _path_part(entity_name(world, entity))
    if member is not None:
        return f'{_frame_path(world, member.body_entity)}/members/{name}'
    return f"world/machines/{_path_part(machine_id(world, entity))}/{'anchors' if _is_anchor(world, entity) else 'bodies'}/{name}"


def capture_snapshot(world):
    frames = []
    for entity in world.query([PositionComponent]):
        member = world.get_component(entity, RigidBodyMemberComponent)
        pos = member.local_position if member is not None else world_position(world, entity)
        ori = member.local_orientation if member is not None else world_orientation(world, entity)
        frames.append({
            'path': _frame_path(world, entity), 'name': entity_name(world, entity),
            'position': pos.tolist(), 'quaternion': (ori or Quaternion()).as_xyzw(),
            'kind': 'anchor' if _is_anchor(world, entity) else 'body',
        })
    for entity in world.query([ExtruderComponent]):
        extruder = world.get_component(entity, ExtruderComponent)
        for machine, center in getattr(extruder, 'machine_effector_centers', {}).items():
            orientation = getattr(extruder, 'machine_effector_orientations', {}).get(machine, [0., 0., 0., 1.])
            frames.append({
                'path': f'world/machines/{_path_part(machine)}/effector',
                'name': 'Effector',
                'position': center.tolist(),
                'quaternion': orientation,
                'kind': 'effector',
            })
    cables = []
    for entity in world.query([CablePathComponent]):
        path = world.get_component(entity, CablePathComponent)
        segments = []
        for joint_id in path.joint_entities:
            joint = world.get_component(joint_id, CableJointComponent)
            if joint is None:
                continue
            a, b = np.asarray(joint.attachment_point_a_world), np.asarray(joint.attachment_point_b_world)
            delta = b - a
            length = float(np.linalg.norm(delta))
            force = max(0., joint.constraint_force_magnitude or 0., joint.transferred_constraint_force_magnitude or 0.)
            segments.append({
                'name': _path_part(entity_name(world, joint_id)), 'points': [a.tolist(), b.tolist()],
                'rest_length': joint.rest_length, 'geometric_length': length, 'force_n': force,
                'force_vector_n': (delta * (force / length) if length > 0 else np.zeros(3)).tolist(), 'origin': a.tolist(),
            })
        guides = sum(path.stored[1:-1]) if path.stored else 0.
        actual = sum(s['rest_length'] for s in segments) + guides
        geometric = sum(s['geometric_length'] for s in segments) + guides
        target_delta = getattr(path, 'target_length_delta', None)
        commanded = None if target_delta is None else actual + target_delta
        render = world.get_component(path.joint_entities[0], RenderableComponent) if path.joint_entities else None
        cables.append({
            'machine': _path_part(machine_id(world, entity)), 'name': _path_part(entity_name(world, entity)),
            'color': render.color if render is not None and render.color else '#ffff00',
            'segments': segments,
            'lengths': {'commanded': commanded, 'actual': actual, 'geometric': geometric,
                        'error': None if commanded is None else actual - commanded, 'stretch': geometric - actual},
        })
    return {'frames': frames, 'cables': cables}


def sample(world, step, dt):
    snapshot = capture_snapshot(world)
    motors = []
    for entity in world.query([StepperMotorComponent]):
        motor = world.get_component(entity, StepperMotorComponent)
        encoder = world.get_component(entity, EncoderComponent)
        axis = world.get_component(entity, SpoolStateComponent)
        measured = None if encoder is None else encoder.angle - (motor.missed_step_encoder_offset or 0.)
        target = motor.commanded_angle - motor.delta_angle
        motors.append({
            'name': entity_name(world, entity), 'axis': getattr(axis, 'axis', None),
            'mode': 'torque' if motor.torque_mode else 'position',
            'target_angle_rad': None if motor.torque_mode else target,
            'encoder_angle_rad': None if encoder is None else encoder.angle,
            'diagnostic_encoder_angle_rad': measured,
            'diagnostic_encoder_offset_rad': motor.missed_step_encoder_offset or 0.,
            'tracking_error_rad': None if motor.torque_mode or measured is None else measured - target,
            'missed_step_slips': motor.missed_steps,
        })
    return {
        'step': step, 'sim_time_s': step * dt,
        'effectors': [f for f in snapshot['frames'] if f['kind'] == 'effector'],
        'motors': motors,
        'cables': [{'name': f"{c['machine']}/{c['name']}", 'lengths_m': c['lengths'],
                    'segment_forces_n': [s['force_n'] for s in c['segments']]} for c in snapshot['cables']],
    }
