# HP5r film recording

Use one Rerun recording per uninterrupted simulation, in metres and radians, with one native step per row. Motion through an edit is a separate list of sample indices. Keep the uncut simulation available for running the vibration model, tracking material and synthesizing the motors before time compression.

| Raw source | Rerun entity | Archetype | Component | Timeline | Scope | Recording | Property |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Scene, solver, firmware, path order, drive and file identities | /source | TextDocument | text | all | static | base | no |
| Body, anchor, or local carriage member | /world/machines/default/bodies/NAME or /world/machines/default/bodies/Effector/members/NAME | Transform3D | translation and quaternion XYZW | sim_step and sim_time | temporal | base | no |
| Nozzle | /world/machines/default/tool_points/tip | Points3D | positions | sim_step and sim_time | temporal | base | no |
| Endpoints in path order | /world/machines/default/cables/PATH/segments | LineStrips3D | strips, two points per span, world space | sim_step and sim_time | temporal | base | no |
| Span force | /cable_forces/default/PATH | Scalars | one value in N per joint | sim_step and sim_time | temporal | base | no |
| Unstretched length | /material/default/PATH/rest_m | Scalars | one value in m per joint | sim_step and sim_time | temporal | base | no |
| Stored cord including drum and rolling wraps | /material/default/PATH/stored_m | Scalars | one value in m per link | sim_step and sim_time | temporal | base | no |
| Native shaft and wheel angles | /encoders/default/NAME/angle_rad | Scalars | rotation in radians | sim_step and sim_time | temporal | base | no |
| Firmware targets and missed steps | /motors/default/NAME/{commanded_angle,missed_steps} | Scalars | radians or count | sim_step and sim_time | temporal | base | no |
| Scheduled positive feed or retraction | /extrusion_lengths/default | Scalars | E command | sim_step and sim_time | temporal | base | no |

The native process writes a temporary transfer buffer. Only the Rerun recording and matching machine assets enter the Blender preparation stage. The generated mesh, frame map, virtual camera and estimated transverse response are derived data.
