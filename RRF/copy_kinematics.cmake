# The simulator builds in a sandbox. Resolve the optional development copy on
# every build so a previous staged build can never shadow a vendored release.
if(NOT "$ENV{HP_KINEMATICS_STAGE}" STREQUAL "")
    set(SOURCE_DIR "$ENV{HP_KINEMATICS_STAGE}/rrf")
endif()
foreach(header ForwardWorkspace.h SwivelPulley.h line_geometry.h forward_solver.h
               line_transforms.h drum_transform.h equilibrium.h axis_prediction.h sheave_route.h
               spool_history.h physics_state.h hangprinter_homing.h)
    configure_file("${SOURCE_DIR}/${header}" "${DEST_DIR}/${header}" COPYONLY)
endforeach()
