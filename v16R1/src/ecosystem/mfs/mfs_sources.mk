# Canonical file lists (engine-relative paths). build_tests.sh embeds
# copies (MFS_ lists are MFS-relative there since it compiles from v16R1/src
# with an ecosystem/mfs/ prefix) — update both files together.
# The default Makefile targets (thin .so files) link no engine objects, but
# `make test` compiles MFS_ENGINE_SRCS into $(BUILD)/eng/*.o — so this list
# must stay complete for the module_1 test to LINK. It had drifted from
# build_tests.sh's CORE (missing mpe_diag.c/event_log.c/mig_void.c) and
# `make test` died on undefined mpe_diag_emit; realigned 2026-12-20.
MFS_ENGINE_SRCS = core/physics_world.c core/physics_world_hull.c core/physics_world_parallel.c core/physics_world_modules.c core/rigidbody.c \
    core/mpe_registry.c core/mpe_loader.c core/mpe_diag.c core/event_log.c \
    core/det_math.c core/mpe_primary.c core/mig_mass.c core/mig_void.c core/mig_hull.c \
    physics/collision_narrowphase.c physics/collision_cache.c \
    physics/collision_solver.c physics/collision_ccd.c \
    physics/collision_cylinder.c physics/broadphase.c \
    physics/constraint.c physics/revolute_joint.c \
    physics/depenetration.c physics/islands.c \
    config/mpe_config.c config/mpe_config_schema.c \
    scene/boundary.c ecosystem/mpe_ecosystem.c
MFS_FTC_SRCS = ecosystem/mfs/modules/ftc/ftc_module.c \
    ecosystem/mfs/modules/ftc/ftc_fleet.c \
    ecosystem/mfs/modules/ftc/submodules/robot.c \
    ecosystem/mfs/modules/ftc/submodules/drivetrain.c \
    ecosystem/mfs/modules/ftc/submodules/intake.c \
    ecosystem/mfs/modules/ftc/submodules/biobuzz.c \
    ecosystem/mfs/modules/ftc/submodules/motor.c \
    ecosystem/mfs/modules/ftc/submodules/motor_presets.c \
    ecosystem/mfs/modules/ftc/submodules/battery.c
