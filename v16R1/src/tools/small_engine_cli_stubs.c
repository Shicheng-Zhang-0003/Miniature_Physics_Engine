/* small_engine_cli_stubs.c — stub TU-bound scene init hooks for the
 * standalone mpe-small CLI link (same pattern as tests/scene_roundtrip_test.c).
 * Scene v203 loading calls these on the primary world; they mirror the
 * scene_roundtrip stubs: id allocator, pool-capacity no-op, clear, joint
 * pool reset, joint add-by-ids. Not part of the engine binary.
 */
#include <stdint.h>
#include "core/physics_world.h"
#include "config/mpe_constants.h"
uint32_t scene_allocate_object_id (void) {
    physics_world *world = physics_world_get_primary ();
    if (world->next_object_id == 0) { world->next_object_id = 1; }
    return world->next_object_id++;
}
void scene_note_loaded_id (uint32_t object_id) {
    if ((object_id == 0) || (object_id == 0xFFFFFFFFu)) { return; }
    physics_world *world = physics_world_get_primary ();
    if (object_id >= world->next_object_id) { world->next_object_id = object_id + 1; }
}
int scene_ensure_pool_capacity (int required_capacity) {
    (void) required_capacity;
    return 1;
}
void scene_clear (void) {
    physics_world *world = physics_world_get_primary ();
    world->body_count = 0;
    joint_init_pool (world);
}
void joint_init_pool (physics_world *world) {
    if (!world) { return; }
    for (int i = 0; i < mpe_max_joints; i++) { world->spring_joints[i].is_active = false; }
    world->spring_joint_count = 0;
}
int add_joint_by_ids (physics_world *world, uint32_t id_a, uint32_t id_b, float eq, float k, float c) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world->spring_joints[i].is_active) {
            world->spring_joints[i].object_id_a = id_a;
            world->spring_joints[i].object_id_b = id_b;
            world->spring_joints[i].equilibrium_length = eq;
            world->spring_joints[i].spring_constant = k;
            world->spring_joints[i].damping_coefficient = c;
            world->spring_joints[i].is_active = true;
            world->spring_joint_count++;
            return i;
        }
    } return -1;
}
