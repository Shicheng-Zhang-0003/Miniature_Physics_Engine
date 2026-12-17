/* PotatoWorld block renderer — GPU chunk meshing for the MPE GL context.
 *
 * This is the render-side bridge only: simulation data stays in the
 * headless core, and GL handles live in this file's chunk cache. A chunk is
 * rebuilt when its dirty flag is set; block edits and world regeneration
 * already maintain that flag in core/world.c.
 */

#include "render/block_render.h"
#include "core/block.h"
#include "core/chunk.h"
#include "core/world.h"
#include "core/raycast.h"
#include "core/potatoworld.h"

#include <epoxy/gl.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHUNK_INDEX(cx, cy, cz) (((cy) * WORLD_CHUNKS_Z + (cz)) * WORLD_CHUNKS_X + (cx))
#define CHUNK_COUNT (WORLD_CHUNKS_X * WORLD_CHUNKS_Y * WORLD_CHUNKS_Z)

typedef struct {
    GLuint vao;
    GLuint vbo;
    GLuint ebo;
    int index_count;
} block_chunk_mesh_t;

static block_chunk_mesh_t chunk_meshes [CHUNK_COUNT];
static const game_world *mesh_world = NULL;
static int mesh_seed = 0;
static unsigned int mesh_generation = 0;

static GLuint block_shader = 0;
static GLint block_proj_loc = -1;
static GLint block_view_loc = -1;
static GLint block_cam_loc = -1;
static GLint block_light_loc = -1;
static GLint block_break_pos_loc = -1;
static GLint block_break_prog_loc = -1;
static bool shader_attempted = false;

static const char *block_vert_src =
    "#version 330 core\n"
    "layout(location = 0) in vec3 aPos;\n"
    "layout(location = 1) in vec3 aNormal;\n"
    "layout(location = 2) in vec3 aColor;\n"
    "uniform mat4 projection;\n"
    "uniform mat4 viewframe;\n"
    "out vec3 FragPos;\n"
    "out vec3 Normal;\n"
    "out vec3 Color;\n"
    "void main() {\n"
    "    FragPos = aPos;\n"
    "    Normal = aNormal;\n"
    "    Color = aColor;\n"
    "    gl_Position = projection * viewframe * vec4(aPos, 1.0);\n"
    "}\n";

static const char *block_frag_src =
    "#version 330 core\n"
    "in vec3 FragPos;\n"
    "in vec3 Normal;\n"
    "in vec3 Color;\n"
    "uniform vec3 camera_position;\n"
    "uniform vec3 light_position;\n"
    "uniform vec3 break_pos;\n"
    "uniform float break_prog;\n"
    "out vec4 FragColor;\n"
    "void main() {\n"
    "    vec3 ambient = 0.5 * Color;\n"
    "    vec3 lightDir = normalize(light_position - FragPos);\n"
    "    float diff = max(dot(Normal, lightDir), 0.0);\n"
    "    vec3 diffuse = diff * 0.7 * Color;\n"
    "    vec3 viewDir = normalize(camera_position - FragPos);\n"
    "    vec3 reflectDir = reflect(-lightDir, Normal);\n"
    "    float spec = pow(max(dot(viewDir, reflectDir), 0.0), 16.0);\n"
    "    vec3 specular = 0.15 * spec * vec3(1.0);\n"
    "    vec3 base = ambient + diffuse + specular;\n"
    "    vec3 f = fract(FragPos);\n"
    "    float d = 1.0;\n"
    "    if (abs(Normal.x) > 0.5) { d = min(min(f.y, 1.0 - f.y), min(f.z, 1.0 - f.z)); }\n"
    "    else if (abs(Normal.y) > 0.5) { d = min(min(f.x, 1.0 - f.x), min(f.z, 1.0 - f.z)); }\n"
    "    else { d = min(min(f.x, 1.0 - f.x), min(f.y, 1.0 - f.y)); }\n"
    "    float border = 1.0;\n"
    "    if (d < 0.015) border = 0.35;\n"
    "    else if (d < 0.03) border = 0.65;\n"
    "    else if (d < 0.045) border = 0.85;\n"
    "    base *= border;\n"
    "    if (break_prog >= 0.0) {\n"
    "        if (FragPos.x >= break_pos.x - 0.02 && FragPos.x <= break_pos.x + 1.02 &&\n"
    "            FragPos.y >= break_pos.y - 0.02 && FragPos.y <= break_pos.y + 1.02 &&\n"
    "            FragPos.z >= break_pos.z - 0.02 && FragPos.z <= break_pos.z + 1.02) {\n"
    "            vec2 uv;\n"
    "            if (abs(Normal.x) > 0.5) uv = fract(FragPos.yz);\n"
    "            else if (abs(Normal.y) > 0.5) uv = fract(FragPos.xz);\n"
    "            else uv = fract(FragPos.xy);\n"
    "            float crack = 0.0;\n"
    "            if (break_prog > 0.05) {\n"
    "                float l1 = abs(sin(uv.x*18.0 + uv.y*12.0));\n"
    "                if (l1 > 0.93 - break_prog*0.18) crack = 1.0;\n"
    "                float l1b = abs(cos(uv.y*16.0 - uv.x*10.0));\n"
    "                if (l1b > 0.94 - break_prog*0.15) crack = 1.0;\n"
    "            }\n"
    "            if (break_prog > 0.35) {\n"
    "                float l2 = abs(sin((uv.x+uv.y)*14.0));\n"
    "                if (l2 > 0.91 - break_prog*0.2) crack = 1.0;\n"
    "                float l2b = abs(cos(uv.x*22.0 - uv.y*18.0));\n"
    "                if (l2b > 0.92 - break_prog*0.18) crack = 1.0;\n"
    "            }\n"
    "            if (break_prog > 0.65) {\n"
    "                float l3 = abs(sin(uv.x*28.0 + uv.y*22.0));\n"
    "                if (l3 > 0.88 - break_prog*0.12) crack = 1.0;\n"
    "            }\n"
    "            if (crack > 0.5) base = mix(base, vec3(0.05,0.05,0.05), 0.85);\n"
    "            else base *= (1.0 - break_prog*0.45);\n"
    "            if (break_prog > 0.7) base.r += 0.08 * break_prog;\n"
    "        }\n"
    "    }\n"
    "    FragColor = vec4(base, 1.0);\n"
    "}\n";

static GLuint compile_shader (GLenum type, const char *src) {
    GLuint s = glCreateShader (type);
    if (!s) {return 0;}
    glShaderSource (s, 1, &src, NULL);
    glCompileShader (s);
    GLint ok = 0;
    glGetShaderiv (s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log [512];
        glGetShaderInfoLog (s, sizeof (log), NULL, log);
        fprintf (stderr, "potatoworld: block shader compile error: %s\n", log);
        glDeleteShader (s);
        return 0;
    }
    return s;
}

static GLuint create_block_shader (void) {
    GLuint vs = compile_shader (GL_VERTEX_SHADER, block_vert_src);
    GLuint fs = compile_shader (GL_FRAGMENT_SHADER, block_frag_src);
    if (!vs || !fs) {
        if (vs) {glDeleteShader (vs);}
        if (fs) {glDeleteShader (fs);}
        return 0;
    }
    GLuint prog = glCreateProgram ();
    if (!prog) {
        glDeleteShader (vs);
        glDeleteShader (fs);
        return 0;
    }
    glAttachShader (prog, vs);
    glAttachShader (prog, fs);
    glLinkProgram (prog);
    GLint ok = 0;
    glGetProgramiv (prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log [512];
        glGetProgramInfoLog (prog, sizeof (log), NULL, log);
        fprintf (stderr, "potatoworld: block shader link error: %s\n", log);
        glDeleteProgram (prog);
        prog = 0;
    }
    glDeleteShader (vs);
    glDeleteShader (fs);
    return prog;
}

void block_render_init (void) {
    if (shader_attempted) {return;}
    shader_attempted = true;
    block_shader = create_block_shader ();
    if (!block_shader) {
        fprintf (stderr, "potatoworld: block renderer unavailable (shader failed)\n");
        return;
    }
    block_proj_loc = glGetUniformLocation (block_shader, "projection");
    block_view_loc = glGetUniformLocation (block_shader, "viewframe");
    block_cam_loc = glGetUniformLocation (block_shader, "camera_position");
    block_light_loc = glGetUniformLocation (block_shader, "light_position");
    block_break_pos_loc = glGetUniformLocation (block_shader, "break_pos");
    block_break_prog_loc = glGetUniformLocation (block_shader, "break_prog");
}

static void destroy_chunk_meshes (void) {
    for (int i = 0; i < CHUNK_COUNT; i++) {
        block_chunk_mesh_t *m = &chunk_meshes [i];
        if (m->vao) {glDeleteVertexArrays (1, &m->vao);}
        if (m->vbo) {glDeleteBuffers (1, &m->vbo);}
        if (m->ebo) {glDeleteBuffers (1, &m->ebo);}
        memset (m, 0, sizeof (*m));
    }
    mesh_world = NULL;
    mesh_seed = 0;
    mesh_generation = 0;
}

void block_render_cleanup (void) {
    destroy_chunk_meshes ();
    if (block_shader) {
        glDeleteProgram (block_shader);
        block_shader = 0;
    }
    block_proj_loc = -1;
    block_view_loc = -1;
    block_cam_loc = -1;
    block_light_loc = -1;
    block_break_pos_loc = -1;
    block_break_prog_loc = -1;
    shader_attempted = false;
}

/* Six faces: +x, -x, +y, -y, +z, -z. Winding matches the legacy v10S
 * renderer; culling is not enabled, so no back-face surprise. */
static const float face_norms [6][3] = {
    { 1, 0, 0}, {-1, 0, 0},
    { 0, 1, 0}, { 0,-1, 0},
    { 0, 0, 1}, { 0, 0,-1},
};
static const unsigned int face_indices [6] = {0, 1, 2, 0, 2, 3};
static const float face_verts [6][4][3] = {
    /* +x */ {{1,0,0}, {1,1,0}, {1,1,1}, {1,0,1}},
    /* -x */ {{0,0,1}, {0,1,1}, {0,1,0}, {0,0,0}},
    /* +y */ {{0,1,0}, {0,1,1}, {1,1,1}, {1,1,0}},
    /* -y */ {{0,0,1}, {0,0,0}, {1,0,0}, {1,0,1}},
    /* +z */ {{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}},
    /* -z */ {{1,0,0}, {0,0,0}, {0,1,0}, {1,1,0}},
};

static void build_chunk_mesh (const game_world *w, const chunk *c, block_chunk_mesh_t *m) {
    const int max_verts = CHUNK_SIZE * CHUNK_SIZE * CHUNK_SIZE * 24;
    const int max_inds = CHUNK_SIZE * CHUNK_SIZE * CHUNK_SIZE * 36;
    float *verts = (float *) malloc ((size_t) max_verts * 9 * sizeof (float));
    unsigned int *inds = (unsigned int *) malloc ((size_t) max_inds * sizeof (unsigned int));
    if (!verts || !inds) {
        free (verts);
        free (inds);
        return;
    }

    int vc = 0;
    int ic = 0;
    const int base_x = c->cx * CHUNK_SIZE;
    const int base_y = c->cy * CHUNK_SIZE;
    const int base_z = c->cz * CHUNK_SIZE;

    for (int ly = 0; ly < CHUNK_SIZE; ly++) {
        for (int lz = 0; lz < CHUNK_SIZE; lz++) {
            for (int lx = 0; lx < CHUNK_SIZE; lx++) {
                const int bid = chunk_get (c, lx, ly, lz);
                if (bid == BLOCK_AIR) {continue;}
                const block_type *bt = block_type_get (bid);
                if (!bt || !bt->solid) {continue;}

                const int wx = base_x + lx;
                const int wy = base_y + ly;
                const int wz = base_z + lz;

                for (int face = 0; face < 6; face++) {
                    const int nx = (int) face_norms [face][0];
                    const int ny = (int) face_norms [face][1];
                    const int nz = (int) face_norms [face][2];
                    const int neighbor = world_get (w, wx + nx, wy + ny, wz + nz);
                    const block_type *nbt = block_type_get (neighbor);
                    if (nbt && nbt->solid && !nbt->transparent) {continue;}

                    const unsigned int base_vert = (unsigned int) (vc / 9);
                    for (int v = 0; v < 4; v++) {
                        verts [vc++] = (float) wx + face_verts [face][v][0];
                        verts [vc++] = (float) wy + face_verts [face][v][1];
                        verts [vc++] = (float) wz + face_verts [face][v][2];
                        verts [vc++] = face_norms [face][0];
                        verts [vc++] = face_norms [face][1];
                        verts [vc++] = face_norms [face][2];
                        verts [vc++] = bt->colour_r;
                        verts [vc++] = bt->colour_g;
                        verts [vc++] = bt->colour_b;
                    }
                    for (int idx = 0; idx < 6; idx++) {
                        inds [ic++] = base_vert + face_indices [idx];
                    }
                }
            }
        }
    }

    if (m->vao) {glDeleteVertexArrays (1, &m->vao);}
    if (m->vbo) {glDeleteBuffers (1, &m->vbo);}
    if (m->ebo) {glDeleteBuffers (1, &m->ebo);}
    memset (m, 0, sizeof (*m));

    if (ic > 0) {
        glGenVertexArrays (1, &m->vao);
        glGenBuffers (1, &m->vbo);
        glGenBuffers (1, &m->ebo);
        if (!m->vao || !m->vbo || !m->ebo) {
            if (m->vao) {glDeleteVertexArrays (1, &m->vao);}
            if (m->vbo) {glDeleteBuffers (1, &m->vbo);}
            if (m->ebo) {glDeleteBuffers (1, &m->ebo);}
            memset (m, 0, sizeof (*m));
        } else {
            glBindVertexArray (m->vao);
            glBindBuffer (GL_ARRAY_BUFFER, m->vbo);
            glBufferData (GL_ARRAY_BUFFER, (size_t) vc * sizeof (float), verts, GL_STATIC_DRAW);
            glBindBuffer (GL_ELEMENT_ARRAY_BUFFER, m->ebo);
            glBufferData (GL_ELEMENT_ARRAY_BUFFER, (size_t) ic * sizeof (unsigned int), inds, GL_STATIC_DRAW);
            glVertexAttribPointer (0, 3, GL_FLOAT, GL_FALSE, 9 * sizeof (float), (void *) 0);
            glEnableVertexAttribArray (0);
            glVertexAttribPointer (1, 3, GL_FLOAT, GL_FALSE, 9 * sizeof (float), (void *) (3 * sizeof (float)));
            glEnableVertexAttribArray (1);
            glVertexAttribPointer (2, 3, GL_FLOAT, GL_FALSE, 9 * sizeof (float), (void *) (6 * sizeof (float)));
            glEnableVertexAttribArray (2);
            glBindVertexArray (0);
            m->index_count = ic;
        }
    }

    free (verts);
    free (inds);
}

void block_render_world (const potatoworld_state_t *state,
                         const float *projection_flat,
                         const float *view_flat,
                         const float *camera_position,
                         const float *camera_forward) {
    if (!state || !projection_flat || !view_flat || !camera_position) {return;}
    block_render_init ();
    if (!block_shader) {return;}

    const game_world *w = &state->world;
    if (mesh_world != w || mesh_seed != w->seed ||
        mesh_generation != state->render_generation) {
        destroy_chunk_meshes ();
        mesh_world = w;
        mesh_seed = w->seed;
        mesh_generation = state->render_generation;
    }

    glUseProgram (block_shader);
    glUniformMatrix4fv (block_proj_loc, 1, GL_FALSE, projection_flat);
    glUniformMatrix4fv (block_view_loc, 1, GL_FALSE, view_flat);
    glUniform3f (block_cam_loc, camera_position [0], camera_position [1], camera_position [2]);
    glUniform3f (block_light_loc, 100.0f, 200.0f, 50.0f);

    /* Targeted-block crack overlay, same DDA ray the simulation uses. */
    float prog = -1.0f;
    float bx = 1e6f, by = 1e6f, bz = 1e6f;
    if (camera_forward) {
        raycast_result br = raycast_voxel (w, camera_position [0], camera_position [1], camera_position [2],
                                           camera_forward [0], camera_forward [1], camera_forward [2],
                                           BREAK_MAX_DISTANCE);
        if (br.hit) {
            const float p = potatoworld_get_break_progress (state, br.block_x, br.block_y, br.block_z);
            if (p >= 0.0f) {
                prog = p;
                bx = (float) br.block_x;
                by = (float) br.block_y;
                bz = (float) br.block_z;
            }
        }
    }
    glUniform3f (block_break_pos_loc, bx, by, bz);
    glUniform1f (block_break_prog_loc, prog);

    for (int cy = 0; cy < WORLD_CHUNKS_Y; cy++) {
        for (int cz = 0; cz < WORLD_CHUNKS_Z; cz++) {
            for (int cx = 0; cx < WORLD_CHUNKS_X; cx++) {
                const chunk *c = &w->chunks [CHUNK_INDEX (cx, cy, cz)];
                block_chunk_mesh_t *m = &chunk_meshes [CHUNK_INDEX (cx, cy, cz)];
                if (c->dirty) {
                    /* The mesh cache owns dirty-flag consumption; the world
                     * itself is logically const during rendering. */
                    build_chunk_mesh (w, c, m);
                    ((chunk *) c)->dirty = false;
                }
                if (m->vao && m->index_count > 0) {
                    glBindVertexArray (m->vao);
                    glDrawElements (GL_TRIANGLES, m->index_count, GL_UNSIGNED_INT, 0);
                }
            }
        }
    }
    glBindVertexArray (0);
    glUseProgram (0);
}
