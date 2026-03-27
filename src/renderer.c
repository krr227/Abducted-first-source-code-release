/*
  renderer.c
  Software renderer front-end: draw world meshes, anim meshes, decals, billboards.
*/

#include "renderer.h"
#include "fbx_anim.h"
#include "config.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

// Runtime render distance (world units). Default comes from config.h.
static float g_render_distance = WORLD_RENDER_DISTANCE;

float renderer_get_render_distance(void){
    return g_render_distance;
}

void renderer_set_render_distance(float d){
    // Keep it sane; tiny distances make the world disappear.
    if(d < 5.0f) d = 5.0f;
    if(d > 10000.0f) d = 10000.0f;
    g_render_distance = d;
}

void renderer_adjust_render_distance(float delta){
    renderer_set_render_distance(g_render_distance + delta);
}

typedef struct { Vec3 p; Vec2 uv; const Texture* tex; bool wrap; bool ztest; } Vtx;

static float renderer_light_mul_at(const World* w, Vec3 p){

    (void)w; (void)p;

    return 1.0f;
}


static int tri_backface_world(const Tri3D* t, Vec3 cam_pos){
    Vec3 e1 = v3_sub(t->p1, t->p0);
    Vec3 e2 = v3_sub(t->p2, t->p0);
    Vec3 n = v3_cross(e1, e2);
    Vec3 center = v3_mul(v3_add(v3_add(t->p0, t->p1), t->p2), 1.0f / 3.0f);
    Vec3 to_cam = v3_sub(cam_pos, center);
    return v3_dot(n, to_cam) <= 0.0001f;
}

static void cam_basis(const Camera* cam, Vec3* out_f, Vec3* out_r, Vec3* out_u){
    Vec3 f = v3_norm(cam_forward(cam->yaw, cam->pitch));

    Vec3 r = v3_norm(yaw_right(cam->yaw));
    Vec3 u = v3_norm(v3_cross(r, f));

    if(cam){
        float cr = cosf(cam->roll);
        float sr = sinf(cam->roll);
        Vec3 rr = v3_add(v3_mul(r, cr), v3_mul(u, sr));
        Vec3 uu = v3_sub(v3_mul(u, cr), v3_mul(r, sr));
        r = v3_norm(rr);
        u = v3_norm(uu);
    }
    *out_f = f; *out_r = r; *out_u = u;
}

static Vec3 world_to_view(Vec3 wpos, Vec3 cam_pos, Vec3 r, Vec3 u, Vec3 f){
    Vec3 v = v3_sub(wpos, cam_pos);
    return v3(v3_dot(v,r), v3_dot(v,u), v3_dot(v,f));
}

static int clip_near(const Vtx* in, int n, Vtx* out, float nearz){
    int outc = 0;
    for(int i=0;i<n;i++){
        const Vtx a = in[i];
        const Vtx b = in[(i+1)%n];
        const int a_in = (a.p.z >= nearz);
        const int b_in = (b.p.z >= nearz);

        if(a_in && b_in){
            out[outc++] = b;
        }else if(a_in && !b_in){
            float t = (nearz - a.p.z) / (b.p.z - a.p.z);
            Vtx c = a;
            c.p = v3_add(a.p, v3_mul(v3_sub(b.p,a.p), t));
            c.uv = v2(a.uv.x + (b.uv.x - a.uv.x)*t,
                    a.uv.y + (b.uv.y - a.uv.y)*t);
            out[outc++] = c;
        }else if(!a_in && b_in){
            float t = (nearz - a.p.z) / (b.p.z - a.p.z);
            Vtx c = b;
            c.p = v3_add(a.p, v3_mul(v3_sub(b.p,a.p), t));
            c.uv = v2(a.uv.x + (b.uv.x - a.uv.x)*t,
                    a.uv.y + (b.uv.y - a.uv.y)*t);
            out[outc++] = c;
            out[outc++] = b;
        }
    }
    return outc;
}

static void project_and_draw(Framebuffer* fb, const Vtx* a, const Vtx* b, const Vtx* c, float fov_deg){
    float fov = deg_to_rad(fov_deg);

    float clip_w = (float)(fb->clip_x1 - fb->clip_x0 + 1);
    float clip_h = (float)(fb->clip_y1 - fb->clip_y0 + 1);
    float focal = 0.5f*clip_w / tanf(0.5f*fov);
    float cx = (float)fb->clip_x0 + 0.5f*clip_w;
    float cy = (float)fb->clip_y0 + 0.5f*clip_h;

    float x0 = cx + (a->p.x / a->p.z) * focal;
    float y0 = cy - (a->p.y / a->p.z) * focal;
    float x1 = cx + (b->p.x / b->p.z) * focal;
    float y1 = cy - (b->p.y / b->p.z) * focal;
    float x2 = cx + (c->p.x / c->p.z) * focal;
    float y2 = cy - (c->p.y / c->p.z) * focal;

    fb_draw_tri_tex(fb, a->tex,
                    x0,y0,a->uv.x,a->uv.y,a->p.z,
                    x1,y1,b->uv.x,b->uv.y,b->p.z,
                    x2,y2,c->uv.x,c->uv.y,c->p.z,
                    a->wrap, a->ztest);
}

static void project_and_draw_lit(Framebuffer* fb, const Vtx* a, const Vtx* b, const Vtx* c, float fov_deg, float light_mul){
    float fov = deg_to_rad(fov_deg);
    float clip_w = (float)(fb->clip_x1 - fb->clip_x0 + 1);
    float clip_h = (float)(fb->clip_y1 - fb->clip_y0 + 1);
    float focal = 0.5f*clip_w / tanf(0.5f*fov);
    float cx = (float)fb->clip_x0 + 0.5f*clip_w;
    float cy = (float)fb->clip_y0 + 0.5f*clip_h;

    float x0 = cx + (a->p.x / a->p.z) * focal;
    float y0 = cy - (a->p.y / a->p.z) * focal;
    float x1 = cx + (b->p.x / b->p.z) * focal;
    float y1 = cy - (b->p.y / b->p.z) * focal;
    float x2 = cx + (c->p.x / c->p.z) * focal;
    float y2 = cy - (c->p.y / c->p.z) * focal;

    fb_draw_tri_tex_lit(fb, a->tex,
                         x0,y0,a->uv.x,a->uv.y,a->p.z,
                         x1,y1,b->uv.x,b->uv.y,b->p.z,
                         x2,y2,c->uv.x,c->uv.y,c->p.z,
                         a->wrap, a->ztest,
                         light_mul);
}

static void project_and_draw_lit_blood(Framebuffer* fb, const Vtx* a, const Vtx* b, const Vtx* c, float fov_deg, float light_mul, float bloodiness){
    float fov = deg_to_rad(fov_deg);
    float clip_w = (float)(fb->clip_x1 - fb->clip_x0 + 1);
    float clip_h = (float)(fb->clip_y1 - fb->clip_y0 + 1);
    float focal = 0.5f*clip_w / tanf(0.5f*fov);
    float cx = (float)fb->clip_x0 + 0.5f*clip_w;
    float cy = (float)fb->clip_y0 + 0.5f*clip_h;

    float x0 = cx + (a->p.x / a->p.z) * focal;
    float y0 = cy - (a->p.y / a->p.z) * focal;
    float x1 = cx + (b->p.x / b->p.z) * focal;
    float y1 = cy - (b->p.y / b->p.z) * focal;
    float x2 = cx + (c->p.x / c->p.z) * focal;
    float y2 = cy - (c->p.y / c->p.z) * focal;

    fb_draw_tri_tex_lit_blood(fb, a->tex,
                         x0,y0,a->uv.x,a->uv.y,a->p.z,
                         x1,y1,b->uv.x,b->uv.y,b->p.z,
                         x2,y2,c->uv.x,c->uv.y,c->p.z,
                         a->wrap, a->ztest,
                         light_mul,
                         bloodiness);
}

static void project_and_draw_key_black_lit(Framebuffer* fb, const Vtx* a, const Vtx* b, const Vtx* c, float fov_deg, float light_mul){
    float fov = deg_to_rad(fov_deg);
    float clip_w = (float)(fb->clip_x1 - fb->clip_x0 + 1);
    float clip_h = (float)(fb->clip_y1 - fb->clip_y0 + 1);
    float focal = 0.5f*clip_w / tanf(0.5f*fov);
    float cx = (float)fb->clip_x0 + 0.5f*clip_w;
    float cy = (float)fb->clip_y0 + 0.5f*clip_h;

    float x0 = cx + (a->p.x / a->p.z) * focal;
    float y0 = cy - (a->p.y / a->p.z) * focal;
    float x1 = cx + (b->p.x / b->p.z) * focal;
    float y1 = cy - (b->p.y / b->p.z) * focal;
    float x2 = cx + (c->p.x / c->p.z) * focal;
    float y2 = cy - (c->p.y / c->p.z) * focal;

    fb_draw_tri_tex_key_black_lit(fb, a->tex,
                              x0,y0,a->uv.x,a->uv.y,a->p.z,
                              x1,y1,b->uv.x,b->uv.y,b->p.z,
                              x2,y2,c->uv.x,c->uv.y,c->p.z,
                              a->wrap, a->ztest,
                              light_mul);
}

static float aabb_sqdist_xz(Vec3 p, Vec3 mn, Vec3 mx){
    float dx = 0.0f, dz = 0.0f;
    if(p.x < mn.x) dx = mn.x - p.x; else if(p.x > mx.x) dx = p.x - mx.x;
    if(p.z < mn.z) dz = mn.z - p.z; else if(p.z > mx.z) dz = p.z - mx.z;
    return dx*dx + dz*dz;
}

static int bsp_node_visible(const WorldBspNode* n, const Camera* cam, Vec3 f, float maxd2, float fov_deg){
    Vec3 c = v3_mul(v3_add(n->bounds_min, n->bounds_max), 0.5f);
    Vec3 ext = v3_mul(v3_sub(n->bounds_max, n->bounds_min), 0.5f);
    const float radius = sqrtf(ext.x*ext.x + ext.y*ext.y + ext.z*ext.z);
    if(aabb_sqdist_xz(cam->pos, n->bounds_min, n->bounds_max) > maxd2) return 0;
    Vec3 to = v3_sub(c, cam->pos);
    float forward = v3_dot(to, f);
    if(forward < -(radius + 1.0f)) return 0;
    const float horiz_len = sqrtf(to.x*to.x + to.z*to.z);
    if(horiz_len > 1e-4f){
        const float cos_limit = cosf(deg_to_rad(fov_deg * 0.75f));
        const float align = (to.x*f.x + to.z*f.z) / horiz_len;
        if(align < cos_limit && horiz_len > radius + 2.0f) return 0;
    }
    return 1;
}

void renderer_draw_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg){
    if(!fb || !w || !cam) return;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    const float rd = g_render_distance;
    const float maxd2 = rd * rd;

    // --- Internal BSP traversal first ---
    if(w->bsp_nodes && w->bsp_tri_indices && w->bsp_node_count > 0 && w->bsp_root < w->bsp_node_count){
        uint32_t stack[128];
        int sp = 0;
        stack[sp++] = w->bsp_root;
        while(sp > 0){
            const uint32_t ni = stack[--sp];
            if(ni >= w->bsp_node_count) continue;
            const WorldBspNode* n = &w->bsp_nodes[ni];
            if(!bsp_node_visible(n, cam, f, maxd2, fov_deg)) continue;

            if(!n->is_leaf && n->front >= 0 && n->back >= 0){
                const float cam_axis = (n->axis == 0) ? cam->pos.x : cam->pos.z;
                const uint32_t near_child = (cam_axis <= n->split) ? (uint32_t)n->front : (uint32_t)n->back;
                const uint32_t far_child  = (cam_axis <= n->split) ? (uint32_t)n->back  : (uint32_t)n->front;
                if(sp + 2 <= 128){
                    stack[sp++] = far_child;
                    stack[sp++] = near_child;
                }
                continue;
            }

            const uint32_t start = n->start;
            const uint32_t end = start + n->count;
            for(uint32_t it = start; it < end; ++it){
                const uint32_t ti = w->bsp_tri_indices[it];
                if(ti >= w->tri_count) continue;
                const Tri3D* t = &w->tris[ti];
                if(tri_backface_world(t, cam->pos)) continue;
                Vec3 center = v3_mul(v3_add(v3_add(t->p0, t->p1), t->p2), 1.0f/3.0f);
                Vec3 dc = v3_sub(center, cam->pos);
                if(v3_dot(dc, dc) > maxd2) continue;
                float lm = renderer_light_mul_at(w, center);

                Vtx in[3];
                in[0] = (Vtx){ world_to_view(t->p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
                in[1] = (Vtx){ world_to_view(t->p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
                in[2] = (Vtx){ world_to_view(t->p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

                Vtx tmp[8];
                int nclip = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
                if(nclip < 3) continue;
                Vtx v0 = tmp[0];
                for(int k=1; k+1<nclip; ++k){
                    if(t->key_black) project_and_draw_key_black_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
                    else project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
                }
            }
        }
        goto draw_decals_and_preview;
    }

    // --- Fallback grid traversal ---
    if(w->cell_offsets && w->cell_tris && w->grid_w > 0 && w->grid_h > 0 && w->grid_cell_size > 0.0f){
        static uint32_t* vis_stamp = NULL;
        static size_t    vis_cap   = 0;
        static uint32_t  vis_epoch = 1;
        if(w->tri_count > vis_cap){
            size_t nc = vis_cap ? vis_cap : 1;
            while(nc < w->tri_count) nc *= 2;
            uint32_t* ns = (uint32_t*)realloc(vis_stamp, nc * sizeof(uint32_t));
            if(ns){
                for(size_t i=vis_cap;i<nc;i++) ns[i] = 0;
                vis_stamp = ns;
                vis_cap = nc;
            }
        }
        if(vis_stamp){
            vis_epoch++;
            if(vis_epoch == 0){
                for(size_t i=0;i<vis_cap;i++) vis_stamp[i] = 0;
                vis_epoch = 1;
            }
            float minx = cam->pos.x - rd;
            float maxx = cam->pos.x + rd;
            float minz = cam->pos.z - rd;
            float maxz = cam->pos.z + rd;
            int cx0 = (int)floorf((minx - w->grid_origin.x) / w->grid_cell_size);
            int cx1 = (int)floorf((maxx - w->grid_origin.x) / w->grid_cell_size);
            int cz0 = (int)floorf((minz - w->grid_origin.z) / w->grid_cell_size);
            int cz1 = (int)floorf((maxz - w->grid_origin.z) / w->grid_cell_size);
            if(cx0 < 0) cx0 = 0;
            if(cz0 < 0) cz0 = 0;
            if(cx1 >= w->grid_w) cx1 = w->grid_w - 1;
            if(cz1 >= w->grid_h) cz1 = w->grid_h - 1;
            for(int gz=cz0; gz<=cz1; ++gz){
                for(int gx=cx0; gx<=cx1; ++gx){
                    const uint32_t ci = (uint32_t)(gz * w->grid_w + gx);
                    const uint32_t start = w->cell_offsets[ci];
                    const uint32_t end   = w->cell_offsets[ci+1];
                    for(uint32_t it=start; it<end; ++it){
                        const uint32_t ti = w->cell_tris[it];
                        if(ti >= w->tri_count) continue;
                        if(vis_stamp[ti] == vis_epoch) continue;
                        vis_stamp[ti] = vis_epoch;
                        const Tri3D* t = &w->tris[ti];
                        if(tri_backface_world(t, cam->pos)) continue;
                        Vec3 center = v3_mul(v3_add(v3_add(t->p0, t->p1), t->p2), 1.0f/3.0f);
                        Vec3 dc = v3_sub(center, cam->pos);
                        if(v3_dot(dc, dc) > maxd2) continue;
                        float lm = renderer_light_mul_at(w, center);
                        Vtx in[3];
                        in[0] = (Vtx){ world_to_view(t->p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
                        in[1] = (Vtx){ world_to_view(t->p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
                        in[2] = (Vtx){ world_to_view(t->p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };
                        Vtx tmp[8];
                        int nclip = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
                        if(nclip < 3) continue;
                        Vtx v0 = tmp[0];
                        for(int k=1; k+1<nclip; ++k){
                            project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
                        }
                    }
                }
            }
            goto draw_decals_and_preview;
        }
    }

    // Fallback: scan all tris (slower, but safe if grid missing)
    for(size_t i=0;i<w->tri_count;i++){
        const Tri3D* t = &w->tris[i];
        if(tri_backface_world(t, cam->pos)) continue;
        Vec3 center = v3_mul(v3_add(v3_add(t->p0, t->p1), t->p2), 1.0f/3.0f);

        Vec3 dc = v3_sub(center, cam->pos);
        if(v3_dot(dc, dc) > maxd2) continue;

        float lm = renderer_light_mul_at(w, center);
        Vtx in[3];
        in[0] = (Vtx){ world_to_view(t->p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(t->p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(t->p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            if(t->key_black) project_and_draw_key_black_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
            else project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
        }
    }

draw_decals_and_preview:

    if(w->decal_count > 0){
        size_t start = (w->decal_head + WORLD_MAX_DECALS - w->decal_count) % WORLD_MAX_DECALS;
        for(size_t i=0; i<w->decal_count; ++i){
            const Decal* d = &w->decals[(start + i) % WORLD_MAX_DECALS];
            const Tri3D* tris[2] = { &d->t0, &d->t1 };
            for(int ti=0; ti<2; ++ti){
                const Tri3D* t = tris[ti];
                Vtx in[3];
                in[0] = (Vtx){ world_to_view(t->p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
                in[1] = (Vtx){ world_to_view(t->p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
                in[2] = (Vtx){ world_to_view(t->p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

                Vtx tmp[8];
                int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
                if(n < 3) continue;
                Vtx v0 = tmp[0];
                for(int k=1; k+1<n; ++k){

                    project_and_draw_key_black_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, 2.20f);
                }
            }
        }
    }

    if(w->preview_active){
        const Tri3D* tris[2] = { &w->preview.t0, &w->preview.t1 };
        for(int ti=0; ti<2; ++ti){
            const Tri3D* t = tris[ti];
            Vtx in[3];
            in[0] = (Vtx){ world_to_view(t->p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
            in[1] = (Vtx){ world_to_view(t->p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
            in[2] = (Vtx){ world_to_view(t->p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

            Vtx tmp[8];
            int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
            if(n < 3) continue;
            Vtx v0 = tmp[0];
            for(int k=1; k+1<n; ++k){
                project_and_draw_key_black_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, 2.20f);
            }
        }
    }
}

static Vec3 yaw_rotate_y(Vec3 p, float yaw){
    float c = cosf(yaw);
    float sn = sinf(yaw);
    return v3(p.x * c - p.z * sn,
              p.y,
              p.x * sn + p.z * c);
}

static Vec3 pitch_rotate_x(Vec3 p, float pitch){
    float c = cosf(pitch);
    float sn = sinf(pitch);
    return v3(p.x,
              p.y * c - p.z * sn,
              p.y * sn + p.z * c);
}

static Vec3 roll_rotate_z(Vec3 p, float roll){
    float c = cosf(roll);
    float sn = sinf(roll);
    return v3(p.x * c - p.y * sn,
              p.x * sn + p.y * c,
              p.z);
}

void renderer_draw_mesh_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                             const Mesh* m, Vec3 pos, float yaw_rad, float scale)
{
    if(!fb || !w || !cam || !m) return;
    if(!m->tris || m->tri_count == 0) return;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    for(size_t i=0;i<m->tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        Vec3 p0 = v3_add(pos, yaw_rotate_y(v3_mul(t->p0, scale), yaw_rad));
        Vec3 p1 = v3_add(pos, yaw_rotate_y(v3_mul(t->p1, scale), yaw_rad));
        Vec3 p2 = v3_add(pos, yaw_rotate_y(v3_mul(t->p2, scale), yaw_rad));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
        }
    }
}


void renderer_draw_mesh_world_ypr(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                 const Mesh* m,
                                 Vec3 pivot_world_pos,
                                 float yaw_rad, float pitch_rad, float roll_rad,
                                 Vec3 local_pivot,
                                 float scale)
{
    if(!fb || !w || !cam || !m) return;
    if(!m->tris || m->tri_count == 0) return;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    for(size_t i=0;i<m->tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        // Transform: scale -> (p - local_pivot) -> yaw/pitch/roll -> +local_pivot -> +pivot_world_pos
        Vec3 lp0 = v3_mul(v3_sub(t->p0, local_pivot), scale);
        Vec3 lp1 = v3_mul(v3_sub(t->p1, local_pivot), scale);
        Vec3 lp2 = v3_mul(v3_sub(t->p2, local_pivot), scale);

        Vec3 rp0 = roll_rotate_z(pitch_rotate_x(yaw_rotate_y(lp0, yaw_rad), pitch_rad), roll_rad);
        Vec3 rp1 = roll_rotate_z(pitch_rotate_x(yaw_rotate_y(lp1, yaw_rad), pitch_rad), roll_rad);
        Vec3 rp2 = roll_rotate_z(pitch_rotate_x(yaw_rotate_y(lp2, yaw_rad), pitch_rad), roll_rad);

        Vec3 p0 = v3_add(pivot_world_pos, v3_add(rp0, v3_mul(local_pivot, scale)));
        Vec3 p1 = v3_add(pivot_world_pos, v3_add(rp1, v3_mul(local_pivot, scale)));
        Vec3 p2 = v3_add(pivot_world_pos, v3_add(rp2, v3_mul(local_pivot, scale)));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
        }
    }
}

void renderer_draw_animmesh_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                 const FbxAnimBaked* a, int frame_index,
                                 Vec3 pos, float yaw_rad, float scale)
{
    if(!fb || !w || !cam || !a) return;
    const Mesh* m = &a->mesh;
    if(!m->tris || m->tri_count == 0) return;
    if(!a->frames || a->frame_count <= 0) return;

    if(frame_index < 0) frame_index = 0;
    if(frame_index >= a->frame_count) frame_index = a->frame_count - 1;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    const size_t tri_count = m->tri_count;
    const size_t base = (size_t)frame_index * a->tri_vert_count;

    for(size_t i=0;i<tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        const Vec3 lp0 = a->frames[base + i*3 + 0];
        const Vec3 lp1 = a->frames[base + i*3 + 1];
        const Vec3 lp2 = a->frames[base + i*3 + 2];

        Vec3 p0 = v3_add(pos, yaw_rotate_y(v3_mul(lp0, scale), yaw_rad));
        Vec3 p1 = v3_add(pos, yaw_rotate_y(v3_mul(lp1, scale), yaw_rad));
        Vec3 p2 = v3_add(pos, yaw_rotate_y(v3_mul(lp2, scale), yaw_rad));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            project_and_draw_lit(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm);
        }
    }
}

void renderer_draw_animmesh_world_blood(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                 const FbxAnimBaked* a, int frame_index,
                                 Vec3 pos, float yaw_rad, float scale,
                                 float bloodiness)
{
    if(!fb || !w || !cam || !a) return;
    const Mesh* m = &a->mesh;
    if(!m->tris || m->tri_count == 0) return;
    if(!a->frames || a->frame_count <= 0) return;

    if(frame_index < 0) frame_index = 0;
    if(frame_index >= a->frame_count) frame_index = a->frame_count - 1;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    const size_t tri_count = m->tri_count;
    const size_t base = (size_t)frame_index * a->tri_vert_count;

    for(size_t i=0;i<tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        const Vec3 lp0 = a->frames[base + i*3 + 0];
        const Vec3 lp1 = a->frames[base + i*3 + 1];
        const Vec3 lp2 = a->frames[base + i*3 + 2];

        Vec3 p0 = v3_add(pos, yaw_rotate_y(v3_mul(lp0, scale), yaw_rad));
        Vec3 p1 = v3_add(pos, yaw_rotate_y(v3_mul(lp1, scale), yaw_rad));
        Vec3 p2 = v3_add(pos, yaw_rotate_y(v3_mul(lp2, scale), yaw_rad));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            project_and_draw_lit_blood(fb, &v0, &tmp[k], &tmp[k+1], fov_deg, lm, bloodiness);
        }
    }
}

void renderer_draw_animmesh_world_ypr(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                     const FbxAnimBaked* a, int frame_index,
                                     Vec3 pivot_world_pos,
                                     float yaw_rad, float pitch_rad, float roll_rad,
                                     Vec3 local_pivot,
                                     float scale)
{
    if(!fb || !w || !cam || !a) return;
    const Mesh* m = &a->mesh;
    if(!m->tris || m->tri_count == 0) return;
    if(!a->frames || a->frame_count <= 0) return;

    if(frame_index < 0) frame_index = 0;
    if(frame_index >= a->frame_count) frame_index = a->frame_count - 1;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    const size_t tri_count = m->tri_count;
    const size_t base = (size_t)frame_index * a->tri_vert_count;

    const Vec3 pivot_scaled = v3_mul(local_pivot, scale);

    for(size_t i=0;i<tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        const Vec3 lp0 = a->frames[base + i*3 + 0];
        const Vec3 lp1 = a->frames[base + i*3 + 1];
        const Vec3 lp2 = a->frames[base + i*3 + 2];

        Vec3 v0 = v3_mul(v3_sub(lp0, local_pivot), scale);
        Vec3 v1 = v3_mul(v3_sub(lp1, local_pivot), scale);
        Vec3 v2 = v3_mul(v3_sub(lp2, local_pivot), scale);

        // Apply roll -> pitch -> yaw
        v0 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v0, roll_rad), pitch_rad), yaw_rad);
        v1 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v1, roll_rad), pitch_rad), yaw_rad);
        v2 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v2, roll_rad), pitch_rad), yaw_rad);

        Vec3 p0 = v3_add(pivot_world_pos, v3_add(v0, yaw_rotate_y(pivot_scaled, yaw_rad)));
        Vec3 p1 = v3_add(pivot_world_pos, v3_add(v1, yaw_rotate_y(pivot_scaled, yaw_rad)));
        Vec3 p2 = v3_add(pivot_world_pos, v3_add(v2, yaw_rotate_y(pivot_scaled, yaw_rad)));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        // Backface cull (view space)
        Vec3 a0 = in[0].p;
        Vec3 a1 = in[1].p;
        Vec3 a2 = in[2].p;
        Vec3 e0 = v3_sub(a1,a0);
        Vec3 e1 = v3_sub(a2,a0);
        Vec3 n = v3_cross(e0,e1);
        if(n.z >= 0.0f) continue;

        project_and_draw_lit(fb, &in[0], &in[1], &in[2], fov_deg, lm);
    }
}

void renderer_draw_animmesh_world_ypr_blood(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                     const FbxAnimBaked* a, int frame_index,
                                     Vec3 pivot_world_pos,
                                     float yaw_rad, float pitch_rad, float roll_rad,
                                     Vec3 local_pivot,
                                     float scale,
                                     float bloodiness)
{
    if(!fb || !w || !cam || !a) return;
    const Mesh* m = &a->mesh;
    if(!m->tris || m->tri_count == 0) return;
    if(!a->frames || a->frame_count <= 0) return;

    if(frame_index < 0) frame_index = 0;
    if(frame_index >= a->frame_count) frame_index = a->frame_count - 1;

    Vec3 f,r,u;
    cam_basis(cam, &f,&r,&u);

    const size_t tri_count = m->tri_count;
    const size_t base = (size_t)frame_index * a->tri_vert_count;

    const Vec3 pivot_scaled = v3_mul(local_pivot, scale);

    for(size_t i=0;i<tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(!t->tex || !t->tex->pixels) continue;

        const Vec3 lp0 = a->frames[base + i*3 + 0];
        const Vec3 lp1 = a->frames[base + i*3 + 1];
        const Vec3 lp2 = a->frames[base + i*3 + 2];

        Vec3 v0 = v3_mul(v3_sub(lp0, local_pivot), scale);
        Vec3 v1 = v3_mul(v3_sub(lp1, local_pivot), scale);
        Vec3 v2 = v3_mul(v3_sub(lp2, local_pivot), scale);

        // Apply roll -> pitch -> yaw
        v0 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v0, roll_rad), pitch_rad), yaw_rad);
        v1 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v1, roll_rad), pitch_rad), yaw_rad);
        v2 = yaw_rotate_y(pitch_rotate_x(roll_rotate_z(v2, roll_rad), pitch_rad), yaw_rad);

        Vec3 p0 = v3_add(pivot_world_pos, v3_add(v0, yaw_rotate_y(pivot_scaled, yaw_rad)));
        Vec3 p1 = v3_add(pivot_world_pos, v3_add(v1, yaw_rotate_y(pivot_scaled, yaw_rad)));
        Vec3 p2 = v3_add(pivot_world_pos, v3_add(v2, yaw_rotate_y(pivot_scaled, yaw_rad)));

        Vec3 center = v3_mul(v3_add(v3_add(p0,p1),p2), 1.0f/3.0f);
        float lm = renderer_light_mul_at(w, center);

        Vtx in[3];
        in[0] = (Vtx){ world_to_view(p0, cam->pos, r,u,f), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ world_to_view(p1, cam->pos, r,u,f), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ world_to_view(p2, cam->pos, r,u,f), t->uv2, t->tex, t->wrap, true };

        // Backface cull (view space)
        // yk..
        Vec3 a0 = in[0].p;
        Vec3 a1 = in[1].p;
        Vec3 a2 = in[2].p;
        Vec3 e0 = v3_sub(a1,a0);
        Vec3 e1 = v3_sub(a2,a0);
        Vec3 n = v3_cross(e0,e1);
        if(n.z >= 0.0f) continue;

        project_and_draw_lit_blood(fb, &in[0], &in[1], &in[2], fov_deg, lm, bloodiness);
    }
}

typedef struct {
    float scale;
    Vec3 t;
    float rx, ry, rz;
} VmXf;

static Vec3 rot_x(Vec3 p, float r){
    float c = cosf(r), s = sinf(r);
    return v3(p.x, p.y*c - p.z*s, p.y*s + p.z*c);
}
static Vec3 rot_y(Vec3 p, float r){
    float c = cosf(r), s = sinf(r);
    return v3(p.x*c + p.z*s, p.y, -p.x*s + p.z*c);
}
static Vec3 rot_z(Vec3 p, float r){
    float c = cosf(r), s = sinf(r);
    return v3(p.x*c - p.y*s, p.x*s + p.y*c, p.z);
}

static Vec3 vm_xform(Vec3 p, const VmXf* xf){
    p = v3_mul(p, xf->scale);
    p = rot_x(p, xf->rx);
    p = rot_y(p, xf->ry);
    p = rot_z(p, xf->rz);
    p = v3_add(p, xf->t);
    return p;
}

void renderer_draw_viewmodel(Framebuffer* fb, const Mesh* m, float fov_deg,
                             float vm_scale, Vec3 vm_translate,
                             Vec3 vm_rot_deg,
                             Vec3* out_muzzle_view, int* out_muzzle_valid){
    if(out_muzzle_valid) *out_muzzle_valid = 0;
    if(!fb || !m || !m->tris || m->tri_count==0) return;

    VmXf xf;
    xf.scale = vm_scale;
    xf.t = vm_translate;
    xf.rx = deg_to_rad(vm_rot_deg.x);
    xf.ry = deg_to_rad(vm_rot_deg.y);
    xf.rz = deg_to_rad(vm_rot_deg.z);

    if(out_muzzle_view && out_muzzle_valid){
        Vec3 mv = vm_xform(m->muzzle_model, &xf);
        if(mv.z > CAMERA_NEAR_Z){
            *out_muzzle_view = mv;
            *out_muzzle_valid = 1;
        }
    }

    for(size_t i=0;i<m->tri_count;i++){
        const Tri3D* t = &m->tris[i];
        Vtx in[3];

        in[0] = (Vtx){ vm_xform(t->p0, &xf), t->uv0, t->tex, t->wrap, true };
        in[1] = (Vtx){ vm_xform(t->p1, &xf), t->uv1, t->tex, t->wrap, true };
        in[2] = (Vtx){ vm_xform(t->p2, &xf), t->uv2, t->tex, t->wrap, true };

        Vtx tmp[8];
        int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
        if(n < 3) continue;

        Vtx v0 = tmp[0];
        for(int k=1; k+1<n; ++k){
            project_and_draw(fb, &v0, &tmp[k], &tmp[k+1], fov_deg);
        }
    }
}

static void draw_tri_key_black_clipped(Framebuffer* fb, const Vtx* a, const Vtx* b, const Vtx* c,
                                      float fov_deg, float light_mul){
    Vtx in[3] = { *a, *b, *c };
    Vtx tmp[8];
    int n = clip_near(in, 3, tmp, CAMERA_NEAR_Z);
    if(n < 3) return;

    Vtx v0 = tmp[0];
    for(int i=1; i+1<n; ++i){
        project_and_draw_key_black_lit(fb, &v0, &tmp[i], &tmp[i+1], fov_deg, light_mul);
    }
}

void renderer_draw_billboard_world_key_black(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                            const Texture* tex, Vec3 pos, float size){
    if(!fb || !w || !cam || !tex || !tex->pixels) return;
    if(size <= 0.0f) return;

    Vec3 f,r,u;
    cam_basis(cam, &f, &r, &u);

    float hs = 0.5f * size;

    Vec3 p0 = v3_add(pos, v3_add(v3_mul(r,-hs), v3_mul(u, hs)));
    Vec3 p1 = v3_add(pos, v3_add(v3_mul(r, hs), v3_mul(u, hs)));
    Vec3 p2 = v3_add(pos, v3_add(v3_mul(r, hs), v3_mul(u,-hs)));
    Vec3 p3 = v3_add(pos, v3_add(v3_mul(r,-hs), v3_mul(u,-hs)));

    Vtx v0 = { world_to_view(p0, cam->pos, r,u,f), v2(0,0), tex, false, true };
    Vtx v1 = { world_to_view(p1, cam->pos, r,u,f), v2(1,0), tex, false, true };
    Vtx v2_ = { world_to_view(p2, cam->pos, r,u,f), v2(1,1), tex, false, true };
    Vtx v3_ = { world_to_view(p3, cam->pos, r,u,f), v2(0,1), tex, false, true };

    float light = renderer_light_mul_at(w, pos);

    draw_tri_key_black_clipped(fb, &v0, &v1, &v2_, fov_deg, light);
    draw_tri_key_black_clipped(fb, &v0, &v2_, &v3_, fov_deg, light);
}

void renderer_draw_decal_world_key_black(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                        const Texture* tex, Vec3 pos, Vec3 n, float size){
    if(!fb || !w || !cam || !tex || !tex->pixels) return;
    if(size <= 0.0f) return;

    Vec3 f,r,u;
    cam_basis(cam, &f, &r, &u);

    Vec3 nn = v3_norm(n);
    if(v3_len(nn) < 1e-6f) nn = v3(0,1,0);

    Vec3 a = (fabsf(nn.y) < 0.95f) ? v3(0,1,0) : v3(1,0,0);
    Vec3 t = v3_norm(v3_cross(a, nn));
    Vec3 b = v3_norm(v3_cross(nn, t));

    float hs = 0.5f * size;

    Vec3 p0 = v3_add(pos, v3_add(v3_mul(t,-hs), v3_mul(b, hs)));
    Vec3 p1 = v3_add(pos, v3_add(v3_mul(t, hs), v3_mul(b, hs)));
    Vec3 p2 = v3_add(pos, v3_add(v3_mul(t, hs), v3_mul(b,-hs)));
    Vec3 p3 = v3_add(pos, v3_add(v3_mul(t,-hs), v3_mul(b,-hs)));

    Vtx v0 = { world_to_view(p0, cam->pos, r,u,f), v2(0,0), tex, false, true };
    Vtx v1 = { world_to_view(p1, cam->pos, r,u,f), v2(1,0), tex, false, true };
    Vtx v2_ = { world_to_view(p2, cam->pos, r,u,f), v2(1,1), tex, false, true };
    Vtx v3_ = { world_to_view(p3, cam->pos, r,u,f), v2(0,1), tex, false, true };

    float light = renderer_light_mul_at(w, pos);

    draw_tri_key_black_clipped(fb, &v0, &v1, &v2_, fov_deg, light);
    draw_tri_key_black_clipped(fb, &v0, &v2_, &v3_, fov_deg, light);
}
