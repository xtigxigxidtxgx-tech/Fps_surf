// main.c - FPS surf (ps2sdk + gsKit)  ETAPA 2
//
// Controles (DualShock):
//   Stick izq (o cruceta) = moverte / strafe
//   Stick der             = mirar
//   L1 = apuntar   R1 = disparar   X = saltar   CIRCULO = agacharse
//   START = reaparecer arriba
//
// Fisica: copia de GoldSrc (CS 1.6) con valores de servidor surf:
//   gravedad 800, accel 10, airaccel 100, friccion 4, salto 45 unidades.
// Mapa: plataforma alta + 2 rampas de surf en V que bajan 4800 unidades.
// Piso: Texture Splatting en 2 pasadas (pasto NEAREST + tierra LINEAR con
//       Vertex Alpha Blending, texturas procedurales 64x64 CT32 en RAM,
//       grilla 32x32 quads = 2048 tris, UV 0..40 y niebla por vertice).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <libpad.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>

// ================= Fisica GoldSrc =================
#define GRAVITY     800.0f
#define MAXSPEED    250.0f
#define ACCEL       10.0f
#define AIRACCEL    100.0f   // servidores surf (CS 1.6 normal = 10)
#define AIRCAP      30.0f
#define FRICTION    4.0f
#define STOPSPEED   75.0f
#define JUMP_V      268.33f  // sqrt(2*800*45)
#define MAXVEL      3500.0f
#define DUCK_MUL    0.333f
#define EYE_STAND   64.0f
#define EYE_DUCK    28.0f

// ================= Mapa =================
#define PLAT_Y      900.0f
#define GAP_HALF    72.0f
#define RAMP_Z0     -500.0f
#define RAMP_L      4800.0f
#define RAMP_W      400.0f
#define RAMP_SEG    400.0f
#define RAMP_DESC   0.15f

// ================= Piso Texture Splatting (32x32, UV 0..40) =================
#define TEX_SIZE       64
#define FLOOR_GRID     32            // 32x32 quads = 2048 triangulos
#define FLOOR_X0       -4096.0f      // coincide exacto con rects[0] (8192x8192)
#define FLOOR_X1       4096.0f
#define FLOOR_Z0       -2048.0f
#define FLOOR_Z1       6144.0f
#define FLOOR_UV_REP   40.0f         // 40 repeticiones por eje
#define PASS2_Y_OFF    0.005f        // micro-offset Y anti Z-fighting
#define SPLAT_SCALE    (120.0f / 8192.0f) // escala ruido 120->8192

// Cielo gris-celeste claro + niebla por vertice escalada al mapa surf
#define SKY_R          155
#define SKY_G          165
#define SKY_B          175
#define FOG_START      900.0f
#define FOG_END        4200.0f

// ================= Camara / juego =================
#define NEAR_Z      1.0f
#define TURN_RATE   2.8f     // rad/seg
#define PITCH_LIM   1.50f
#define FIRE_DELAY  0.85f
#define PUMP_TRAVEL 4.5f
#define DEADZONE    0.20f
#define PAD_PORT    0
#define PAD_SLOT    0
#define PBUF        160

typedef struct { float x, y, z; } V3;
typedef struct {
    float px, py, pz;
    float fx, fy, fz;
    float rx, ry, rz;
    float ux, uy, uz;
    float f, cx, cy, tx, ty;
} Cam;
typedef struct { float lx, ly, rx, ry; unsigned int btn; } Input;
typedef struct { V3 pos, vel; float yaw, pitch, eye; } Player;
typedef struct { float sx[10], sy[10]; int n; float key; u64 color; } Poly;
typedef struct { V3 o, r, c, n, ku, kv; } SurfRamp;
typedef struct { float x0, x1, z0, z1, y; } FloorRect;
typedef struct { int cyl; float cx, cy, cz, hx, hy, hz; int r, g, b, pump; } GunBox;

// Estructuras exclusivas para el piso con Texture Splatting
typedef struct {
    float x, y, z;
    float u, v;
    int r, g, b, a;
} FloorVert;

typedef struct {
    GSTEXTURE gsTex;
    u64 tex0;
    u64 tex1;
    u64 clamp;
} FloorTex;

static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;
static Poly pbuf[PBUF];
static SurfRamp ramps[2];
static FloorTex grassTex, dirtTex;
static FloorVert floorGrid[FLOOR_GRID + 1][FLOOR_GRID + 1];

static const FloorRect rects[2] = {
    { FLOOR_X0, FLOOR_X1, FLOOR_Z0, FLOOR_Z1, 0.0f },  // piso (8192x8192)
    { -GAP_HALF, GAP_HALF, -500.0f, 0.0f, PLAT_Y }     // plataforma
};

// ---------------- Vectores ----------------
static V3 v3(float x, float y, float z) { V3 v; v.x = x; v.y = y; v.z = z; return v; }
static V3 vadd(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static V3 vmul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V3 vcross(V3 a, V3 b)
{
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static V3 vnorm(V3 a)
{
    float l = sqrtf(vdot(a, a));
    if (l < 1.0e-6f) return a;
    return vmul(a, 1.0f / l);
}
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---------------- Texturas procedurales 64x64 (CT32) ----------------
static u32 floor_rng = 0x51A7C0DEu;

static u32 floor_rng_next(void)
{
    u32 x = floor_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    floor_rng = x;
    return x;
}

static int floor_rng_range(int lo, int hi)
{
    return lo + (int)(floor_rng_next() % (u32)(hi - lo + 1));
}

static u32 f32_to_u32(float f)
{
    union { float f; u32 u; } u;
    u.f = f;
    return u.u;
}

static float splat_noise_2d(float x, float z)
{
    float sx = (x - (FLOOR_X0 + FLOOR_X1) * 0.5f) * SPLAT_SCALE;
    float sz = (z - (FLOOR_Z0 + FLOOR_Z1) * 0.5f) * SPLAT_SCALE;
    float n = 0.0f;
    n += 0.44f * sinf(sx * 0.11f + sz * 0.07f);
    n += 0.28f * cosf(sx * 0.19f - sz * 0.15f + 1.2f);
    n += 0.18f * sinf(sx * 0.31f + sz * 0.27f - 0.8f);
    n += 0.10f * cosf(sx * 0.53f - sz * 0.49f + 2.4f);
    return clampf(n * 0.5f + 0.5f, 0.0f, 1.0f);
}

static int dirt_vertex_alpha(float x, float z)
{
    float n = splat_noise_2d(x, z);
    if (n < 0.46f) return 0;
    if (n < 0.62f) {
        float t = (n - 0.46f) / (0.62f - 0.46f);
        t = t * t * (3.0f - 2.0f * t);
        return (int)(t * 80.0f + 0.5f);
    }
    {
        float t = clampf((n - 0.62f) / 0.26f, 0.0f, 1.0f);
        return 80 + (int)(t * 48.0f + 0.5f);
    }
}

static void floor_tex_upload(FloorTex *out, u32 *pixels, int filter)
{
    u32 texSize;
    int fbit;

    memset(out, 0, sizeof(*out));
    out->gsTex.Width = TEX_SIZE;
    out->gsTex.Height = TEX_SIZE;
    out->gsTex.PSM = GS_PSM_CT32;
    out->gsTex.Mem = pixels;
    out->gsTex.Filter = filter;
    out->gsTex.Clut = NULL;
    out->gsTex.ClutPSM = 0;
    out->gsTex.ClutStorageMode = 0;

    // Reservar VRAM explicitamente antes de subir (evita corrupcion de framebuffer)
    texSize = gsKit_texture_size(TEX_SIZE, TEX_SIZE, GS_PSM_CT32);
    out->gsTex.Vram = gsKit_vram_alloc(gs, texSize, GSKIT_ALLOC_USERBUFFER);
    gsKit_texture_upload(gs, &out->gsTex);

    // TEX0: TBP0 = Vram/256, TBW = 1 (64/64), TW=6, TH=6, TCC=1 (RGBA), TFX=0 (MODULATE)
    out->tex0 = GS_SETREG_TEX0(out->gsTex.Vram / 256,
                               TEX_SIZE / 64,
                               GS_PSM_CT32,
                               6, 6, 1, 0,
                               0, 0, 0, 0, 0);

    // TEX1: 0 = GS_FILTER_NEAREST, 1 = GS_FILTER_LINEAR
    fbit = (filter == GS_FILTER_LINEAR) ? 1 : 0;
    out->tex1 = GS_SETREG_TEX1(0, 0, fbit, fbit, 0, 0, 0);

    // CLAMP: REPEAT en S y T para permitir tiling UV 0.0..40.0
    out->clamp = GS_SETREG_CLAMP(0, 0, 0, 0, 0, 0);
}

static void floor_textures_init(void)
{
    u32 *grassBuf = (u32 *)memalign(128, TEX_SIZE * TEX_SIZE * 4);
    u32 *dirtBuf  = (u32 *)memalign(128, TEX_SIZE * TEX_SIZE * 4);
    int x, y;

    // Pasto 64x64: tonos verde musgo y oliva apagado [75,95,40], GS_FILTER_NEAREST
    floor_rng = 0x13572468u;
    for (y = 0; y < TEX_SIZE; y++) {
        for (x = 0; x < TEX_SIZE; x++) {
            int r = 75 + floor_rng_range(-12, 16);
            int g = 95 + floor_rng_range(-14, 18);
            int b = 40 + floor_rng_range(-8, 12);
            int grain = (int)(((x * 13 + y * 29) ^ (x * 7 - y * 11)) & 7);
            if (grain == 0) {
                r -= 10; g -= 12; b -= 6;
            } else if (grain == 7 && (floor_rng_next() & 3u) == 0u) {
                r += 14; g += 16; b += 7;
            }
            // En el GS de PS2, Alpha opaco de textura = 128 (0x80), NO 255
            grassBuf[y * TEX_SIZE + x] =
                (u32)clampi(r, 0, 255) |
                ((u32)clampi(g, 0, 255) << 8) |
                ((u32)clampi(b, 0, 255) << 16) |
                ((u32)128 << 24);
        }
    }
    floor_tex_upload(&grassTex, grassBuf, GS_FILTER_NEAREST);

    // Tierra 64x64: marron tierra [85,70,55] + puntos oscuros y piedritas, GS_FILTER_LINEAR
    floor_rng = 0x2468ACE1u;
    for (y = 0; y < TEX_SIZE; y++) {
        for (x = 0; x < TEX_SIZE; x++) {
            int r = 85 + floor_rng_range(-12, 14);
            int g = 70 + floor_rng_range(-10, 12);
            int b = 55 + floor_rng_range(-10, 10);
            u32 roll = floor_rng_next() % 100u;
            if (roll < 7u) {
                r -= 28; g -= 24; b -= 20;
            } else if (roll > 94u) {
                int stone = floor_rng_range(122, 148);
                r = stone; g = stone - 3; b = stone - 8;
            }
            dirtBuf[y * TEX_SIZE + x] =
                (u32)clampi(r, 0, 255) |
                ((u32)clampi(g, 0, 255) << 8) |
                ((u32)clampi(b, 0, 255) << 16) |
                ((u32)128 << 24);
        }
    }
    floor_tex_upload(&dirtTex, dirtBuf, GS_FILTER_LINEAR);
}

// ---------------- Pad ----------------
static float dzone(int v)
{
    float f = ((float)v - 128.0f) / 128.0f;
    if (fabsf(f) < DEADZONE) return 0.0f;
    return f;
}

static void pad_update(Input *in)
{
    static int mode_set = 0;
    struct padButtonStatus b;
    unsigned int pressed;
    int st;
    in->lx = in->ly = in->rx = in->ry = 0.0f;
    in->btn = 0;
    st = padGetState(PAD_PORT, PAD_SLOT);
    if (st != PAD_STATE_STABLE && st != PAD_STATE_FINDCTP1)
        return;
    if (!mode_set) {
        padSetMainMode(PAD_PORT, PAD_SLOT, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
        mode_set = 1;
        return;
    }
    if (padRead(PAD_PORT, PAD_SLOT, &b) == 0)
        return;
    pressed = 0xffff ^ b.btns;
    in->btn = pressed;
    if ((b.mode >> 4) == 7) {
        in->lx = dzone(b.ljoy_h);
        in->ly = dzone(b.ljoy_v);
        in->rx = dzone(b.rjoy_h);
        in->ry = dzone(b.rjoy_v);
    }
    if (pressed & PAD_UP)    in->ly -= 1.0f;
    if (pressed & PAD_DOWN)  in->ly += 1.0f;
    if (pressed & PAD_LEFT)  in->lx -= 1.0f;
    if (pressed & PAD_RIGHT) in->lx += 1.0f;
    in->lx = clampf(in->lx, -1.0f, 1.0f);
    in->ly = clampf(in->ly, -1.0f, 1.0f);
}

// ---------------- Mapa: rampas ----------------
static void ramp_init(SurfRamp *k, V3 o, V3 c)
{
    V3 cn, nr;
    float det;
    k->o = o;
    k->c = c;
    k->r = v3(0.0f, -RAMP_DESC, 1.0f);
    k->n = vnorm(vcross(c, k->r));
    if (k->n.y < 0.0f) k->n = vmul(k->n, -1.0f);
    cn = vcross(c, k->n);
    nr = vcross(k->n, k->r);
    det = vdot(k->r, cn);
    k->ku = vmul(cn, 1.0f / det);
    k->kv = vmul(nr, 1.0f / det);
}

static V3 ramp_point(const SurfRamp *k, float u, float v)
{
    return vadd(k->o, vadd(vmul(k->r, u), vmul(k->c, v)));
}

// ---------------- Fisica ----------------
static int on_ground(const V3 *p, float vy)
{
    int i;
    if (vy > 180.0f) return 0;
    for (i = 0; i < 2; i++) {
        const FloorRect *r = &rects[i];
        if (p->x >= r->x0 && p->x <= r->x1 && p->z >= r->z0 && p->z <= r->z1) {
            float d = p->y - r->y;
            if (d >= -0.1f && d <= 2.0f) return 1;
        }
    }
    return 0;
}

static void friction(V3 *vel, float dt)
{
    float speed = sqrtf(vel->x * vel->x + vel->z * vel->z);
    float control, drop, ns;
    if (speed < 0.1f) return;
    control = speed < STOPSPEED ? STOPSPEED : speed;
    drop = control * FRICTION * dt;
    ns = speed - drop;
    if (ns < 0.0f) ns = 0.0f;
    ns /= speed;
    vel->x *= ns;
    vel->z *= ns;
}

static void accelerate(V3 *vel, V3 wishdir, float wishspeed, float accel, float cap, float dt)
{
    float wishspd = wishspeed > cap ? cap : wishspeed;
    float cur = vel->x * wishdir.x + vel->z * wishdir.z;
    float add = wishspd - cur;
    float as;
    if (add <= 0.0f) return;
    as = accel * wishspeed * dt;
    if (as > add) as = add;
    vel->x += as * wishdir.x;
    vel->z += as * wishdir.z;
}

static void player_reset(Player *p)
{
    p->pos = v3(0.0f, PLAT_Y, -300.0f);
    p->vel = v3(0.0f, 0.0f, 0.0f);
    p->yaw = 0.0f;
    p->pitch = 0.0f;
    p->eye = EYE_STAND;
}

static void player_move(Player *p, const Input *in, int jump, int duck, float dt)
{
    float sy = sinf(p->yaw), cy = cosf(p->yaw);
    float fmove = -in->ly * 400.0f;
    float smove = in->lx * 400.0f;
    float wx = sy * fmove + cy * smove;
    float wz = cy * fmove - sy * smove;
    float wishspeed = sqrtf(wx * wx + wz * wz);
    float maxspd = MAXSPEED * (duck ? DUCK_MUL : 1.0f);
    V3 wishdir = v3(0.0f, 0.0f, 0.0f);
    V3 old;
    float spd3;
    int ground, i;
    if (wishspeed > 0.001f) { wishdir.x = wx / wishspeed; wishdir.z = wz / wishspeed; }
    if (wishspeed > maxspd) wishspeed = maxspd;
    ground = on_ground(&p->pos, p->vel.y);
    if (ground && jump) { p->vel.y = JUMP_V; ground = 0; }
    if (!ground) p->vel.y -= GRAVITY * 0.5f * dt;
    if (ground) {
        p->vel.y = 0.0f;
        friction(&p->vel, dt);
        accelerate(&p->vel, wishdir, wishspeed, ACCEL, 1.0e9f, dt);
    } else {
        accelerate(&p->vel, wishdir, wishspeed, AIRACCEL, AIRCAP, dt);
    }
    spd3 = sqrtf(vdot(p->vel, p->vel));
    if (spd3 > MAXVEL) p->vel = vmul(p->vel, MAXVEL / spd3);
    old = p->pos;
    p->pos = vadd(p->pos, vmul(p->vel, dt));

    // superficies de surf: se quita la velocidad contra el plano (overbounce 1.0)
    for (i = 0; i < 2; i++) {
        const SurfRamp *k = &ramps[i];
        V3 dn = vsub(p->pos, k->o);
        float dist = vdot(k->n, dn);
        if (dist < 0.0f) {
            float dold = vdot(k->n, vsub(old, k->o));
            if (dold >= -0.5f) {
                float u = vdot(dn, k->ku);
                float v = vdot(dn, k->kv);
                if (u >= 0.0f && u <= RAMP_L && v >= 0.0f && v <= RAMP_W) {
                    float back;
                    p->pos = vadd(p->pos, vmul(k->n, -dist + 0.03f));
                    back = vdot(p->vel, k->n);
                    if (back < 0.0f) p->vel = vsub(p->vel, vmul(k->n, back));
                }
            }
        }
    }

    // pisos horizontales
    for (i = 0; i < 2; i++) {
        const FloorRect *r = &rects[i];
        if (p->pos.x >= r->x0 && p->pos.x <= r->x1 &&
            p->pos.z >= r->z0 && p->pos.z <= r->z1 &&
            old.y >= r->y - 0.5f && p->pos.y < r->y) {
            p->pos.y = r->y;
            if (p->vel.y < 0.0f) p->vel.y = 0.0f;
        }
    }
    if (!on_ground(&p->pos, p->vel.y)) p->vel.y -= GRAVITY * 0.5f * dt;
}

// ---------------- Camara y recorte ----------------
static void make_cam(Cam *c, V3 eye, float yaw, float pitch, float th)
{
    float sy = sinf(yaw), cy = cosf(yaw), sp = sinf(pitch), cp = cosf(pitch);
    c->px = eye.x; c->py = eye.y; c->pz = eye.z;
    c->fx = sy * cp;  c->fy = sp;   c->fz = cy * cp;
    c->rx = cy;       c->ry = 0.0f; c->rz = -sy;
    c->ux = -sp * sy; c->uy = cp;   c->uz = -sp * cy;
    c->cx = gs->Width * 0.5f;
    c->cy = gs->Height * 0.5f;
    c->tx = th;
    c->f = c->cx / th;
    c->ty = c->cy / c->f;
}

static void w2c(const Cam *c, V3 w, V3 *o)
{
    float dx = w.x - c->px, dy = w.y - c->py, dzz = w.z - c->pz;
    o->x = dx * c->rx + dy * c->ry + dzz * c->rz;
    o->y = dx * c->ux + dy * c->uy + dzz * c->uz;
    o->z = dx * c->fx + dy * c->fy + dzz * c->fz;
}

static int clip_plane(const V3 *in, int n, V3 *out, float a, float b, float c, float d)
{
    int i, m = 0;
    for (i = 0; i < n; i++) {
        V3 p = in[i];
        V3 q = in[(i + 1) % n];
        float dp = a * p.x + b * p.y + c * p.z + d;
        float dq = a * q.x + b * q.y + c * q.z + d;
        if (dp >= 0.0f) out[m++] = p;
        if ((dp >= 0.0f) != (dq >= 0.0f)) {
            float t = dp / (dp - dq);
            out[m].x = p.x + (q.x - p.x) * t;
            out[m].y = p.y + (q.y - p.y) * t;
            out[m].z = p.z + (q.z - p.z) * t;
            m++;
        }
    }
    return m;
}

// cv = 4 vertices en espacio de camara. Devuelve 1 si queda algo visible.
static int build_poly(const Cam *c, const V3 *cv, u64 color, Poly *o)
{
    V3 a[16], b[16];
    int n = 4, i;
    float zs = 0.0f;
    for (i = 0; i < 4; i++) a[i] = cv[i];
    n = clip_plane(a, n, b, 0.0f, 0.0f, 1.0f, -NEAR_Z);  if (n < 3) return 0;
    n = clip_plane(b, n, a, 1.0f, 0.0f, c->tx, 0.0f);    if (n < 3) return 0;
    n = clip_plane(a, n, b, -1.0f, 0.0f, c->tx, 0.0f);   if (n < 3) return 0;
    n = clip_plane(b, n, a, 0.0f, 1.0f, c->ty, 0.0f);    if (n < 3) return 0;
    n = clip_plane(a, n, b, 0.0f, -1.0f, c->ty, 0.0f);   if (n < 3) return 0;
    for (i = 0; i < n; i++) {
        float iz = 1.0f / b[i].z;
        o->sx[i] = c->cx + c->f * b[i].x * iz;
        o->sy[i] = c->cy - c->f * b[i].y * iz;
        zs += b[i].z;
    }
    o->n = n;
    o->key = zs / (float)n;
    o->color = color;
    return 1;
}

static int push_quad(const Cam *c, V3 q0, V3 q1, V3 q2, V3 q3, u64 col, Poly *arr, int n)
{
    V3 cv[4];
    if (n >= PBUF) return n;
    w2c(c, q0, &cv[0]);
    w2c(c, q1, &cv[1]);
    w2c(c, q2, &cv[2]);
    w2c(c, q3, &cv[3]);
    if (build_poly(c, cv, col, &arr[n])) return n + 1;
    return n;
}

static int cmp_far_first(const void *pa, const void *pb)
{
    float ka = ((const Poly *)pa)->key;
    float kb = ((const Poly *)pb)->key;
    return (ka < kb) - (ka > kb);
}

static void flush_polys(const Poly *p, int n)
{
    int k, i;
    for (k = 0; k < n; k++) {
        for (i = 1; i < p[k].n - 1; i++) {
            gsKit_prim_triangle_3d(gs,
                                   p[k].sx[0], p[k].sy[0], 1,
                                   p[k].sx[i], p[k].sy[i], 1,
                                   p[k].sx[i + 1], p[k].sy[i + 1], 1,
                                   p[k].color);
        }
    }
}

static void rect2d(float x0, float y0, float x1, float y1, u64 col)
{
    gsKit_prim_triangle_3d(gs, x0, y0, 1, x1, y0, 1, x1, y1, 1, col);
    gsKit_prim_triangle_3d(gs, x0, y0, 1, x1, y1, 1, x0, y1, 1, col);
}

// ---------------- Piso: Texture Splatting en 2 pasadas ----------------
static int clip_floor_plane(const FloorVert *in, int n, FloorVert *out,
                            float a, float b, float c, float d)
{
    int i, m = 0;
    for (i = 0; i < n; i++) {
        const FloorVert *p = &in[i];
        const FloorVert *q = &in[(i + 1) % n];
        float dp = a * p->x + b * p->y + c * p->z + d;
        float dq = a * q->x + b * q->y + c * q->z + d;
        if (dp >= 0.0f) out[m++] = *p;
        if ((dp >= 0.0f) != (dq >= 0.0f)) {
            float t = dp / (dp - dq);
            out[m].x = p->x + (q->x - p->x) * t;
            out[m].y = p->y + (q->y - p->y) * t;
            out[m].z = p->z + (q->z - p->z) * t;
            out[m].u = p->u + (q->u - p->u) * t;
            out[m].v = p->v + (q->v - p->v) * t;
            out[m].r = (int)(p->r + (q->r - p->r) * t + 0.5f);
            out[m].g = (int)(p->g + (q->g - p->g) * t + 0.5f);
            out[m].b = (int)(p->b + (q->b - p->b) * t + 0.5f);
            out[m].a = (int)(p->a + (q->a - p->a) * t + 0.5f);
            m++;
        }
    }
    return m;
}

static void gs_bind_floor_pass(const FloorTex *tex, int alphaBlendOn)
{
    // 6 pares (valor, registro) = 96 bytes
    // Nota: gs->ZBuffering esta OFF en este proyecto (orden pintor).
    u64 *p = (u64 *)gsKit_heap_alloc(gs, 6, 96, GIF_AD);

    *p++ = 0;
    *p++ = GS_TEXFLUSH;

    *p++ = tex->tex0;
    *p++ = GS_TEX0_1;

    *p++ = tex->tex1;
    *p++ = GS_TEX1_1;

    *p++ = tex->clamp;
    *p++ = GS_CLAMP_1;

    // GS_ATEST_OFF (ATE=0), ZTE=0 (respetando pintor del juego base)
    *p++ = GS_SETREG_TEST(0, 0, 0, 0, 0, 0, 0, 1);
    *p++ = GS_TEST_1;

    if (alphaBlendOn) {
        *p++ = GS_SETREG_ALPHA(0, 1, 0, 1, 0);
        *p++ = GS_ALPHA_1;
    } else {
        *p++ = GS_SETREG_ALPHA(0, 0, 0, 0, 0);
        *p++ = GS_ALPHA_1;
    }
}

static void gs_restore_base_state(void)
{
    u64 *p = (u64 *)gsKit_heap_alloc(gs, 2, 32, GIF_AD);
    *p++ = GS_SETREG_TEST(0, 0, 0, 0, 0, 0, 0, 1);
    *p++ = GS_TEST_1;
    *p++ = GS_SETREG_ALPHA(0, 0, 0, 0, 0);
    *p++ = GS_ALPHA_1;
}

static void gs_emit_floor_tri(const Cam *c,
                              const FloorVert *v0,
                              const FloorVert *v1,
                              const FloorVert *v2,
                              int alphaBlendOn)
{
    const FloorVert *vs[3] = { v0, v1, v2 };
    int gx[3], gy[3], i;
    float q[3];
    u64 *p;

    for (i = 0; i < 3; i++) {
        float iz = 1.0f / vs[i]->z;
        float px = c->cx + c->f * vs[i]->x * iz;
        float py = c->cy - c->f * vs[i]->y * iz;
        gx[i] = clampi((int)(px * 16.0f + 0.5f) + gs->OffsetX, 0, 65535);
        gy[i] = clampi((int)(py * 16.0f + 0.5f) + gs->OffsetY, 0, 65535);
        q[i] = iz;
    }

    // 10 pares (valor, registro) = 160 bytes
    p = (u64 *)gsKit_heap_alloc(gs, 10, 160, GIF_AD);

    // PRIM: 3=TRIANGLE, IIP=1 (Gouraud), TME=1, FGE=0, ABE, FST=0 (STQ perspectiva)
    *p++ = GS_SETREG_PRIM(3, 1, 1, 0, alphaBlendOn ? 1 : 0, 0, 0, 0, 0);
    *p++ = GS_PRIM;

    for (i = 0; i < 3; i++) {
        u8 r = (u8)clampi(vs[i]->r, 0, 255);
        u8 g = (u8)clampi(vs[i]->g, 0, 255);
        u8 b = (u8)clampi(vs[i]->b, 0, 255);
        u8 a = (u8)clampi(vs[i]->a, 0, 128);
        u32 qb = f32_to_u32(q[i]);
        u32 sb = f32_to_u32(vs[i]->u * q[i]);
        u32 tb = f32_to_u32(vs[i]->v * q[i]);

        *p++ = (u64)r | ((u64)g << 8) | ((u64)b << 16) |
               ((u64)a << 24) | ((u64)qb << 32);
        *p++ = GS_RGBAQ;

        *p++ = (u64)sb | ((u64)tb << 32);
        *p++ = GS_ST;

        *p++ = (u64)gx[i] | ((u64)gy[i] << 16) | ((u64)1 << 32);
        *p++ = GS_XYZ2;
    }
}

static void draw_floor_quad(const Cam *c,
                            const FloorVert *v00, const FloorVert *v10,
                            const FloorVert *v11, const FloorVert *v01,
                            int alphaBlendOn)
{
    FloorVert a[12], b[12];
    int n = 4, i;

    a[0] = *v00; a[1] = *v10; a[2] = *v11; a[3] = *v01;

    // Recorte contra los 5 planos del frustum interpolando UV y RGBA
    n = clip_floor_plane(a, n, b, 0.0f, 0.0f, 1.0f, -NEAR_Z); if (n < 3) return;
    n = clip_floor_plane(b, n, a, 1.0f, 0.0f, c->tx, 0.0f);   if (n < 3) return;
    n = clip_floor_plane(a, n, b, -1.0f, 0.0f, c->tx, 0.0f);  if (n < 3) return;
    n = clip_floor_plane(b, n, a, 0.0f, 1.0f, c->ty, 0.0f);   if (n < 3) return;
    n = clip_floor_plane(a, n, b, 0.0f, -1.0f, c->ty, 0.0f);  if (n < 3) return;

    for (i = 1; i < n - 1; i++) {
        gs_emit_floor_tri(c, &b[0], &b[i], &b[i + 1], alphaBlendOn);
    }
}

static void render_floor_pass(const Cam *c, const FloorTex *tex, int isDirtPass)
{
    const float spanX = FLOOR_X1 - FLOOR_X0;
    const float spanZ = FLOOR_Z1 - FLOOR_Z0;
    const float stepX = spanX / (float)FLOOR_GRID;
    const float stepZ = spanZ / (float)FLOOR_GRID;
    const float stepUV = FLOOR_UV_REP / (float)FLOOR_GRID;
    const float yPos = isDirtPass ? PASS2_Y_OFF : 0.0f;
    int gx, gz;

    for (gz = 0; gz <= FLOOR_GRID; gz++) {
        float wz = FLOOR_Z0 + (float)gz * stepZ;
        float vv = (float)gz * stepUV;
        for (gx = 0; gx <= FLOOR_GRID; gx++) {
            float wx = FLOOR_X0 + (float)gx * stepX;
            float uu = (float)gx * stepUV;
            int r = 128, g = 128, b = 128, a = 128;
            float dx, dy, dz, dist, fogT;
            V3 camP;

            if (isDirtPass) {
                a = dirt_vertex_alpha(wx, wz);
                // Sombreado de profundidad en manchas de tierra (A > 40)
                if (a > 40) { r = 95; g = 95; b = 95; }
            }

            // Niebla por vertice hacia el color cielo (155, 165, 175)
            dx = wx - c->px;
            dy = yPos - c->py;
            dz = wz - c->pz;
            dist = sqrtf(dx * dx + dy * dy + dz * dz);
            fogT = clampf((dist - FOG_START) / (FOG_END - FOG_START), 0.0f, 1.0f);
            r = (int)(r + (SKY_R - r) * fogT + 0.5f);
            g = (int)(g + (SKY_G - g) * fogT + 0.5f);
            b = (int)(b + (SKY_B - b) * fogT + 0.5f);

            w2c(c, v3(wx, yPos, wz), &camP);
            floorGrid[gz][gx].x = camP.x;
            floorGrid[gz][gx].y = camP.y;
            floorGrid[gz][gx].z = camP.z;
            floorGrid[gz][gx].u = uu;
            floorGrid[gz][gx].v = vv;
            floorGrid[gz][gx].r = r;
            floorGrid[gz][gx].g = g;
            floorGrid[gz][gx].b = b;
            floorGrid[gz][gx].a = a;
        }
    }

    gs_bind_floor_pass(tex, isDirtPass);

    for (gz = 0; gz < FLOOR_GRID; gz++) {
        for (gx = 0; gx < FLOOR_GRID; gx++) {
            const FloorVert *v00 = &floorGrid[gz][gx];
            const FloorVert *v10 = &floorGrid[gz][gx + 1];
            const FloorVert *v01 = &floorGrid[gz + 1][gx];
            const FloorVert *v11 = &floorGrid[gz + 1][gx + 1];

            // Culling rapido detras de la camara
            if (v00->z < NEAR_Z && v10->z < NEAR_Z &&
                v01->z < NEAR_Z && v11->z < NEAR_Z) {
                continue;
            }
            // En pasada 2, saltar quads completamente invisibles
            if (isDirtPass &&
                v00->a == 0 && v10->a == 0 && v01->a == 0 && v11->a == 0) {
                continue;
            }

            draw_floor_quad(c, v00, v10, v11, v01, isDirtPass);
        }
    }

    // Flush por pasada para no desbordar la cola DMA de gsKit
    gsKit_queue_exec(gs);
}

static void draw_splat_floor(const Cam *c)
{
    render_floor_pass(c, &grassTex, 0); // Pasada 1: Pasto opaco (NEAREST)
    render_floor_pass(c, &dirtTex,  1); // Pasada 2: Tierra Vertex Alpha (LINEAR)
    gs_restore_base_state();
}

// ---------------- Mundo ----------------
static void draw_world(const Cam *c)
{
    const u64 ra = GS_SETREG_RGBAQ(0x4A, 0x6F, 0xA5, 0x80, 0x00);
    const u64 rb = GS_SETREG_RGBAQ(0x33, 0x50, 0x82, 0x80, 0x00);
    const u64 pc = GS_SETREG_RGBAQ(0x9A, 0x9A, 0xA2, 0x80, 0x00);
    int n = 0, i, s, k;

    // capa 1: nuevo piso Texture Splatting en 2 pasadas (reemplaza damero verde)
    draw_splat_floor(c);

    // capa 2: plataforma + rampas, ordenadas de lejos a cerca (intacto)
    n = 0;
    n = push_quad(c,
                  v3(-GAP_HALF, PLAT_Y, -500.0f), v3(GAP_HALF, PLAT_Y, -500.0f),
                  v3(GAP_HALF, PLAT_Y, 0.0f), v3(-GAP_HALF, PLAT_Y, 0.0f), pc, pbuf, n);
    for (k = 0; k < 2; k++) {
        const SurfRamp *r = &ramps[k];
        int segs = (int)(RAMP_L / RAMP_SEG);
        for (i = 0; i < segs; i++) {
            float u0 = i * RAMP_SEG, u1 = u0 + RAMP_SEG;
            for (s = 0; s < 2; s++) {
                float v0 = s * (RAMP_W * 0.5f), v1 = v0 + RAMP_W * 0.5f;
                n = push_quad(c,
                              ramp_point(r, u0, v0), ramp_point(r, u1, v0),
                              ramp_point(r, u1, v1), ramp_point(r, u0, v1),
                              ((i + s) & 1) ? ra : rb, pbuf, n);
            }
        }
    }
    qsort(pbuf, n, sizeof(Poly), cmp_far_first);
    flush_polys(pbuf, n);
}

// ---------------- Escopeta (cubitos + canon redondo) ----------------
static const GunBox gun[] = {
    //  cil   cx     cy      cz     hx     hy     hz     r    g    b  pump
    {  0,  0.0f, -0.9f,  15.0f, 0.65f, 0.65f, 9.5f,   36,  38,  44, 0 },
    {  0,  0.0f, -0.9f,  24.8f, 0.85f, 0.85f, 0.5f,   84,  86,  94, 0 },
    {  0,  0.0f, -1.3f,  13.0f, 1.5f,  1.1f,  4.5f,  122,  74,  34, 1 },
    {  0,  0.0f,  0.075f, 9.0f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  0.075f,15.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  0.075f,21.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    {  1,  0.0f,  1.1f,  17.0f, 0.75f, 0.0f, 12.0f,   44,  46,  52, 0 },
    {  1,  0.0f,  1.1f,  29.3f, 0.95f, 0.0f,  0.4f,   96,  98, 106, 0 },
    {  0,  0.0f,  2.05f, 26.0f, 0.25f, 0.25f, 0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  2.55f, 26.5f, 0.15f, 0.25f, 0.15f, 235, 235, 200, 0 },
    {  0,  0.0f,  0.0f,   0.0f, 1.7f,  1.9f,  5.5f,   58,  60,  66, 0 },
    {  0,  0.0f,  2.05f, -0.5f, 0.9f,  0.15f, 4.5f,   40,  42,  48, 0 },
    {  0, -0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0 },
    {  0,  0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0 },
    {  0, -1.9f,  0.95f, -3.3f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.95f, -1.9f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.95f, -0.5f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.35f, -3.3f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    {  0, -1.9f,  0.35f, -1.9f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    {  0, -1.9f,  0.35f, -0.5f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    {  0, -1.75f,-0.9f,   3.5f, 0.08f, 0.2f,  0.2f,  160, 160, 168, 0 },
    {  0, -1.75f, 0.9f,   3.5f, 0.08f, 0.2f,  0.2f,  160, 160, 168, 0 },
    {  0,  0.0f, -2.6f,   1.2f, 0.3f,  0.8f,  0.25f,  50,  52,  58, 0 },
    {  0,  0.0f, -2.6f,  -3.0f, 0.3f,  0.8f,  0.25f,  50,  52,  58, 0 },
    {  0,  0.0f, -3.35f, -0.9f, 0.3f,  0.25f, 2.4f,   50,  52,  58, 0 },
    {  0,  0.0f, -2.5f,  -0.9f, 0.12f, 0.6f,  0.12f, 150, 150, 155, 0 },
    {  0,  0.0f, -3.9f,  -5.5f, 1.1f,  2.0f,  1.4f,  122,  74,  34, 0 },
    {  0,  0.0f, -3.0f, -14.95f,1.0f,  1.5f,  1.95f, 122,  74,  34, 0 },
    {  0,  0.0f,  0.2f, -11.45f,1.0f,  1.7f,  5.45f, 122,  74,  34, 0 },
    {  0,  0.0f, -1.3f, -17.2f, 1.05f, 3.2f,  0.3f,   25,  25,  28, 0 }
};
#define GUN_N ((int)(sizeof(gun) / sizeof(gun[0])))

#define PI_F      3.14159265f
#define CYL_SIDES 10

static float cyl_c[CYL_SIDES + 1], cyl_s[CYL_SIDES + 1];
static float cyl_mc[CYL_SIDES], cyl_ms[CYL_SIDES];

static void cyl_init(void)
{
    int i;
    for (i = 0; i <= CYL_SIDES; i++) {
        float a = 2.0f * PI_F * (float)i / (float)CYL_SIDES;
        cyl_c[i] = cosf(a);
        cyl_s[i] = sinf(a);
    }
    for (i = 0; i < CYL_SIDES; i++) {
        float a = 2.0f * PI_F * ((float)i + 0.5f) / (float)CYL_SIDES;
        cyl_mc[i] = cosf(a);
        cyl_ms[i] = sinf(a);
    }
}

static float vm_ox, vm_oy, vm_oz, vm_ca, vm_sa;

static V3 vm_T(V3 p)
{
    return v3(p.x + vm_ox,
              p.y * vm_ca + p.z * vm_sa + vm_oy,
              -p.y * vm_sa + p.z * vm_ca + vm_oz);
}

static V3 vm_R(V3 n)
{
    return v3(n.x, n.y * vm_ca + n.z * vm_sa, -n.y * vm_sa + n.z * vm_ca);
}

static int push_face(const Cam *gc, int n, V3 fcl, V3 nl, const V3 *p, int r, int g, int b)
{
    V3 fc, nr, cv[4];
    float sh;
    int q;
    if (n >= PBUF - 8) return n;
    fc = vm_T(fcl);
    nr = vm_R(nl);
    if (vdot(nr, fc) >= 0.0f) return n;
    for (q = 0; q < 4; q++) cv[q] = vm_T(p[q]);
    sh = 0.45f + 0.55f * (nr.x * 0.356f + nr.y * 0.814f - nr.z * 0.458f);
    if (sh < 0.45f) sh = 0.45f;
    if (sh > 1.0f) sh = 1.0f;
    if (build_poly(gc, cv, GS_SETREG_RGBAQ((int)(r * sh), (int)(g * sh), (int)(b * sh), 0x80, 0x00),
                   &pbuf[n]))
        return n + 1;
    return n;
}

static int add_box(const Cam *gc, int n, float cx, float cy, float cz,
                   float hx, float hy, float hz, int r, int g, int b)
{
    static const int sg[4][2] = { {1, 1}, {1, -1}, {-1, -1}, {-1, 1} };
    float c3[3], h3[3];
    int ax, sgn, q;
    c3[0] = cx; c3[1] = cy; c3[2] = cz;
    h3[0] = hx; h3[1] = hy; h3[2] = hz;
    for (ax = 0; ax < 3; ax++) {
        for (sgn = -1; sgn <= 1; sgn += 2) {
            float fl[3], nl[3];
            int a1 = (ax + 1) % 3, a2 = (ax + 2) % 3;
            V3 p[4];
            fl[0] = c3[0]; fl[1] = c3[1]; fl[2] = c3[2];
            fl[ax] += sgn * h3[ax];
            nl[0] = nl[1] = nl[2] = 0.0f;
            nl[ax] = (float)sgn;
            for (q = 0; q < 4; q++) {
                float t[3];
                t[0] = fl[0]; t[1] = fl[1]; t[2] = fl[2];
                t[a1] += sg[q][0] * h3[a1];
                t[a2] += sg[q][1] * h3[a2];
                p[q] = v3(t[0], t[1], t[2]);
            }
            n = push_face(gc, n, v3(fl[0], fl[1], fl[2]), v3(nl[0], nl[1], nl[2]), p, r, g, b);
        }
    }
    return n;
}

static int add_cyl(const Cam *gc, int n, float cx, float cy, float cz,
                   float rad, float hl, int r, int g, int b)
{
    int k;
    for (k = 0; k < CYL_SIDES; k++) {
        V3 p[4];
        V3 nl = v3(cyl_mc[k], cyl_ms[k], 0.0f);
        V3 fcl = v3(cx + nl.x * rad, cy + nl.y * rad, cz);
        p[0] = v3(cx + rad * cyl_c[k],     cy + rad * cyl_s[k],     cz - hl);
        p[1] = v3(cx + rad * cyl_c[k],     cy + rad * cyl_s[k],     cz + hl);
        p[2] = v3(cx + rad * cyl_c[k + 1], cy + rad * cyl_s[k + 1], cz + hl);
        p[3] = v3(cx + rad * cyl_c[k + 1], cy + rad * cyl_s[k + 1], cz - hl);
        n = push_face(gc, n, fcl, nl, p, r, g, b);
    }
    return n;
}

static void draw_gun(const Cam *gc, float pump_off, float flash)
{
    int n = 0, i;
    for (i = 0; i < GUN_N; i++) {
        const GunBox *b = &gun[i];
        float cz = b->cz - (b->pump ? pump_off : 0.0f);
        if (b->cyl)
            n = add_cyl(gc, n, b->cx, b->cy, cz, b->hx, b->hz, b->r, b->g, b->b);
        else
            n = add_box(gc, n, b->cx, b->cy, cz, b->hx, b->hy, b->hz, b->r, b->g, b->b);
    }
    if (flash > 0.0f) {
        V3 m = vm_T(v3(0.0f, 1.1f, 30.4f));
        V3 cv[4];
        float R;
        R = 7.0f;
        cv[0] = v3(m.x - R, m.y, m.z); cv[1] = v3(m.x, m.y + R, m.z);
        cv[2] = v3(m.x + R, m.y, m.z); cv[3] = v3(m.x, m.y - R, m.z);
        if (build_poly(gc, cv, GS_SETREG_RGBAQ(255, 150, 30, 0x80, 0x00), &pbuf[n])) n++;
        R = 4.8f;
        cv[0] = v3(m.x - R, m.y - R, m.z); cv[1] = v3(m.x - R, m.y + R, m.z);
        cv[2] = v3(m.x + R, m.y + R, m.z); cv[3] = v3(m.x + R, m.y - R, m.z);
        if (build_poly(gc, cv, GS_SETREG_RGBAQ(255, 190, 60, 0x80, 0x00), &pbuf[n])) n++;
        R = 3.2f;
        cv[0] = v3(m.x - R, m.y, m.z); cv[1] = v3(m.x, m.y + R, m.z);
        cv[2] = v3(m.x + R, m.y, m.z); cv[3] = v3(m.x, m.y - R, m.z);
        if (build_poly(gc, cv, GS_SETREG_RGBAQ(255, 240, 120, 0x80, 0x00), &pbuf[n])) n++;
        R = 2.0f;
        cv[0] = v3(m.x - R, m.y - R, m.z); cv[1] = v3(m.x - R, m.y + R, m.z);
        cv[2] = v3(m.x + R, m.y + R, m.z); cv[3] = v3(m.x + R, m.y - R, m.z);
        if (build_poly(gc, cv, GS_SETREG_RGBAQ(255, 255, 230, 0x80, 0x00), &pbuf[n])) n++;
    }
    flush_polys(pbuf, n);
}

// ---------------- HUD ----------------
static void draw_hud(float ads, float hspeed)
{
    float W = (float)gs->Width, H = (float)gs->Height;
    float cx = W * 0.5f, cy = H * 0.5f;
    float frac = hspeed / 2000.0f;
    const u64 green = GS_SETREG_RGBAQ(0, 255, 0, 0x80, 0x00);
    if (ads < 0.5f) {
        rect2d(cx - 11.0f, cy - 1.0f, cx - 4.0f, cy + 1.0f, green);
        rect2d(cx + 4.0f, cy - 1.0f, cx + 11.0f, cy + 1.0f, green);
        rect2d(cx - 1.0f, cy - 11.0f, cx + 1.0f, cy - 4.0f, green);
        rect2d(cx - 1.0f, cy + 4.0f, cx + 1.0f, cy + 11.0f, green);
    }
    frac = clampf(frac, 0.0f, 1.0f);
    rect2d(cx - 102.0f, H - 36.0f, cx + 102.0f, H - 24.0f, GS_SETREG_RGBAQ(20, 20, 24, 0x80, 0x00));
    rect2d(cx - 100.0f, H - 34.0f, cx - 100.0f + 200.0f * frac, H - 26.0f,
           GS_SETREG_RGBAQ((int)(255 * frac), (int)(255 * (1.0f - frac)), 40, 0x80, 0x00));
}

// ---------------- Main ----------------
int main(void)
{
    Input in;
    Player pl;
    float ads = 0.0f, kick = 0.0f, punch = 0.0f, flash = 0.0f;
    float pump_t = FIRE_DELAY;
    unsigned int prev_btn = 0;
    float dt;
    // Cielo gris-celeste claro acorde a la niebla del nuevo piso
    const u64 sky = GS_SETREG_RGBAQ(SKY_R, SKY_G, SKY_B, 0x80, 0x00);

    ramp_init(&ramps[0], v3(-GAP_HALF, PLAT_Y, RAMP_Z0), v3(-1.0f, 1.5f, 0.0f));
    ramp_init(&ramps[1], v3(GAP_HALF, PLAT_Y, RAMP_Z0), v3(1.0f, 1.5f, 0.0f));
    cyl_init();

    SifInitRpc(0);
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    padInit(0);
    padPortOpen(PAD_PORT, PAD_SLOT, padBuf);

    gs = gsKit_init_global();
    gs->ZBuffering = GS_SETTING_OFF;
    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);
    gsKit_init_screen(gs);
    gsKit_mode_switch(gs, GS_ONESHOT);

    // Generar y subir las dos texturas procedurales 64x64 del piso a VRAM
    floor_textures_init();

    dt = (gs->Mode == GS_MODE_PAL) ? 0.02f : (1.0f / 60.0f);
    player_reset(&pl);
    printf("fps surf etapa 3 OK (%dx%d)\n", gs->Width, gs->Height);

    while (1) {
        Cam c, gc;
        V3 eye;
        float turn, k, th, ang, ph, pump_off, hspeed, tgt_eye;
        unsigned int edge;
        int duck;

        pad_update(&in);
        edge = in.btn & ~prev_btn;
        prev_btn = in.btn;

        if (in.btn & PAD_START) player_reset(&pl);
        if (pl.pos.y < -1500.0f) player_reset(&pl);

        // --- apuntar ---
        k = 10.0f * dt; if (k > 1.0f) k = 1.0f;
        ads += (((in.btn & PAD_L1) ? 1.0f : 0.0f) - ads) * k;

        // --- mirar ---
        turn = TURN_RATE * dt * (1.0f - 0.45f * ads);
        pl.yaw   += in.rx * turn;
        pl.pitch -= in.ry * turn;
        pl.pitch = clampf(pl.pitch, -PITCH_LIM, PITCH_LIM);

        // --- agacharse ---
        duck = (in.btn & PAD_CIRCLE) ? 1 : 0;
        tgt_eye = duck ? EYE_DUCK : EYE_STAND;
        k = 12.0f * dt; if (k > 1.0f) k = 1.0f;
        pl.eye += (tgt_eye - pl.eye) * k;

        // --- fisica ---
        player_move(&pl, &in, (edge & PAD_CROSS) ? 1 : 0, duck, dt);

        // --- disparo (balas infinitas) ---
        if (pump_t < FIRE_DELAY) pump_t += dt;
        if ((in.btn & PAD_R1) && pump_t >= FIRE_DELAY) {
            pump_t = 0.0f;
            kick = 1.0f;
            punch += 0.08f;
            flash = 0.07f;
        }
        k = 9.0f * dt; if (k > 1.0f) k = 1.0f;
        kick -= kick * k;
        k = 5.0f * dt; if (k > 1.0f) k = 1.0f;
        punch -= punch * k;
        if (flash > 0.0f) flash -= dt;

        // --- bombeo de la escopeta ---
        ph = pump_t / FIRE_DELAY; if (ph > 1.0f) ph = 1.0f;
        pump_off = 0.0f;
        if (ph > 0.25f && ph <= 0.5f) pump_off = (ph - 0.25f) * 4.0f * PUMP_TRAVEL;
        else if (ph > 0.5f && ph < 0.75f) pump_off = (0.75f - ph) * 4.0f * PUMP_TRAVEL;

        // --- camara ---
        eye = v3(pl.pos.x, pl.pos.y + pl.eye, pl.pos.z);
        th = 1.0f + (0.72f - 1.0f) * ads;
        make_cam(&c, eye, pl.yaw, clampf(pl.pitch + punch, -1.55f, 1.55f), th);
        make_cam(&gc, eye, 0.0f, 0.0f, 1.0f);   // el arma usa FOV fijo
        ang = kick * 0.13f;
        vm_ca = cosf(ang);
        vm_sa = sinf(ang);
        vm_ox = 7.5f * (1.0f - ads);
        vm_oy = -7.5f + 4.5f * ads + kick * 0.4f;
        vm_oz = 20.0f - ads * 1.0f - kick * 2.0f;
        hspeed = sqrtf(pl.vel.x * pl.vel.x + pl.vel.z * pl.vel.z);

        // --- dibujo ---
        gsKit_clear(gs, sky);
        draw_world(&c);
        draw_gun(&gc, pump_off, flash);
        draw_hud(ads, hspeed);
        gsKit_queue_exec(gs);
        gsKit_sync_flip(gs);
    }
    return 0;
}
