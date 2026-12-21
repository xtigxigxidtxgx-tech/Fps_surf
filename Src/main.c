// main.c - FPS surf (ps2sdk + gsKit)  ETAPA 4
//
// Controles (DualShock):
//   Stick izq (o cruceta) = moverte / strafe
//   Stick der             = mirar
//   L1 = apuntar   R1 = disparar   X = saltar   CIRCULO = agacharse
//   START = reaparecer arriba
//
// Fisica: copia de GoldSrc (CS 1.6) con valores de servidor surf:
//   gravedad 800, accel 10, airaccel 100, friccion 4, salto 45 unidades.
// Mapa: isla flotante de pasto 8x8 + 2 canales de surf (rampas) sobre el vacio + obstaculos.
// Sonidos (salto, caida, disparo, bombeo) sintetizados por codigo con audsrv.
// Todo el 3D es por software (proyeccion + recorte + painter) con triangulos gsKit.

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <libpad.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>
#include <audsrv.h>

// ================= Fisica GoldSrc =================
#define GRAVITY    800.0f
#define MAXSPEED   250.0f
#define ACCEL      10.0f
#define AIRACCEL   100.0f   // servidores surf (CS 1.6 normal = 10)
#define AIRCAP     30.0f
#define FRICTION   4.0f
#define STOPSPEED  75.0f
#define JUMP_V     268.33f  // sqrt(2*800*45)
#define MAXVEL     3500.0f
#define DUCK_MUL   0.333f
#define EYE_STAND  64.0f
#define EYE_DUCK   28.0f

// ================= Mapa (isla flotante + canales de surf sobre el vacio) =================
#define ISLAND_Y   1000.0f
#define ISLAND_H   768.0f      // mitad del lado de la isla: 8x8 casillas de pasto de 192
#define GAP_HALF   72.0f       // mitad del ancho del canal de surf
#define BRIDGE_L   300.0f
#define RAMP_L     6000.0f
#define RAMP_W     400.0f
#define RAMP_SEG   400.0f
#define RAMP_DESC  0.15f
#define PAD_Y      60.0f
#define PAD_LEN    1000.0f
#define PAD_HW     400.0f
#define VOID_Y     -400.0f     // si caes por debajo, reapareces
#define PL_R       16.0f       // radio del jugador contra las cajas
#define NRAMPS     4
#define NRECT      5
#define NBOX       12

// ================= Camara / juego =================
#define NEAR_Z     1.0f
#define TURN_RATE  2.8f     // rad/seg
#define PITCH_LIM  1.50f
#define FIRE_DELAY 0.85f
#define PUMP_TRAVEL 4.5f
#define DEADZONE   0.20f
#define PAD_PORT   0
#define PAD_SLOT   0
#define PBUF       420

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

static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;
static Poly pbuf[PBUF];
typedef struct { float x0, x1, z0, z1, y0, y1; int r, g, b; } WBox;

static SurfRamp ramps[NRAMPS];
static FloorRect rects[NRECT];
static WBox boxes[NBOX];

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
// s = centro del inicio del canal, (dx,dz) = direccion horizontal, side = -1/+1 (cual pared)
static void ramp_init(SurfRamp *k, V3 s, float dx, float dz, float side)
{
    V3 perp = v3(dz, 0.0f, -dx);
    V3 cn, nr;
    float det;

    k->o = vadd(s, vmul(perp, side * GAP_HALF));
    k->c = v3(side * perp.x, 1.5f, side * perp.z);
    k->r = v3(dx, -RAMP_DESC, dz);
    k->n = vnorm(vcross(k->c, k->r));
    if (k->n.y < 0.0f) k->n = vmul(k->n, -1.0f);
    cn = vcross(k->c, k->n);
    nr = vcross(k->n, k->r);
    det = vdot(k->r, cn);
    k->ku = vmul(cn, 1.0f / det);
    k->kv = vmul(nr, 1.0f / det);
}

static V3 ramp_point(const SurfRamp *k, float u, float v)
{
    return vadd(k->o, vadd(vmul(k->r, u), vmul(k->c, v)));
}

static void set_rect(int i, float x0, float x1, float z0, float z1, float y)
{
    rects[i].x0 = x0; rects[i].x1 = x1;
    rects[i].z0 = z0; rects[i].z1 = z1;
    rects[i].y = y;
}

static void set_box(int i, float x0, float x1, float z0, float z1, float y0, float y1,
                    int r, int g, int b)
{
    boxes[i].x0 = x0; boxes[i].x1 = x1;
    boxes[i].z0 = z0; boxes[i].z1 = z1;
    boxes[i].y0 = y0; boxes[i].y1 = y1;
    boxes[i].r = r; boxes[i].g = g; boxes[i].b = b;
}

static void map_init(void)
{
    float e = ISLAND_H;
    float pe = ISLAND_H + RAMP_L;

    // 2 canales de surf (cada uno = 2 paredes) que bajan hacia el vacio
    ramp_init(&ramps[0], v3(0.0f, ISLAND_Y, e), 0.0f, 1.0f, -1.0f);
    ramp_init(&ramps[1], v3(0.0f, ISLAND_Y, e), 0.0f, 1.0f,  1.0f);
    ramp_init(&ramps[2], v3(e, ISLAND_Y, 0.0f), 1.0f, 0.0f, -1.0f);
    ramp_init(&ramps[3], v3(e, ISLAND_Y, 0.0f), 1.0f, 0.0f,  1.0f);

    // pisos: isla, 2 puentes de entrada, 2 plataformas de llegada
    set_rect(0, -e, e, -e, e, ISLAND_Y);
    set_rect(1, -GAP_HALF, GAP_HALF, e, e + BRIDGE_L, ISLAND_Y);
    set_rect(2, e, e + BRIDGE_L, -GAP_HALF, GAP_HALF, ISLAND_Y);
    set_rect(3, -PAD_HW, PAD_HW, pe, pe + PAD_LEN, PAD_Y);
    set_rect(4, pe, pe + PAD_LEN, -PAD_HW, PAD_HW, PAD_Y);

    // obstaculos en la isla: escalera, muro, cajones, pilar, plataforma larga
    set_box(0, -560.0f, -440.0f, -340.0f, -220.0f, ISLAND_Y, ISLAND_Y + 36.0f, 150, 100, 50);
    set_box(1, -440.0f, -320.0f, -340.0f, -220.0f, ISLAND_Y, ISLAND_Y + 72.0f, 150, 100, 50);
    set_box(2, -320.0f, -200.0f, -340.0f, -220.0f, ISLAND_Y, ISLAND_Y + 108.0f, 150, 100, 50);
    set_box(3, 200.0f, 520.0f, -520.0f, -460.0f, ISLAND_Y, ISLAND_Y + 96.0f, 110, 120, 140);
    set_box(4, 300.0f, 360.0f, 100.0f, 160.0f, ISLAND_Y, ISLAND_Y + 36.0f, 170, 120, 60);
    set_box(5, 380.0f, 440.0f, 160.0f, 220.0f, ISLAND_Y, ISLAND_Y + 72.0f, 170, 120, 60);
    set_box(6, -100.0f, -40.0f, 300.0f, 360.0f, ISLAND_Y, ISLAND_Y + 200.0f, 120, 120, 130);
    set_box(7, -700.0f, -540.0f, 420.0f, 660.0f, ISLAND_Y, ISLAND_Y + 60.0f, 130, 90, 50);

    // obstaculos en las plataformas de llegada
    set_box(8,  -300.0f, -100.0f, pe + 400.0f, pe + 460.0f, PAD_Y, PAD_Y + 80.0f, 110, 120, 140);
    set_box(9,   100.0f,  300.0f, pe + 650.0f, pe + 710.0f, PAD_Y, PAD_Y + 40.0f, 170, 120, 60);
    set_box(10, pe + 400.0f, pe + 460.0f, -300.0f, -100.0f, PAD_Y, PAD_Y + 80.0f, 110, 120, 140);
    set_box(11, pe + 650.0f, pe + 710.0f,  100.0f,  300.0f, PAD_Y, PAD_Y + 40.0f, 170, 120, 60);
}

// ---------------- Fisica ----------------
static int ev_jump = 0, ev_land = 0;       // eventos para el sonido
static float ev_land_speed = 0.0f;

static int in_xz(float x, float z, float x0, float x1, float z0, float z1)
{
    return x >= x0 && x <= x1 && z >= z0 && z <= z1;
}

static int on_ground(const V3 *p, float vy)
{
    int i;
    if (vy > 180.0f) return 0;
    for (i = 0; i < NRECT; i++) {
        const FloorRect *r = &rects[i];
        if (in_xz(p->x, p->z, r->x0, r->x1, r->z0, r->z1)) {
            float d = p->y - r->y;
            if (d >= -0.1f && d <= 2.0f) return 1;
        }
    }
    for (i = 0; i < NBOX; i++) {
        const WBox *b = &boxes[i];
        if (in_xz(p->x, p->z, b->x0, b->x1, b->z0, b->z1)) {
            float d = p->y - b->y1;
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
    p->pos = v3(0.0f, ISLAND_Y, -400.0f);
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
    float spd3, land_v = 0.0f;
    int ground, i;

    if (wishspeed > 0.001f) { wishdir.x = wx / wishspeed; wishdir.z = wz / wishspeed; }
    if (wishspeed > maxspd) wishspeed = maxspd;

    ground = on_ground(&p->pos, p->vel.y);

    if (ground && jump) { p->vel.y = JUMP_V; ground = 0; ev_jump = 1; }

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
    for (i = 0; i < NRAMPS; i++) {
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
    for (i = 0; i < NRECT; i++) {
        const FloorRect *r = &rects[i];
        if (in_xz(p->pos.x, p->pos.z, r->x0, r->x1, r->z0, r->z1) &&
            old.y >= r->y - 0.5f && p->pos.y < r->y) {
            p->pos.y = r->y;
            if (p->vel.y < 0.0f) {
                if (-p->vel.y > land_v) land_v = -p->vel.y;
                p->vel.y = 0.0f;
            }
        }
    }

    // cajas: arriba se camina, los costados son paredes
    for (i = 0; i < NBOX; i++) {
        const WBox *b = &boxes[i];
        if (in_xz(p->pos.x, p->pos.z, b->x0, b->x1, b->z0, b->z1) &&
            old.y >= b->y1 - 0.5f && p->pos.y < b->y1) {
            p->pos.y = b->y1;
            if (p->vel.y < 0.0f) {
                if (-p->vel.y > land_v) land_v = -p->vel.y;
                p->vel.y = 0.0f;
            }
        } else if (p->pos.y < b->y1 - 0.5f && p->pos.y + 72.0f > b->y0 &&
                   in_xz(p->pos.x, p->pos.z, b->x0 - PL_R, b->x1 + PL_R,
                         b->z0 - PL_R, b->z1 + PL_R)) {
            float dl = p->pos.x - (b->x0 - PL_R);
            float dr = (b->x1 + PL_R) - p->pos.x;
            float dd = p->pos.z - (b->z0 - PL_R);
            float du = (b->z1 + PL_R) - p->pos.z;
            float m = dl;
            int s = 0;
            if (dr < m) { m = dr; s = 1; }
            if (dd < m) { m = dd; s = 2; }
            if (du < m) { m = du; s = 3; }
            if (s == 0)      { p->pos.x = b->x0 - PL_R; if (p->vel.x > 0.0f) p->vel.x = 0.0f; }
            else if (s == 1) { p->pos.x = b->x1 + PL_R; if (p->vel.x < 0.0f) p->vel.x = 0.0f; }
            else if (s == 2) { p->pos.z = b->z0 - PL_R; if (p->vel.z > 0.0f) p->vel.z = 0.0f; }
            else             { p->pos.z = b->z1 + PL_R; if (p->vel.z < 0.0f) p->vel.z = 0.0f; }
        }
    }

    if (land_v > 0.0f && !ground) { ev_land = 1; ev_land_speed = land_v; }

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

// ---------------- Mundo ----------------
// Colores del pasto sacados de tu foto (de oscuro a claro)
static const unsigned char grass_pal[6][3] = {
    { 78, 86, 43 },
    { 84, 92, 52 },
    { 84, 101, 37 },
    { 96, 98, 52 },
    { 93, 107, 49 },
    { 81, 122, 61 }
};

static u64 grass_col(int i, int j)
{
    unsigned int h = (unsigned int)(i * 73856093) ^ (unsigned int)(j * 19349663);
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    h %= 6u;
    return GS_SETREG_RGBAQ(grass_pal[h][0], grass_pal[h][1], grass_pal[h][2], 0x80, 0x00);
}

static u64 shade_col(int r, int g, int b, float f)
{
    int rr = (int)(r * f), gg = (int)(g * f), bb = (int)(b * f);
    if (rr > 255) rr = 255;
    if (gg > 255) gg = 255;
    if (bb > 255) bb = 255;
    return GS_SETREG_RGBAQ(rr, gg, bb, 0x80, 0x00);
}

static int push_grass(const Cam *c, float x0, float x1, float z0, float z1,
                      float y, float tile, int n)
{
    int nx = (int)((x1 - x0) / tile + 0.5f);
    int nz = (int)((z1 - z0) / tile + 0.5f);
    int i, j;
    float sx, sz;
    int ox = (int)(x0 / 100.0f), oz = (int)(z0 / 100.0f);

    if (nx < 1) nx = 1;
    if (nz < 1) nz = 1;
    sx = (x1 - x0) / (float)nx;
    sz = (z1 - z0) / (float)nz;

    for (j = 0; j < nz; j++) {
        for (i = 0; i < nx; i++) {
            float a = x0 + i * sx, b = z0 + j * sz;
            n = push_quad(c, v3(a, y, b), v3(a + sx, y, b),
                          v3(a + sx, y, b + sz), v3(a, y, b + sz),
                          grass_col(i + ox, j + oz), pbuf, n);
        }
    }
    return n;
}

// Caja: solo se dibujan las caras que miran a la camara
static int push_box(const Cam *c, const WBox *b, int n)
{
    if (c->py > b->y1)
        n = push_quad(c, v3(b->x0, b->y1, b->z0), v3(b->x1, b->y1, b->z0),
                      v3(b->x1, b->y1, b->z1), v3(b->x0, b->y1, b->z1),
                      shade_col(b->r, b->g, b->b, 1.15f), pbuf, n);
    if (c->px < b->x0)
        n = push_quad(c, v3(b->x0, b->y0, b->z0), v3(b->x0, b->y0, b->z1),
                      v3(b->x0, b->y1, b->z1), v3(b->x0, b->y1, b->z0),
                      shade_col(b->r, b->g, b->b, 0.80f), pbuf, n);
    if (c->px > b->x1)
        n = push_quad(c, v3(b->x1, b->y0, b->z0), v3(b->x1, b->y0, b->z1),
                      v3(b->x1, b->y1, b->z1), v3(b->x1, b->y1, b->z0),
                      shade_col(b->r, b->g, b->b, 0.80f), pbuf, n);
    if (c->pz < b->z0)
        n = push_quad(c, v3(b->x0, b->y0, b->z0), v3(b->x1, b->y0, b->z0),
                      v3(b->x1, b->y1, b->z0), v3(b->x0, b->y1, b->z0),
                      shade_col(b->r, b->g, b->b, 0.65f), pbuf, n);
    if (c->pz > b->z1)
        n = push_quad(c, v3(b->x0, b->y0, b->z1), v3(b->x1, b->y0, b->z1),
                      v3(b->x1, b->y1, b->z1), v3(b->x0, b->y1, b->z1),
                      shade_col(b->r, b->g, b->b, 0.65f), pbuf, n);
    return n;
}

static void draw_world(const Cam *c)
{
    const u64 ra = GS_SETREG_RGBAQ(0x4A, 0x6F, 0xA5, 0x80, 0x00);
    const u64 rb = GS_SETREG_RGBAQ(0x33, 0x50, 0x82, 0x80, 0x00);
    const u64 pc = GS_SETREG_RGBAQ(0x9A, 0x9A, 0xA2, 0x80, 0x00);
    float pe = ISLAND_H + RAMP_L;
    int n = 0, i, s, k, segs = (int)(RAMP_L / RAMP_SEG);

    // capa 1: pasto (isla 8x8 y plataformas de llegada)
    n = push_grass(c, -ISLAND_H, ISLAND_H, -ISLAND_H, ISLAND_H, ISLAND_Y, 192.0f, n);
    n = push_grass(c, -PAD_HW, PAD_HW, pe, pe + PAD_LEN, PAD_Y, 200.0f, n);
    n = push_grass(c, pe, pe + PAD_LEN, -PAD_HW, PAD_HW, PAD_Y, 200.0f, n);
    qsort(pbuf, n, sizeof(Poly), cmp_far_first);
    flush_polys(pbuf, n);

    // capa 2: puentes, rampas de surf y cajas, de lejos a cerca
    n = 0;
    for (i = 1; i <= 2; i++) {
        const FloorRect *r = &rects[i];
        n = push_quad(c, v3(r->x0, r->y, r->z0), v3(r->x1, r->y, r->z0),
                      v3(r->x1, r->y, r->z1), v3(r->x0, r->y, r->z1), pc, pbuf, n);
    }

    for (k = 0; k < NRAMPS; k++) {
        const SurfRamp *r = &ramps[k];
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

    for (i = 0; i < NBOX; i++) n = push_box(c, &boxes[i], n);

    qsort(pbuf, n, sizeof(Poly), cmp_far_first);
    flush_polys(pbuf, n);
}

// ---------------- Escopeta (cubitos + canon redondo) ----------------
// Se dibuja en orden fijo de lejos a cerca (la camara siempre la ve igual) y se
// descartan las caras traseras. No hace falta ordenar ni usar Z-buffer.
static const GunBox gun[] = {
    //  cil   cx     cy      cz     hx     hy     hz     r    g    b  pump
    // tubo cargador (unico) + tapa
    {  0,  0.0f, -0.9f,  15.0f, 0.65f, 0.65f, 9.5f,   36,  38,  44, 0 },
    {  0,  0.0f, -0.9f,  24.8f, 0.85f, 0.85f, 0.5f,   84,  86,  94, 0 },
    // guardamanos de madera (se mueve al bombear)
    {  0,  0.0f, -1.3f,  13.0f, 1.5f,  1.1f,  4.5f,  122,  74,  34, 1 },
    // abrazaderas canon-tubo
    {  0,  0.0f,  0.075f, 9.0f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  0.075f,15.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  0.075f,21.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0 },
    // canon redondo largo + anillo de la boca (hx = radio, hz = mitad del largo)
    {  1,  0.0f,  1.1f,  17.0f, 0.75f, 0.0f, 12.0f,   44,  46,  52, 0 },
    {  1,  0.0f,  1.1f,  29.3f, 0.95f, 0.0f,  0.4f,   96,  98, 106, 0 },
    // mira delantera
    {  0,  0.0f,  2.05f, 26.0f, 0.25f, 0.25f, 0.6f,   70,  72,  80, 0 },
    {  0,  0.0f,  2.55f, 26.5f, 0.15f, 0.25f, 0.15f, 235, 235, 200, 0 },
    // receptor + cresta superior
    {  0,  0.0f,  0.0f,   0.0f, 1.7f,  1.9f,  5.5f,   58,  60,  66, 0 },
    {  0,  0.0f,  2.05f, -0.5f, 0.9f,  0.15f, 4.5f,   40,  42,  48, 0 },
    // mira trasera (dos cubitos)
    {  0, -0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0 },
    {  0,  0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0 },
    // cartuchos en el costado (rojo + base de laton)
    {  0, -1.9f,  0.95f, -3.3f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.95f, -1.9f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.95f, -0.5f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0 },
    {  0, -1.9f,  0.35f, -3.3f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    {  0, -1.9f,  0.35f, -1.9f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    {  0, -1.9f,  0.35f, -0.5f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0 },
    // tornillos
    {  0, -1.75f,-0.9f,   3.5f, 0.08f, 0.2f,  0.2f,  160, 160, 168, 0 },
    {  0, -1.75f, 0.9f,   3.5f, 0.08f, 0.2f,  0.2f,  160, 160, 168, 0 },
    // guardamonte + gatillo
    {  0,  0.0f, -2.6f,   1.2f, 0.3f,  0.8f,  0.25f,  50,  52,  58, 0 },
    {  0,  0.0f, -2.6f,  -3.0f, 0.3f,  0.8f,  0.25f,  50,  52,  58, 0 },
    {  0,  0.0f, -3.35f, -0.9f, 0.3f,  0.25f, 2.4f,   50,  52,  58, 0 },
    {  0,  0.0f, -2.5f,  -0.9f, 0.12f, 0.6f,  0.12f, 150, 150, 155, 0 },
    // mango cuadrado
    {  0,  0.0f, -3.9f,  -5.5f, 1.1f,  2.0f,  1.4f,  122,  74,  34, 0 },
    // culata (sin cajas superpuestas)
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

// Una cara del arma: descarta si mira para atras, sombrea y recorta.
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

// Cilindro a lo largo de Z (canon redondo)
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

    // fogonazo (se dibuja encima de todo)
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

    if (ads < 0.5f) {   // mira verde
        rect2d(cx - 11.0f, cy - 1.0f, cx - 4.0f, cy + 1.0f, green);
        rect2d(cx + 4.0f, cy - 1.0f, cx + 11.0f, cy + 1.0f, green);
        rect2d(cx - 1.0f, cy - 11.0f, cx + 1.0f, cy - 4.0f, green);
        rect2d(cx - 1.0f, cy + 4.0f, cx + 1.0f, cy + 11.0f, green);
    }

    // barra de velocidad horizontal (llena = 2000 u/s)
    frac = clampf(frac, 0.0f, 1.0f);
    rect2d(cx - 102.0f, H - 36.0f, cx + 102.0f, H - 24.0f, GS_SETREG_RGBAQ(20, 20, 24, 0x80, 0x00));
    rect2d(cx - 100.0f, H - 34.0f, cx - 100.0f + 200.0f * frac, H - 26.0f,
           GS_SETREG_RGBAQ((int)(255 * frac), (int)(255 * (1.0f - frac)), 40, 0x80, 0x00));
}

// ---------------- Sonido (sintetizado por codigo, sin archivos) ----------------
// Se genera todo al arrancar y se mezcla a mano; audsrv solo recibe el audio ya mezclado.
#define SND_RATE   22050
#define SHOT_LEN   22050     // 1.00 s
#define PUMP_LEN   12100     // 0.55 s
#define JUMP_LEN   3600      // 0.16 s
#define LAND_LEN   7000      // 0.32 s
#define SND_SHOT   0
#define SND_PUMP   1
#define SND_JUMP   2
#define SND_LAND   3
#define SND_N      4
#define MAX_VOICES 8
#define AUDIO_TARGET 1800    // bytes que mantenemos en cola (~40 ms)

extern unsigned char audsrv_irx[];
extern unsigned int size_audsrv_irx;

static short snd_shot[SHOT_LEN];
static short snd_pump[PUMP_LEN];
static short snd_jump[JUMP_LEN];
static short snd_land[LAND_LEN];
static const short *snd_data[SND_N];
static int snd_len[SND_N];

static int v_id[MAX_VOICES], v_pos[MAX_VOICES], v_gain[MAX_VOICES];
static int audio_ok = 0;
static unsigned int rng_state = 12345u;

static float frand(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return (float)((rng_state >> 8) & 0xFFFF) / 32768.0f - 1.0f;
}

// saturacion suave: da "pegada" sin recortar feo
static short sat(float x, float drive)
{
    float y = x * drive;
    y = y / (1.0f + fabsf(y));
    return (short)(y * 32000.0f);
}

static float fade_end(int i, int len)
{
    float f = (float)(len - i) / 300.0f;
    return f < 1.0f ? f : 1.0f;
}

static void synth_shot(void)
{
    float lp1 = 0.0f, lp2 = 0.0f, ph = 0.0f;
    int i;
    for (i = 0; i < SHOT_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float n1 = frand();
        float crack = n1 * expf(-t * 70.0f);                       // chasquido agudo
        float a = 0.04f + 0.30f * expf(-t * 8.0f);
        float body, thump, tail, f, s;
        lp1 += (n1 - lp1) * a;
        body = lp1 * expf(-t * 6.0f) * 3.2f;                       // cuerpo del estruendo
        f = 40.0f + 95.0f * expf(-t * 20.0f);
        ph += 2.0f * PI_F * f / (float)SND_RATE;
        thump = sinf(ph) * expf(-t * 6.5f) * 1.3f;                 // golpe grave
        lp2 += (frand() - lp2) * 0.025f;
        tail = lp2 * expf(-t * 2.4f) * 3.0f;                       // eco / rumor
        s = crack * 0.9f + body + thump + tail;
        snd_shot[i] = (short)(sat(s, 1.8f) * fade_end(i, SHOT_LEN));
    }
}

static void synth_pump(void)
{
    int i;
    for (i = 0; i < PUMP_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float s, tt;
        tt = t;   // clac 1: cerrojo atras
        s = (frand() * 0.5f + 0.55f * sinf(2.0f * PI_F * 1750.0f * tt)
             + 0.35f * sinf(2.0f * PI_F * 3100.0f * tt)) * expf(-tt * 65.0f);
        s += sinf(2.0f * PI_F * 130.0f * tt) * expf(-tt * 45.0f) * 0.9f;
        if (t >= 0.435f) {   // clac 2: cerrojo adelante
            tt = t - 0.435f;
            s += (frand() * 0.5f + 0.55f * sinf(2.0f * PI_F * 2100.0f * tt)
                  + 0.35f * sinf(2.0f * PI_F * 3600.0f * tt)) * expf(-tt * 60.0f) * 1.1f;
            s += sinf(2.0f * PI_F * 110.0f * tt) * expf(-tt * 40.0f);
        }
        snd_pump[i] = (short)(sat(s * 0.7f, 1.4f) * fade_end(i, PUMP_LEN));
    }
}

static void synth_jump(void)
{
    float lp = 0.0f, ph = 0.0f;
    int i;
    for (i = 0; i < JUMP_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float att = t * 400.0f, env, f, s;
        if (att > 1.0f) att = 1.0f;
        env = expf(-t * 22.0f) * att;
        lp += (frand() - lp) * 0.18f;
        f = 120.0f - 400.0f * t;
        ph += 2.0f * PI_F * f / (float)SND_RATE;
        s = (lp * 1.6f + sinf(ph) * 0.7f) * env;
        snd_jump[i] = (short)(sat(s * 0.8f, 1.2f) * fade_end(i, JUMP_LEN));
    }
}

static void synth_land(void)
{
    float lp = 0.0f, ph = 0.0f;
    int i;
    for (i = 0; i < LAND_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float f = 35.0f + 60.0f * expf(-t * 9.0f), s;
        ph += 2.0f * PI_F * f / (float)SND_RATE;
        lp += (frand() - lp) * 0.12f;
        s = sinf(ph) * expf(-t * 11.0f) * 1.4f + lp * expf(-t * 22.0f) * 1.6f;
        snd_land[i] = (short)(sat(s, 1.6f) * fade_end(i, LAND_LEN));
    }
}

static int audio_init(void)
{
    struct audsrv_fmt_t fmt;
    int ret, rc = 0, v;

    SifLoadModule("rom0:LIBSD", 0, NULL);
    ret = SifExecModuleBuffer(audsrv_irx, size_audsrv_irx, 0, NULL, &rc);
    if (ret < 0) { printf("audio: no cargo audsrv.irx (%d)\n", ret); return 0; }
    if (audsrv_init() != 0) { printf("audio: audsrv_init fallo\n"); return 0; }

    fmt.bits = 16;
    fmt.freq = SND_RATE;
    fmt.channels = 1;
    if (audsrv_set_format(&fmt) != 0) { printf("audio: formato no soportado\n"); return 0; }
    audsrv_set_volume(0x3FFF);

    synth_shot();
    synth_pump();
    synth_jump();
    synth_land();
    snd_data[SND_SHOT] = snd_shot; snd_len[SND_SHOT] = SHOT_LEN;
    snd_data[SND_PUMP] = snd_pump; snd_len[SND_PUMP] = PUMP_LEN;
    snd_data[SND_JUMP] = snd_jump; snd_len[SND_JUMP] = JUMP_LEN;
    snd_data[SND_LAND] = snd_land; snd_len[SND_LAND] = LAND_LEN;
    for (v = 0; v < MAX_VOICES; v++) v_id[v] = -1;

    audio_ok = 1;
    printf("audio OK\n");
    return 1;
}

// gain: 0..256
static void snd_play(int id, int gain)
{
    int v, pick = 0;
    if (!audio_ok) return;
    for (v = 0; v < MAX_VOICES; v++) {
        if (v_id[v] < 0) { pick = v; break; }
    }
    v_id[pick] = id;
    v_pos[pick] = 0;
    v_gain[pick] = gain;
}

// Mezcla las voces activas y mantiene la cola de audsrv llena (~40 ms)
static void audio_update(void)
{
    static short mixbuf[1024];
    static int acc[1024];
    int q, bytes, n, i, v;

    if (!audio_ok) return;
    q = audsrv_queued();
    if (q >= AUDIO_TARGET) return;
    bytes = AUDIO_TARGET - q;
    if (bytes > (int)sizeof(mixbuf)) bytes = (int)sizeof(mixbuf);
    n = bytes / 2;
    if (n < 16) return;

    for (i = 0; i < n; i++) acc[i] = 0;
    for (v = 0; v < MAX_VOICES; v++) {
        int id = v_id[v];
        const short *d;
        int len, pos, g;
        if (id < 0) continue;
        d = snd_data[id];
        len = snd_len[id];
        pos = v_pos[v];
        g = v_gain[v];
        for (i = 0; i < n && pos < len; i++, pos++)
            acc[i] += ((int)d[pos] * g) >> 8;
        v_pos[v] = pos;
        if (pos >= len) v_id[v] = -1;
    }
    for (i = 0; i < n; i++) {
        int s = acc[i];
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        mixbuf[i] = (short)s;
    }
    audsrv_play_audio((const char *)mixbuf, n * 2);
}

// ---------------- Main ----------------
int main(void)
{
    Input in;
    Player pl;
    float ads = 0.0f, kick = 0.0f, punch = 0.0f, flash = 0.0f;
    float pump_t = FIRE_DELAY, prev_pump;
    unsigned int prev_btn = 0;
    float dt;
    const u64 sky = GS_SETREG_RGBAQ(0x28, 0x6A, 0xB5, 0x80, 0x00);
    const u64 voidc = GS_SETREG_RGBAQ(0x12, 0x1A, 0x3A, 0x80, 0x00);

    map_init();
    cyl_init();

    SifInitRpc(0);
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    padInit(0);
    padPortOpen(PAD_PORT, PAD_SLOT, padBuf);

    audio_init();

    gs = gsKit_init_global();
    gs->ZBuffering = GS_SETTING_OFF;

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    gsKit_init_screen(gs);
    gsKit_mode_switch(gs, GS_ONESHOT);

    dt = (gs->Mode == GS_MODE_PAL) ? 0.02f : (1.0f / 60.0f);
    player_reset(&pl);

    printf("fps surf etapa 4 OK (%dx%d)\n", gs->Width, gs->Height);

    while (1) {
        Cam c, gc;
        V3 eye;
        float turn, k, th, ang, ph, pump_off, hspeed, tgt_eye, pe, hy;
        unsigned int edge;
        int duck;

        pad_update(&in);
        edge = in.btn & ~prev_btn;
        prev_btn = in.btn;

        if (in.btn & PAD_START) player_reset(&pl);
        if (pl.pos.y < VOID_Y) player_reset(&pl);   // caiste al vacio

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

        // --- sonidos de salto y caida ---
        if (ev_jump) { snd_play(SND_JUMP, 150); ev_jump = 0; }
        if (ev_land) {
            if (ev_land_speed > 150.0f) {
                float f = ev_land_speed / 800.0f;
                if (f > 1.0f) f = 1.0f;
                snd_play(SND_LAND, 70 + (int)(f * 186.0f));
            }
            ev_land = 0;
        }

        // --- disparo (balas infinitas) ---
        prev_pump = pump_t;
        if (pump_t < FIRE_DELAY) pump_t += dt;
        if ((in.btn & PAD_R1) && pump_t >= FIRE_DELAY) {
            pump_t = 0.0f;
            kick = 1.0f;
            punch += 0.08f;
            flash = 0.07f;
            snd_play(SND_SHOT, 256);
        } else if (prev_pump < 0.2f && pump_t >= 0.2f) {
            snd_play(SND_PUMP, 190);
        }
        audio_update();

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
        pe = clampf(pl.pitch + punch, -1.55f, 1.55f);
        make_cam(&c, eye, pl.yaw, pe, th);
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
        hy = c.cy + c.f * tanf(pe);      // horizonte: debajo es el vacio
        if (hy < 0.0f) hy = 0.0f;
        if (hy < (float)gs->Height) rect2d(0.0f, hy, (float)gs->Width, (float)gs->Height, voidc);
        draw_world(&c);
        draw_gun(&gc, pump_off, flash);
        draw_hud(ads, hspeed);
        gsKit_queue_exec(gs);
        gsKit_sync_flip(gs);
    }

    return 0;
}
