// main.c - FPS surf (ps2sdk + gsKit)  ETAPA 2 + AUDIO USB
//
// Controles (DualShock):
//   Stick izq (o cruceta) = moverte / strafe
//   Stick der             = mirar
//   L1 = apuntar   R1 = disparar   X = saltar   CIRCULO = agacharse
//   START = reaparecer arriba

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <sbv_patches.h>
#include <libpad.h>
#include <audsrv.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>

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

// ================= Mapa =================
#define PLAT_Y     900.0f
#define GAP_HALF   72.0f
#define RAMP_Z0    -500.0f
#define RAMP_L     4800.0f
#define RAMP_W     400.0f
#define RAMP_SEG   400.0f
#define RAMP_DESC  0.15f
#define TILE       1024.0f
#define GRID       8

// ================= Camara / juego =================
#define NEAR_Z     1.0f
#define TURN_RATE  2.8f     // rad/seg
#define PITCH_LIM  1.50f
#define FIRE_DELAY 0.85f
#define PUMP_TRAVEL 4.5f
#define DEADZONE   0.20f
#define PAD_PORT   0
#define PAD_SLOT   0
#define PBUF       160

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
static SurfRamp ramps[2];

// ================= Audio ADPCM =================
static audsrv_adpcm_t sfx_shotgun;
static int sfx_loaded = 0;

static void init_audio_usb(void)
{
    FILE *f;
    long sz;
    void *buf;

    // Parches para cargar IRX desde rom0 y acceso USB
    sbv_patch_enable_lmb();
    sbv_patch_disable_prefix_check();

    // Modulos USB
    SifLoadModule("rom0:USBD", 0, NULL);
    SifLoadModule("rom0:USBHDFSD", 0, NULL);

    // Modulos de sonido
    SifLoadModule("rom0:LIBSD", 0, NULL);
    SifLoadModule("rom0:AUDSRV", 0, NULL);

    // Esperar brevemente a que monte el pendrive
    nopdelay();
    nopdelay();

    if (audsrv_init() != 0) return;
    if (audsrv_adpcm_init() != 0) return;
    audsrv_set_volume(MAX_VOLUME);

    f = fopen("mass:shotgun.adp", "rb");
    if (!f) return;

    fseek(f, 0, SEEK_END);
    sz = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (sz > 0) {
        buf = malloc(sz);
        if (buf) {
            if (fread(buf, 1, sz, f) == (size_t)sz) {
                if (audsrv_load_adpcm(&sfx_shotgun, buf, sz) == 0) {
                    sfx_loaded = 1;
                }
            }
            free(buf);
        }
    }
    fclose(f);
}

static const FloorRect rects[2] = {
    { -4096.0f, 4096.0f, -2048.0f, 6144.0f, 0.0f },       // piso
    { -GAP_HALF, GAP_HALF, -500.0f, 0.0f, PLAT_Y }        // plataforma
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
