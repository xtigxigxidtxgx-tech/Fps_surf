// main.c - DayZ / GoldSrc Sandbox (ps2sdk + gsKit + audsrv)
// Estetica: pasto con tierra, niebla gris, tuneles octogonales, rocas,
//           escopeta con audio sintetizado por codigo y 5 zombis activos.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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
#define GRAVITY     800.0f
#define MAXSPEED    250.0f
#define ACCEL       10.0f
#define AIRACCEL    100.0f
#define AIRCAP      30.0f
#define FRICTION    4.0f
#define STOPSPEED   75.0f
#define JUMP_V      268.33f
#define MAXVEL      3500.0f
#define DUCK_MUL    0.333f
#define EYE_STAND   64.0f
#define EYE_DUCK    28.0f
#define PL_RAD      16.0f

// ================= Mundo y Niebla =================
#define TILE        512.0f
#define GRID        12
#define FOG_START   700.0f
#define FOG_END     2500.0f
#define FOG_R       168
#define FOG_G       176
#define FOG_B       182

// ================= Camara / Armas / Zombis =================
#define NEAR_Z      2.0f
#define TURN_RATE   2.8f
#define PITCH_LIM   1.50f
#define FIRE_DELAY  0.85f
#define PUMP_TRAVEL 4.5f
#define DEADZONE    0.20f
#define PAD_PORT    0
#define PAD_SLOT    0
#define PBUF        480
#define MAX_ZOMBIES 5

// ================= Audio Sintetizado =================
#define SND_RATE    11025
#define SHOT_LEN    (SND_RATE / 2)   // 0.50s escopetazo
#define PUMP_LEN    (SND_RATE / 4)   // 0.25s bombeo

typedef struct { float x, y, z; } V3;

typedef struct {
    float px, py, pz;
    float fx, fy, fz;
    float rx, ry, rz;
    float ux, uy, uz;
    float f, cx, cy, tx, ty;
} Cam;

typedef struct { float lx, ly, rx, ry; unsigned int btn; } Input;
typedef struct { V3 pos, vel; float yaw, pitch, eye; int hp; } Player;
typedef struct { float sx[10], sy[10]; int n; float key; u64 color; } Poly;
typedef struct { float x0, x1, y0, y1, z0, z1; int r, g, b; } Box;
typedef struct { float x, y, z, rad, h; int r, g, b; } Rock;
typedef struct { float cx, cy, cz, len, r_in, r_out; } Tube;
typedef struct { V3 o, r, c, n, ku, kv; float len, w; } SurfRamp;
typedef struct { int cyl; float cx, cy, cz, hx, hy, hz; int r, g, b, pump; } GunBox;
typedef struct { V3 pos; float yaw, walk_t, hurt_t; int hp, active; } Zombie;

static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;
static Poly pbuf[PBUF];

static short snd_shot[SHOT_LEN * 2];
static short snd_pump[PUMP_LEN * 2];
static int audio_ok = 0;

static SurfRamp ramps[2];
static Zombie zombies[MAX_ZOMBIES];

// Bloques de concreto estilo mapa de prueba
static const Box boxes[] = {
    // x0, x1, y0, y1, z0, z1, r, g, b
    { -320.0f, -140.0f,   0.0f, 110.0f,  520.0f,  720.0f, 132, 134, 138 },
    {  480.0f,  680.0f,   0.0f, 180.0f,  950.0f, 1150.0f, 126, 128, 132 },
    { -950.0f, -650.0f,   0.0f,  90.0f, -450.0f, -250.0f, 138, 140, 144 },
    {  750.0f, 1150.0f,   0.0f, 130.0f, -650.0f, -450.0f, 130, 132, 136 },
    { -220.0f,  220.0f,   0.0f, 220.0f, 1550.0f, 1750.0f, 120, 122, 126 },
    // Plataforma conectada a la rampa de surf
    {  140.0f,  420.0f,   0.0f, 240.0f,  450.0f,  850.0f, 136, 138, 142 }
};
#define NUM_BOXES ((int)(sizeof(boxes) / sizeof(boxes[0])))

// Tuneles octogonales huecos (podes caminar por adentro!)
static const Tube tubes[] = {
    // cx, cy, cz, len, r_in, r_out
    { 540.0f, 95.0f, 650.0f, 420.0f, 76.0f, 95.0f },
    { -520.0f, 85.0f, 1100.0f, 360.0f, 68.0f, 85.0f }
};
#define NUM_TUBES ((int)(sizeof(tubes) / sizeof(tubes[0])))

// Rocas poligonales dispersas en el pasto
static const Rock rocks[] = {
    { -180.0f, 0.0f,  260.0f, 38.0f, 34.0f, 112, 114, 118 },
    {  260.0f, 0.0f,  310.0f, 52.0f, 46.0f, 106, 108, 112 },
    { -420.0f, 0.0f,  780.0f, 44.0f, 38.0f, 115, 117, 120 },
    {  120.0f, 0.0f, 1180.0f, 58.0f, 50.0f, 108, 110, 114 },
    { -680.0f, 0.0f,  150.0f, 32.0f, 28.0f, 118, 120, 124 },
    {  620.0f, 0.0f, -180.0f, 48.0f, 42.0f, 110, 112, 116 }
};
#define NUM_ROCKS ((int)(sizeof(rocks) / sizeof(rocks[0])))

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

// ---------------- Audio Procedural ----------------
static void audio_init(void)
{
    struct audsrv_fmt_t fmt;
    int i, ret;
    unsigned int seed = 0x12345678u;
    float phase = 0.0f, lp = 0.0f;

    sbv_patch_enable_lmb();
    if (SifLoadModule("rom0:LIBSD", 0, NULL) < 0) return;
    if (SifLoadModule("rom0:AUDSRV", 0, NULL) < 0) return;

    if (audsrv_init() != 0) return;

    fmt.bits = 16;
    fmt.freq = SND_RATE;
    fmt.channels = 2;
    ret = audsrv_set_format(&fmt);
    if (ret < 0) return;

    audsrv_set_volume(MAX_VOLUME);

    // Sintetizar escopetazo: golpe grave + ruido blanco filtrado con decaimiento
    for (i = 0; i < SHOT_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float env = expf(-t * 11.5f);
        float punch_env = expf(-t * 32.0f);
        float freq = 165.0f * expf(-t * 18.0f) + 38.0f;
        float noise, boom, sig;
        short s;

        seed = seed * 1664525u + 1013904223u;
        noise = ((float)((seed >> 16) & 0x7FFF) / 16384.0f) - 1.0f;
        lp += 0.35f * (noise - lp); // filtro pasa-bajos para dar cuerpo

        phase += (2.0f * 3.14159265f * freq) / (float)SND_RATE;
        boom = sinf(phase) * punch_env * 0.85f;

        sig = (lp * env * 0.95f + boom) * 28000.0f;
        if (sig > 32000.0f) sig = 32000.0f;
        if (sig < -32000.0f) sig = -32000.0f;
        s = (short)sig;

        snd_shot[i * 2] = s;
        snd_shot[i * 2 + 1] = s;
    }

    // Sintetizar bombeo metalico (chick-chack)
    for (i = 0; i < PUMP_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float e1 = (t < 0.08f) ? expf(-t * 45.0f) : 0.0f;
        float e2 = (t >= 0.11f) ? expf(-(t - 0.11f) * 45.0f) : 0.0f;
        float noise, sig;
        short s;

        seed = seed * 1664525u + 1013904223u;
        noise = ((float)((seed >> 16) & 0x7FFF) / 16384.0f) - 1.0f;
        sig = noise * (e1 + e2 * 0.9f) * 14000.0f;
        s = (short)sig;

        snd_pump[i * 2] = s;
        snd_pump[i * 2 + 1] = s;
    }

    audio_ok = 1;
}

static void play_sound(const short *buf, int samples)
{
    if (!audio_ok) return;
    audsrv_play_audio((char *)buf, samples * 4);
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

// ---------------- Niebla ----------------
static u64 fog_color(int r, int g, int b, float dist)
{
    float f = (dist - FOG_START) / (FOG_END - FOG_START);
    f = clampf(f, 0.0f, 1.0f);
    int fr = (int)(r + (FOG_R - r) * f);
    int fg = (int)(g + (FOG_G - g) * f);
    int fb = (int)(b + (FOG_B - b) * f);
    return GS_SETREG_RGBAQ(fr, fg, fb, 0x80, 0x00);
}

// ---------------- Rampas ----------------
static void ramp_init(SurfRamp *k, V3 o, V3 r_dir, V3 c_dir, float len, float w)
{
    V3 cn, nr;
    float det;
    k->o = o;
    k->r = r_dir;
    k->c = c_dir;
    k->len = len;
    k->w = w;
    k->n = vnorm(vcross(c_dir, r_dir));
    if (k->n.y < 0.0f) k->n = vmul(k->n, -1.0f);
    cn = vcross(c_dir, k->n);
    nr = vcross(k->n, r_dir);
    det = vdot(r_dir, cn);
    k->ku = vmul(cn, 1.0f / det);
    k->kv = vmul(nr, 1.0f / det);
}

static V3 ramp_point(const SurfRamp *k, float u, float v)
{
    return vadd(k->o, vadd(vmul(k->r, u), vmul(k->c, v)));
}

// ---------------- Zombis ----------------
static void zombie_spawn(Zombie *z, V3 pl_pos, int idx)
{
    float ang = (float)idx * 1.25f + (float)(rand() % 100) * 0.02f;
    float dist = 950.0f + (float)(rand() % 650);
    z->pos.x = clampf(pl_pos.x + cosf(ang) * dist, -2600.0f, 2600.0f);
    z->pos.z = clampf(pl_pos.z + sinf(ang) * dist, -2600.0f, 2600.0f);
    z->pos.y = 0.0f;
    z->yaw = ang + 3.14159f;
    z->walk_t = (float)idx;
    z->hurt_t = 0.0f;
    z->hp = 100;
    z->active = 1;
}

static void zombies_init(V3 pl_pos)
{
    int i;
    for (i = 0; i < MAX_ZOMBIES; i++) {
        zombie_spawn(&zombies[i], pl_pos, i);
    }
}

static void zombies_update(Player *pl, float dt)
{
    int i, j;
    for (i = 0; i < MAX_ZOMBIES; i++) {
