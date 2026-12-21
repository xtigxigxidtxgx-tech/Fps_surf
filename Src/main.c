// main.c - DayZ / GoldSrc Sandbox (ps2sdk + gsKit + audsrv)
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

extern unsigned char freesd_irx;
extern unsigned int size_freesd_irx;
extern unsigned char audsrv_irx;
extern unsigned int size_audsrv_irx;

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

#define TILE        512.0f
#define GRID        12
#define FOG_START   700.0f
#define FOG_END     2500.0f
#define FOG_R       168
#define FOG_G       176
#define FOG_B       182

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

#define SND_RATE    11025
#define SHOT_LEN    5512
#define PUMP_LEN    2756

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
typedef struct { V3 v0, v1, v2, v3; } Quad3;
typedef struct { float x0, y0, x1, y1, x2, y2, x3, y3, x4, y4, x5, y5, x6, y6, x7, y7; int n; float key; u64 color; } Poly;
typedef struct { float x0, x1, y0, y1, z0, z1; int r, g, b; } Box;
typedef struct { float x, y, z, rad, h; int r, g, b; } Rock;
typedef struct { float cx, cy, cz, len, r_in, r_out; } Tube;
typedef struct { V3 o, r, c, n, ku, kv; float len, w; } SurfRamp;
typedef struct { int cyl; float cx, cy, cz, hx, hy, hz; int r, g, b, pump; } GunBox;
typedef struct { V3 pos; float yaw, walk_t, hurt_t; int hp, active; } Zombie;

static char *padBuf;
static GSGLOBAL *gs;
static Poly *pbuf;
static short *snd_shot;
static short *snd_pump;
static int audio_ok = 0;

static SurfRamp *ramps;
static Zombie *zombies;
static Box *boxes;
static Tube *tubes;
static Rock *rocks;
static GunBox *gun;
static float *cyl_c;
static float *cyl_s;
static float *cyl_mc;
static float *cyl_ms;

#define NUM_BOXES 6
#define NUM_TUBES 2
#define NUM_ROCKS 6
#define GUN_N     23
#define CYL_SIDES 10
#define PI_F      3.14159265f

static V3 v3(float x, float y, float z) { V3 v; v.x = x; v.y = y; v.z = z; return v; }
static V3 vadd(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static V3 vmul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V3 vcross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static V3 vnorm(V3 a) { float l = sqrtf(vdot(a, a)); return (l < 1.0e-6f) ? a : vmul(a, 1.0f / l); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void set_box(Box *b, float x0, float x1, float y0, float y1, float z0, float z1, int r, int g, int bl)
{
    b->x0 = x0; b->x1 = x1; b->y0 = y0; b->y1 = y1; b->z0 = z0; b->z1 = z1; b->r = r; b->g = g; b->b = bl;
}

static void set_gun(GunBox *g, int cyl, float cx, float cy, float cz, float hx, float hy, float hz, int r, int gr, int b, int pump)
{
    g->cyl = cyl; g->cx = cx; g->cy = cy; g->cz = cz; g->hx = hx; g->hy = hy; g->hz = hz; g->r = r; g->g = gr; g->b = b; g->pump = pump;
}

static void world_data_init(void)
{
    int i;
    padBuf   = (char *)memalign(64, 256);
    pbuf     = (Poly *)malloc(sizeof(Poly) * PBUF);
    snd_shot = (short *)malloc(sizeof(short) * SHOT_LEN * 2);
    snd_pump = (short *)malloc(sizeof(short) * PUMP_LEN * 2);
    ramps    = (SurfRamp *)malloc(sizeof(SurfRamp) * 2);
    zombies  = (Zombie *)malloc(sizeof(Zombie) * MAX_ZOMBIES);
    boxes    = (Box *)malloc(sizeof(Box) * NUM_BOXES);
    tubes    = (Tube *)malloc(sizeof(Tube) * NUM_TUBES);
    rocks    = (Rock *)malloc(sizeof(Rock) * NUM_ROCKS);
    gun      = (GunBox *)malloc(sizeof(GunBox) * GUN_N);
    cyl_c    = (float *)malloc(sizeof(float) * (CYL_SIDES + 1));
    cyl_s    = (float *)malloc(sizeof(float) * (CYL_SIDES + 1));
    cyl_mc   = (float *)malloc(sizeof(float) * CYL_SIDES);
    cyl_ms   = (float *)malloc(sizeof(float) * CYL_SIDES);

    set_box(boxes + 0, -320.0f, -140.0f, 0.0f, 110.0f,  520.0f,  720.0f, 132, 134, 138);
    set_box(boxes + 1,  480.0f,  680.0f, 0.0f, 180.0f,  950.0f, 1150.0f, 126, 128, 132);
    set_box(boxes + 2, -950.0f, -650.0f, 0.0f,  90.0f, -450.0f, -250.0f, 138, 140, 144);
    set_box(boxes + 3,  750.0f, 1150.0f, 0.0f, 130.0f, -650.0f, -450.0f, 130, 132, 136);
    set_box(boxes + 4, -220.0f,  220.0f, 0.0f, 220.0f, 1550.0f, 1750.0f, 120, 122, 126);
    set_box(boxes + 5,  140.0f,  420.0f, 0.0f, 240.0f,  450.0f,  850.0f, 136, 138, 142);

    (tubes + 0)->cx = 540.0f;  (tubes + 0)->cy = 95.0f; (tubes + 0)->cz = 650.0f;  (tubes + 0)->len = 420.0f; (tubes + 0)->r_in = 76.0f; (tubes + 0)->r_out = 95.0f;
    (tubes + 1)->cx = -520.0f; (tubes + 1)->cy = 85.0f; (tubes + 1)->cz = 1100.0f; (tubes + 1)->len = 360.0f; (tubes + 1)->r_in = 68.0f; (tubes + 1)->r_out = 85.0f;

    (rocks + 0)->x = -180.0f; (rocks + 0)->y = 0.0f; (rocks + 0)->z =  260.0f; (rocks + 0)->rad = 38.0f; (rocks + 0)->h = 34.0f; (rocks + 0)->r = 112; (rocks + 0)->g = 114; (rocks + 0)->b = 118;
    (rocks + 1)->x =  260.0f; (rocks + 1)->y = 0.0f; (rocks + 1)->z =  310.0f; (rocks + 1)->rad = 52.0f; (rocks + 1)->h = 46.0f; (rocks + 1)->r = 106; (rocks + 1)->g = 108; (rocks + 1)->b = 112;
    (rocks + 2)->x = -420.0f; (rocks + 2)->y = 0.0f; (rocks + 2)->z =  780.0f; (rocks + 2)->rad = 44.0f; (rocks + 2)->h = 38.0f; (rocks + 2)->r = 115; (rocks + 2)->g = 117; (rocks + 2)->b = 120;
    (rocks + 3)->x =  120.0f; (rocks + 3)->y = 0.0f; (rocks + 3)->z = 1180.0f; (rocks + 3)->rad = 58.0f; (rocks + 3)->h = 50.0f; (rocks + 3)->r = 108; (rocks + 3)->g = 110; (rocks + 3)->b = 114;
    (rocks + 4)->x = -680.0f; (rocks + 4)->y = 0.0f; (rocks + 4)->z =  150.0f; (rocks + 4)->rad = 32.0f; (rocks + 4)->h = 28.0f; (rocks + 4)->r = 118; (rocks + 4)->g = 120; (rocks + 4)->b = 124;
    (rocks + 5)->x =  620.0f; (rocks + 5)->y = 0.0f; (rocks + 5)->z = -180.0f; (rocks + 5)->rad = 48.0f; (rocks + 5)->h = 42.0f; (rocks + 5)->r = 110; (rocks + 5)->g = 112; (rocks + 5)->b = 116;

    set_gun(gun + 0,  0,  0.0f, -0.9f,  15.0f, 0.65f, 0.65f, 9.5f,   36,  38,  44, 0);
    set_gun(gun + 1,  0,  0.0f, -0.9f,  24.8f, 0.85f, 0.85f, 0.5f,   84,  86,  94, 0);
    set_gun(gun + 2,  0,  0.0f, -1.3f,  13.0f, 1.5f,  1.1f,  4.5f,  122,  74,  34, 1);
    set_gun(gun + 3,  0,  0.0f,  0.075f, 9.0f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0);
    set_gun(gun + 4,  0,  0.0f,  0.075f,15.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0);
    set_gun(gun + 5,  0,  0.0f,  0.075f,21.5f, 0.5f,  0.275f,0.6f,   70,  72,  80, 0);
    set_gun(gun + 6,  1,  0.0f,  1.1f,  17.0f, 0.75f, 0.0f, 12.0f,   44,  46,  52, 0);
    set_gun(gun + 7,  1,  0.0f,  1.1f,  29.3f, 0.95f, 0.0f,  0.4f,   96,  98, 106, 0);
    set_gun(gun + 8,  0,  0.0f,  2.05f, 26.0f, 0.25f, 0.25f, 0.6f,   70,  72,  80, 0);
    set_gun(gun + 9,  0,  0.0f,  2.55f, 26.5f, 0.15f, 0.25f, 0.15f, 235, 235, 200, 0);
    set_gun(gun + 10, 0,  0.0f,  0.0f,   0.0f, 1.7f,  1.9f,  5.5f,   58,  60,  66, 0);
    set_gun(gun + 11, 0,  0.0f,  2.05f, -0.5f, 0.9f,  0.15f, 4.5f,   40,  42,  48, 0);
    set_gun(gun + 12, 0, -0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0);
    set_gun(gun + 13, 0,  0.45f, 2.35f, -3.5f, 0.15f, 0.3f,  0.4f,   30,  30,  34, 0);
    set_gun(gun + 14, 0, -1.9f,  0.95f, -3.3f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0);
    set_gun(gun + 15, 0, -1.9f,  0.95f, -1.9f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0);
    set_gun(gun + 16, 0, -1.9f,  0.95f, -0.5f, 0.2f,  0.35f, 0.45f, 200,  40,  40, 0);
    set_gun(gun + 17, 0, -1.9f,  0.35f, -3.3f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0);
    set_gun(gun + 18, 0, -1.9f,  0.35f, -1.9f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0);
    set_gun(gun + 19, 0, -1.9f,  0.35f, -0.5f, 0.2f,  0.25f, 0.45f, 200, 170,  60, 0);
    set_gun(gun + 20, 0,  0.0f, -3.9f,  -5.5f, 1.1f,  2.0f,  1.4f,  122,  74,  34, 0);
    set_gun(gun + 21, 0,  0.0f, -3.0f, -14.95f,1.0f,  1.5f,  1.95f, 122,  74,  34, 0);
    set_gun(gun + 22, 0,  0.0f,  0.2f, -11.45f,1.0f,  1.7f,  5.45f, 122,  74,  34, 0);

    for (i = 0; i <= CYL_SIDES; i++) {
        float a = 2.0f * PI_F * (float)i / (float)CYL_SIDES;
        *(cyl_c + i) = cosf(a);
        *(cyl_s + i) = sinf(a);
    }
    for (i = 0; i < CYL_SIDES; i++) {
        float a = 2.0f * PI_F * ((float)i + 0.5f) / (float)CYL_SIDES;
        *(cyl_mc + i) = cosf(a);
        *(cyl_ms + i) = sinf(a);
    }
}

static void audio_init(void)
{
    struct audsrv_fmt_t fmt;
    int i, ret;
    unsigned int seed = 0x12345678u;
    float phase = 0.0f, lp = 0.0f;

    sbv_patch_enable_lmb();
    SifExecModuleBuffer(&freesd_irx, size_freesd_irx, 0, NULL, &ret);
    SifExecModuleBuffer(&audsrv_irx, size_audsrv_irx, 0, NULL, &ret);

    if (audsrv_init() != 0) return;

    fmt.bits = 16;
    fmt.freq = SND_RATE;
    fmt.channels = 2;
    if (audsrv_set_format(&fmt) < 0) return;

    audsrv_set_volume(MAX_VOLUME);

    for (i = 0; i < SHOT_LEN; i++) {
        float t = (float)i / (float)SND_RATE;
        float env = expf(-t * 11.5f);
        float punch_env = expf(-t * 32.0f);
        float freq = 165.0f * expf(-t * 18.0f) + 38.0f;
        float noise, boom, sig;
        short s;

        seed = seed * 1664525u + 1013904223u;
