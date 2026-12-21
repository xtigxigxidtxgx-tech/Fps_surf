// main.c - FPS Surf + Ambientacion DayZ (ps2sdk + gsKit + audsrv)
// 100% Procedural: Cero archivos externos (.png, .wav, .ttf)
//
// Controles:
//   Stick Izq / Cruceta = Mover / Strafe
//   Stick Der           = Mirar
//   R1 = Disparar (impulso fisico + casquillo + sonido)
//   L1 = Apuntar (ADS)
//   X  = Saltar  |  CIRCULO = Agacharse
//   START = Menu de Pausa / Cheats  |  SELECT = Activar/Desactivar Noclip

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <libpad.h>
#include <audsrv.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>

// ================= Fisica GoldSrc =================
#define GRAVITY     800.0f
#define MAXSPEED    260.0f
#define ACCEL       10.0f
#define AIRACCEL    110.0f
#define AIRCAP      32.0f
#define FRICTION    4.0f
#define STOPSPEED   75.0f
#define JUMP_V      285.0f
#define MAXVEL      3500.0f
#define DUCK_MUL    0.35f
#define EYE_STAND   64.0f
#define EYE_DUCK    28.0f
#define SHOT_KICK   340.0f   // Impulso fisico de la escopeta

// ================= Mapa DayZ / Surf (120x120m en unidades GoldSrc) =================
#define MAP_HALF    3200.0f
#define TILE        400.0f
#define GRID        16

// ================= Camara / Render =================
#define NEAR_Z      2.0f
#define FAR_Z       3600.0f
#define TURN_RATE   2.8f
#define PITCH_LIM   1.50f
#define FIRE_DELAY  0.80f
#define PUMP_TRAVEL 4.5f
#define DEADZONE    0.20f
#define PAD_PORT    0
#define PAD_SLOT    0
#define PBUF        420

#define PI_F        3.14159265f
#define CYL_SIDES   10
#define TUBE_SEGS   14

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

typedef struct {
    float sx[10], sy[10], u[10], v[10];
    int n, tex_id;
    float key;
    u64 color;
} Poly;

typedef struct { V3 o, r, c, n, ku, kv; float len, wid; } SurfRamp;
typedef struct { float x0, x1, z0, z1, y; } FloorRect;
typedef struct { int cyl; float cx, cy, cz, hx, hy, hz; int r, g, b, pump; } GunBox;
typedef struct { int active; V3 pos, vel; float rot, life; } Shell;
typedef struct { float x, z, h, phase; int flower; } GrassTuft;

static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;
static GSTEXTURE tex_grass;
static GSTEXTURE tex_conc;
static Poly pbuf[PBUF];

static SurfRamp ramps[2];
static FloorRect rects[3];
static Shell shells[12];
static GrassTuft tufts[90];

static int audio_ok = 0;
static int menu_open = 1;
static int menu_sel = 0;
static int opt_noclip = 0;
static int opt_lowgrav = 0;
static float world_time = 0.0f;

// Tubo curvo real (centro, radio, inicio Z, largo Z)
static const float TUBE_CX = 520.0f;
static const float TUBE_CY = 260.0f;
static const float TUBE_RAD = 220.0f;
static const float TUBE_Z0 = 400.0f;
static const float TUBE_Z1 = 2600.0f;

// ---------------- Vectores ----------------
static V3 v3(float x, float y, float z) { V3 v = {x, y, z}; return v; }
static V3 vadd(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static V3 vmul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V3 vcross(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static V3 vnorm(V3 a) {
    float l = sqrtf(vdot(a, a));
    return (l < 1.0e-6f) ? a : vmul(a, 1.0f / l);
}
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---------------- Audio Procedural (audsrv, 0 archivos externos) ----------------
enum { SND_SHOT = 0, SND_PUMP, SND_JUMP, SND_STEP, SND_CLICK, SND_COUNT };
static short *snd_buf[SND_COUNT];
static int snd_len[SND_COUNT];
static int snd_cur = -1, snd_pos = 0;

static void audio_init(void)
{
    struct audsrv_fmt_t fmt;
    int i, s;

    if (SifLoadModule("rom0:LIBSD", 0, NULL) < 0) return;
    if (SifLoadModule("rom0:AUDSRV", 0, NULL) < 0) {
        // Si no esta en rom0, continuamos sin bloquear el juego
        return;
    }
    if (audsrv_init() != 0) return;

    fmt.bits = 16;
    fmt.freq = 22050;
    fmt.channels = 1;
    audsrv_set_format(&fmt);
    audsrv_set_volume(MAX_VOLUME);

    // 0: Disparo de escopeta (ruido filtrado + golpe grave + cola)
    snd_len[SND_SHOT] = 22050 / 3;
    snd_buf[SND_SHOT] = (short *)malloc(snd_len[SND_SHOT] * sizeof(short));
    if (snd_buf[SND_SHOT]) {
        float lp = 0.0f;
        for (i = 0; i < snd_len[SND_SHOT]; i++) {
            float t = (float)i / (float)snd_len[SND_SHOT];
            float env = powf(1.0f - t, 2.2f);
            float n = ((float)(rand() % 2000) - 1000.0f) / 1000.0f;
            float boom = sinf(2.0f * PI_F * (95.0f * (1.0f - t * 0.7f)) * ((float)i / 22050.0f));
            lp += 0.35f * (n - lp);
            snd_buf[SND_SHOT][i] = (short)((lp * 0.75f + boom * 0.55f) * env * 28000.0f);
        }
    }

    // 1: Bombeo de escopeta (doble clack metalico)
    snd_len[SND_PUMP] = 22050 / 5;
    snd_buf[SND_PUMP] = (short *)malloc(snd_len[SND_PUMP] * sizeof(short));
    if (snd_buf[SND_PUMP]) {
        for (i = 0; i < snd_len[SND_PUMP]; i++) {
            float t = (float)i / (float)snd_len[SND_PUMP];
            float pulse = (t < 0.25f) ? (1.0f - t * 4.0f) : ((t > 0.55f && t < 0.85f) ? (1.0f - (t - 0.55f) * 3.3f) : 0.0f);
            float n = ((float)(rand() % 2000) - 1000.0f) / 1000.0f;
            snd_buf[SND_PUMP][i] = (short)(n * pulse * pulse * 16000.0f);
        }
    }

    // 2: Salto (barrido grave -> medio)
    snd_len[SND_JUMP] = 22050 / 8;
    snd_buf[SND_JUMP] = (short *)malloc(snd_len[SND_JUMP] * sizeof(short));
    if (snd_buf[SND_JUMP]) {
        for (i = 0; i < snd_len[SND_JUMP]; i++) {
            float t = (float)i / (float)snd_len[SND_JUMP];
            float freq = 110.0f + 160.0f * t;
            float env = (1.0f - t);
            snd_buf[SND_JUMP][i] = (short)(sinf(2.0f * PI_F * freq * ((float)i / 22050.0f)) * env * 12000.0f);
        }
    }

    // 3: Paso en pasto
    snd_len[SND_STEP] = 22050 / 14;
    snd_buf[SND_STEP] = (short *)malloc(snd_len[SND_STEP] * sizeof(short));
    if (snd_buf[SND_STEP]) {
        for (i = 0; i < snd_len[SND_STEP]; i++) {
            float t = (float)i / (float)snd_len[SND_STEP];
            float n = ((float)(rand() % 2000) - 1000.0f) / 1000.0f;
            snd_buf[SND_STEP][i] = (short)(n * (1.0f - t) * 7000.0f);
        }
    }

    // 4: Clic de menu
    snd_len[SND_CLICK] = 22050 / 25;
    snd_buf[SND_CLICK] = (short *)malloc(snd_len[SND_CLICK] * sizeof(short));
    if (snd_buf[SND_CLICK]) {
        for (i = 0; i < snd_len[SND_CLICK]; i++) {
            float t = (float)i / (float)snd_len[SND_CLICK];
            snd_buf[SND_CLICK][i] = (short)(sinf(2.0f * PI_F * 680.0f * ((float)i / 22050.0f)) * (1.0f - t) * 11000.0f);
        }
    }

    for (s = 0; s < SND_COUNT; s++) {
        if (!snd_buf[s]) snd_len[s] = 0;
    }
    audio_ok = 1;
}

static void play_snd(int id)
{
    if (!audio_ok || id < 0 || id >= SND_COUNT || !snd_buf[id]) return;
    snd_cur = id;
    snd_pos = 0;
}

static void audio_feed(void)
{
    int chunk = 736; // ~1 frame a 60fps en 22050Hz mono
    if (!audio_ok || snd_cur < 0) return;
    int rem = snd_len[snd_cur] - snd_pos;
    if (rem <= 0) { snd_cur = -1; return; }
    if (rem < chunk) chunk = rem;
    audsrv_play_audio((const char *)&snd_buf[snd_cur][snd_pos], chunk * sizeof(short));
    snd_pos += chunk;
    if (snd_pos >= snd_len[snd_cur]) snd_cur = -1;
}

// ---------------- Texturas Procedurales en VRAM ----------------
static void textures_init(void)
{
    int x, y;

    // 1. Pasto opaco estilo DayZ (128x128, RGB 38, 72, 27 + ruido)
    tex_grass.Width = 128;
    tex_grass.Height = 128;
    tex_grass.PSM = GS_PSM_CT32;
    tex_grass.Filter = GS_FILTER_LINEAR;
    tex_grass.Vram = gsKit_vram_alloc(gs, gsKit_texture_size(128, 128, GS_PSM_CT32), GSKIT_ALLOC_USERBUFFER);
    tex_grass.Mem = (u32 *)memalign(128, gsKit_texture_size(128, 128, GS_PSM_CT32));

    srand(1337);
    for (y = 0; y < 128; y++) {
        for (x = 0; x < 128; x++) {
            int ruido = (rand() % 24) - 12;
            int r = 38 + ruido;
            int g = 72 + (ruido * 3) / 2;
            int b = 27 + (ruido / 2);
            // Pequenas briznas mas oscuras o claras
            if ((rand() % 100) < 7) { r -= 8; g -= 12; b -= 5; }
            if ((rand() % 100) < 5) { r += 10; g += 14; b += 4; }
            tex_grass.Mem[y * 128 + x] = GS_SETREG_RGBAQ(r, g, b, 0x80, 0x00);
        }
    }
    gsKit_texture_upload(gs, &tex_grass);
    free(tex_grass.Mem); // Liberamos RAM principal, ya vive en VRAM

    // 2. Hormigon / cemento con juntas de losa (64x64)
    tex_conc.Width = 64;
    tex_conc.Height = 64;
    tex_conc.PSM = GS_PSM_CT32;
    tex_conc.Filter = GS_FILTER_LINEAR;
    tex_conc.Vram = gsKit_vram_alloc(gs, gsKit_texture_size(64, 64, GS_PSM_CT32), GSKIT_ALLOC_USERBUFFER);
    tex_conc.Mem = (u32 *)memalign(128, gsKit_texture_size(64, 64, GS_PSM_CT32));

    for (y = 0; y < 64; y++) {
        for (x = 0; x < 64; x++) {
            int n = (rand() % 14) - 7;
            int base = 128 + n;
            // Juntas oscuras estilo losas de hormigon
            if (x == 0 || y == 0 || x == 32 || y == 32) base -= 32;
            else if (x == 1 || y == 1 || x == 33 || y == 33) base += 12;
            tex_conc.Mem[y * 64 + x] = GS_SETREG_RGBAQ(base, base + 2, base + 4, 0x80, 0x00);
        }
    }
    gsKit_texture_upload(gs, &tex_conc);
    free(tex_conc.Mem);
}

// ---------------- Pad ----------------
static float dzone(int v)
{
    float f = ((float)v - 128.0f) / 128.0f;
    return (fabsf(f) < DEADZONE) ? 0.0f : f;
}

