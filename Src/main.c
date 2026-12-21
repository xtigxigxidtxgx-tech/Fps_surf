// main.c - PS2SDK + gsKit
// Camara libre en primera persona sobre un piso plano 8x8 (tipo ajedrez).
//
// Controles (DualShock):
//   Stick izquierdo (o cruceta) = caminar / strafe
//   Stick derecho               = mirar (camara libre, yaw + pitch)
//
// Todo el 3D se hace por software (proyeccion + recorte) y se dibuja
// con triangulos de gsKit, asi no depende de math3d/draw3d.

#include <stdio.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <libpad.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>

// ---------------- Config ----------------
#define GRID        8        // 8x8 casillas
#define TILE        8.0f     // tamano de cada casilla (unidades)
#define EYE_H       1.7f     // altura de los ojos
#define NEAR_Z      0.1f     // plano cercano
#define TAN_HFOV    0.7673f  // tan(37.5 grados) -> FOV horizontal 75
#define WALK_SPEED  0.16f    // unidades por frame
#define TURN_SPEED  0.045f   // radianes por frame
#define PITCH_LIMIT 1.50f    // ~86 grados
#define DEADZONE    0.20f

#define PAD_PORT 0
#define PAD_SLOT 0

#define PI_F 3.14159265f

// ---------------- Tipos ----------------
typedef struct { float x, y, z; } V3;

typedef struct {
    float px, py, pz;          // posicion
    float fx, fy, fz;          // adelante
    float rx, ry, rz;          // derecha
    float ux, uy, uz;          // arriba
    float f, cx, cy, tx, ty;   // proyeccion
} Cam;

typedef struct { float lx, ly, rx, ry; } Input;

// ---------------- Globales ----------------
static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;

// ---------------- Pad ----------------
static float dz(int v)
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

    st = padGetState(PAD_PORT, PAD_SLOT);
    if (st != PAD_STATE_STABLE && st != PAD_STATE_FINDCTP1)
        return;

    if (!mode_set) {
        // Pide modo analogico (DualShock) y lo bloquea
        padSetMainMode(PAD_PORT, PAD_SLOT, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
        mode_set = 1;
        return;
    }

    if (padRead(PAD_PORT, PAD_SLOT, &b) == 0)
        return;

    pressed = 0xffff ^ b.btns;

    // Tipo 7 = DualShock (sticks analogicos validos)
    if ((b.mode >> 4) == 7) {
        in->lx = dz(b.ljoy_h);
        in->ly = dz(b.ljoy_v);
        in->rx = dz(b.rjoy_h);
        in->ry = dz(b.rjoy_v);
    }

    // Cruceta como respaldo para caminar
    if (pressed & PAD_UP)    in->ly -= 1.0f;
    if (pressed & PAD_DOWN)  in->ly += 1.0f;
    if (pressed & PAD_LEFT)  in->lx -= 1.0f;
    if (pressed & PAD_RIGHT) in->lx += 1.0f;

    if (in->lx > 1.0f) in->lx = 1.0f;
    if (in->lx < -1.0f) in->lx = -1.0f;
    if (in->ly > 1.0f) in->ly = 1.0f;
    if (in->ly < -1.0f) in->ly = -1.0f;
}

// ---------------- Recorte ----------------
// Recorta el poligono contra el plano a*x + b*y + c*z + d >= 0
static int clip_plane(const V3 *in, int n, V3 *out,
                      float a, float b, float c, float d)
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

// Dibuja un cuadrilatero del mundo (4 vertices)
static void draw_world_quad(const Cam *c, const V3 *w, u64 color)
{
    V3 a[16], b[16];
    float sx[16], sy[16];
    int n = 4, i;

    // mundo -> espacio de camara
    for (i = 0; i < 4; i++) {
        float dx = w[i].x - c->px;
        float dy = w[i].y - c->py;
        float dzz = w[i].z - c->pz;
        a[i].x = dx * c->rx + dy * c->ry + dzz * c->rz;
        a[i].y = dx * c->ux + dy * c->uy + dzz * c->uz;
        a[i].z = dx * c->fx + dy * c->fy + dzz * c->fz;
    }

    // recorte: cerca, izquierda, derecha, arriba, abajo
    n = clip_plane(a, n, b, 0.0f, 0.0f, 1.0f, -NEAR_Z);   if (n < 3) return;
    n = clip_plane(b, n, a, 1.0f, 0.0f, c->tx, 0.0f);     if (n < 3) return;
    n = clip_plane(a, n, b, -1.0f, 0.0f, c->tx, 0.0f);    if (n < 3) return;
    n = clip_plane(b, n, a, 0.0f, 1.0f, c->ty, 0.0f);     if (n < 3) return;
    n = clip_plane(a, n, b, 0.0f, -1.0f, c->ty, 0.0f);    if (n < 3) return;

    // proyeccion a pantalla
    for (i = 0; i < n; i++) {
        float iz = 1.0f / b[i].z;
        sx[i] = c->cx + c->f * b[i].x * iz;
        sy[i] = c->cy - c->f * b[i].y * iz;
    }

    // abanico de triangulos
    for (i = 1; i < n - 1; i++) {
        gsKit_prim_triangle_3d(gs,
                               sx[0], sy[0], 1,
                               sx[i], sy[i], 1,
                               sx[i + 1], sy[i + 1], 1,
                               color);
    }
}

// ---------------- Piso 8x8 ----------------
static void draw_floor(const Cam *c)
{
    const u64 colA = GS_SETREG_RGBAQ(0x2E, 0x55, 0x22, 0x80, 0x00);
    const u64 colB = GS_SETREG_RGBAQ(0x3A, 0x70, 0x2E, 0x80, 0x00);
    int gx, gz;

    for (gz = 0; gz < GRID; gz++) {
        for (gx = 0; gx < GRID; gx++) {
            float x0 = ((float)gx - GRID * 0.5f) * TILE;
            float z0 = ((float)gz - GRID * 0.5f) * TILE;
            float x1 = x0 + TILE;
            float z1 = z0 + TILE;
            V3 q[4];

            q[0].x = x0; q[0].y = 0.0f; q[0].z = z0;
            q[1].x = x1; q[1].y = 0.0f; q[1].z = z0;
            q[2].x = x1; q[2].y = 0.0f; q[2].z = z1;
            q[3].x = x0; q[3].y = 0.0f; q[3].z = z1;

            draw_world_quad(c, q, ((gx + gz) & 1) ? colA : colB);
        }
    }
}

// ---------------- Main ----------------
int main(void)
{
    Input in;
    float px = 0.0f, pz = -(GRID * TILE * 0.5f) + 12.0f;
    float yaw = 0.0f, pitch = 0.0f;
    const float half = GRID * TILE * 0.5f - 0.3f;
    const u64 sky = GS_SETREG_RGBAQ(0x28, 0x6A, 0xB5, 0x80, 0x00);

    // --- IRX del pad (estan en la ROM de la consola) ---
    SifInitRpc(0);
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    padInit(0);
    padPortOpen(PAD_PORT, PAD_SLOT, padBuf);

    // --- Video ---
    gs = gsKit_init_global();
    gs->ZBuffering = GS_SETTING_OFF;   // solo piso plano, no hace falta Z

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    gsKit_init_screen(gs);
    gsKit_mode_switch(gs, GS_ONESHOT);

    printf("main.elf: camara libre OK (%dx%d)\n", gs->Width, gs->Height);

    while (1) {
        Cam c;
        float sy, cy, sp, cp, mf, ms, mag;

        // --- Entrada ---
        pad_update(&in);

        yaw   += in.rx * TURN_SPEED;
        pitch -= in.ry * TURN_SPEED;   // stick arriba = mirar arriba
        if (pitch > PITCH_LIMIT)  pitch = PITCH_LIMIT;
        if (pitch < -PITCH_LIMIT) pitch = -PITCH_LIMIT;
        if (yaw > PI_F)  yaw -= 2.0f * PI_F;
        if (yaw < -PI_F) yaw += 2.0f * PI_F;

        sy = sinf(yaw);   cy = cosf(yaw);
        sp = sinf(pitch); cp = cosf(pitch);

        // --- Caminar (solo en el plano, ignora el pitch) ---
        mf = -in.ly;   // stick arriba = adelante
        ms = in.lx;    // stick derecha = derecha
        mag = sqrtf(mf * mf + ms * ms);
        if (mag > 1.0f) { mf /= mag; ms /= mag; }

        px += (sy * mf + cy * ms) * WALK_SPEED;
        pz += (cy * mf - sy * ms) * WALK_SPEED;

        // no salirse del piso
        if (px >  half) px =  half;
        if (px < -half) px = -half;
        if (pz >  half) pz =  half;
        if (pz < -half) pz = -half;

        // --- Camara ---
        c.px = px; c.py = EYE_H; c.pz = pz;
        c.fx = sy * cp;  c.fy = sp;  c.fz = cy * cp;
        c.rx = cy;       c.ry = 0.0f; c.rz = -sy;
        c.ux = -sp * sy; c.uy = cp;  c.uz = -sp * cy;

        c.cx = gs->Width  * 0.5f;
        c.cy = gs->Height * 0.5f;
        c.f  = c.cx / TAN_HFOV;
        c.tx = TAN_HFOV;
        c.ty = c.cy / c.f;

        // --- Dibujo ---
        gsKit_clear(gs, sky);
        draw_floor(&c);
        gsKit_queue_exec(gs);
        gsKit_sync_flip(gs);
    }

    return 0;
}
