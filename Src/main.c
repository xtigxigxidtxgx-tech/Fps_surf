
/* =====================================================
   PASTO PROCEDURAL PS2
   Textura plana estilo Minecraft.
   Sin archivos externos ni texturas.
   ===================================================== */

#define GRASS_CELLS 64
#define GRASS_STEP 128.0f

static unsigned int grass_hash(unsigned int x, unsigned int z)
{
    unsigned int h;

    h = x * 374761393u + z * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;

    return h;
}

static u64 grass_color(int x, int z)
{
    unsigned int h;
    unsigned int macro;

    int r, g, b;

    h = grass_hash((unsigned int)x, (unsigned int)z);
    macro = grass_hash((unsigned int)(x >> 2),
                       (unsigned int)(z >> 2));

    /* Variacion natural de verde oliva */
    r = 43 + (int)(h & 15u);
    g = 59 + (int)((h >> 4) & 23u);
    b = 28 + (int)((h >> 9) & 13u);

    /* Variacion de manchas grandes */
    r += (int)(macro & 3u);
    g += (int)((macro >> 3) & 5u);

    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;

    return GS_SETREG_RGBAQ(r, g, b, 0x80, 0x00);
}

static int draw_grass(const Cam *c)
{
    int x, z;
    int n = 0;

    for (z = 0; z < GRASS_CELLS; z++) {
        for (x = 0; x < GRASS_CELLS; x++) {

            float x0 = -4096.0f + x * GRASS_STEP;
            float z0 = -2048.0f + z * GRASS_STEP;

            float x1 = x0 + GRASS_STEP;
            float z1 = z0 + GRASS_STEP;

            u64 col = grass_color(x, z);

            n = push_quad(
                c,
                v3(x0, 0.0f, z0),
                v3(x1, 0.0f, z0),
                v3(x1, 0.0f, z1),
                v3(x0, 0.0f, z1),
                col,
                pbuf,
                n
            );

            /* Lotes para respetar PBUF */
            if (n >= PBUF - 1) {
                flush_polys(pbuf, n);
                n = 0;
            }
        }
    }

    if (n > 0)
        flush_polys(pbuf, n);

    return 0;
}
