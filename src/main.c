#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <tamtypes.h>
#include <kernel.h>
#include <dmaKit.h>
#include <gsKit.h>
#include <libpad.h>

// Carpeta donde están el ELF y physics.cfg.
// Con ps2link usá "host:". En USB, "mass:/sandbox/".
#define BASE "host:"

#define TILE      2.0f
#define MAP_W     65
#define MAP_H     56
#define BORDE     3
#define EYE_H     1.6f
#define RADIO     0.35f
#define FOCAL     320.0f
#define NEAR_Z    0.1f
#define FAR_D     60.0f
#define DT        (1.0f / 60.0f)
#define SOMBRA_R  0.45f    // radio del círculo negro bajo los pies

enum { T_PASTO, T_PASTO2, T_CAMINO, T_MONTANA };

typedef struct { float x, y, z; } V3;

typedef struct {
    float gravedad;
    float salto_altura;
    float velocidad;
    float aceleracion;
    float friccion;
    float sensibilidad;
    float draw_dist;
} Config;

static Config cfg = { -9.8f, 1.0f, 5.0f, 0.25f, 0.82f, 2.2f, 30.0f };

static unsigned char mapa[MAP_H][MAP_W];
static float alt[MAP_H][MAP_W];

static GSGLOBAL *gsGlobal;
static float scr_w, scr_h;

static float px, py, pz, vx, vy, vz;
static float yaw, pitch;
static int en_suelo = 1;

static float ex, ey, ez;
static float fwd[3], rgt[3], upv[3];

static const color_t COL_CIELO = { 110, 170, 255, 128, 1.0f };

static char padbuf[256] __attribute__((aligned(64)));

static float clampf(float v, float a, float b) {
    return v < a ? a : (v > b ? b : v);
}

static color_t mk(u8 r, u8 g, u8 b) {
    color_t c = { r, g, b, 128, 1.0f };
    return c;
}

// ---------- config ----------

static void config_load(const char *ruta) {
    FILE *f = fopen(ruta, "r");
    if (!f) return;

    char linea[128];
    while (fgets(linea, sizeof linea, f)) {
        char *eq = strchr(linea, '=');
        if (linea[0] == '#' || !eq) continue;
        *eq = '\0';
        float v = (float)atof(eq + 1);

        if      (!strcmp(linea, "gravedad"))     cfg.gravedad     = v;
        else if (!strcmp(linea, "salto_altura")) cfg.salto_altura = v;
        else if (!strcmp(linea, "velocidad"))    cfg.velocidad    = v;
        else if (!strcmp(linea, "aceleracion"))  cfg.aceleracion  = v;
        else if (!strcmp(linea, "friccion"))     cfg.friccion     = v;
        else if (!strcmp(linea, "sensibilidad")) cfg.sensibilidad = v;
        else if (!strcmp(linea, "draw_dist"))    cfg.draw_dist    = v;
    }
    fclose(f);

    cfg.gravedad     = clampf(cfg.gravedad,     -30.0f, -1.0f);
    cfg.salto_altura = clampf(cfg.salto_altura,   0.3f,  4.0f);
    cfg.velocidad    = clampf(cfg.velocidad,      0.5f, 15.0f);
    cfg.aceleracion  = clampf(cfg.aceleracion,    0.02f, 1.0f);
    cfg.friccion     = clampf(cfg.friccion,       0.5f,  0.99f);
    cfg.sensibilidad = clampf(cfg.sensibilidad,   0.2f,  6.0f);
    cfg.draw_dist    = clampf(cfg.draw_dist,     10.0f, 50.0f);
}

// ---------- mapa ----------

static void mapa_generar(void) {
    for (int y = 0; y < MAP_H; y++) {
        for (int x = 0; x < MAP_W; x++) {
            int dx = x < MAP_W - 1 - x ? x : MAP_W - 1 - x;
            int dy = y < MAP_H - 1 - y ? y : MAP_H - 1 - y;
            int d  = dx < dy ? dx : dy;

            if (d < BORDE) {
                mapa[y][x] = T_MONTANA;
                alt[y][x] = 12.0f + (float)((x * 7 + y * 13) % 9) - d * 2.0f;
                if (alt[y][x] < 4.0f) alt[y][x] = 4.0f;
            } else if (x == MAP_W / 2 || y == MAP_H / 2) {
                mapa[y][x] = T_CAMINO;
            } else {
                mapa[y][x] = ((x + y) & 1) ? T_PASTO : T_PASTO2;
            }
        }
    }
}

static int ocupado(int tx, int tz) {
    if (tx < 0 || tz < 0 || tx >= MAP_W || tz >= MAP_H) return 0;
    return mapa[tz][tx] == T_MONTANA;
}

static int punto_bloqueado(float wx, float wz) {
    int tx = (int)floorf(wx / TILE);
    int tz = (int)floorf(wz / TILE);
    if (tx < 0 || tz < 0 || tx >= MAP_W || tz >= MAP_H) return 1;
    return mapa[tz][tx] == T_MONTANA;
}

static int choca(float x, float z) {
    return punto_bloqueado(x - RADIO, z - RADIO) ||
           punto_bloqueado(x + RADIO, z - RADIO) ||
           punto_bloqueado(x - RADIO, z + RADIO) ||
           punto_bloqueado(x + RADIO, z + RADIO);
}

// ---------- entrada y física ----------

static float eje(u8 raw) {
    float v = ((float)raw - 128.0f) / 127.0f;
    v = clampf(v, -1.0f, 1.0f);
    if (fabsf(v) < 0.15f) return 0.0f;
    return v;
}

static void actualizar(float mov_x, float mov_y, float look_x, float look_y, int saltar) {
    yaw   += look_x * cfg.sensibilidad * DT;
    pitch += look_y * cfg.sensibilidad * DT;
    pitch  = clampf(pitch, -1.3f, 1.3f);

    float fx = sinf(yaw), fz = cosf(yaw);
    float rx = cosf(yaw), rz = -sinf(yaw);
    float wx = fx * mov_y + rx * mov_x;
    float wz = fz * mov_y + rz * mov_x;
    float mag = sqrtf(wx * wx + wz * wz);
    if (mag > 1.0f) { wx /= mag; wz /= mag; }

    int hay_input = (fabsf(mov_x) > 0.0f || fabsf(mov_y) > 0.0f);

    if (en_suelo) {
        if (hay_input) {
            vx += (wx * cfg.velocidad - vx) * cfg.aceleracion;
            vz += (wz * cfg.velocidad - vz) * cfg.aceleracion;
        } else {
            vx *= cfg.friccion;
            vz *= cfg.friccion;
        }
    } else {
        vx += (wx * cfg.velocidad - vx) * cfg.aceleracion * 0.15f;
        vz += (wz * cfg.velocidad - vz) * cfg.aceleracion * 0.15f;
    }

    if (en_suelo && saltar) {
        vy = sqrtf(-2.0f * cfg.gravedad * cfg.salto_altura);
    }
    vy += cfg.gravedad * DT;

    float nx = px + vx * DT;
    if (!choca(nx, pz)) px = nx; else vx = 0.0f;
    float nz = pz + vz * DT;
    if (!choca(px, nz)) pz = nz; else vz = 0.0f;

    py += vy * DT;
    en_suelo = 0;
    if (py <= 0.0f) {
        py = 0.0f;
        vy = 0.0f;
        en_suelo = 1;
    }
}

// ---------- cámara y proyección ----------

static void frame_camara(void) {
    ex = px; ey = py + EYE_H; ez = pz;

    float cy = cosf(yaw), sn = sinf(yaw);
    float cp = cosf(pitch), sp = sinf(pitch);

    fwd[0] = sn * cp; fwd[1] = sp;  fwd[2] = cy * cp;
    rgt[0] = cy;      rgt[1] = 0;   rgt[2] = -sn;
    upv[0] = -sp * sn; upv[1] = cp; upv[2] = -sp * cy;
}

static int proyectar(V3 p, float *sx, float *sy, float *sz) {
    float dx = p.x - ex, dy = p.y - ey, dz = p.z - ez;

    float zc = dx * fwd[0] + dy * fwd[1] + dz * fwd[2];
    if (zc < NEAR_Z) return 0;

    float xc = dx * rgt[0] + dy * rgt[1] + dz * rgt[2];
    float yc = dx * upv[0] + dy * upv[1] + dz * upv[2];

    *sx = scr_w * 0.5f + FOCAL * xc / zc;
    *sy = scr_h * 0.5f - FOCAL * yc / zc;
    *sz = clampf(zc / FAR_D, 0.0f, 1.0f) * 16777215.0f;
    return 1;
}

// ---------- dibujo ----------

static void tri(V3 a, V3 b, V3 c, color_t col) {
    float x1, y1, z1, x2, y2, z2, x3, y3, z3;
    if (!proyectar(a, &x1, &y1, &z1)) return;
    if (!proyectar(b, &x2, &y2, &z2)) return;
    if (!proyectar(c, &x3, &y3, &z3)) return;
    gsKit_prim_triangle_gouraud_3d(gsGlobal,
        x1, y1, z1, x2, y2, z2, x3, y3, z3,
        col, col, col);
}

static void quad(V3 a, V3 b, V3 c, V3 d, color_t col) {
    tri(a, b, c, col);
    tri(a, c, d, col);
}

static void muro(float xa, float za, float xb, float zb, float h, color_t col) {
    V3 a = { xa, 0, za }, b = { xb, 0, zb };
    V3 c = { xb, h, zb }, d = { xa, h, za };
    quad(a, b, c, d, col);
}

static color_t niebla(color_t c, float dist) {
    float f = clampf(dist / cfg.draw_dist, 0.0f, 1.0f);
    f = f * f;
    color_t o;
    o.r = (u8)(c.r + (COL_CIELO.r - c.r) * f);
    o.g = (u8)(c.g + (COL_CIELO.g - c.g) * f);
    o.b = (u8)(c.b + (COL_CIELO.b - c.b) * f);
    o.a = 128;
    o.q = 1.0f;
    return o;
}

static void dibujar_mundo(void) {
    float dd = cfg.draw_dist;

    for (int tz = 0; tz < MAP_H; tz++) {
        for (int tx = 0; tx < MAP_W; tx++) {
            float cx = (tx + 0.5f) * TILE;
            float cz = (tz + 0.5f) * TILE;
            float ddx = cx - px, ddz = cz - pz;
            float dist = sqrtf(ddx * ddx + ddz * ddz);
            if (dist > dd) continue;

            float x0 = tx * TILE, x1 = x0 + TILE;
            float z0 = tz * TILE, z1 = z0 + TILE;

            if (mapa[tz][tx] != T_MONTANA) {
                color_t c;
                if (mapa[tz][tx] == T_CAMINO)      c = mk(160, 150, 120);
                else if (mapa[tz][tx] == T_PASTO2) c = mk(60, 115, 42);
                else                               c = mk(70, 130, 50);
                c = niebla(c, dist);

                V3 a = { x0, 0, z0 }, b = { x1, 0, z0 };
                V3 cc = { x1, 0, z1 }, d = { x0, 0, z1 };
                quad(a, b, cc, d, c);
            } else {
                float h = alt[tz][tx];
                color_t top  = niebla(mk(128, 118, 108), dist);
                color_t side = niebla(mk(88, 80, 74), dist);

                V3 a = { x0, h, z0 }, b = { x1, h, z0 };
                V3 cc = { x1, h, z1 }, d = { x0, h, z1 };
                quad(a, b, cc, d, top);

                if (!ocupado(tx, tz - 1)) muro(x0, z0, x1, z0, h, side);
                if (!ocupado(tx, tz + 1)) muro(x1, z1, x0, z1, h, side);
                if (!ocupado(tx - 1, tz)) muro(x0, z1, x0, z0, h, side);
                if (!ocupado(tx + 1, tz)) muro(x1, z0, x1, z1, h, side);
            }
        }
    }
}

// Círculo negro sólido en el suelo, justo debajo del personaje.
// Sigue al jugador y se achica un poco al saltar.
static void dibujar_circulo_piso(void) {
    const float PI2 = 6.2831853f;
    const int   SEG = 16;

    float r = SOMBRA_R * clampf(1.0f - py * 0.2f, 0.4f, 1.0f);
    float y = 0.02f;                       // apenas arriba del piso para no pelear con el z-buffer

    color_t negro = { 0, 0, 0, 128, 1.0f };
    V3 centro = { px, y, pz };

    for (int i = 0; i < SEG; i++) {
        float a0 = PI2 * i / SEG;
        float a1 = PI2 * (i + 1) / SEG;
        V3 p0 = { px + cosf(a0) * r, y, pz + sinf(a0) * r };
        V3 p1 = { px + cosf(a1) * r, y, pz + sinf(a1) * r };
        tri(centro, p0, p1, negro);
    }
}

// ---------- inicialización ----------

static void init_gs(void) {
    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STD_OFF,
                D_CTRL_RCYC_OFF, D_CTRL_RCYC_OFF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    gsGlobal = gsKit_init_global();
    gsGlobal->ZBuffering      = GS_SETTING_ON;
    gsGlobal->PSMZ            = GS_PSMZ_24;
    gsGlobal->DoubleBuffering = GS_SETTING_ON;
    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ONESHOT);
    gsKit_set_test(gsGlobal, GS_ZTEST_ON);

    scr_w = (float)gsGlobal->Width;
    scr_h = (float)gsGlobal->Height;
}

static void pad_init(void) {
    padInit(0);
    padPortOpen(0, 0, padbuf);
    padWaitReady(0, 0);
    padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
    padWaitReady(0, 0);
}

// ---------- main ----------

int main(void) {
    config_load(BASE "physics.cfg");
    mapa_generar();
    init_gs();
    pad_init();

    px = 32.5f * TILE;
    pz = 28.0f * TILE;
    py = 0.0f;
    vx = vy = vz = 0.0f;
    yaw = pitch = 0.0f;

    while (1) {
        struct padButtonStatus b;
        float mov_x = 0, mov_y = 0, look_x = 0, look_y = 0;
        int saltar = 0;

        if (padRead(0, 0, &b) != 0) {
            mov_x  =  eje(b.ljoy_h);
            mov_y  = -eje(b.ljoy_v);
            look_x =  eje(b.rjoy_h);
            look_y = -eje(b.rjoy_v);
            saltar = !(b.btns & PAD_CROSS);
        }

        actualizar(mov_x, mov_y, look_x, look_y, saltar);
        frame_camara();

        gsKit_clear(gsGlobal, COL_CIELO);
        dibujar_mundo();
        dibujar_circulo_piso();
        gsKit_queue_exec(gsGlobal);
        gsKit_sync_flip(gsGlobal);
    }

    return 0;
}
