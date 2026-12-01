/* ===========================================================================
 *  BACKROOMS MONSTER TAG 3DS  -  Gorilla-Tag-style movement + monster rounds
 *  New 3DS (.3dsx).  C + devkitARM + libctru + citro3d.  Everything is made in
 *  code (no asset files).  Fixed 1/60 s physics, stereoscopic 3D (3D slider).
 *
 *  THE GAME
 *    Small yellow backrooms maze.  You + 5 bots.  Every round one random player is
 *    the MONSTER.  Monster: catch everybody before the timer ends - hold a hand
 *    grab near a runner (reach ~1.25 m) and keep holding: they get hurt, then are
 *    ripped apart.  Runner: survive until the timer runs out.
 *
 *  CONTROLS
 *    Gyro ................ look.   SELECT = recenter,  hold SELECT 1.5 s = calibrate gyro
 *    D-Pad Left/Right .... turn            D-Pad Up/Down .... look up / down
 *    Hold X (0.5 s) ...... cycle control scheme        Y = toggle AUTO-RESET arms
 *    Scheme 1 DUAL-STICK  : Circle Pad = left hand X/Z, C-Stick = right hand X/Z
 *    Scheme 2 PAD+TOUCH   : Circle Pad = left hand, touch screen = right hand
 *    Scheme 3 ALT-TOUCH   : touch LEFT half = left hand, RIGHT half = right hand
 *    L / ZL = left hand up / down     R / ZR = right hand up / down
 *    L + ZL together ..... left hand GRABS  (R + ZR together = right hand grabs)
 *    A (hold) ............ both hands grab.  Grab = hang on a surface, or (monster) grab a runner
 *    B ................... respawn      START ... exit
 *    Touch screen ........ settings menu (in touch schemes tap [SETTINGS] / [CLOSE])
 *
 *  WORLD UNITS: 1.0 = 1 metre.  +Y is up.  Yaw 0 looks toward -Z.
 * =========================================================================== */

#include <3ds.h>
#include <citro3d.h>

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The New 3DS C-Stick / ZL / ZR come from the "irrst" service on most libctru
 * versions.  Use it when the header exists, otherwise fall back to HID. */
#if defined(__has_include)
#  if __has_include(<3ds/services/irrst.h>)
#    include <3ds/services/irrst.h>
#    define HAVE_IRRST 1
#  endif
#endif
#ifndef HAVE_IRRST
extern void hidCstickRead(circlePosition *pos) __attribute__((weak));
#endif

/* Compiled vertex shader (Makefile: picasso + bin2s from source/vshader.v.pica) */
extern const u8  vshader_shbin[];
extern const u32 vshader_shbin_size;

#ifndef SAVE_PATH
#define SAVE_PATH "sdmc:/gt3ds_save.bin"
#endif

/* ---------------------------------------------------------------------------
 *  TUNING CONSTANTS  (safe to play with)
 * ------------------------------------------------------------------------- */
#define DT                 (1.0f / 60.0f)
#define PI_F               3.14159265f
#define DEG2RAD            (PI_F / 180.0f)
#define GRAVITY            9.8f

#define BODY_R             0.36f    /* body collision sphere                 */
#define EYE_UP             0.12f    /* camera height above body centre       */
#define SHOULDER_X         0.24f    /* shoulder sideways offset              */
#define SHOULDER_Y        (-0.12f)  /* shoulder height relative to body      */
#define ARM_REACH          0.85f    /* base radius of the reach sphere       */
#define HAND_R             0.11f    /* hand collision radius                 */
#define HAND_MAX_SPEED     8.0f     /* m/s an arm can physically move        */
#define ARM_SMOOTH_T       0.07f    /* arm smoothing time (s): higher = floatier */
#define ARM_GATE           0.012f   /* stick changes smaller than this are ignored */
#define Y_RATE             8.0f     /* shoulder-trigger rate (axis units/s)  */
#define READY_Y            0.15f    /* AUTO-RESET: "ready" hand height       */
#define MAX_BODY_SPEED     14.0f    /* hard speed cap for the player         */
#define PUSH_TOLERANCE     0.15f    /* hand counts as pushing if v.n <= this */
#define LAUNCH_SMOOTH      0.5f     /* take-off velocity smoothing (0..1)    */
#define BODY_FLOOR_FRICTION 2.0f    /* 1/s, body resting on a surface (lower = glidier) */
#define PLANTED_FRICTION   1.5f     /* 1/s, hand dragging a surface (free)   */
#define SUPPORT_NY         0.5f     /* surfaces this flat can hold you up    */
#define WALL_DRAG          0.35f    /* per-frame drag from one wall contact (stickiness) */
#define WALL_BOUNCE        0.25f    /* how hard a wall slap pushes you away (0..1)      */
#define ELBOW_R            0.055f   /* drawn elbow joint radius              */


#define GYRO_RAW_PER_DPS   14.375f
#define GYRO_DEADZONE_DPS  1.0f
#define DPAD_TURN_DPS      100.0f
#define DPAD_PITCH_DPS     70.0f

#define CPAD_FULL          150.0f   /* Circle Pad raw full scale             */
#define CPAD_BOOST         0.15f    /* quadratic boost strength (pad)        */
#define CSTICK_FULL        95.0f    /* C-Stick is stiff: reach 1.0 sooner    */

#define STEREO_IOD_MAX     0.06f    /* eye separation at full 3D slider      */
#define STEREO_FOCAL       1.2f     /* zero-parallax distance (metres)       */

#define SKY_COLOR          0x2A2410FF   /* only visible if something goes wrong */
#define DISPLAY_TRANSFER_FLAGS \
	(GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | \
	GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGB8) | \
	GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO))

/* ---------------------------------------------------------------------------
 *  Small math library (plain floats, no dependencies)
 * ------------------------------------------------------------------------- */
typedef struct { float x, y, z; } V3;
typedef struct { float m[4][4]; } M4;           /* row-major, column vectors */

static inline V3 v3(float x, float y, float z) { V3 r = { x, y, z }; return r; }
static inline V3 v3add(V3 a, V3 b)  { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 v3sub(V3 a, V3 b)  { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 v3mul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float v3dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 v3cross(V3 a, V3 b)
{
	return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float v3len(V3 a) { return sqrtf(v3dot(a, a)); }
static inline V3 v3norm(V3 a)
{
	float l = v3len(a);
	return (l > 1e-6f) ? v3mul(a, 1.0f / l) : v3(0, 0, 0);
}
static inline V3 v3clamp(V3 a, float maxLen)
{
	float l = v3len(a);
	return (l > maxLen && l > 1e-6f) ? v3mul(a, maxLen / l) : a;
}
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static M4 m4_mul(const M4 *a, const M4 *b)
{
	M4 r;
	for (int i = 0; i < 4; i++)
		for (int j = 0; j < 4; j++) {
			float s = 0.0f;
			for (int k = 0; k < 4; k++) s += a->m[i][k] * b->m[k][j];
			r.m[i][j] = s;
		}
	return r;
}

static M4 m4_identity(void)
{
	M4 r;
	memset(&r, 0, sizeof(r));
	for (int i = 0; i < 4; i++) r.m[i][i] = 1.0f;
	return r;
}

/* Model matrix from three basis vectors (already scaled) and a translation */
static M4 m4_basis(V3 ax, V3 ay, V3 az, V3 t)
{
	M4 r = m4_identity();
	r.m[0][0] = ax.x; r.m[1][0] = ax.y; r.m[2][0] = ax.z;
	r.m[0][1] = ay.x; r.m[1][1] = ay.y; r.m[2][1] = ay.z;
	r.m[0][2] = az.x; r.m[1][2] = az.y; r.m[2][2] = az.z;
	r.m[0][3] = t.x;  r.m[1][3] = t.y;  r.m[2][3] = t.z;
	return r;
}

static void m4_to_c3d(const M4 *in, C3D_Mtx *out)
{
	for (int i = 0; i < 4; i++) {
		out->r[i].x = in->m[i][0];
		out->r[i].y = in->m[i][1];
		out->r[i].z = in->m[i][2];
		out->r[i].w = in->m[i][3];
	}
}

static M4 m4_from_c3d(const C3D_Mtx *in)
{
	M4 r;
	for (int i = 0; i < 4; i++) {
		r.m[i][0] = in->r[i].x;
		r.m[i][1] = in->r[i].y;
		r.m[i][2] = in->r[i].z;
		r.m[i][3] = in->r[i].w;
	}
	return r;
}

/* Camera: yaw 0 looks toward -Z, positive yaw turns left, positive pitch looks up */
static M4 make_view(V3 eye, float yaw, float pitch)
{
	float cy = cosf(yaw), sy = sinf(yaw), cp = cosf(pitch), sp = sinf(pitch);
	V3 f = v3(-sy * cp, sp, -cy * cp);
	V3 r = v3(cy, 0.0f, -sy);
	V3 u = v3cross(r, f);
	M4 m = m4_identity();
	m.m[0][0] = r.x;  m.m[0][1] = r.y;  m.m[0][2] = r.z;  m.m[0][3] = -v3dot(r, eye);
	m.m[1][0] = u.x;  m.m[1][1] = u.y;  m.m[1][2] = u.z;  m.m[1][3] = -v3dot(u, eye);
	m.m[2][0] = -f.x; m.m[2][1] = -f.y; m.m[2][2] = -f.z; m.m[2][3] = v3dot(f, eye);
	return m;
}

/* Rotate a vector from the player's yaw-only frame (x right, y up, z forward)
 * into world axes. Hands and shoulders live in this frame. */
static V3 yaw_rot(V3 l, float yaw)
{
	float c = cosf(yaw), s = sinf(yaw);
	return v3(l.x * c - l.z * s, l.y, -l.x * s - l.z * c);
}

/* ---------------------------------------------------------------------------
 *  Settings (edited from the bottom-screen GUI, saved to the SD card)
 * ------------------------------------------------------------------------- */
enum { SCHEME_DUAL, SCHEME_PADTOUCH, SCHEME_ALTTOUCH, NUM_SCHEMES };
enum { DPAD_SMOOTH, DPAD_SNAP45, DPAD_SNAP90 };
enum { FOV_NORMAL, FOV_WIDE, FOV_DYNAMIC };

typedef struct {
	int armSpeed;    /* 0..6  -> 0.50x .. 2.00x (0.25 steps) */
	int armReach;    /* 0..6  -> 0.8x .. 1.4x   (0.1 steps)  */
	int csBoost;     /* 0..6  -> 1.00x .. 2.50x (0.25 steps) */
	int deadzone;    /* 0..5  -> 0.05 .. 0.30   (0.05 steps) */
	int gyro;        /* 0..8  -> 0.0x (OFF) .. 2.0x          */
	int scheme;      /* SCHEME_*                              */
	int autoReset;   /* 0 MANUAL, 1 AUTO-RESET                */
	int stickSwap;   /* 0 NORMAL, 1 SWAPPED                   */
	int dpadMode;    /* DPAD_*                                */
	int fovMode;     /* FOV_*                                 */
	int furSkin;     /* 0..5                                  */
} Settings;

static Settings g_set = { 2, 2, 3, 1, 4, SCHEME_DUAL, 0, 0, DPAD_SMOOTH, FOV_NORMAL, 0 };
static bool g_saveDirty = false;
static int  g_saveDelay = 0;
static char g_saveStatus[32] = "SAVE: --";

static float st_armSpeed(void)  { return 0.50f + 0.25f * (float)g_set.armSpeed; }
static float st_reach(void)     { return 0.80f + 0.10f * (float)g_set.armReach; }
static float st_csBoost(void)   { return 1.00f + 0.25f * (float)g_set.csBoost; }
static float st_deadzone(void)  { return 0.05f + 0.05f * (float)g_set.deadzone; }
static float st_gyro(void)      { return 0.25f * (float)g_set.gyro; }

static void mark_dirty(void) { g_saveDirty = true; g_saveDelay = 24; }

#define SAVE_MAGIC   0x33445447u      /* "GTD3" */
#define SAVE_VERSION 2u
#define SAVE_FIELDS  11
typedef struct { u32 magic, version; u32 v[SAVE_FIELDS]; u32 check; } SaveFile;

static const int k_setMax[SAVE_FIELDS] = { 6, 6, 6, 5, 8, 2, 1, 1, 2, 2, 5 };

static int *setting_slot(int i)
{
	switch (i) {
	case 0: return &g_set.armSpeed;  case 1: return &g_set.armReach;
	case 2: return &g_set.csBoost;   case 3: return &g_set.deadzone;
	case 4: return &g_set.gyro;      case 5: return &g_set.scheme;
	case 6: return &g_set.autoReset; case 7: return &g_set.stickSwap;
	case 8: return &g_set.dpadMode;  case 9: return &g_set.fovMode;
	default: return &g_set.furSkin;
	}
}

static u32 save_check(const SaveFile *s)
{
	const u32 *p = (const u32 *)s;
	u32 c = 0x9E3779B9u;
	for (size_t i = 0; i < sizeof(SaveFile) / 4 - 1; i++) c = (c * 31u) ^ p[i];
	return c;
}

static void save_game(void)
{
	SaveFile s;
	memset(&s, 0, sizeof(s));
	s.magic = SAVE_MAGIC;
	s.version = SAVE_VERSION;
	for (int i = 0; i < SAVE_FIELDS; i++) s.v[i] = (u32)*setting_slot(i);
	s.check = save_check(&s);
	FILE *f = fopen(SAVE_PATH, "wb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: NO SD CARD"); return; }
	size_t n = fwrite(&s, sizeof(s), 1, f);
	fclose(f);
	snprintf(g_saveStatus, sizeof(g_saveStatus), n == 1 ? "SAVE: OK" : "SAVE: WRITE FAILED");
	g_saveDirty = false;
}

static void load_game(void)
{
	FILE *f = fopen(SAVE_PATH, "rb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: NEW FILE"); return; }
	SaveFile s;
	size_t n = fread(&s, sizeof(s), 1, f);
	fclose(f);
	if (n != 1 || s.magic != SAVE_MAGIC || s.version != SAVE_VERSION || s.check != save_check(&s)) {
		snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: BAD FILE (IGNORED)");
		return;
	}
	for (int i = 0; i < SAVE_FIELDS; i++)
		if (s.v[i] <= (u32)k_setMax[i]) *setting_slot(i) = (int)s.v[i];
	snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: LOADED");
}

/* ---------------------------------------------------------------------------
 *  Procedural textures (8x8 Morton-swizzled RGBA8)
 * ------------------------------------------------------------------------- */
enum {
	T_CARPET, T_WALL, T_CEIL, T_WHITE, T_SHADOW,
	T_FUR0,                      /* 6 hand-fur skins   */
	NUM_TEX = T_FUR0 + 6
};

static C3D_Tex g_tex[NUM_TEX];
static u32 g_lin[64 * 64];     /* linear texel scratch (row 0 = V 0)    */
static u32 g_swz[64 * 64];     /* swizzled (8x8 tiles, Morton) scratch  */
static u32 g_rng = 0x1234567u;

static u32 rnd(void) { g_rng = g_rng * 1664525u + 1013904223u; return g_rng >> 8; }
static int noise_i(int amp) { return (int)(rnd() % (u32)(2 * amp + 1)) - amp; }

/* GPU_RGBA8 texel = 0xRRGGBBAA */
static u32 rgba_a(int r, int g, int b, int a)
{
	r = clampi(r, 0, 255); g = clampi(g, 0, 255); b = clampi(b, 0, 255); a = clampi(a, 0, 255);
	return ((u32)r << 24) | ((u32)g << 16) | ((u32)b << 8) | (u32)a;
}
static u32 rgba(int r, int g, int b) { return rgba_a(r, g, b, 255); }

static void gen_carpet(void)         /* 64x64: damp yellow-brown carpet */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int n = noise_i(9);
			int r = 146 + n, g = 124 + n, b = 62 + n / 2;
			if (((x / 16) + (y / 16)) & 1) { r -= 7; g -= 7; b -= 4; }
			if ((rnd() % 17u) == 0) { r -= 24; g -= 24; b -= 14; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_wallpaper(void)      /* 64x64: yellow striped backrooms wallpaper */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int stripe = (x / 8) & 1;
			int r = stripe ? 216 : 204, g = stripe ? 194 : 183, b = stripe ? 94 : 84;
			int n = noise_i(5);
			if ((x % 8) == 0) { r -= 26; g -= 26; b -= 18; }
			if (((x * 7 + y * 13) % 97) < 2) { r -= 30; g -= 30; b -= 24; }   /* stains */
			g_lin[y * 64 + x] = rgba(r + n, g + n, b + n);
		}
}

static void gen_ceiling(void)        /* 64x64: ceiling tiles, every other tile has a light panel */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int tx = x % 32, ty = y % 32, n = noise_i(3);
			int r = 226 + n, g = 224 + n, b = 208 + n;
			if (tx < 1 || ty < 1) { r = 150; g = 148; b = 136; }
			else if ((((x / 32) + (y / 32)) & 1) == 0 && tx >= 6 && tx < 26 && ty >= 8 && ty < 24) { r = 255; g = 255; b = 246; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_white(void)          /* 8x8 plain white (used for tint overlays) */
{
	for (int i = 0; i < 64; i++) g_lin[i] = rgba(255, 255, 255);
}

static void gen_shadow(void)         /* 32x32: soft black blob, alpha falls off */
{
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			float dx = ((float)x + 0.5f - 16.0f) / 16.0f, dy = ((float)y + 0.5f - 16.0f) / 16.0f;
			float d = sqrtf(dx * dx + dy * dy);
			float a = clampf(1.0f - d, 0.0f, 1.0f);
			a = a * (2.0f - a);                          /* smooth-ish falloff */
			g_lin[y * 32 + x] = rgba_a(0, 0, 0, (int)(a * 200.0f));
		}
}

static const char *k_furNames[6] = { "Monke Brown", "Lava Orange", "Ice Blue", "Gold", "Neon Green", "Ghost White" };
static const int k_furColors[6][3] = {
	{ 122, 78, 44 }, { 235, 92, 24 }, { 120, 200, 240 }, { 232, 184, 48 }, { 60, 235, 80 }, { 236, 240, 246 }
};

static void gen_fur(int skin)        /* 32x32: fur strands in the chosen colour */
{
	const int *c = k_furColors[skin];
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int d = noise_i(9);
			if (((x * 2 + y * 3) % 9) < 2) d -= 38;
			if (((x + y * 5) % 13) == 0)   d += 30;
			if (y < 3) d -= 28;      /* darker cuff line along one edge */
			g_lin[y * 32 + x] = rgba(c[0] + d, c[1] + d, c[2] + d);
		}
}

/* Morton (Z-order) index inside one 8x8 tile */
static u32 morton8(u32 x, u32 y)
{
	return (x & 1u) | ((y & 1u) << 1) | ((x & 2u) << 1) |
	       ((y & 2u) << 2) | ((x & 4u) << 2) | ((y & 4u) << 3);
}

/* linear (row-major) RGBA8 -> PICA200 tiled layout */
static void swizzle_rgba8(u32 *dst, const u32 *src, int w, int h)
{
	int tilesX = w / 8, tilesY = h / 8;
	for (int ty = 0; ty < tilesY; ty++)
		for (int tx = 0; tx < tilesX; tx++) {
			u32 *tile = dst + (u32)(ty * tilesX + tx) * 64u;
			for (int y = 0; y < 8; y++)
				for (int x = 0; x < 8; x++)
					tile[morton8((u32)x, (u32)y)] = src[(ty * 8 + y) * w + (tx * 8 + x)];
		}
}

static bool upload_texture(int idx, int w, int h, bool smooth)
{
	swizzle_rgba8(g_swz, g_lin, w, h);
	C3D_Tex *t = &g_tex[idx];
	if (!C3D_TexInit(t, (u16)w, (u16)h, GPU_RGBA8)) return false;
	C3D_TexUpload(t, g_swz);
	if (smooth) {
		C3D_TexSetFilter(t, GPU_LINEAR, GPU_LINEAR);
		C3D_TexSetWrap(t, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);
	} else {
		C3D_TexSetFilter(t, GPU_NEAREST, GPU_LINEAR);
		C3D_TexSetWrap(t, GPU_REPEAT, GPU_REPEAT);
	}
	return true;
}

static bool build_textures(void)
{
	bool ok = true;
	gen_carpet();                                              ok &= upload_texture(T_CARPET, 64, 64, false);
	gen_wallpaper();                                           ok &= upload_texture(T_WALL, 64, 64, false);
	gen_ceiling();                                             ok &= upload_texture(T_CEIL, 64, 64, false);
	gen_white();                                               ok &= upload_texture(T_WHITE, 8, 8, false);
	gen_shadow();                                              ok &= upload_texture(T_SHADOW, 32, 32, true);
	for (int i = 0; i < 6; i++) { gen_fur(i);                  ok &= upload_texture(T_FUR0 + i, 32, 32, false); }
	return ok;
}

/* ---------------------------------------------------------------------------
 *  Level: solid boxes (optionally tilted about the X axis -> the ramp)
 * ------------------------------------------------------------------------- */
typedef struct {
	V3    c;          /* centre                                   */
	V3    h;          /* half extents (local)                     */
	float cs, sn;     /* cos / sin of the X-axis tilt             */
	int   tex;
	float tile;       /* metres per texture repeat                */
	float br;         /* bounding-sphere radius (quick reject)    */
} Solid;

#define MAX_SOLIDS 96
static Solid g_solids[MAX_SOLIDS];
static int   g_nSolids;

static void add_solid(int tex, float cx, float cy, float cz,
                      float hx, float hy, float hz, float angle, float tile)
{
	if (g_nSolids >= MAX_SOLIDS) return;
	Solid *s = &g_solids[g_nSolids++];
	s->c = v3(cx, cy, cz);
	s->h = v3(hx, hy, hz);
	s->cs = cosf(angle);
	s->sn = sinf(angle);
	s->tex = tex;
	s->tile = tile;
	s->br = sqrtf(hx * hx + hy * hy + hz * hz);
}

/* ---- the backrooms maze: 12 x 12 cells of 3 m ('#' wall, '.' open, 'p' pillar) ---- */
#define MAP_W   12
#define MAP_H   12
#define NCELL   (MAP_W * MAP_H)
#define CELL    3.0f
#define CEIL_H  3.2f
static const char *k_map[MAP_H] = {
	"############",
	"#....#.....#",
	"#.##.#.###.#",
	"#.#..p..#..#",
	"#.#.###.#.##",
	"#...#...#..#",
	"###.#.###.##",
	"#.....#....#",
	"#.###.#.##.#",
	"#.#p..p..#.#",
	"#...##...#.#",
	"############"
};

static bool cell_open(int cx, int cz)
{
	if (cx < 0 || cz < 0 || cx >= MAP_W || cz >= MAP_H) return false;
	return k_map[cz][cx] != '#';
}

static V3 cell_center(int c)
{
	int cx = c % MAP_W, cz = c / MAP_W;
	return v3(((float)cx - (float)MAP_W * 0.5f + 0.5f) * CELL, 0.0f, ((float)cz - (float)MAP_H * 0.5f + 0.5f) * CELL);
}

static int pos_cell(V3 p)
{
	int cx = (int)floorf(p.x / CELL + (float)MAP_W * 0.5f);
	int cz = (int)floorf(p.z / CELL + (float)MAP_H * 0.5f);
	cx = clampi(cx, 0, MAP_W - 1); cz = clampi(cz, 0, MAP_H - 1);
	return cz * MAP_W + cx;
}

static void build_level(void)
{
	g_nSolids = 0;
	float W = (float)MAP_W * CELL, Hh = (float)MAP_H * CELL;
	add_solid(T_CARPET, 0.0f, -0.5f, 0.0f, W * 0.5f + 1.0f, 0.5f, Hh * 0.5f + 1.0f, 0.0f, 2.0f);                    /* floor   */
	add_solid(T_CEIL, 0.0f, CEIL_H + 0.5f, 0.0f, W * 0.5f + 1.0f, 0.5f, Hh * 0.5f + 1.0f, 0.0f, 2.0f);              /* ceiling */
	for (int cz = 0; cz < MAP_H; cz++) {                       /* walls: merge runs of '#' along X */
		int cx = 0;
		while (cx < MAP_W) {
			if (k_map[cz][cx] != '#') { cx++; continue; }
			int run = 1;
			while (cx + run < MAP_W && k_map[cz][cx + run] == '#') run++;
			V3 c0 = cell_center(cz * MAP_W + cx);
			add_solid(T_WALL, c0.x + (float)(run - 1) * CELL * 0.5f, CEIL_H * 0.5f, c0.z,
			          (float)run * CELL * 0.5f, CEIL_H * 0.5f, CELL * 0.5f, 0.0f, 2.0f);
			cx += run;
		}
	}
	for (int cz = 0; cz < MAP_H; cz++)                         /* pillars */
		for (int cx = 0; cx < MAP_W; cx++)
			if (k_map[cz][cx] == 'p') {
				V3 c = cell_center(cz * MAP_W + cx);
				add_solid(T_WALL, c.x + 0.9f, CEIL_H * 0.5f, c.z + 0.9f, 0.35f, CEIL_H * 0.5f, 0.35f, 0.0f, 1.5f);
			}
}

/* local -> world rotation about X (and its inverse), used by solids */
static inline V3 rotx(V3 p, float cs, float sn) { return v3(p.x, p.y * cs - p.z * sn, p.y * sn + p.z * cs); }
static inline V3 rotx_inv(V3 p, float cs, float sn) { return v3(p.x, p.y * cs + p.z * sn, -p.y * sn + p.z * cs); }

/* Sphere vs (possibly tilted) box. Returns true on overlap with the outward
 * push direction n and penetration depth pen. */
static bool sphere_vs_solid(const Solid *s, V3 p, float r, V3 *outN, float *outPen)
{
	V3 dc = v3sub(p, s->c);
	float rr = s->br + r;
	if (v3dot(dc, dc) > rr * rr) return false;           /* quick reject */
	V3 q = rotx_inv(dc, s->cs, s->sn);
	V3 cl = v3(clampf(q.x, -s->h.x, s->h.x), clampf(q.y, -s->h.y, s->h.y), clampf(q.z, -s->h.z, s->h.z));
	V3 d = v3sub(q, cl);
	float d2 = v3dot(d, d);
	V3 nl;
	float pen;
	if (d2 > r * r) return false;
	if (d2 > 1e-10f) {
		float dist = sqrtf(d2);
		nl = v3mul(d, 1.0f / dist);
		pen = r - dist;
	} else {                                   /* centre inside the box */
		float px = s->h.x - fabsf(q.x), py = s->h.y - fabsf(q.y), pz = s->h.z - fabsf(q.z);
		if (px <= py && px <= pz)  { nl = v3(signf(q.x), 0, 0); pen = px + r; }
		else if (py <= pz)         { nl = v3(0, signf(q.y), 0); pen = py + r; }
		else                       { nl = v3(0, 0, signf(q.z)); pen = pz + r; }
	}
	*outN = rotx(nl, s->cs, s->sn);
	*outPen = pen;
	return true;
}

/* Push a sphere out of all solids. Returns true if it touched anything. */
static bool resolve_sphere(V3 *p, float r, V3 *nOut)
{
	bool hit = false;
	float bestPen = 0.0f;
	V3 bestN = v3(0, 1, 0);
	for (int it = 0; it < 4; it++) {
		bool any = false;
		for (int i = 0; i < g_nSolids; i++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[i], *p, r, &n, &pen)) {
				*p = v3add(*p, v3mul(n, pen));
				any = hit = true;
				if (pen > bestPen) { bestPen = pen; bestN = n; }
			}
		}
		if (!any) break;
	}
	if (hit && nOut) *nOut = bestN;
	return hit;
}

/* Highest top surface directly below p (used for drop shadows). */
static bool ground_below(V3 p, float *outY, V3 *outN)
{
	bool found = false;
	float bestY = -1e9f;
	V3 bestN = v3(0, 1, 0);
	for (int i = 0; i < g_nSolids; i++) {
		const Solid *s = &g_solids[i];
		if (s->cs < 0.3f) continue;
		V3 q0 = rotx_inv(v3sub(p, s->c), s->cs, s->sn);
		float t = (q0.y - s->h.y) / s->cs;            /* distance down to the top plane */
		if (t < -0.05f) continue;                      /* plane is above us */
		float qz = q0.z + t * s->sn;
		if (fabsf(q0.x) > s->h.x || fabsf(qz) > s->h.z) continue;
		float y = p.y - t;
		if (y > bestY) { bestY = y; bestN = rotx(v3(0, 1, 0), s->cs, s->sn); found = true; }
	}
	if (found) { *outY = bestY; *outN = bestN; }
	return found;
}

/* ---------------------------------------------------------------------------
 *  Geometry -> one vertex buffer in linear memory
 * ------------------------------------------------------------------------- */
typedef struct { float x, y, z, u, v, r, g, b, a; } Vertex;

#define MAX_VERTS 4096
static Vertex g_cpuVerts[MAX_VERTS];
static int    g_nVerts;
static Vertex *g_vbo;
static int    g_texStart[NUM_TEX], g_texCount[NUM_TEX];
static int    g_cubeStart, g_quadStart, g_ringStart, g_sphereStart, g_sphereCount;

static float shade_for_normal(V3 n)
{
	V3 l = v3norm(v3(0.35f, 0.85f, 0.40f));
	float d = v3dot(n, l);
	return 0.80f + 0.20f * (d > 0.0f ? d : 0.0f);      /* flat, office-style lighting */
}

static void push_quad(const Vertex q[4])
{
	static const int idx[6] = { 0, 1, 2, 0, 2, 3 };
	if (g_nVerts + 6 > MAX_VERTS) return;
	for (int i = 0; i < 6; i++) g_cpuVerts[g_nVerts++] = q[idx[i]];
}

/* One box. UVs follow world metres so patterns stay a constant size. */
static void emit_box(V3 c, V3 hv, float cs, float sn, float tile, bool worldUV)
{
	float h[3] = { hv.x, hv.y, hv.z };
	float cen[3] = { c.x, c.y, c.z };
	for (int a = 0; a < 3; a++) {
		for (int sg = -1; sg <= 1; sg += 2) {
			int t1 = (a + 1) % 3, t2 = (a + 2) % 3;
			float nl[3] = { 0, 0, 0 };
			nl[a] = (float)sg;
			float shade = shade_for_normal(rotx(v3(nl[0], nl[1], nl[2]), cs, sn));
			int ua, va;
			if (a == 0) { ua = 2; va = 1; } else if (a == 1) { ua = 0; va = 2; } else { ua = 0; va = 1; }
			Vertex q[4];
			for (int k = 0; k < 4; k++) {
				float lc[3];
				float s1 = (k == 1 || k == 2) ? 1.0f : -1.0f;
				float s2 = (k >= 2) ? 1.0f : -1.0f;
				lc[a] = (float)sg * h[a]; lc[t1] = s1 * h[t1]; lc[t2] = s2 * h[t2];
				V3 w = v3add(c, rotx(v3(lc[0], lc[1], lc[2]), cs, sn));
				q[k].x = w.x; q[k].y = w.y; q[k].z = w.z;
				if (worldUV) {
					q[k].u = (lc[ua] + cen[ua]) / tile;
					q[k].v = (lc[va] + cen[va]) / tile;
				} else {
					q[k].u = (s1 > 0) ? 1.0f : 0.0f;
					q[k].v = (s2 > 0) ? 1.0f : 0.0f;
				}
				q[k].r = q[k].g = q[k].b = shade;
				q[k].a = 1.0f;
			}
			push_quad(q);
		}
	}
}

static Vertex mkv(float x, float y, float z, float u, float v, float a)
{
	Vertex r = { x, y, z, u, v, 1.0f, 1.0f, 1.0f, a };
	return r;
}

/* Unit sphere (diameter 1, centred): round hands and elbow joints */
static void emit_sphere(void)
{
	const int SEG = 12, RINGS = 8;
	for (int i = 0; i < RINGS; i++) {
		float t0 = PI_F * (float)i / (float)RINGS, t1 = PI_F * (float)(i + 1) / (float)RINGS;
		for (int j = 0; j < SEG; j++) {
			float p0 = 2.0f * PI_F * (float)j / (float)SEG, p1 = 2.0f * PI_F * (float)(j + 1) / (float)SEG;
			float th[4] = { t0, t0, t1, t1 }, ph[4] = { p0, p1, p1, p0 };
			Vertex q[4];
			for (int k = 0; k < 4; k++) {
				V3 n = v3(sinf(th[k]) * cosf(ph[k]), cosf(th[k]), sinf(th[k]) * sinf(ph[k]));
				float sh = shade_for_normal(n);
				q[k].x = 0.5f * n.x; q[k].y = 0.5f * n.y; q[k].z = 0.5f * n.z;
				q[k].u = 2.0f * ph[k] / (2.0f * PI_F);
				q[k].v = th[k] / PI_F;
				q[k].r = q[k].g = q[k].b = sh;
				q[k].a = 1.0f;
			}
			push_quad(q);
		}
	}
}

static bool build_geometry(void)
{
	g_nVerts = 0;
	for (int t = 0; t < NUM_TEX; t++) {
		g_texStart[t] = g_nVerts;
		for (int i = 0; i < g_nSolids; i++)
			if (g_solids[i].tex == t)
				emit_box(g_solids[i].c, g_solids[i].h, g_solids[i].cs, g_solids[i].sn, g_solids[i].tile, true);
		g_texCount[t] = g_nVerts - g_texStart[t];
	}
	/* unit cube (side 1, centred) used for the arm segments */
	g_cubeStart = g_nVerts;
	emit_box(v3(0, 0, 0), v3(0.5f, 0.5f, 0.5f), 1.0f, 0.0f, 1.0f, false);

	g_sphereStart = g_nVerts;
	emit_sphere();
	g_sphereCount = g_nVerts - g_sphereStart;

	/* unit quad lying in the XZ plane (drop shadows) */
	g_quadStart = g_nVerts;
	{
		Vertex q[4] = { mkv(-0.5f, 0, -0.5f, 0, 0, 1), mkv(0.5f, 0, -0.5f, 1, 0, 1),
		                mkv(0.5f, 0, 0.5f, 1, 1, 1),   mkv(-0.5f, 0, 0.5f, 0, 1, 1) };
		push_quad(q);
	}

	/* screen-edge ring for the vignette: alpha 1 at the outer edge, 0 inside */
	g_ringStart = g_nVerts;
	{
		const float ox = 1.02f, oy = 1.02f, ix = 0.86f, iy = 0.80f;
		float O[4][2] = { { -ox, -oy }, { ox, -oy }, { ox, oy }, { -ox, oy } };
		float I[4][2] = { { -ix, -iy }, { ix, -iy }, { ix, iy }, { -ix, iy } };
		for (int i = 0; i < 4; i++) {
			int j = (i + 1) & 3;
			Vertex q[4] = { mkv(O[i][0], O[i][1], 0, 0, 0, 1), mkv(O[j][0], O[j][1], 0, 1, 0, 1),
			                mkv(I[j][0], I[j][1], 0, 1, 1, 0), mkv(I[i][0], I[i][1], 0, 0, 1, 0) };
			push_quad(q);
		}
	}

	size_t bytes = sizeof(Vertex) * (size_t)g_nVerts;
	g_vbo = (Vertex *)linearAlloc(bytes);
	if (!g_vbo) return false;
	memcpy(g_vbo, g_cpuVerts, bytes);
	GSPGPU_FlushDataCache(g_vbo, (u32)bytes);
	return true;
}

/* ---------------------------------------------------------------------------
 *  Game state
 * ------------------------------------------------------------------------- */
typedef struct {
	V3    L;            /* arm "controller" position, relative to shoulder, yaw frame */
	V3    vrel;         /* arm velocity relative to the body, world axes              */
	V3    H;            /* real hand position (world), stopped by geometry             */
	V3    anchor;       /* world position locked while grabbing a surface              */
	V3    launch;       /* smoothed push/pull velocity, used for take-off              */
	V3    n;            /* last contact normal                                         */
	V3    Lv;           /* arm smoothing velocity (local)                              */
	V3    cmdHeld;      /* last accepted stick target (noise gate)                     */
	V3    perp;         /* smoothed elbow bend direction                               */
	V3    elbow;        /* elbow position (computed once per frame)                    */
	int   heldBot;      /* monster: bot being held by this hand (-1 none)              */
	float y;            /* vertical axis -1..1 from the shoulder triggers              */
	bool  contact;      /* hand overlaps a surface                                     */
	bool  wasContact;
	bool  pushing;      /* ... and is moving into / along it                           */
	bool  grabbed;      /* locked onto a surface with A                                */
	bool  engaged, wasEngaged;   /* pushing || grabbed                                 */
} Hand;

typedef struct {
	float sx[2], sz[2]; /* per hand: X (right +) and Z (forward +), -1..1 */
	int   ydir[2];      /* per hand: +1 raise, -1 lower, 0 neutral        */
	bool  grabA;        /* A held: both hands grab                         */
	bool  grabH[2];     /* L+ZL (left) / R+ZR (right) held: that hand grabs */
} GameInput;

static V3    g_pos, g_vel;
static float g_yaw, g_pitch;               /* radians */
static Hand  g_hand[2];
static M4    g_proj;

/* effects / messages */
static float g_time = 0.0f;
static float g_slap = 0.0f;                /* 1 -> 0, hard-slap vignette    */
static float g_hurt = 0.0f;                /* 1 -> 0, being torn apart      */
static float g_shake = 0.0f;               /* camera shake                  */
static float g_fovCur = 75.0f;
static char  g_msg[40] = "";
static int   g_msgTimer = 0;

static void set_msg(const char *s, int frames)
{
	snprintf(g_msg, sizeof(g_msg), "%s", s);
	g_msgTimer = frames;
}

static float reach_now(void) { return ARM_REACH * st_reach(); }

static V3 shoulder_pos(int h)
{
	V3 local = v3(h == 0 ? -SHOULDER_X : SHOULDER_X, SHOULDER_Y, 0.0f);
	return v3add(g_pos, yaw_rot(local, g_yaw));
}

/* ---------------------------------------------------------------------------
 *  Bots, monster rounds, torn-apart pieces
 * ------------------------------------------------------------------------- */
#define NUM_BOTS          5
#define BOT_WANDER_SPEED  2.0f
#define BOT_FLEE_SPEED    3.4f
#define BOT_MONSTER_SPEED 3.7f
#define FLEE_R            14.0f
#define MONSTER_GRAB_R    1.25f     /* monster reach: hand to victim centre   */
#define INJURE_T          0.35f     /* seconds held before they are hurt      */
#define RIP_T             0.85f     /* seconds held before they are ripped    */
#define INTERMISSION_T    6.0f
#define ROUND_T           75.0f
#define ROUND_END_T       4.0f
#define MAX_GIBS          40

typedef struct {
	V3    p, dir;                 /* floor position, facing (unit, horizontal) */
	int   goal;
	int   dist[NCELL];            /* BFS distance field toward its goal        */
	float think, walk, stun, stage;
	int   skin, held;             /* held = player hand index, or -1           */
	bool  alive, monster, injured;
} Bot;

typedef struct { V3 p, v; float r, life, ang, spin; int skin, shape; bool on; } Gib;

enum { PH_INTERMISSION, PH_RUNNING, PH_END };
static Bot   g_bot[NUM_BOTS];
static Gib   g_gib[MAX_GIBS];
static int   g_phase = PH_INTERMISSION, g_round = 0, g_monster = 0;    /* monster: 0 = you, 1..5 = bots */
static float g_phaseT = 0.0f, g_caughtT = 0.0f, g_deadT = 0.0f;
static bool  g_playerAlive = true, g_caught = false;
static int   g_catcher = -1, g_wins = 0, g_losses = 0, g_spawnCell = 0;

static float frand01(void) { return (float)(rand() & 0x7fff) / 32767.0f; }
static bool  ent_monster(int e) { return e == g_monster; }
static bool  ent_alive(int e)   { return e == 0 ? g_playerAlive : g_bot[e - 1].alive; }
static V3    ent_pos(int e)     { return e == 0 ? g_pos : g_bot[e - 1].p; }
static V3    ent_center(int e)  { return e == 0 ? g_pos : v3add(g_bot[e - 1].p, v3(0, 0.62f, 0)); }

static void bfs(int from, int *dist)
{
	static int q[NCELL];
	static const int dx[4] = { 1, -1, 0, 0 }, dz[4] = { 0, 0, 1, -1 };
	for (int i = 0; i < NCELL; i++) dist[i] = 9999;
	int qh = 0, qt = 0;
	dist[from] = 0; q[qt++] = from;
	while (qh < qt) {
		int c = q[qh++], cx = c % MAP_W, cz = c / MAP_W;
		for (int k = 0; k < 4; k++) {
			int nx = cx + dx[k], nz = cz + dz[k];
			if (!cell_open(nx, nz)) continue;
			int n = nz * MAP_W + nx;
			if (dist[n] > dist[c] + 1) { dist[n] = dist[c] + 1; q[qt++] = n; }
		}
	}
}

static int step_down(int from, const int *dist)
{
	static const int dx[4] = { 1, -1, 0, 0 }, dz[4] = { 0, 0, 1, -1 };
	int best = from, cx = from % MAP_W, cz = from / MAP_W;
	for (int k = 0; k < 4; k++) {
		int nx = cx + dx[k], nz = cz + dz[k];
		if (!cell_open(nx, nz)) continue;
		int n = nz * MAP_W + nx;
		if (dist[n] < dist[best]) best = n;
	}
	return best;
}

static int random_open_cell(void)
{
	for (int t = 0; t < 400; t++) {
		int c = rand() % NCELL;
		if (cell_open(c % MAP_W, c / MAP_W)) return c;
	}
	return pos_cell(v3(0, 0, 0));
}

/* is there open floor all along the straight line a -> b (no wall in between)? */
static bool los(V3 a, V3 b)
{
	V3 d = v3sub(b, a);
	d.y = 0.0f;
	int n = (int)(v3len(d) / 0.4f) + 1;
	for (int i = 0; i <= n; i++) {
		V3 p = v3add(a, v3mul(d, (float)i / (float)n));
		int cx = (int)floorf(p.x / CELL + (float)MAP_W * 0.5f), cz = (int)floorf(p.z / CELL + (float)MAP_H * 0.5f);
		if (!cell_open(cx, cz)) return false;
	}
	return true;
}

static void spawn_gib(V3 p, V3 v, float r, int skin, int shape)
{
	for (int i = 0; i < MAX_GIBS; i++) {
		Gib *g = &g_gib[i];
		if (g->on) continue;
		g->on = true; g->p = p; g->v = v; g->r = r; g->life = 9.0f;
		g->ang = frand01() * 6.28f; g->spin = (frand01() - 0.5f) * 12.0f;
		g->skin = skin; g->shape = shape;
		return;
	}
}

/* a cartoon "torn apart": the body falls into head / torso / arms / hands / chunks */
static void rip_apart(V3 c, V3 away, int skin)
{
	static const float oy[10] = { 0.45f, 0.10f, 0.15f, 0.15f, 0.0f, 0.0f, 0.2f, 0.0f, 0.3f, -0.1f };
	static const float rr[10] = { 0.17f, 0.27f, 0.10f, 0.10f, 0.11f, 0.11f, 0.07f, 0.07f, 0.07f, 0.07f };
	static const int   sh[10] = { 0, 0, 1, 1, 0, 0, 0, 0, 0, 0 };
	for (int i = 0; i < 10; i++) {
		V3 v = v3((frand01() - 0.5f) * 5.0f + away.x * 2.0f, 2.0f + frand01() * 4.0f, (frand01() - 0.5f) * 5.0f + away.z * 2.0f);
		spawn_gib(v3add(c, v3(0, oy[i], 0)), v, rr[i], skin, sh[i]);
	}
}

static void gibs_update(void)
{
	for (int i = 0; i < MAX_GIBS; i++) {
		Gib *g = &g_gib[i];
		if (!g->on) continue;
		g->life -= DT;
		if (g->life <= 0.0f) { g->on = false; continue; }
		g->v.y -= GRAVITY * DT;
		g->p = v3add(g->p, v3mul(g->v, DT));
		g->ang += g->spin * DT;
		for (int it = 0; it < 2; it++)
			for (int k = 0; k < g_nSolids; k++) {
				V3 n; float pen;
				if (!sphere_vs_solid(&g_solids[k], g->p, g->r, &n, &pen)) continue;
				g->p = v3add(g->p, v3mul(n, pen));
				float vn = v3dot(g->v, n);
				if (vn < 0.0f) g->v = v3sub(g->v, v3mul(n, 1.35f * vn));
				if (n.y > 0.6f) { g->v.x *= 0.96f; g->v.z *= 0.96f; g->spin *= 0.95f; }
			}
	}
}

static void rip_bot(int bi, V3 away)
{
	Bot *b = &g_bot[bi];
	if (!b->alive) return;
	rip_apart(v3add(b->p, v3(0, 0.62f, 0)), away, b->skin);
	b->alive = false;
	b->held = -1;
	g_shake = fmaxf(g_shake, 0.6f);
}

static int count_runners(void)
{
	int n = (g_monster != 0 && g_playerAlive) ? 1 : 0;
	for (int i = 0; i < NUM_BOTS; i++) if (g_bot[i].alive && !g_bot[i].monster) n++;
	return n;
}

static void place_player(int cell)
{
	V3 c = cell_center(cell);
	g_pos = v3(c.x, 0.6f, c.z);
	g_vel = v3(0, 0, 0);
	g_caught = false;
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		memset(hd, 0, sizeof(*hd));
		hd->n = v3(0, 1, 0);
		hd->heldBot = -1;
		hd->y = g_set.autoReset ? READY_Y : 0.0f;
		hd->H = shoulder_pos(h);
		hd->anchor = hd->H;
	}
	for (int i = 0; i < NUM_BOTS; i++) g_bot[i].held = -1;
}

static void reset_player(void)       /* B button */
{
	if (g_caught) return;
	place_player(g_spawnCell);
}

static void start_round(void)
{
	g_round++;
	g_monster = rand() % (NUM_BOTS + 1);
	memset(g_gib, 0, sizeof(g_gib));
	g_caught = false; g_catcher = -1; g_caughtT = 0.0f; g_deadT = 0.0f;
	g_hurt = 0.0f; g_playerAlive = true;

	int centerCell = pos_cell(v3(0, 0, 0));
	if (!cell_open(centerCell % MAP_W, centerCell / MAP_W)) centerCell = random_open_cell();
	static int dm[NCELL];
	bfs(centerCell, dm);

	int cellOf[NUM_BOTS + 1];
	for (int e = 0; e <= NUM_BOTS; e++) {
		int c = centerCell;
		if (e != g_monster) {
			for (int t = 0; t < 200; t++) {
				c = random_open_cell();
				bool clash = false;
				for (int k = 0; k < e; k++) if (cellOf[k] == c) clash = true;
				if (dm[c] >= 6 && !clash) break;
			}
		}
		cellOf[e] = c;
	}
	for (int i = 0; i < NUM_BOTS; i++) {
		Bot *b = &g_bot[i];
		memset(b, 0, sizeof(*b));
		b->p = cell_center(cellOf[i + 1]);
		b->dir = v3(0, 0, -1);
		b->alive = true;
		b->monster = (g_monster == i + 1);
		b->skin = (g_set.furSkin + 1 + i) % 6;
		b->held = -1;
		b->goal = cellOf[i + 1];
	}
	g_spawnCell = cellOf[0];
	place_player(g_spawnCell);
	g_phase = PH_INTERMISSION;
	g_phaseT = INTERMISSION_T;
}

static void end_round(bool monsterWon)
{
	g_phase = PH_END;
	g_phaseT = ROUND_END_T;
	bool youWin = (g_monster == 0) ? monsterWon : (g_playerAlive && !monsterWon);
	if (youWin) g_wins++; else g_losses++;
	set_msg(youWin ? "YOU WIN THE ROUND!" : "YOU LOSE THE ROUND", 240);
}

static void round_update(void)
{
	if (g_phase == PH_INTERMISSION) {
		g_phaseT -= DT;
		if (g_phaseT <= 0.0f) {
			g_phase = PH_RUNNING; g_phaseT = ROUND_T;
			set_msg(g_monster == 0 ? "GO! CATCH THEM ALL" : "GO! RUN!", 120);
		}
	} else if (g_phase == PH_RUNNING) {
		g_phaseT -= DT;
		if (count_runners() == 0) end_round(true);
		else if (g_phaseT <= 0.0f) end_round(false);
		else if (!g_playerAlive) {                     /* spectating: skip ahead */
			g_deadT += DT;
			if (g_deadT > 3.0f) end_round(true);
		}
	} else {
		g_phaseT -= DT;
		if (g_phaseT <= 0.0f) start_round();
	}
}

static void bot_pick_escape(Bot *b, int myCell)
{
	static int dm[NCELL], ds[NCELL];
	bfs(pos_cell(ent_pos(g_monster)), dm);
	bfs(myCell, ds);
	int best = myCell;
	float bs = -1e9f;
	for (int c = 0; c < NCELL; c++) {
		if (!cell_open(c % MAP_W, c / MAP_W) || dm[c] >= 9999 || ds[c] >= 9999) continue;
		float score = (float)dm[c] - 1.2f * (float)ds[c];
		if (dm[c] <= ds[c]) score -= 20.0f;
		if (score > bs) { bs = score; best = c; }
	}
	b->goal = best;
	bfs(best, b->dist);
}

static void bot_update(int bi)
{
	Bot *b = &g_bot[bi];
	if (!b->alive || b->held >= 0) return;
	const float dt = DT;
	b->think -= dt;
	if (b->stun > 0.0f) b->stun -= dt;
	bool running = (g_phase == PH_RUNNING);
	bool idle = (g_phase == PH_END) || (b->monster && !running) || b->stun > 0.0f;
	if (idle) return;

	int myCell = pos_cell(b->p);
	float speed = BOT_WANDER_SPEED;
	if (b->monster) {
		speed = BOT_MONSTER_SPEED;
		if (b->think <= 0.0f) {
			int best = -1;
			float bd = 1e9f;
			for (int e = 0; e <= NUM_BOTS; e++) {
				if (e == bi + 1 || !ent_alive(e) || ent_monster(e)) continue;
				V3 d = v3sub(ent_pos(e), b->p); d.y = 0.0f;
				float l = v3len(d);
				if (l < bd) { bd = l; best = e; }
			}
			bfs(best >= 0 ? pos_cell(ent_pos(best)) : myCell, b->dist);
			b->think = 0.30f;
		}
	} else {
		V3 md = v3sub(ent_pos(g_monster), b->p); md.y = 0.0f;
		bool threat = running && ent_alive(g_monster) && v3len(md) < FLEE_R;
		if (threat) {
			speed = BOT_FLEE_SPEED;
			if (b->think <= 0.0f) { bot_pick_escape(b, myCell); b->think = 0.5f; }
		} else if (b->think <= 0.0f || myCell == b->goal) {
			b->goal = random_open_cell();
			bfs(b->goal, b->dist);
			b->think = 4.0f + frand01() * 4.0f;
		}
	}
	int nx = step_down(myCell, b->dist);
	V3 target = cell_center(nx);
	V3 d = v3sub(target, b->p); d.y = 0.0f;
	float len = v3len(d);
	if (len > 0.02f) {
		V3 dir = v3mul(d, 1.0f / len);
		float step = fminf(speed * dt, len);
		b->p = v3add(b->p, v3mul(dir, step));
		V3 nd = v3add(v3mul(b->dir, 0.8f), v3mul(dir, 0.2f));
		b->dir = v3norm(nd);
		if (v3len(b->dir) < 0.5f) b->dir = dir;
		b->walk += speed * dt * 2.2f;
	}
}

static void bot_monster_catch(int bi)
{
	Bot *m = &g_bot[bi];
	if (!m->alive || !m->monster || g_phase != PH_RUNNING || m->stun > 0.0f || g_caught) return;
	V3 mc = v3add(m->p, v3(0, 0.62f, 0));
	for (int e = 0; e <= NUM_BOTS; e++) {
		if (e == bi + 1 || !ent_alive(e) || ent_monster(e)) continue;
		if (v3len(v3sub(ent_center(e), mc)) >= MONSTER_GRAB_R || !los(m->p, ent_pos(e))) continue;
		if (e == 0) { g_caught = true; g_catcher = bi; g_caughtT = 0.0f; m->stun = RIP_T + 0.6f; }
		else        { rip_bot(e - 1, m->dir); m->stun = 0.8f; }
		return;
	}
}

static void release_bot_from_hand(int h, bool drop)
{
	Hand *hd = &g_hand[h];
	if (hd->heldBot < 0) return;
	Bot *b = &g_bot[hd->heldBot];
	b->held = -1;
	if (drop && b->alive) { b->p = cell_center(pos_cell(b->p)); b->stun = 1.5f; b->stage = 0.0f; }
	hd->heldBot = -1;
}

/* Move a hand toward its target in small steps so it can never tunnel
 * through geometry.  Returns true if it touched something. */
static bool move_hand(V3 *H, V3 target, V3 *nOut)
{
	V3 delta = v3sub(target, *H);
	float len = v3len(delta);
	int steps = (int)ceilf(len / 0.05f);
	if (steps < 1) steps = 1;
	if (steps > 24) steps = 24;
	V3 stepv = v3mul(delta, 1.0f / (float)steps);
	bool contact = false;
	for (int i = 0; i < steps; i++) {
		*H = v3add(*H, stepv);
		V3 n;
		if (resolve_sphere(H, HAND_R, &n)) { contact = true; *nOut = n; }
	}
	{
		V3 n;
		if (resolve_sphere(H, HAND_R, &n)) { contact = true; *nOut = n; }
	}
	return contact;
}

static void body_collide(void)
{
	bool onSurface = false;
	for (int it = 0; it < 4; it++) {
		bool any = false;
		for (int i = 0; i < g_nSolids; i++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[i], g_pos, BODY_R, &n, &pen)) {
				g_pos = v3add(g_pos, v3mul(n, pen));
				float vn = v3dot(g_vel, n);
				if (vn < 0.0f) g_vel = v3sub(g_vel, v3mul(n, vn));
				if (n.y > 0.6f) onSurface = true;    /* standing / lying on something */
				any = true;
			}
		}
		if (!any) break;
	}
	if (onSurface) {                                 /* ground friction: once per frame */
		float f = clampf(1.0f - BODY_FLOOR_FRICTION * DT, 0.0f, 1.0f);
		g_vel.x *= f; g_vel.z *= f;
	}
}

/* One fixed 1/60 s simulation step. dyaw/dpitch = gyro/D-Pad look (radians). */
/* critically-damped smoothing (acceleration limited, no overshoot) */
static V3 smooth_damp(V3 cur, V3 target, V3 *vel, float smoothTime, float maxSpeed, float dt)
{
	float omega = 2.0f / smoothTime, x = omega * dt;
	float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
	V3 orig = target;
	V3 change = v3clamp(v3sub(cur, target), maxSpeed * smoothTime);
	target = v3sub(cur, change);
	V3 temp = v3mul(v3add(*vel, v3mul(change, omega)), dt);
	*vel = v3mul(v3sub(*vel, v3mul(temp, omega)), ex);
	V3 out = v3add(target, v3mul(v3add(change, temp), ex));
	if (v3dot(v3sub(orig, cur), v3sub(out, orig)) > 0.0f) { out = orig; *vel = v3(0, 0, 0); }
	return out;
}

/* Two-bone arm: where the elbow sits for a shoulder S and a hand H.  The bend
 * direction is smoothed so the elbow never flicks. */
static V3 arm_elbow(int h, V3 S, V3 H)
{
	float a = reach_now() * 0.5f;                     /* upper arm = forearm length */
	V3 d = v3sub(H, S);
	float dist = v3len(d);
	if (dist >= 1.998f * a) return v3mul(v3add(S, H), 0.5f);          /* fully straight */
	V3 fwd = yaw_rot(v3(0, 0, -1), g_yaw);
	V3 axis = (dist > 1e-4f) ? v3mul(d, 1.0f / dist) : fwd;
	float side = (h == 0) ? -1.0f : 1.0f;
	V3 out = yaw_rot(v3(side, 0, 0), g_yaw);
	V3 pole = v3add(v3add(v3mul(out, 0.55f), v3(0, -1.0f, 0)), yaw_rot(v3(0, 0, -0.35f), g_yaw));
	float k = clampf(dist / 0.12f, 0.0f, 1.0f);
	V3 planeAxis = v3norm(v3add(v3mul(axis, k), v3mul(fwd, 1.0f - k)));
	V3 perp = v3sub(pole, v3mul(planeAxis, v3dot(pole, planeAxis)));
	perp = v3sub(perp, v3mul(axis, v3dot(perp, axis)));
	if (v3len(perp) < 0.05f) perp = v3sub(out, v3mul(axis, v3dot(out, axis)));
	perp = v3norm(perp);
	Hand *hd = &g_hand[h];
	if (v3dot(hd->perp, hd->perp) < 0.25f) {
		hd->perp = perp;
	} else {
		V3 pm = v3add(v3mul(hd->perp, 0.7f), v3mul(perp, 0.3f));
		pm = v3sub(pm, v3mul(axis, v3dot(pm, axis)));
		if (v3len(pm) > 0.05f) perp = v3norm(pm);
		hd->perp = perp;
	}
	float half = 0.5f * dist;
	float hgt = sqrtf(fmaxf(a * a - half * half, 0.0f));
	return v3add(v3add(S, v3mul(axis, half)), v3mul(perp, hgt));
}

/* One fixed 1/60 s simulation step. dyaw/dpitch = gyro/D-Pad look (radians). */
static void update_game(const GameInput *in, float dyaw, float dpitch)
{
	const float dt = DT;
	const float reach = reach_now();
	const float vmax = HAND_MAX_SPEED * st_armSpeed();
	const float yrate = Y_RATE * st_armSpeed();

	g_time += dt;
	g_yaw += dyaw;
	if (g_yaw > PI_F) g_yaw -= 2.0f * PI_F; else if (g_yaw < -PI_F) g_yaw += 2.0f * PI_F;
	g_pitch = clampf(g_pitch + dpitch, -1.50f, 1.50f);

	/* 1) Arms: the stick/touch position is a TARGET inside the reach sphere.  Tiny
	 *    changes are ignored and the arm glides to the target (smoothed). */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!in->grabH[h]) {
			if (g_set.autoReset) {
				float yt = (in->ydir[h] != 0) ? (float)in->ydir[h] : READY_Y;
				hd->y += clampf(yt - hd->y, -yrate * dt, yrate * dt);
			} else {
				hd->y = clampf(hd->y + (float)in->ydir[h] * yrate * dt, -1.0f, 1.0f);
			}
		}
		V3 cmd = v3clamp(v3(in->sx[h] * reach, hd->y * reach, in->sz[h] * reach), reach);
		if (v3len(v3sub(cmd, hd->cmdHeld)) < ARM_GATE * reach) cmd = hd->cmdHeld; else hd->cmdHeld = cmd;
		V3 newL = smooth_damp(hd->L, cmd, &hd->Lv, ARM_SMOOTH_T, vmax, dt);
		hd->vrel = yaw_rot(v3mul(v3sub(newL, hd->L), 1.0f / dt), g_yaw);   /* velocity relative to the body */
		hd->L = newL;
	}

	/* 2) Hands move to where the arms want them but cannot enter solid geometry.
	 *    A hand that is gripping a surface stays locked on its anchor. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		hd->wasContact = hd->contact;
		if (hd->grabbed) {
			hd->H = hd->anchor;
			hd->contact = true;
		} else {
			V3 target = v3add(shoulder_pos(h), yaw_rot(hd->L, g_yaw));
			V3 n = hd->n;
			hd->contact = move_hand(&hd->H, target, &n);
			hd->n = n;
			if (hd->contact && !hd->wasContact) {        /* hard-slap vignette */
				float vin = -v3dot(hd->vrel, n);
				if (vin > 3.5f) g_slap = fmaxf(g_slap, clampf(0.25f + (vin - 3.5f) / 9.0f, 0.25f, 1.0f));
			}
		}
	}

	/* 3) Grabbing.  Monster: grab a runner that is within reach of the hand and keep
	 *    holding to hurt, then rip them apart.  Everyone: hang on a touched surface. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		bool wants = in->grabA || in->grabH[h];
		if (hd->heldBot >= 0) {
			Bot *b = &g_bot[hd->heldBot];
			if (!b->alive) { hd->heldBot = -1; }
			else if (!wants) { release_bot_from_hand(h, true); }
			else {
				V3 target = v3sub(hd->H, v3(0, 0.62f, 0));
				b->p = v3add(b->p, v3mul(v3sub(target, b->p), 0.5f));
				b->stage += dt;
				g_shake = fmaxf(g_shake, 0.12f);
				if (!b->injured && b->stage >= INJURE_T) {
					b->injured = true;
					spawn_gib(v3add(b->p, v3(0, 0.7f, 0)), v3(frand01() * 3.0f - 1.5f, 3.0f, frand01() * 3.0f - 1.5f), 0.10f, b->skin, 1);
					g_shake = fmaxf(g_shake, 0.4f);
				}
				if (b->stage >= RIP_T) {
					V3 away = v3norm(v3sub(hd->H, shoulder_pos(h)));
					rip_bot((int)(b - g_bot), away);
					hd->heldBot = -1;
				}
			}
		} else if (g_monster == 0 && g_playerAlive && g_phase == PH_RUNNING && wants) {
			int best = -1;
			float bd = MONSTER_GRAB_R;
			for (int i = 0; i < NUM_BOTS; i++) {
				Bot *b = &g_bot[i];
				if (!b->alive || b->monster || b->held >= 0) continue;
				V3 c = v3add(b->p, v3(0, 0.62f, 0));
				float dd = v3len(v3sub(c, hd->H));
				if (dd < bd && los(hd->H, b->p)) { bd = dd; best = i; }
			}
			if (best >= 0) { g_bot[best].held = h; g_bot[best].stage = 0.0f; hd->heldBot = best; }
		}
		if (!wants || hd->heldBot >= 0) hd->grabbed = false;
		else if (!hd->grabbed && hd->contact) { hd->grabbed = true; hd->anchor = hd->H; }
	}

	/* 4) Which hands are acting on the body */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		hd->pushing = hd->contact && !hd->grabbed && (v3dot(hd->vrel, hd->n) <= PUSH_TOLERANCE);
		hd->wasEngaged = hd->engaged;
		hd->engaged = hd->pushing || hd->grabbed;
	}

	/* 5) Body velocity.  Gravity always acts.  A hand hanging from a surface, pushing
	 *    on a floor-like surface, or pinched between two walls replaces the velocity with
	 *    the exact inverse of its own velocity.  One wall contact is a little sticky: it
	 *    drags you, barely pushes you away, and you slide down it slowly. */
	V3 v = g_vel;
	v.y -= GRAVITY * dt;
	int nEng = 0, nPush = 0;
	bool support = false;
	V3 acc = v3(0, 0, 0), nrm[2];
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!hd->engaged) continue;
		V3 inv = v3mul(hd->vrel, -1.0f);
		acc = v3add(acc, inv);
		nEng++;
		V3 linv = inv;                                   /* take-off speed: walls give little push-off */
		if (!hd->grabbed && hd->n.y < SUPPORT_NY)
			linv = v3sub(inv, v3mul(hd->n, v3dot(inv, hd->n) * (1.0f - WALL_BOUNCE)));
		hd->launch = v3add(v3mul(hd->launch, LAUNCH_SMOOTH), v3mul(linv, 1.0f - LAUNCH_SMOOTH));
		if (hd->grabbed) {
			support = true;
		} else {
			if (hd->n.y >= SUPPORT_NY) support = true;
			nrm[nPush++] = hd->n;
		}
	}
	if (!support && nPush == 2 && v3dot(nrm[0], nrm[1]) < -0.5f) support = true;   /* pinch */
	if (nEng > 0) {
		if (support) {
			v = v3mul(acc, 1.0f / (float)nEng);
		} else {
			for (int h = 0; h < 2; h++) {
				Hand *hd = &g_hand[h];
				if (!hd->engaged) continue;
				V3 inv = v3mul(hd->vrel, -1.0f), n = hd->n;
				float vnI = v3dot(inv, n), vnF = v3dot(v, n);
				v = v3add(v, v3mul(n, (vnI * WALL_BOUNCE - vnF) * WALL_DRAG));      /* soft push-off, no drifting away */
				V3 vt = v3sub(v, v3mul(n, v3dot(v, n)));
				V3 it = v3sub(inv, v3mul(n, v3dot(inv, n)));
				v = v3add(v, v3mul(v3sub(it, vt), WALL_DRAG));                      /* drag along it */
			}
		}
	} else {
		V3 best = v3(0, 0, 0);
		bool released = false;
		for (int h = 0; h < 2; h++) {
			Hand *hd = &g_hand[h];
			if (hd->wasEngaged && !hd->engaged) {        /* let go: keep the speed it gave us */
				if (!released || v3len(hd->launch) > v3len(best)) best = hd->launch;
				released = true;
			}
		}
		if (released) {
			if (v3len(best) > v3len(v)) v = best;
		} else if (g_hand[0].contact || g_hand[1].contact) {   /* planted hand dragging: friction */
			float f = clampf(1.0f - PLANTED_FRICTION * dt, 0.0f, 1.0f);
			v.x *= f; v.z *= f;
		}
	}
	for (int h = 0; h < 2; h++)
		if (!g_hand[h].engaged) g_hand[h].launch = v3(0, 0, 0);
	g_vel = v3clamp(v, MAX_BODY_SPEED);

	/* 6) Integrate the body, keep it within arm's length of anchored hands,
	 *    then keep it out of solid objects */
	g_pos = v3add(g_pos, v3mul(g_vel, dt));
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!hd->grabbed) continue;
		V3 d = v3sub(hd->anchor, shoulder_pos(h));
		float dist = v3len(d), maxD = reach * 1.03f;
		if (dist > maxD) g_pos = v3add(g_pos, v3mul(d, 1.0f - maxD / dist));
	}
	body_collide();

	/* 7) Caught by the monster: held in its grip, then torn apart */
	if (g_caught) {
		Bot *m = &g_bot[g_catcher];
		V3 hold = v3add(m->p, v3add(v3mul(m->dir, 0.9f), v3(0, 1.0f, 0)));
		g_pos = v3add(g_pos, v3mul(v3sub(hold, g_pos), 0.25f));
		g_vel = v3(0, 0, 0);
		g_caughtT += dt;
		g_hurt = clampf(g_caughtT / RIP_T, 0.0f, 1.0f);
		g_shake = fmaxf(g_shake, 0.5f * g_hurt);
		if (g_caughtT >= RIP_T) {
			rip_apart(g_pos, m->dir, g_set.furSkin);
			g_playerAlive = false;
			g_caught = false;
			g_hurt = 1.0f;
			g_shake = 0.8f;
			m->stun = 1.0f;
			for (int h = 0; h < 2; h++) { g_hand[h].grabbed = false; release_bot_from_hand(h, true); }
			set_msg("YOU WERE TORN APART!", 240);
		}
	}

	/* 8) World: elbows, bots, gibs, round flow, effects */
	for (int h = 0; h < 2; h++) g_hand[h].elbow = arm_elbow(h, shoulder_pos(h), g_hand[h].H);
	for (int i = 0; i < NUM_BOTS; i++) { bot_update(i); bot_monster_catch(i); }
	gibs_update();
	round_update();
	g_slap = fmaxf(0.0f, g_slap - 3.0f * dt);
	if (!g_caught) g_hurt = fmaxf(0.0f, g_hurt - 0.45f * dt);
	g_shake = fmaxf(0.0f, g_shake - 2.5f * dt);
	if (g_msgTimer > 0) g_msgTimer--;
	if (g_pos.y < -12.0f || fabsf(g_pos.x) > 60.0f || fabsf(g_pos.z) > 60.0f) place_player(g_spawnCell);
}

/* ---------------------------------------------------------------------------
 *  Gyroscope handling + calibration wizard
 * ------------------------------------------------------------------------- */
static int   g_yawAxis = 2, g_pitchAxis = 1;     /* 0=x 1=y 2=z of angularRate */
static float g_yawSign = 1.0f, g_pitchSign = 1.0f;
static int   g_calStage = 0;                     /* 0 idle, 1 yaw, 2 pitch */
static bool  g_calPending = false;               /* wizard starts once the sensor is re-zeroed */
static float g_calTimer = 0.0f;
static float g_calSum[3];
static char  g_calMsg[48] = "";
static float g_gyroBias[3];                      /* resting offset of the sensor */
static float g_gyroC[3];                         /* bias-corrected raw rates (shown on the HUD) */

/* The sensor can output junk for a moment after it is switched on and every
 * unit has a small resting offset.  If that offset is not removed the camera
 * slowly turns by itself, so: ignore the first second, then average a still
 * second to learn the offset, and keep re-learning it whenever the 3DS rests. */
#define GYRO_WARMUP    60        /* frames ignored right after enabling the sensor   */
#define GYRO_COLLECT   60        /* frames averaged to find the resting offset       */
#define GYRO_STILL     40.0f     /* max raw spread allowed while zeroing             */
#define GYRO_TRACK_N   30        /* frames in the "is it resting?" window            */
#define GYRO_TRACK_SPREAD 14.0f  /* raw spread that still counts as resting          */
#define GYRO_TRACK_MAX 60.0f     /* never track away from the offset by more than this */
static int   g_gyroState = 0;                    /* 0 warm-up, 1 zeroing, 2 running */
static int   g_gyroCount = 0, g_gyroTries = 0, g_gNonZero = 0;
static float g_gSum[3], g_gMin[3], g_gMax[3];
static float g_ring[GYRO_TRACK_N][3];
static int   g_ringPos = 0, g_ringFill = 0;

static int best_axis(const float s[3], int exclude, float *val)
{
	int best = -1;
	float bv = 0.0f;
	for (int i = 0; i < 3; i++) {
		if (i == exclude) continue;
		if (best < 0 || fabsf(s[i]) > fabsf(bv)) { best = i; bv = s[i]; }
	}
	*val = bv;
	return best;
}

static void gyro_collect_reset(void)
{
	g_gyroCount = 0; g_gNonZero = 0;
	for (int i = 0; i < 3; i++) { g_gSum[i] = 0.0f; g_gMin[i] = 1e9f; g_gMax[i] = -1e9f; }
}

static void gyro_begin_zero(void)
{
	g_gyroState = 0; g_gyroCount = 0; g_gyroTries = 0;
	g_ringPos = 0; g_ringFill = 0;
}

/* Calibration wizard: re-zero first, then 2 quick gestures (turn left, tilt up) */
static void start_calibration(void)
{
	g_calPending = true;
	g_calStage = 0;
	gyro_begin_zero();
}

/* raw = gyro axes (x,y,z) in raw units.  Outputs this frame's look change in radians. */
static void process_gyro(const float raw[3], float *dyaw, float *dpitch)
{
	*dyaw = 0.0f;
	*dpitch = 0.0f;

	if (g_gyroState == 0) {                                   /* warm-up */
		snprintf(g_calMsg, sizeof(g_calMsg), "GYRO: HOLD STILL...");
		if (++g_gyroCount >= GYRO_WARMUP) { g_gyroState = 1; gyro_collect_reset(); }
		return;
	}
	if (g_gyroState == 1) {                                   /* learn the resting offset */
		snprintf(g_calMsg, sizeof(g_calMsg), "GYRO: HOLD STILL...");
		for (int i = 0; i < 3; i++) {
			g_gSum[i] += raw[i];
			if (raw[i] < g_gMin[i]) g_gMin[i] = raw[i];
			if (raw[i] > g_gMax[i]) g_gMax[i] = raw[i];
		}
		if (raw[0] != 0.0f || raw[1] != 0.0f || raw[2] != 0.0f) g_gNonZero++;
		if (++g_gyroCount >= GYRO_COLLECT) {
			bool still = g_gNonZero >= GYRO_COLLECT / 2;      /* sensor really delivering data */
			for (int i = 0; i < 3; i++)
				if (g_gMax[i] - g_gMin[i] > GYRO_STILL) still = false;
			if (!still && ++g_gyroTries < 8) { gyro_collect_reset(); return; }
			for (int i = 0; i < 3; i++) g_gyroBias[i] = g_gSum[i] / (float)g_gyroCount;
			g_gyroState = 2;
			g_calMsg[0] = 0;
			set_msg(still ? "GYRO ZEROED" : "GYRO: NO STEADY SIGNAL", 120);
			if (g_calPending) {
				g_calPending = false;
				g_calStage = 1; g_calTimer = 2.0f;
				memset(g_calSum, 0, sizeof(g_calSum));
			}
		}
		return;
	}

	/* running: keep re-learning the offset while the 3DS is resting */
	g_ring[g_ringPos][0] = raw[0]; g_ring[g_ringPos][1] = raw[1]; g_ring[g_ringPos][2] = raw[2];
	g_ringPos = (g_ringPos + 1) % GYRO_TRACK_N;
	if (g_ringFill < GYRO_TRACK_N) g_ringFill++;
	if (g_ringFill == GYRO_TRACK_N && g_calStage == 0) {
		float mean[3];
		bool resting = true;
		for (int i = 0; i < 3; i++) {
			float lo = 1e9f, hi = -1e9f, sum = 0.0f;
			for (int k = 0; k < GYRO_TRACK_N; k++) {
				float v = g_ring[k][i];
				if (v < lo) lo = v;
				if (v > hi) hi = v;
				sum += v;
			}
			mean[i] = sum / (float)GYRO_TRACK_N;
			if (hi - lo > GYRO_TRACK_SPREAD || fabsf(mean[i] - g_gyroBias[i]) > GYRO_TRACK_MAX) resting = false;
		}
		if (resting)
			for (int i = 0; i < 3; i++) g_gyroBias[i] += (mean[i] - g_gyroBias[i]) * 0.05f;
	}

	float c[3], dps[3];
	for (int i = 0; i < 3; i++) {
		c[i] = raw[i] - g_gyroBias[i];
		g_gyroC[i] = c[i];
		dps[i] = c[i] / GYRO_RAW_PER_DPS;
		if (fabsf(dps[i]) < GYRO_DEADZONE_DPS) dps[i] = 0.0f;
	}

	if (g_calStage != 0) {
		for (int i = 0; i < 3; i++) g_calSum[i] += c[i];
		g_calTimer -= DT;
		if (g_calStage == 1)
			snprintf(g_calMsg, sizeof(g_calMsg), "CAL 1/2: TURN 3DS LEFT  %.1f", g_calTimer > 0 ? g_calTimer : 0.0f);
		else
			snprintf(g_calMsg, sizeof(g_calMsg), "CAL 2/2: TILT 3DS UP    %.1f", g_calTimer > 0 ? g_calTimer : 0.0f);
		if (g_calTimer <= 0.0f) {
			float val;
			int ax = best_axis(g_calSum, g_calStage == 2 ? g_yawAxis : -1, &val);
			if (ax < 0 || fabsf(val) < 3000.0f) {
				g_calStage = 0;
				g_calMsg[0] = 0;
				set_msg("CAL FAILED - move more, retry", 180);
			} else if (g_calStage == 1) {
				g_yawAxis = ax; g_yawSign = signf(val);
				g_calStage = 2; g_calTimer = 2.0f;
				memset(g_calSum, 0, sizeof(g_calSum));
			} else {
				char t[40];
				g_pitchAxis = ax; g_pitchSign = signf(val);
				g_calStage = 0;
				g_calMsg[0] = 0;
				snprintf(t, sizeof(t), "CAL OK  yaw=%c pitch=%c", 'x' + g_yawAxis, 'x' + g_pitchAxis);
				set_msg(t, 180);
			}
		}
		return;
	}
	float sens = st_gyro();
	*dyaw   = g_yawSign   * dps[g_yawAxis]   * sens * DT * DEG2RAD;
	*dpitch = g_pitchSign * dps[g_pitchAxis] * sens * DT * DEG2RAD;
}

/* ---------------------------------------------------------------------------
 *  Bottom-screen GUI: a 39 x 30 text grid drawn with the console.
 *  Top part = telemetry, bottom part = settings (3-row tall buttons / boxes).
 * ------------------------------------------------------------------------- */
#define GRID_W 39
#define GRID_H 30
static char g_grid[GRID_H][GRID_W + 1];
static char g_rowSgr[GRID_H];

enum { ID_ARMSPEED, ID_REACH, ID_CSBOOST, ID_DEADZONE, ID_GYRO,
       ID_SCHEME, ID_AUTORESET, ID_SWAP, ID_DPAD, ID_FOV, ID_FUR, ID_CALIB };
enum { UK_NONE, UK_SLIDER, UK_TOGGLE, UK_BUTTON };
typedef struct { int kind; const char *label; int id; } UiItem;

static const UiItem k_pages[3][5] = {
	{ { UK_SLIDER, "Arm Speed", ID_ARMSPEED }, { UK_SLIDER, "Arm Reach", ID_REACH },
	  { UK_SLIDER, "C-Stick Boost", ID_CSBOOST }, { UK_SLIDER, "Stick Deadzone", ID_DEADZONE },
	  { UK_SLIDER, "Gyro Look", ID_GYRO } },
	{ { UK_TOGGLE, "Ctrl Scheme", ID_SCHEME }, { UK_TOGGLE, "Arm Mode", ID_AUTORESET },
	  { UK_TOGGLE, "Stick Swap", ID_SWAP }, { UK_TOGGLE, "D-Pad Turn", ID_DPAD }, { UK_NONE, "", 0 } },
	{ { UK_TOGGLE, "Camera FOV", ID_FOV }, { UK_TOGGLE, "Hand Fur", ID_FUR },
	  { UK_BUTTON, "Gyro Calib", ID_CALIB }, { UK_NONE, "", 0 }, { UK_NONE, "", 0 } }
};
static const int   k_pageCount[3] = { 5, 4, 3 };
static const char *k_pageNames[3] = { "SLIDERS", "CONTROLS", "VISUALS" };
static const char *k_schemeNames[NUM_SCHEMES] = { "DUAL-STICK", "PAD+TOUCH", "ALT-TOUCH" };

static int  g_page = 0;
static bool g_menuOpen = false;     /* only used in the touch schemes */
static int  g_touchOwner = 0;       /* 0 none, 1 arms, 2 menu         */
static int  g_touchX = 0, g_touchY = 0;   /* last touch position (pixels)   */

static bool ui_visible(void) { return g_set.scheme == SCHEME_DUAL || g_menuOpen; }

static int setting_max_for(int id) { return k_setMax[id]; }
static int *setting_for(int id)      { return setting_slot(id); }

static void ui_adjust(int id, int dir)
{
	if (id == ID_CALIB) { start_calibration(); return; }
	int *p = setting_for(id);
	int mx = setting_max_for(id), old = *p;
	if (id <= ID_GYRO) *p = clampi(*p + dir, 0, mx);                  /* sliders clamp */
	else               *p = (*p + dir + (mx + 1)) % (mx + 1);         /* toggles cycle */
	if (*p != old) mark_dirty();
	if (id == ID_SCHEME) g_menuOpen = true;                           /* keep the menu up */
}

static void cycle_scheme(void)      /* hold-X shortcut */
{
	g_set.scheme = (g_set.scheme + 1) % NUM_SCHEMES;
	mark_dirty();
}

static void ui_value(int id, char *out, size_t n)
{
	switch (id) {
	case ID_ARMSPEED: snprintf(out, n, "%.2fx", st_armSpeed()); break;
	case ID_REACH:    snprintf(out, n, "%.1fx", st_reach()); break;
	case ID_CSBOOST:  snprintf(out, n, "%.2fx", st_csBoost()); break;
	case ID_DEADZONE: snprintf(out, n, "%.2f", st_deadzone()); break;
	case ID_GYRO:     if (g_set.gyro == 0) snprintf(out, n, "OFF (0.0x)"); else snprintf(out, n, "%.2fx", st_gyro()); break;
	case ID_SCHEME:   snprintf(out, n, "%s", k_schemeNames[g_set.scheme]); break;
	case ID_AUTORESET: snprintf(out, n, "%s", g_set.autoReset ? "AUTO-RESET" : "MANUAL"); break;
	case ID_SWAP:     snprintf(out, n, "%s", g_set.stickSwap ? "SWAPPED L=C-Stk R=Pad" : "NORMAL L=Pad R=C-Stk"); break;
	case ID_DPAD:     snprintf(out, n, "%s", g_set.dpadMode == DPAD_SMOOTH ? "SMOOTH" : (g_set.dpadMode == DPAD_SNAP45 ? "SNAP 45deg" : "SNAP 90deg")); break;
	case ID_FOV:      snprintf(out, n, "%s", g_set.fovMode == FOV_NORMAL ? "75deg NORMAL" : (g_set.fovMode == FOV_WIDE ? "95deg WIDE" : "DYNAMIC")); break;
	case ID_FUR:      snprintf(out, n, "%s", k_furNames[g_set.furSkin]); break;
	default:          snprintf(out, n, "TAP TO START"); break;
	}
}

/* Tap at console cell (col,row) while the menu is visible */
static void ui_tap(int col, int row)
{
	if (row >= 9 && row <= 11) {                                       /* page strip */
		if (col <= 6)       g_page = (g_page + 2) % 3;
		else if (col >= 32) g_page = (g_page + 1) % 3;
		return;
	}
	if (row < 12) return;
	int idx = (row - 12) / 3;
	if (idx >= k_pageCount[g_page]) return;
	const UiItem *it = &k_pages[g_page][idx];
	if (it->kind == UK_SLIDER) {
		if (col >= 26 && col < 32)  ui_adjust(it->id, -1);
		else if (col >= 32)         ui_adjust(it->id, +1);
	} else if (it->kind == UK_TOGGLE || it->kind == UK_BUTTON) {
		ui_adjust(it->id, +1);
	}
}

static bool in_menu_button(int col, int row)       /* [SETTINGS] / [CLOSE] in the top-right */
{
	return g_set.scheme != SCHEME_DUAL && row <= 3 && col >= 25;
}

static void g_clear(void)
{
	for (int r = 0; r < GRID_H; r++) {
		memset(g_grid[r], ' ', GRID_W);
		g_grid[r][GRID_W] = 0;
		g_rowSgr[r] = 0;
	}
}

static void g_put(int r, int c, const char *s)
{
	if (r < 0 || r >= GRID_H) return;
	for (; *s && c < GRID_W; s++, c++)
		if (c >= 0) g_grid[r][c] = *s;
}

static void g_putf(int r, int c, const char *fmt, ...)
{
	char buf[64];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	g_put(r, c, buf);
}

static void g_box(int r0, int c0, int r1, int c1)
{
	for (int c = c0 + 1; c < c1; c++) { g_grid[r0][c] = '-'; g_grid[r1][c] = '-'; }
	for (int r = r0 + 1; r < r1; r++) { g_grid[r][c0] = '|'; g_grid[r][c1] = '|'; }
	g_grid[r0][c0] = g_grid[r0][c1] = g_grid[r1][c0] = g_grid[r1][c1] = '+';
}

static const char *hand_state(int h)
{
	if (g_hand[h].heldBot >= 0) return "HOLDING";
	if (g_hand[h].grabbed) return "WALL_GRAB";
	if (g_hand[h].contact) return "SURFACE";
	return "FREE";
}

static void draw_telemetry(void)
{
	int alive = count_runners();
	g_box(0, 0, 8, 38);
	if (g_monster == 0) g_put(1, 2, "RND   MONSTER: YOU");
	else                g_putf(1, 2, "RND   MONSTER: BOT %d", g_monster);
	g_putf(1, 6, "%-2d", g_round);
	if (g_phase == PH_INTERMISSION) g_putf(2, 2, "MONSTER FREE IN %d", (int)ceilf(g_phaseT));
	else if (g_phase == PH_RUNNING) g_putf(2, 2, "TIME %2d  RUNNERS %d", (int)ceilf(g_phaseT), alive);
	else                            g_put(2, 2, "ROUND OVER");
	g_putf(3, 2, "YOU: %-8s W%d L%d", g_monster == 0 ? "MONSTER" : (g_playerAlive ? "RUNNER" : "GHOST"), g_wins, g_losses);
	g_putf(4, 2, "VEL %+4.1f %+4.1f %+4.1f", g_vel.x, g_vel.y, g_vel.z);
	g_putf(5, 2, "L:%-9s R:%-9s", hand_state(0), hand_state(1));
	g_putf(6, 2, "GYRO P%+4.0f Y%+4.0f RAW %+3.0f", g_pitch / DEG2RAD, g_yaw / DEG2RAD, g_gyroC[g_yawAxis]);
	g_putf(4, 28, "ARM %s", g_set.autoReset ? "AUTO" : "MAN");
	if (g_msgTimer > 0)      g_put(7, 2, g_msg);
	else if (g_calMsg[0])    g_put(7, 2, g_calMsg);
	else                     g_put(7, 2, g_saveStatus);
	if (g_set.scheme != SCHEME_DUAL) {              /* big top-right toggle for touch schemes */
		g_put(1, 26, "############");
		g_put(2, 26, g_menuOpen ? "# [CLOSE]  #" : "#[SETTINGS]#");
		g_put(3, 26, "############");
	}
}

static void draw_menu(void)
{
	g_box(9, 0, 11, 4);   g_put(10, 2, "<");
	g_box(9, 34, 11, 38); g_put(10, 36, ">");
	g_putf(10, 8, "PAGE %d/3  %s", g_page + 1, k_pageNames[g_page]);
	for (int i = 0; i < k_pageCount[g_page]; i++) {
		const UiItem *it = &k_pages[g_page][i];
		int r0 = 12 + 3 * i, rc = r0 + 1;
		char val[32];
		g_box(r0, 0, r0 + 2, 38);
		g_put(rc, 2, it->label);
		ui_value(it->id, val, sizeof(val));
		if (it->kind == UK_SLIDER) {
			g_put(rc, 17, val);
			g_put(rc, 27, "[ - ]");
			g_put(rc, 33, "[ + ]");
		} else if (it->kind == UK_TOGGLE) {
			g_put(rc, 16, val);
			g_put(rc, 37, ">");
		} else {
			g_put(rc, 16, "[ TAP TO START ]");
		}
	}
}

static void draw_touchzone(void)
{
	g_box(9, 0, 29, 38);
	if (g_set.scheme == SCHEME_ALTTOUCH) {
		for (int r = 10; r < 29; r++) g_grid[r][19] = '|';
		g_put(11, 5, "LEFT HAND");  g_put(11, 24, "RIGHT HAND");
		g_put(13, 3, "slap / swipe here");  g_put(13, 22, "slap / swipe here");
	} else {
		g_putf(11, 2, "Touch screen = %s hand", g_set.stickSwap ? "LEFT" : "RIGHT");
		g_putf(13, 2, "Circle Pad   = %s hand", g_set.stickSwap ? "RIGHT" : "LEFT");
	}
	g_put(20, 2, "L+ZL / R+ZR: that hand GRABS");
	g_put(21, 2, "A: both hands grab");
	g_put(22, 2, "Monster: grab + hold = rip apart");
	g_put(23, 2, "D-Pad: turn, look up / down");
	g_put(24, 2, "L/ZL, R/ZR : hand up / down");
	g_put(25, 2, "Touch a wall: you stick a little");
	g_put(26, 2, "B: respawn   SELECT: recenter");
	g_put(27, 2, "X(hold): scheme   Y: arm mode");
	g_put(28, 2, "tap [SETTINGS] for options");
	if (g_touchOwner == 1) {                                 /* live finger marker */
		int c = clampi(g_touchX / 8, 1, 37), r = clampi(g_touchY / 8, 10, 28);
		g_grid[r][c] = 'O';
	}
}

static void ui_render(void)
{
	g_clear();
	draw_telemetry();
	if (ui_visible()) draw_menu(); else draw_touchzone();
	for (int r = 0; r < GRID_H; r++) {
		if (g_rowSgr[r]) printf("\x1b[%d;1H\x1b[3%cm%s\x1b[0m", r + 1, g_rowSgr[r], g_grid[r]);
		else             printf("\x1b[%d;1H%s", r + 1, g_grid[r]);
	}
	gfxFlushBuffers();
}

/* ---------------------------------------------------------------------------
 *  Input
 * ------------------------------------------------------------------------- */
static float g_xHold = 0.0f;
static bool  g_xFired = false;
static float g_selHold = 0.0f;
static bool  g_selFired = false;

/* radial dead zone + quadratic "boost" curve:  y = x + k*x*(1-x)  (y(1) = 1) */
static void shape_stick(int dx, int dy, float full, float dead, float boost, float *ox, float *oy)
{
	float fx = (float)dx, fy = (float)dy;
	float m = sqrtf(fx * fx + fy * fy);
	if (m <= dead) { *ox = 0.0f; *oy = 0.0f; return; }
	float t = clampf((m - dead) / (full - dead), 0.0f, 1.0f);
	t = t + boost * t * (1.0f - t);
	t = clampf(t, 0.0f, 1.0f);
	*ox = (fx / m) * t;
	*oy = (fy / m) * t;
}

static void read_cstick(circlePosition *cs)
{
	cs->dx = 0; cs->dy = 0;
#ifdef HAVE_IRRST
	irrstCstickRead(cs);
#else
	if (hidCstickRead) hidCstickRead(cs);
#endif
}

/* Turns hardware state into a GameInput + this frame's D-Pad yaw change */
static void read_input(GameInput *in, float *dpadYaw, float *dpadPitch, u32 down, u32 held)
{
	memset(in, 0, sizeof(*in));
	*dpadYaw = 0.0f;
	*dpadPitch = 0.0f;

	/* hold X (0.5 s): next control scheme */
	if (held & KEY_X) {
		g_xHold += DT;
		if (g_xHold >= 0.5f && !g_xFired) { cycle_scheme(); g_xFired = true; }
	} else { g_xHold = 0.0f; g_xFired = false; }

	/* SELECT: tap = recenter, hold 1.5 s = calibrate gyro */
	if (down & KEY_SELECT) { g_yaw = 0.0f; g_pitch = 0.0f; }
	if (held & KEY_SELECT) {
		g_selHold += DT;
		if (g_selHold >= 1.5f && !g_selFired && g_calStage == 0) { start_calibration(); g_selFired = true; }
	} else { g_selHold = 0.0f; g_selFired = false; }

	if (down & KEY_B) reset_player();
	if (down & KEY_Y) {                         /* MANUAL <-> AUTO-RESET arms */
		g_set.autoReset ^= 1;
		mark_dirty();
		set_msg(g_set.autoReset ? "ARM MODE: AUTO-RESET" : "ARM MODE: MANUAL", 90);
	}

	/* D-Pad turning */
	if (g_set.dpadMode == DPAD_SMOOTH) {
		if (held & KEY_DLEFT)  *dpadYaw += DPAD_TURN_DPS * DEG2RAD * DT;
		if (held & KEY_DRIGHT) *dpadYaw -= DPAD_TURN_DPS * DEG2RAD * DT;
	} else {
		float step = (g_set.dpadMode == DPAD_SNAP45 ? 45.0f : 90.0f) * DEG2RAD;
		if (down & KEY_DLEFT)  *dpadYaw += step;
		if (down & KEY_DRIGHT) *dpadYaw -= step;
	}

	/* D-Pad Up / Down: look up / down */
	if (held & KEY_DUP)   *dpadPitch += DPAD_PITCH_DPS * DEG2RAD * DT;
	if (held & KEY_DDOWN) *dpadPitch -= DPAD_PITCH_DPS * DEG2RAD * DT;

	/* triggers + grips: L+ZL (left) or R+ZR (right) together = that hand grabs */
	in->ydir[0] = ((held & KEY_L) ? 1 : 0) + ((held & KEY_ZL) ? -1 : 0);
	in->ydir[1] = ((held & KEY_R) ? 1 : 0) + ((held & KEY_ZR) ? -1 : 0);
	in->grabA = (held & KEY_A) != 0;
	in->grabH[0] = (held & KEY_L) && (held & KEY_ZL);
	in->grabH[1] = (held & KEY_R) && (held & KEY_ZR);

	/* sticks + touch */
	circlePosition cp, cs;
	hidCircleRead(&cp);
	read_cstick(&cs);
	bool touching = (held & KEY_TOUCH) != 0;
	touchPosition tp;
	tp.px = 0; tp.py = 0;
	if (touching) { hidTouchRead(&tp); g_touchX = tp.px; g_touchY = tp.py; }

	/* who owns a new touch: the menu button / menu, or the arms */
	if (down & KEY_TOUCH) {
		int col = tp.px / 8, row = tp.py / 8;
		if (in_menu_button(col, row))   { g_menuOpen = !g_menuOpen; g_touchOwner = 2; }
		else if (ui_visible())          { ui_tap(col, row);        g_touchOwner = 2; }
		else                            { g_touchOwner = 1; }
	}
	if (!touching) g_touchOwner = 0;
	bool armTouch = touching && g_touchOwner == 1;

	float tx = 0.0f, tz = 0.0f;
	if (armTouch) {
		tx = ((float)tp.px - 160.0f) / 160.0f;
		tz = (120.0f - (float)tp.py) / 120.0f;
	}
	float dz = st_deadzone();
	float padX, padZ, csX, csZ;
	shape_stick(cp.dx, cp.dy, CPAD_FULL, dz * CPAD_FULL, CPAD_BOOST, &padX, &padZ);
	shape_stick(cs.dx, cs.dy, CSTICK_FULL, dz * CSTICK_FULL, st_csBoost() - 1.0f, &csX, &csZ);
	int L = g_set.stickSwap ? 1 : 0, R = 1 - L;       /* L = hand driven by the Circle Pad */

	switch (g_set.scheme) {
	case SCHEME_DUAL:
		in->sx[L] = padX; in->sz[L] = padZ;
		in->sx[R] = csX;  in->sz[R] = csZ;
		break;
	case SCHEME_PADTOUCH:
		in->sx[L] = padX; in->sz[L] = padZ;
		in->sx[R] = tx;   in->sz[R] = tz;
		break;
	default: /* SCHEME_ALTTOUCH */
		if (armTouch) {
			if (tp.px < 160) { in->sx[0] = ((float)tp.px - 80.0f) / 80.0f;  in->sz[0] = tz; }
			else             { in->sx[1] = ((float)tp.px - 240.0f) / 80.0f; in->sz[1] = tz; }
		}
		break;
	}
}

/* ---------------------------------------------------------------------------
 *  Rendering
 * ------------------------------------------------------------------------- */
static int uLoc_mvp, uLoc_tint;
static const float k_white[4] = { 1, 1, 1, 1 };

static void draw_range(const M4 *mvp, int tex, int first, int count, const float tint[4])
{
	if (count <= 0) return;
	C3D_Mtx cm;
	m4_to_c3d(mvp, &cm);
	C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, uLoc_mvp, &cm);
	C3D_FVUnifSet(GPU_VERTEX_SHADER, uLoc_tint, tint[0], tint[1], tint[2], tint[3]);
	C3D_TexBind(0, &g_tex[tex]);
	C3D_DrawArrays(GPU_TRIANGLES, first, count);
}

static void draw_cube(const M4 *vp, const M4 *model, int tex, const float tint[4])
{
	M4 mvp = m4_mul(vp, model);
	draw_range(&mvp, tex, g_cubeStart, 36, tint);
}

/* Blob shadow on the surface under p (works on the ramp too) */
static void draw_shadow(const M4 *vp, V3 p, float radius, float strength)
{
	float gy;
	V3 n;
	if (!ground_below(p, &gy, &n)) return;
	float h = fmaxf(0.0f, p.y - gy);
	float a = strength * clampf(1.0f - h / 6.0f, 0.0f, 1.0f);
	if (a < 0.03f) return;
	float size = radius * 2.0f * (1.0f + 0.12f * h);
	V3 right = v3(1, 0, 0);
	V3 fwd = v3cross(right, n);
	V3 pos = v3(p.x, gy, p.z);
	pos = v3add(pos, v3mul(n, 0.02f));
	M4 m = m4_basis(v3mul(right, size), n, v3mul(fwd, size), pos);
	M4 mvp = m4_mul(vp, &m);
	float tint[4] = { 1, 1, 1, a };
	draw_range(&mvp, T_SHADOW, g_quadStart, 6, tint);
}

static void draw_vignette(float intensity, float r, float g, float b, float fovDeg)
{
	if (intensity < 0.02f) return;
	float hh = STEREO_FOCAL * tanf(0.5f * fovDeg * DEG2RAD);
	float ww = hh * C3D_AspectRatioTop;
	M4 model = m4_basis(v3(ww, 0, 0), v3(0, hh, 0), v3(0, 0, 1), v3(0, 0, -STEREO_FOCAL));
	M4 mvp = m4_mul(&g_proj, &model);
	float tint[4] = { r, g, b, clampf(intensity, 0.0f, 1.0f) };
	draw_range(&mvp, T_WHITE, g_ringStart, 24, tint);
}

/* colour overlay for hand state: 0 none, 1 touching, 2 hanging on a surface, 3 monster / holding a runner */
static int hand_visual_state(int h)
{
	if (g_hand[h].grabbed) return 2;
	if (g_hand[h].heldBot >= 0) return 3;
	if (g_hand[h].contact) return 1;
	if (g_monster == 0 && g_playerAlive) return 3;       /* monster hands glow red */
	return 0;
}

/* Two-bone arm: where the elbow sits for a shoulder S and a hand H.  The elbow
 * bends down and outward, so folding the arm (hand near the shoulder, or
 * swinging behind the body) looks like a real arm instead of a spinning stick. */
static void draw_sphere(const M4 *vp, V3 c, float radius, int tex, const float tint[4])
{
	M4 m = m4_basis(v3(2.0f * radius, 0, 0), v3(0, 2.0f * radius, 0), v3(0, 0, 2.0f * radius), c);
	M4 mvp = m4_mul(vp, &m);
	draw_range(&mvp, tex, g_sphereStart, g_sphereCount, tint);
}

/* a box stretched between two points (arm segment) */
static void draw_limb(const M4 *vp, V3 a, V3 b, float thick, int tex, const float tint[4])
{
	V3 d = v3sub(b, a);
	float len = v3len(d);
	if (len < 0.02f) return;
	V3 z = v3mul(d, 1.0f / len);
	V3 x = v3cross(v3(0, 1, 0), z);
	if (v3len(x) < 0.05f) x = v3cross(v3(1, 0, 0), z);
	x = v3norm(x);
	V3 y = v3cross(z, x);
	M4 m = m4_basis(v3mul(x, thick), v3mul(y, thick), v3mul(z, len), v3mul(v3add(a, b), 0.5f));
	draw_cube(vp, &m, tex, tint);
}

/* elbow for a bot arm (shoulder S, hand H, segment length seg) */
static V3 elbow_gen(V3 S, V3 H, float seg, V3 out, V3 fwd)
{
	V3 d = v3sub(H, S);
	float dist = v3len(d);
	if (dist >= 1.998f * seg) return v3mul(v3add(S, H), 0.5f);
	V3 axis = (dist > 1e-4f) ? v3mul(d, 1.0f / dist) : fwd;
	V3 pole = v3sub(v3add(v3mul(out, 0.6f), v3(0, -1.0f, 0)), v3mul(fwd, 0.3f));
	V3 perp = v3sub(pole, v3mul(axis, v3dot(pole, axis)));
	if (v3len(perp) < 0.05f) perp = v3sub(out, v3mul(axis, v3dot(out, axis)));
	perp = v3norm(perp);
	float half = 0.5f * dist;
	return v3add(v3add(S, v3mul(axis, half)), v3mul(perp, sqrtf(fmaxf(seg * seg - half * half, 0.0f))));
}

static void bot_parts(const Bot *b, V3 *body, V3 *head, V3 sh[2], V3 hand[2], V3 el[2])
{
	V3 f = b->dir, r = v3(-f.z, 0, f.x);
	float ph = b->walk, bob = 0.04f * sinf(ph * 2.0f);
	*body = v3add(b->p, v3(0, 0.62f + bob, 0));
	*head = v3add(*body, v3add(v3mul(f, 0.24f), v3(0, 0.30f, 0)));
	for (int s = 0; s < 2; s++) {
		float sg = (s == 0) ? -1.0f : 1.0f, a = ph + (s == 0 ? 0.0f : PI_F), swing = sinf(a);
		sh[s] = v3add(*body, v3add(v3mul(r, 0.30f * sg), v3(0, 0.10f, 0)));
		hand[s] = v3add(b->p, v3add(v3mul(r, 0.38f * sg),
		                 v3add(v3mul(f, 0.42f * swing), v3(0, 0.12f + 0.22f * fmaxf(0.0f, cosf(a)), 0))));
		el[s] = elbow_gen(sh[s], hand[s], 0.42f, v3mul(r, sg), f);
	}
}

static void draw_bot(const M4 *vp, const Bot *b)
{
	V3 body, head, sh[2], hand[2], el[2];
	bot_parts(b, &body, &head, sh, hand, el);
	const int fur = T_FUR0 + b->skin;
	float k = b->monster ? 1.25f : 1.0f;
	draw_sphere(vp, body, 0.30f * k, fur, k_white);
	draw_sphere(vp, head, 0.17f * k, fur, k_white);
	for (int s = 0; s < 2; s++) {
		draw_limb(vp, sh[s], el[s], 0.085f * k, fur, k_white);
		draw_limb(vp, el[s], hand[s], 0.075f * k, fur, k_white);
		draw_sphere(vp, hand[s], 0.12f * k, fur, k_white);
	}
	if (b->monster) {                                   /* glowing eyes */
		static const float yel[4] = { 1.0f, 0.95f, 0.1f, 1.0f };
		V3 f = b->dir, r = v3(-f.z, 0, f.x);
		for (int s = -1; s <= 1; s += 2)
			draw_sphere(vp, v3add(head, v3add(v3mul(f, 0.15f * k), v3add(v3mul(r, 0.07f * s * k), v3(0, 0.03f, 0)))), 0.04f * k, T_WHITE, yel);
	}
}

static void draw_bot_overlay(const M4 *vp, const Bot *b)
{
	if (!b->monster && !b->injured) return;
	V3 body, head, sh[2], hand[2], el[2];
	bot_parts(b, &body, &head, sh, hand, el);
	float k = b->monster ? 1.25f : 1.0f;
	float tint[4] = { b->monster ? 1.0f : 0.8f, b->monster ? 0.10f : 0.0f, 0.05f, 0.40f };
	draw_sphere(vp, body, 0.30f * k * 1.06f, T_WHITE, tint);
	draw_sphere(vp, head, 0.17f * k * 1.06f, T_WHITE, tint);
	for (int s = 0; s < 2; s++) draw_sphere(vp, hand[s], 0.12f * k * 1.08f, T_WHITE, tint);
}

static void draw_gib(const M4 *vp, const Gib *g)
{
	static const float tint[4] = { 1.0f, 0.55f, 0.55f, 1.0f };
	float sc = clampf(g->life / 1.5f, 0.0f, 1.0f);
	if (g->shape == 0) {
		draw_sphere(vp, g->p, g->r * sc, T_FUR0 + g->skin, tint);
	} else {
		V3 ax = v3(cosf(g->ang) * 0.27f * sc, 0.0f, sinf(g->ang) * 0.27f * sc);
		draw_limb(vp, v3sub(g->p, ax), v3add(g->p, ax), 0.11f * sc, T_FUR0 + g->skin, tint);
	}
}

static void render_scene(void)
{
	V3 eye = v3(g_pos.x, g_pos.y + EYE_UP, g_pos.z);
	if (g_shake > 0.0f) {                                           /* camera shake */
		float a = g_shake * 0.06f;
		eye = v3add(eye, v3(sinf(g_time * 47.0f) * a, sinf(g_time * 61.0f) * a, sinf(g_time * 53.0f) * a));
	}
	M4 view = make_view(eye, g_yaw, g_pitch);
	M4 vp = m4_mul(&g_proj, &view);

	/* static world, grouped by texture */
	for (int t = 0; t < NUM_TEX; t++)
		draw_range(&vp, t, g_texStart[t], g_texCount[t], k_white);

	/* drop shadows under hands and bots (blended, no depth writes) */
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	for (int h = 0; h < 2; h++) draw_shadow(&vp, g_hand[h].H, 0.16f, 0.55f);
	for (int i = 0; i < NUM_BOTS; i++)
		if (g_bot[i].alive && v3len(v3sub(g_bot[i].p, g_pos)) < 20.0f) draw_shadow(&vp, v3add(g_bot[i].p, v3(0, 0.3f, 0)), 0.35f, 0.6f);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);

	/* bots + torn-apart pieces */
	for (int i = 0; i < NUM_BOTS; i++)
		if (g_bot[i].alive && v3len(v3sub(g_bot[i].p, g_pos)) < 30.0f) draw_bot(&vp, &g_bot[i]);
	for (int i = 0; i < MAX_GIBS; i++)
		if (g_gib[i].on) draw_gib(&vp, &g_gib[i]);

	/* your arms: shoulder -> elbow -> round hand */
	const int fur = T_FUR0 + g_set.furSkin;
	V3 S[2];
	const float mk = (g_monster == 0 && g_playerAlive) ? 1.25f : 1.0f;   /* monster hands are bigger */
	for (int h = 0; h < 2; h++) {
		S[h] = shoulder_pos(h);
		V3 E = g_hand[h].elbow, H = g_hand[h].H;
		float fist = (hand_visual_state(h) == 2) ? 0.85f : 1.0f;        /* closed fist when hanging on */
		draw_limb(&vp, S[h], E, 0.075f, fur, k_white);
		draw_limb(&vp, E, H, 0.065f, fur, k_white);
		draw_sphere(&vp, E, ELBOW_R, fur, k_white);
		draw_sphere(&vp, H, HAND_R * 1.15f * fist * mk, fur, k_white);
	}

	/* colour shells (blended over the fur) */
	static const float k_state[4][4] = {
		{ 0, 0, 0, 0 },
		{ 1.00f, 0.95f, 0.15f, 0.50f },     /* yellow : touching a surface        */
		{ 1.00f, 0.50f, 0.05f, 0.60f },     /* orange : hanging on a surface      */
		{ 1.00f, 0.10f, 0.05f, 0.45f }      /* red    : monster / holding a runner */
	};
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	for (int i = 0; i < NUM_BOTS; i++)
		if (g_bot[i].alive && v3len(v3sub(g_bot[i].p, g_pos)) < 30.0f) draw_bot_overlay(&vp, &g_bot[i]);
	for (int h = 0; h < 2; h++) {
		int st = hand_visual_state(h);
		if (st == 0) continue;
		float fist = (st == 2) ? 0.85f : 1.0f;
		float tint[4] = { k_state[st][0], k_state[st][1], k_state[st][2], k_state[st][3] * 0.45f };
		V3 E = g_hand[h].elbow, H = g_hand[h].H;
		draw_sphere(&vp, H, HAND_R * 1.15f * fist * mk * 1.07f, T_WHITE, k_state[st]);
		draw_limb(&vp, S[h], E, 0.085f, T_WHITE, tint);
		draw_limb(&vp, E, H, 0.075f, T_WHITE, tint);
		draw_sphere(&vp, E, ELBOW_R * 1.12f, T_WHITE, tint);
	}

	/* screen-edge vignettes (no depth test) */
	C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
	draw_vignette(g_slap * 0.85f, 1.0f, 0.93f, 0.85f, g_fovCur);                       /* hard slap       */
	draw_vignette(g_hurt * 0.95f, 0.80f, 0.02f, 0.02f, g_fovCur);                      /* torn apart      */
	if (g_monster == 0 && g_playerAlive)                                               /* you are monster */
		draw_vignette(0.22f + 0.08f * sinf(g_time * 3.0f), 0.75f, 0.08f, 0.05f, g_fovCur);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);
}

static void render_eye(C3D_RenderTarget *target, float iod)
{
	C3D_RenderTargetClear(target, C3D_CLEAR_ALL, SKY_COLOR, 0);
	C3D_FrameDrawOn(target);
	C3D_Mtx p;
	Mtx_PerspStereoTilt(&p, C3D_AngleFromDegrees(g_fovCur), C3D_AspectRatioTop, 0.05f, 300.0f,
	                    iod, STEREO_FOCAL, false);
	g_proj = m4_from_c3d(&p);
	render_scene();
}

static void update_fov(void)
{
	float target = 75.0f;
	if (g_set.fovMode == FOV_WIDE) target = 95.0f;
	else if (g_set.fovMode == FOV_DYNAMIC) target = 75.0f + 25.0f * clampf((v3len(g_vel) - 4.0f) / 10.0f, 0.0f, 1.0f);
	g_fovCur += (target - g_fovCur) * 0.12f;
}

/* ---------------------------------------------------------------------------
 *  main
 * ------------------------------------------------------------------------- */
int main(int argc, char **argv)
{
	(void)argc; (void)argv;

	gfxInitDefault();
	gfxSet3D(true);
	consoleInit(GFX_BOTTOM, NULL);
	C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
#ifdef HAVE_IRRST
	irrstInit();
#endif
	HIDUSER_EnableGyroscope();

	C3D_RenderTarget *topL = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTarget *topR = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTargetSetOutput(topL, GFX_TOP, GFX_LEFT,  DISPLAY_TRANSFER_FLAGS);
	C3D_RenderTargetSetOutput(topR, GFX_TOP, GFX_RIGHT, DISPLAY_TRANSFER_FLAGS);

	/* shader */
	DVLB_s *vsh_dvlb = DVLB_ParseFile((u32 *)vshader_shbin, vshader_shbin_size);
	shaderProgram_s program;
	shaderProgramInit(&program);
	shaderProgramSetVsh(&program, &vsh_dvlb->DVLE[0]);
	C3D_BindProgram(&program);
	uLoc_mvp  = shaderInstanceGetUniformLocation(program.vertexShader, "mvp");
	uLoc_tint = shaderInstanceGetUniformLocation(program.vertexShader, "tint");

	/* vertex layout: position(3f) texcoord(2f) color(4f) */
	C3D_AttrInfo *attr = C3D_GetAttrInfo();
	AttrInfo_Init(attr);
	AttrInfo_AddLoader(attr, 0, GPU_FLOAT, 3);
	AttrInfo_AddLoader(attr, 1, GPU_FLOAT, 2);
	AttrInfo_AddLoader(attr, 2, GPU_FLOAT, 4);

	build_level();
	bool ok = build_textures() && build_geometry();

	if (ok) {
		C3D_BufInfo *buf = C3D_GetBufInfo();
		BufInfo_Init(buf);
		BufInfo_Add(buf, g_vbo, sizeof(Vertex), 3, 0x210);

		/* texture * vertex colour (colour = baked shading * tint) */
		C3D_TexEnv *env = C3D_GetTexEnv(0);
		C3D_TexEnvInit(env);
		C3D_TexEnvSrc(env, C3D_Both, GPU_TEXTURE0, GPU_PRIMARY_COLOR, 0);
		C3D_TexEnvFunc(env, C3D_Both, GPU_MODULATE);

		C3D_CullFace(GPU_CULL_NONE);
		C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA,
		               GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA);

		load_game();
		srand((unsigned)osGetTime());
		start_round();
	} else {
		printf("Init failed (texture/vertex memory).\nPress START to exit.\n");
	}

	u32 frame = 0;
	while (aptMainLoop()) {
		hidScanInput();
		u32 down = hidKeysDown();
		u32 held = hidKeysHeld();
#ifdef HAVE_IRRST
		irrstScanInput();
		held |= irrstKeysHeld();
#endif
		if (down & KEY_START) break;
		if (!ok) { gspWaitForVBlank(); continue; }

		GameInput in;
		float dpadYaw, dpadPitch;
		read_input(&in, &dpadYaw, &dpadPitch, down, held);

		/* look: gyro + D-Pad */
		angularRate gr;
		hidGyroRead(&gr);
		float raw[3] = { (float)gr.x, (float)gr.y, (float)gr.z };
		float dyaw, dpitch;
		process_gyro(raw, &dyaw, &dpitch);

		update_game(&in, dyaw + dpadYaw, dpitch + dpadPitch);

		/* settings auto-save (debounced so rapid taps make one write) */
		if (g_saveDirty && --g_saveDelay <= 0) save_game();

		update_fov();
		float iod = osGet3DSliderState() * STEREO_IOD_MAX;

		C3D_FrameBegin(C3D_FRAME_SYNCDRAW);        /* locks to the 60 Hz refresh */
		render_eye(topL, -iod);
		if (iod > 0.0f) render_eye(topR, iod);
		C3D_FrameEnd(0);

		if ((frame++ & 1u) == 0u) ui_render();
	}

	if (g_saveDirty) save_game();
	HIDUSER_DisableGyroscope();
#ifdef HAVE_IRRST
	irrstExit();
#endif
	for (int i = 0; i < NUM_TEX; i++) C3D_TexDelete(&g_tex[i]);
	if (g_vbo) linearFree(g_vbo);
	shaderProgramFree(&program);
	DVLB_Free(vsh_dvlb);
	C3D_Fini();
	gfxExit();
	return 0;
}
