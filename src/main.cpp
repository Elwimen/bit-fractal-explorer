// Fractal & attractor explorer for the CircuitMess Bit (hardware rev 3, ESP32-S3).
//
// 27 modes in four families (Menu tap = next mode; Menu hold = settings panel, whose
// first row jumps to any mode; Up/Down select, Left/Right change, A reset, B close):
//   escape-time  Mandelbrot, Julia, Julia morph, Burning Ship, Tricorn, Multibrot,
//                Newton z^3-1, Lyapunov AB              D-pad pan, A/B zoom
//   density      Buddhabrot, Clifford, De Jong, Henon, Ikeda, Tinkerbell,
//                Gumowski-Mira, Barnsley fern, Sierpinski
//                                                       L/R param a, U/D param b, A/B zoom
//   3D flows     Lorenz, Aizawa, Thomas, Rossler, Halvorsen, Chen (RK4, auto-fit)
//                                                       D-pad rotate, A/B zoom
//   ray-marched  Mandelbulb (trig-free power 8), Menger sponge, Mandelbox,
//                quaternion Julia                       D-pad orbit, A/B distance
//
// Pin map and panel settings come from Bit-Firmware/main/src/Pins.cpp (Revision3)
// and Bit-Firmware/main/src/Devices/Display.cpp (revision == 3).

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <atomic>
#include <cmath>

namespace Pin {
constexpr int Up = 11, Down = 13, Left = 12, Right = 9, A = 14, B = 15, Menu = 21;
constexpr int Backlight = 8;   // active LOW (stock firmware drives it with an inverted PWM)
constexpr int Buzzer = 16;
constexpr int CalibVrefEn = 2;
constexpr int TftSck = 4, TftMosi = 5, TftDc = 6, TftRst = 7;
}

// ---------------------------------------------------------------- display

class BitDisplay : public lgfx::LGFX_Device {
	lgfx::Panel_ST7735S panel;
	lgfx::Bus_SPI bus;

public:
	BitDisplay(){
		auto b = bus.config();
		b.spi_host = SPI2_HOST;
		b.spi_mode = 0;
		b.freq_write = 40000000;
		b.freq_read = 16000000;
		b.spi_3wire = false;
		b.use_lock = true;
		b.dma_channel = SPI_DMA_CH_AUTO;
		b.pin_sclk = Pin::TftSck;
		b.pin_mosi = Pin::TftMosi;
		b.pin_miso = -1;
		b.pin_dc = Pin::TftDc;
		bus.config(b);
		panel.setBus(&bus);

		auto p = panel.config();
		p.pin_cs = -1;
		p.pin_rst = Pin::TftRst;
		p.pin_busy = -1;
		p.memory_width = 132;
		p.memory_height = 132;
		p.panel_width = 128;
		p.panel_height = 128;
		p.offset_x = 2;
		p.offset_y = 1;
		p.offset_rotation = 0;
		p.readable = false;
		p.invert = false;
		p.rgb_order = false;
		p.dlen_16bit = false;
		p.bus_shared = false;
		panel.config(p);
		setPanel(&panel);
	}
};

static constexpr int W = 128, H = 128;
static BitDisplay lcd;
static LGFX_Sprite canvas(&lcd);
static uint16_t fb[W * H];   // fractal pixels, byte-swapped RGB565 (sprite-native order)

static inline uint16_t swap16(uint16_t c){ return (uint16_t) ((c >> 8) | (c << 8)); }

// ---------------------------------------------------------------- palettes

struct Key { uint8_t pos, r, g, b; };

struct Palette {
	const char* name;
	uint16_t lut[256];
};

static Palette palettes[4] = { { "Classic" }, { "Fire" }, { "Ocean" }, { "Rainbow" } };
static constexpr int PaletteCount = 4;

static void buildPalette(Palette& pal, const Key* keys, int n){
	// keys sorted by pos, first pos 0, gradient wraps from last key back to first
	for(int i = 0; i < 256; i++){
		int k = 0;
		while(k + 1 < n && keys[k + 1].pos <= i) k++;
		const Key& a = keys[k];
		const Key& b = keys[(k + 1) % n];
		int span = (k + 1 < n ? b.pos : 256) - a.pos;
		float t = span > 0 ? (float) (i - a.pos) / span : 0.f;
		uint8_t r = a.r + (b.r - a.r) * t;
		uint8_t g = a.g + (b.g - a.g) * t;
		uint8_t bl = a.b + (b.b - a.b) * t;
		pal.lut[i] = swap16(lgfx::color565(r, g, bl));
	}
}

static void buildPalettes(){
	static const Key classic[] = { { 0, 0, 7, 100 }, { 64, 32, 107, 203 }, { 128, 237, 255, 255 },
								   { 172, 255, 170, 0 }, { 216, 0, 2, 0 } };
	static const Key fire[] = { { 0, 0, 0, 0 }, { 64, 128, 0, 0 }, { 128, 255, 96, 0 },
								{ 192, 255, 230, 64 }, { 224, 255, 255, 220 } };
	static const Key ocean[] = { { 0, 0, 10, 30 }, { 80, 0, 90, 140 }, { 150, 40, 200, 210 },
								 { 200, 220, 255, 255 }, { 230, 20, 60, 120 } };
	buildPalette(palettes[0], classic, 5);
	buildPalette(palettes[1], fire, 5);
	buildPalette(palettes[2], ocean, 5);
	for(int i = 0; i < 256; i++){   // HSV rainbow
		float h = i / 256.f * 6.f;
		int sector = (int) h;
		float f = h - sector;
		uint8_t q = 255 * (1 - f), t = 255 * f;
		uint8_t r, g, b;
		switch(sector){
			case 0: r = 255; g = t; b = 0; break;
			case 1: r = q; g = 255; b = 0; break;
			case 2: r = 0; g = 255; b = t; break;
			case 3: r = 0; g = q; b = 255; break;
			case 4: r = t; g = 0; b = 255; break;
			default: r = 255; g = 0; b = q; break;
		}
		palettes[3].lut[i] = swap16(lgfx::color565(r, g, b));
	}
}

// ================================================================ modes
// Four families share four renderers: escape-time (pan/zoom), density
// histograms (iterated maps / IFS / Buddhabrot), 3D flows (RK4 trails) and
// ray-marched distance estimators.

enum class Fam { Escape, Density, Flow, March };
enum EscF { E_MANDEL, E_JULIA, E_MORPH, E_SHIP, E_TRICORN, E_MULTI, E_NEWTON, E_LYAP, E_COUNT };
enum DenF { D_BUDDHA, D_CLIFF, D_DEJONG, D_HENON, D_IKEDA, D_TINK, D_GUMO, D_FERN, D_SIERP, D_COUNT };
enum FlowF { F_LORENZ, F_AIZAWA, F_THOMAS, F_ROSSLER, F_HALV, F_CHEN, F_COUNT };
enum MarF { M_BULB, M_MENGER, M_BOX, M_QJULIA, M_COUNT };

struct ModeDef { const char* name; Fam fam; int sub; };
static const ModeDef modes[] = {
	{ "Mandelbrot", Fam::Escape, E_MANDEL },     { "Julia", Fam::Escape, E_JULIA },
	{ "Julia morph", Fam::Escape, E_MORPH },     { "Burning Ship", Fam::Escape, E_SHIP },
	{ "Tricorn", Fam::Escape, E_TRICORN },       { "Multibrot", Fam::Escape, E_MULTI },
	{ "Newton z^3-1", Fam::Escape, E_NEWTON },   { "Lyapunov AB", Fam::Escape, E_LYAP },
	{ "Buddhabrot", Fam::Density, D_BUDDHA },    { "Clifford", Fam::Density, D_CLIFF },
	{ "De Jong", Fam::Density, D_DEJONG },       { "Henon", Fam::Density, D_HENON },
	{ "Ikeda", Fam::Density, D_IKEDA },          { "Tinkerbell", Fam::Density, D_TINK },
	{ "Gumowski-Mira", Fam::Density, D_GUMO },   { "Barnsley fern", Fam::Density, D_FERN },
	{ "Sierpinski", Fam::Density, D_SIERP },     { "Lorenz", Fam::Flow, F_LORENZ },
	{ "Aizawa", Fam::Flow, F_AIZAWA },           { "Thomas", Fam::Flow, F_THOMAS },
	{ "Rossler", Fam::Flow, F_ROSSLER },         { "Halvorsen", Fam::Flow, F_HALV },
	{ "Chen", Fam::Flow, F_CHEN },               { "Mandelbulb", Fam::March, M_BULB },
	{ "Menger sponge", Fam::March, M_MENGER },   { "Mandelbox", Fam::March, M_BOX },
	{ "Quaternion Julia", Fam::March, M_QJULIA },
};
static constexpr int ModeCount = sizeof(modes) / sizeof(modes[0]);

static int mode = 0;
static int paletteIdx = 0;
static bool paused = false;    // settings panel open
static int panelSel = 0;

static inline Fam fam(){ return modes[mode].fam; }
static inline int sub(){ return modes[mode].sub; }
static uint32_t now_ms(){ return millis(); }

// ---------------------------------------------------------------- escape-time state

struct View { double cx, cy, scale; };   // scale = width of the view in plane units

static const View escHome[E_COUNT] = {
	{ -0.6, 0.0, 3.0 }, { 0.0, 0.0, 3.2 }, { 0.0, 0.0, 3.2 }, { -0.5, 0.5, 3.2 },
	{ -0.3, 0.0, 4.0 }, { 0.0, 0.0, 3.2 }, { 0.0, 0.0, 3.0 }, { 3.0, 3.0, 2.0 },
};
static View escView[E_COUNT];
static constexpr double MaxScale = 8.0;
static constexpr double MinScale = 1e-12;   // double precision runs out around here
static double juliaRe = -0.6, juliaIm = 0.0;
static int iterBias = 0;
static int multiPow = 3;
static float morphTheta = 0, morphR = 0.7885f, morphSpeed = 0.015f;
static int lyapN = 120;

static View& curView(){ return escView[sub()]; }

static int autoIterations(double scale){
	int it = (int) (64 + 40.0 * std::log2(3.0 / scale)) + iterBias;
	return constrain(it, 16, 5000);
}

static constexpr double FloatLimit = 4e-6;   // pixel pitch where floats get blocky
static bool needsDouble(const View& v){ return v.scale / W < FloatLimit; }

// ---------------------------------------------------------------- density state

struct DenDef { const char* pn[4]; float def[4]; int np; };
static const DenDef denDefs[D_COUNT] = {
	{ { "", "", "", "" }, { 0, 0, 0, 0 }, 0 },                                  // Buddhabrot
	{ { "a", "b", "c", "d" }, { -1.4f, 1.6f, 1.0f, 0.7f }, 4 },                 // Clifford
	{ { "a", "b", "c", "d" }, { 1.641f, 1.902f, 0.316f, 1.525f }, 4 },          // De Jong
	{ { "a", "b", "", "" }, { 1.4f, 0.3f, 0, 0 }, 2 },                          // Henon
	{ { "u", "", "", "" }, { 0.918f, 0, 0, 0 }, 1 },                            // Ikeda
	{ { "a", "b", "c", "d" }, { 0.9f, -0.6013f, 2.0f, 0.5f }, 4 },              // Tinkerbell
	{ { "mu", "a", "b", "" }, { -0.496f, 0.008f, 0.05f, 0 }, 3 },               // Gumowski-Mira
	{ { "", "", "", "" }, { 0, 0, 0, 0 }, 0 },                                  // fern
	{ { "", "", "", "" }, { 0, 0, 0, 0 }, 0 },                                  // Sierpinski
};
static float dP[D_COUNT][4];
static float denZoom = 1.0f;
static int buddhaIter = 300;

struct CliffPreset { float a, b, c, d; };
static const CliffPreset cliffPresets[] = {
	{ -1.4f, 1.6f, 1.0f, 0.7f }, { 1.7f, 1.7f, 0.6f, 1.2f }, { 1.5f, -1.8f, 1.6f, 0.9f },
	{ -1.7f, 1.3f, -0.1f, -1.2f }, { -1.8f, -2.0f, -0.5f, -0.9f }, { -1.24f, -1.25f, -1.81f, -1.91f },
};
static constexpr int CliffPresetCount = sizeof(cliffPresets) / sizeof(cliffPresets[0]);
static int cliffPreset = 0;

static uint32_t hist[W * H];                 // hit counts (racy increments are fine)
static std::atomic<uint32_t> denPoints{ 0 };
static float orbitBuf[2][512][2];            // Buddhabrot orbits, one per worker

// ---------------------------------------------------------------- flow state

struct FlowDef { const char* pn[3]; float def[3]; float dt; float start[3]; int spf; };
static const FlowDef flowDefs[F_COUNT] = {
	{ { "sigma", "rho", "beta" }, { 10.0f, 28.0f, 8.0f / 3.0f }, 0.005f, { 0.1f, 0, 0 }, 6 },
	{ { "a", "d", "e" }, { 0.95f, 3.5f, 0.25f }, 0.01f, { 0.1f, 0, 0 }, 6 },
	{ { "b", "", "" }, { 0.208186f, 0, 0 }, 0.05f, { 0.1f, 0, 0 }, 6 },
	{ { "a", "b", "c" }, { 0.2f, 0.2f, 5.7f }, 0.02f, { 0.1f, 0, 0 }, 6 },
	{ { "a", "", "" }, { 1.89f, 0, 0 }, 0.004f, { -1.48f, -1.51f, 2.04f }, 6 },
	{ { "a", "b", "c" }, { 35.0f, 3.0f, 28.0f }, 0.0015f, { -10.0f, 0, 37.0f }, 8 },
};
static float fP[F_COUNT][3];
static float fDtMul = 1.0f;
static float fYaw = 0.6f, fPitch = 0.35f, fZoom = 1.0f;
static bool fAutoRotate = true;
static constexpr int TrailLen = 2400;
static float trail[TrailLen][3];
static int trailHead = 0, trailCount = 0;
static float fx, fy, fz;

// ---------------------------------------------------------------- march state

struct MarDef { float bound, dist; int iter; };
static const MarDef marDefs[M_COUNT] = {
	{ 1.25f, 2.6f, 6 }, { 1.75f, 3.4f, 4 }, { 7.0f, 12.0f, 10 }, { 1.6f, 3.0f, 10 },
};
static float mYaw = 0.7f, mPitch = 0.35f, mDist = 2.6f, boxScale = 2.0f;
static int mIter = 6, mSteps = 72;
static bool mAutoRotate = false;

static void resetAll(){
	for(int i = 0; i < E_COUNT; i++) escView[i] = escHome[i];
	for(int i = 0; i < D_COUNT; i++) memcpy(dP[i], denDefs[i].def, sizeof(dP[i]));
	for(int i = 0; i < F_COUNT; i++) memcpy(fP[i], flowDefs[i].def, sizeof(fP[i]));
}

// ================================================================ renderer jobs

enum class Kind { Escape, Density, March };

struct Job {
	Kind kind;
	int f;                  // formula within the family
	int step;               // progressive pass block size: 4, 2, 1
	bool full;              // render every pixel (no coarse-pass reuse)
	const uint16_t* lut;
	// escape time
	double x0, y0, pitch, jr, ji;
	bool useDouble;
	int maxIt, power;
	// density
	float p[4], cx, cy, k;
	// march
	float cam[3], fw[3], rt[3], up[3], bound, boxScale;
	int iter, steps;
};

static Job job;
static std::atomic<int> rowCounter{ 0 };
static std::atomic<int> workersDone{ 0 };
static std::atomic<bool> abortFlag{ false };
static TaskHandle_t workers[2];

static inline void fillBlock(int x, int y, int s, uint16_t c){
	for(int dy = 0; dy < s; dy++){
		uint16_t* row = &fb[(y + dy) * W + x];
		for(int dx = 0; dx < s; dx++) row[dx] = c;
	}
}

static inline uint16_t shade(uint16_t swappedColor, float k){
	uint16_t c = swap16(swappedColor);
	int r = ((c >> 11) & 31) * k, g = ((c >> 5) & 63) * k, b = (c & 31) * k;
	r = r > 31 ? 31 : r < 0 ? 0 : r;
	g = g > 63 ? 63 : g < 0 ? 0 : g;
	b = b > 31 ? 31 : b < 0 ? 0 : b;
	return swap16((uint16_t) ((r << 11) | (g << 5) | b));
}

// ---------------------------------------------------------------- escape-time pixels

template<typename T>
static inline uint16_t escPixel(const Job& j, T re, T im){
	const int maxIt = j.maxIt;
	int i = 0;
	switch(j.f){
		case E_MANDEL: {
			T xq = re - (T) 0.25, q = xq * xq + im * im;   // cardioid / period-2 bulb never escape
			if(q * (q + xq) <= (T) 0.25 * im * im) return 0;
			if((re + 1) * (re + 1) + im * im <= (T) 0.0625) return 0;
			T zx = 0, zy = 0, x2 = 0, y2 = 0;
			while(i < maxIt && x2 + y2 <= 4){ zy = 2 * zx * zy + im; zx = x2 - y2 + re; x2 = zx * zx; y2 = zy * zy; i++; }
			break;
		}
		case E_JULIA:
		case E_MORPH: {
			T zx = re, zy = im, x2 = zx * zx, y2 = zy * zy, cr = (T) j.jr, ci = (T) j.ji;
			while(i < maxIt && x2 + y2 <= 4){ zy = 2 * zx * zy + ci; zx = x2 - y2 + cr; x2 = zx * zx; y2 = zy * zy; i++; }
			break;
		}
		case E_SHIP: {
			T zx = 0, zy = 0, ci = -im;   // y flipped so the ship sits upright
			while(i < maxIt && zx * zx + zy * zy <= 4){
				T ax = zx < 0 ? -zx : zx, ay = zy < 0 ? -zy : zy;
				zy = 2 * ax * ay + ci;
				zx = ax * ax - ay * ay + re;
				i++;
			}
			break;
		}
		case E_TRICORN: {
			T zx = 0, zy = 0;
			while(i < maxIt && zx * zx + zy * zy <= 4){ T nx = zx * zx - zy * zy + re; zy = -2 * zx * zy + im; zx = nx; i++; }
			break;
		}
		case E_MULTI: {
			T zx = 0, zy = 0;
			while(i < maxIt && zx * zx + zy * zy <= 4){
				T px = zx, py = zy;
				for(int k = 1; k < j.power; k++){ T nx = px * zx - py * zy; py = px * zy + py * zx; px = nx; }
				zx = px + re;
				zy = py + im;
				i++;
			}
			break;
		}
		default: break;
	}
	return i >= maxIt ? 0 : j.lut[(i * 4) & 255];
}

static uint16_t newtonPixel(const Job& j, float zx, float zy){
	static const float rx[3] = { 1.0f, -0.5f, -0.5f }, ry[3] = { 0.0f, 0.8660254f, -0.8660254f };
	for(int i = 0; i < 48; i++){
		// z <- z - (z^3 - 1) / (3 z^2)
		float x2 = zx * zx, y2 = zy * zy;
		float fr = zx * (x2 - 3 * y2) - 1, fi = zy * (3 * x2 - y2);
		float dr = 3 * (x2 - y2), di = 6 * zx * zy;
		float den = dr * dr + di * di;
		if(den < 1e-12f) return 0;
		zx -= (fr * dr + fi * di) / den;
		zy -= (fi * dr - fr * di) / den;
		for(int r = 0; r < 3; r++){
			float ex = zx - rx[r], ey = zy - ry[r];
			if(ex * ex + ey * ey < 1e-6f) return shade(j.lut[(r * 85 + 30) & 255], 1.15f - i * 0.045f);
		}
	}
	return 0;
}

static uint16_t lyapPixel(const Job& j, float a, float b){
	if(a <= 0 || a > 4 || b <= 0 || b > 4) return 0;
	float x = 0.5f;
	for(int n = 0; n < 40; n++){ float r = (n & 1) ? b : a; x = r * x * (1 - x); }
	float sum = 0;
	for(int n = 0; n < j.maxIt; n++){
		float r = (n & 1) ? b : a;
		x = r * x * (1 - x);
		float d = fabsf(r * (1 - 2 * x));
		sum += logf(d < 1e-12f ? 1e-12f : d);
	}
	float lam = sum / j.maxIt;
	if(lam < 0){
		int idx = (int) (-lam * 140.0f);
		return j.lut[idx > 255 ? 255 : idx];
	}
	return swap16(lgfx::color565(0, 0, (uint8_t) fminf(lam * 160.0f, 120.0f)));
}

template<typename T>
static void renderEscapeRow(const Job& j, int y){
	const int s = j.step;
	const T im = (T) (j.y0 - y * j.pitch);
	for(int x = 0; x < W; x += s){
		if(!j.full && s < 4 && (x % (2 * s)) == 0 && (y % (2 * s)) == 0) continue;   // done in a coarser pass
		const T re = (T) (j.x0 + x * j.pitch);
		uint16_t c;
		if(j.f == E_NEWTON) c = newtonPixel(j, (float) re, (float) im);
		else if(j.f == E_LYAP) c = lyapPixel(j, (float) re, (float) im);
		else c = escPixel<T>(j, re, im);
		fillBlock(x, y, s, c);
	}
}

// ---------------------------------------------------------------- ray-marched distance estimators

static float deBulb(float px, float py, float pz, int iter, float* trap){
	// Mandelbulb power 8, trig-free (Inigo Quilez), y up; checked against the trig form
	float wx = px, wy = py, wz = pz, m = wx * wx + wy * wy + wz * wz, dz = 1.0f, t = m;
	for(int i = 0; i < iter; i++){
		float m2 = m * m, m4 = m2 * m2;
		dz = 8.0f * sqrtf(m4 * m2 * m) * dz + 1.0f;
		float x = wx, x2 = x * x, x4 = x2 * x2, y = wy, y2 = y * y, y4 = y2 * y2, z = wz, z2 = z * z, z4 = z2 * z2;
		float k3 = x2 + z2, k3_2 = k3 * k3, k3_4 = k3_2 * k3_2;
		float k2 = 1.0f / sqrtf(k3_4 * k3_2 * k3 + 1e-30f);
		float k1 = x4 + y4 + z4 - 6.0f * y2 * z2 - 6.0f * x2 * y2 + 2.0f * z2 * x2;
		float k4 = x2 - y2 + z2;
		wx = px + 64.0f * x * y * z * (x2 - z2) * k4 * (x4 - 6.0f * x2 * z2 + z4) * k1 * k2;
		wy = py + -16.0f * y2 * k3 * k4 * k4 + k1 * k1;
		wz = pz + -8.0f * y * k4 * (x4 * x4 - 28.0f * x4 * x2 * z2 + 70.0f * x4 * z4 - 28.0f * x2 * z2 * z4 + z4 * z4) * k1 * k2;
		m = wx * wx + wy * wy + wz * wz;
		if(m < t) t = m;
		if(m > 256.0f) break;
	}
	if(trap) *trap = sqrtf(t);
	return 0.25f * logf(m) * sqrtf(m) / dz;
}

static inline float fmod2(float a){ return a - 2.0f * floorf(a * 0.5f); }

static float deMenger(float x, float y, float z, int iter, float* trap){
	float qx = fabsf(x) - 1, qy = fabsf(y) - 1, qz = fabsf(z) - 1;
	float ox = fmaxf(qx, 0), oy = fmaxf(qy, 0), oz = fmaxf(qz, 0);
	float d = sqrtf(ox * ox + oy * oy + oz * oz) + fminf(fmaxf(qx, fmaxf(qy, qz)), 0.0f);
	float s = 1.0f, layer = 0;
	for(int m = 0; m < iter; m++){
		float ax = fmod2(x * s) - 1, ay = fmod2(y * s) - 1, az = fmod2(z * s) - 1;
		s *= 3.0f;
		float rx = fabsf(1 - 3 * fabsf(ax)), ry = fabsf(1 - 3 * fabsf(ay)), rz = fabsf(1 - 3 * fabsf(az));
		float da = fmaxf(rx, ry), db = fmaxf(ry, rz), dc = fmaxf(rz, rx);
		float c = (fminf(da, fminf(db, dc)) - 1.0f) / s;
		if(c > d){ d = c; layer = (m + 1.0f) / iter; }
	}
	if(trap) *trap = 0.15f + 0.8f * layer;
	return d;
}

static float deBox(float x, float y, float z, int iter, float scale, float* trap){
	float px = x, py = y, pz = z, dr = 1.0f, t = 1e9f;
	for(int i = 0; i < iter; i++){
		x = fminf(fmaxf(x, -1), 1) * 2 - x;   // box fold
		y = fminf(fmaxf(y, -1), 1) * 2 - y;
		z = fminf(fmaxf(z, -1), 1) * 2 - z;
		float r2 = x * x + y * y + z * z;     // sphere fold
		if(r2 < t) t = r2;
		if(r2 < 0.25f){ x *= 4; y *= 4; z *= 4; dr *= 4; }
		else if(r2 < 1.0f){ float k = 1.0f / r2; x *= k; y *= k; z *= k; dr *= k; }
		x = scale * x + px;
		y = scale * y + py;
		z = scale * z + pz;
		dr = dr * fabsf(scale) + 1.0f;
	}
	if(trap) *trap = fminf(sqrtf(t), 1.0f);
	return sqrtf(x * x + y * y + z * z) / fabsf(dr);
}

static float deQJulia(float x, float y, float z, int iter, float* trap){
	const float c0 = -0.291f, c1 = -0.399f, c2 = 0.339f, c3 = 0.437f;
	float a = x, b = y, c = z, d = 0, dq2 = 1.0f, q2 = a * a + b * b + c * c, t = q2;
	for(int i = 0; i < iter; i++){
		dq2 *= 4.0f * q2;
		float na = a * a - b * b - c * c - d * d + c0;
		float nb = 2 * a * b + c1, nc = 2 * a * c + c2, nd = 2 * a * d + c3;
		a = na; b = nb; c = nc; d = nd;
		q2 = a * a + b * b + c * c + d * d;
		if(q2 < t) t = q2;
		if(q2 > 16.0f) break;
	}
	if(trap) *trap = fminf(sqrtf(t), 1.0f);
	return 0.25f * sqrtf(q2 / dq2) * logf(q2);
}

static inline float de(const Job& j, float x, float y, float z, float* trap){
	switch(j.f){
		case M_MENGER: return deMenger(x, y, z, j.iter, trap);
		case M_BOX: return deBox(x, y, z, j.iter, j.boxScale, trap);
		case M_QJULIA: return deQJulia(x, y, z, j.iter, trap);
		default: return deBulb(x, y, z, j.iter, trap);
	}
}

static void renderMarchRow(const Job& j, int y){
	const int s = j.step;
	const float fov = 0.9f, R2 = j.bound * j.bound;
	for(int x = 0; x < W; x += s){
		if(s < 4 && (x % (2 * s)) == 0 && (y % (2 * s)) == 0) continue;
		float u = ((x + 0.5f * s) / W - 0.5f) * fov * 2, v = (0.5f - (y + 0.5f * s) / H) * fov * 2;
		float d[3];
		for(int i = 0; i < 3; i++) d[i] = j.fw[i] + u * j.rt[i] + v * j.up[i];
		float inv = 1.0f / sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		for(int i = 0; i < 3; i++) d[i] *= inv;
		const float* o = j.cam;
		float bq = o[0] * d[0] + o[1] * d[1] + o[2] * d[2];
		float cq = o[0] * o[0] + o[1] * o[1] + o[2] * o[2] - R2;
		float disc = bq * bq - cq;
		uint16_t bg = swap16(lgfx::color565(4, 6, 18 + y / 4));
		if(disc < 0){ fillBlock(x, y, s, bg); continue; }
		float sq = sqrtf(disc), t = -bq - sq, tmax = -bq + sq;
		if(t < 0) t = 0;
		bool hit = false;
		int n = 0;
		float trap = 1;
		for(; n < j.steps && t < tmax; n++){
			float dd = de(j, o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t, &trap);
			if(dd < 0.0008f * (t + 0.5f)){ hit = true; break; }
			t += dd;
		}
		if(!hit){ fillBlock(x, y, s, bg); continue; }
		float p[3] = { o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t };
		const float h = 0.0006f * (t + 0.5f);   // tetrahedral gradient of the DE
		float e1 = de(j, p[0] + h, p[1] - h, p[2] - h, nullptr);
		float e2 = de(j, p[0] - h, p[1] - h, p[2] + h, nullptr);
		float e3 = de(j, p[0] - h, p[1] + h, p[2] - h, nullptr);
		float e4 = de(j, p[0] + h, p[1] + h, p[2] + h, nullptr);
		float nx = e1 - e2 - e3 + e4, ny = -e1 - e2 + e3 + e4, nz = -e1 + e2 - e3 + e4;
		float nl = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz + 1e-20f);
		nx *= nl; ny *= nl; nz *= nl;
		float lx = -0.4f * j.rt[0] + 0.7f * j.up[0] - 0.6f * j.fw[0];
		float ly = -0.4f * j.rt[1] + 0.7f * j.up[1] - 0.6f * j.fw[1];
		float lz = -0.4f * j.rt[2] + 0.7f * j.up[2] - 0.6f * j.fw[2];
		float ll = 1.0f / sqrtf(lx * lx + ly * ly + lz * lz);
		float diff = fmaxf((nx * lx + ny * ly + nz * lz) * ll, 0.0f);
		float head = fmaxf(-(nx * d[0] + ny * d[1] + nz * d[2]), 0.0f);
		float ao = 1.0f - 0.7f * n / (float) j.steps;
		float k = (0.15f + 0.75f * diff + 0.35f * head) * ao;
		fillBlock(x, y, s, shade(j.lut[(int) (trap * 255.0f) & 255], k));
	}
}

// ---------------------------------------------------------------- density maps

static inline float frand01(uint32_t& s){
	s ^= s << 13; s ^= s >> 17; s ^= s << 5;
	return (s & 0xFFFFFF) / 16777216.0f;
}

static inline void dmap(int f, const float* p, float& x, float& y, uint32_t& s){
	switch(f){
		case D_CLIFF: { float nx = sinf(p[0] * y) + p[2] * cosf(p[0] * x); y = sinf(p[1] * x) + p[3] * cosf(p[1] * y); x = nx; break; }
		case D_DEJONG: { float nx = sinf(p[0] * y) - cosf(p[1] * x); y = sinf(p[2] * x) - cosf(p[3] * y); x = nx; break; }
		case D_HENON: { float nx = 1 - p[0] * x * x + y; y = p[1] * x; x = nx; break; }
		case D_IKEDA: {
			float t = 0.4f - 6.0f / (1 + x * x + y * y), ct = cosf(t), st = sinf(t);
			float nx = 1 + p[0] * (x * ct - y * st);
			y = p[0] * (x * st + y * ct);
			x = nx;
			break;
		}
		case D_TINK: { float nx = x * x - y * y + p[0] * x + p[1] * y; y = 2 * x * y + p[2] * x + p[3] * y; x = nx; break; }
		case D_GUMO: {
			float mu = p[0], a = p[1], b = p[2];
			float fxv = mu * x + 2 * (1 - mu) * x * x / (1 + x * x);
			float nx = y + a * (1 - b * y * y) * y + fxv;
			float fnx = mu * nx + 2 * (1 - mu) * nx * nx / (1 + nx * nx);
			y = -x + fnx;
			x = nx;
			break;
		}
		case D_FERN: {
			float r = frand01(s), nx, ny;
			if(r < 0.01f){ nx = 0; ny = 0.16f * y; }
			else if(r < 0.86f){ nx = 0.85f * x + 0.04f * y; ny = -0.04f * x + 0.85f * y + 1.6f; }
			else if(r < 0.93f){ nx = 0.2f * x - 0.26f * y; ny = 0.23f * x + 0.22f * y + 1.6f; }
			else{ nx = -0.15f * x + 0.28f * y; ny = 0.26f * x + 0.24f * y + 0.44f; }
			x = nx; y = ny;
			break;
		}
		case D_SIERP: {
			static const float vx[3] = { 0.0f, -0.866f, 0.866f }, vy[3] = { 1.0f, -0.5f, -0.5f };
			int v = (int) (frand01(s) * 3) % 3;
			x = (x + vx[v]) * 0.5f;
			y = (y + vy[v]) * 0.5f;
			break;
		}
		default: break;
	}
	if(!(x == x) || fabsf(x) > 1e6f || fabsf(y) > 1e6f){ x = frand01(s) * 0.2f; y = frand01(s) * 0.2f; }
}

static void runDensity(const Job& j, uint32_t seed, int wid){
	if(j.f == D_BUDDHA){
		float (*orb)[2] = orbitBuf[wid];
		const int maxIt = j.maxIt;
		while(!abortFlag.load(std::memory_order_relaxed)){
			for(int sample = 0; sample < 256; sample++){
				float cr = -2.0f + 3.0f * frand01(seed), ci = -1.5f + 3.0f * frand01(seed);
				float xq = cr - 0.25f, q = xq * xq + ci * ci;
				if(q * (q + xq) <= 0.25f * ci * ci || (cr + 1) * (cr + 1) + ci * ci <= 0.0625f) continue;
				float zx = 0, zy = 0;
				int n = 0;
				for(; n < maxIt && zx * zx + zy * zy <= 4.0f; n++){
					float nx = zx * zx - zy * zy + cr;
					zy = 2 * zx * zy + ci;
					zx = nx;
					if(n < 512){ orb[n][0] = zx; orb[n][1] = zy; }
				}
				if(n >= maxIt) continue;   // inside: not part of the Buddhabrot
				int m = n < 512 ? n : 512;
				for(int i = 0; i < m; i++){   // real axis vertical: the "Buddha" sits upright
					int px = (int) (W / 2 + orb[i][1] * j.k), py = (int) (H / 2 + (orb[i][0] + 0.4f) * j.k);
					if((unsigned) px < W && (unsigned) py < H) hist[py * W + px]++;
				}
				denPoints.fetch_add(m, std::memory_order_relaxed);
			}
		}
		return;
	}
	float x = 0.1f + frand01(seed) * 0.1f, y = 0.1f + frand01(seed) * 0.1f;
	for(int i = 0; i < 100; i++) dmap(j.f, j.p, x, y, seed);
	while(!abortFlag.load(std::memory_order_relaxed)){
		for(int n = 0; n < 4096; n++){
			dmap(j.f, j.p, x, y, seed);
			int px = (int) (W / 2 + (x - j.cx) * j.k), py = (int) (H / 2 - (y - j.cy) * j.k);
			if((unsigned) px < W && (unsigned) py < H) hist[py * W + px]++;
		}
		denPoints.fetch_add(4096, std::memory_order_relaxed);
	}
}

// ---------------------------------------------------------------- workers

static void workerTask(void* arg){
	const int id = (int) (uintptr_t) arg;
	for(;;){
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		const Job j = job;
		if(j.kind == Kind::Density){
			runDensity(j, 0x9E3779B9u * (id + 1) ^ esp_random(), id);
		}else{
			const int rows = H / j.step;
			while(!abortFlag.load(std::memory_order_relaxed)){
				int r = rowCounter.fetch_add(1);
				if(r >= rows) break;
				if(j.kind == Kind::March) renderMarchRow(j, r * j.step);
				else if(j.useDouble) renderEscapeRow<double>(j, r * j.step);
				else renderEscapeRow<float>(j, r * j.step);
			}
		}
		workersDone.fetch_add(1);
	}
}

static bool rendering = false;
static int passStep = 0;     // step of the pass in flight / last finished; 0 = nothing yet
static bool dirty = true;    // view changed, restart from the coarse pass
static bool needPresent = false;

static void launch(){
	abortFlag = false;
	rowCounter = 0;
	workersDone = 0;
	rendering = true;
	xTaskNotifyGive(workers[0]);
	xTaskNotifyGive(workers[1]);
}

static void stopWorkers(){
	if(!rendering) return;
	abortFlag = true;
	while(workersDone.load() < 2) vTaskDelay(1);
	rendering = false;
}

static void marchCamera(Job& j){
	float cp = cosf(mPitch), sp = sinf(mPitch), cy = cosf(mYaw), sy = sinf(mYaw);
	j.cam[0] = mDist * cp * sy;
	j.cam[1] = mDist * sp;
	j.cam[2] = mDist * cp * cy;
	float f[3] = { -j.cam[0], -j.cam[1], -j.cam[2] };
	float fl = 1.0f / sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
	for(float& v : f) v *= fl;
	float r[3] = { -f[2], 0, f[0] };   // right = forward x up(0,1,0)
	float rl = 1.0f / sqrtf(r[0] * r[0] + r[2] * r[2] + 1e-12f);
	r[0] *= rl; r[2] *= rl;
	float u[3] = { r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0] };
	memcpy(j.fw, f, sizeof(f));
	memcpy(j.rt, r, sizeof(r));
	memcpy(j.up, u, sizeof(u));
}

static void startPass(int step, bool full = false){
	job.step = step;
	job.full = full;
	job.lut = palettes[paletteIdx].lut;
	job.f = sub();
	if(fam() == Fam::March){
		job.kind = Kind::March;
		marchCamera(job);
		job.iter = mIter;
		job.steps = mSteps;
		job.bound = marDefs[sub()].bound;
		job.boxScale = boxScale;
	}else{
		const View& v = curView();
		job.kind = Kind::Escape;
		job.pitch = v.scale / W;
		job.x0 = v.cx - v.scale / 2 + job.pitch / 2;
		job.y0 = v.cy + v.scale / 2 - job.pitch / 2;
		job.jr = juliaRe;
		job.ji = juliaIm;
		if(sub() == E_MORPH){
			job.jr = morphR * cosf(morphTheta);
			job.ji = morphR * sinf(morphTheta);
		}
		job.useDouble = needsDouble(v) && sub() != E_NEWTON && sub() != E_LYAP;
		job.maxIt = sub() == E_LYAP ? lyapN : autoIterations(v.scale);
		job.power = multiPow;
	}
	passStep = step;
	launch();
}

/* Fit the density view: iterate the map once on this core and take its extent. */
static void startDensity(){
	memset(hist, 0, sizeof(hist));
	denPoints = 0;
	job.kind = Kind::Density;
	job.f = sub();
	job.lut = palettes[paletteIdx].lut;
	memcpy(job.p, dP[sub()], sizeof(job.p));
	if(sub() == D_BUDDHA){
		job.maxIt = buddhaIter;
		job.k = denZoom * (H - 4) / 3.0f;
	}else{
		uint32_t s = 12345;
		float x = 0.1f, y = 0.1f, x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
		for(int i = 0; i < 300; i++) dmap(sub(), job.p, x, y, s);
		for(int i = 0; i < 30000; i++){
			dmap(sub(), job.p, x, y, s);
			x0 = fminf(x0, x); x1 = fmaxf(x1, x); y0 = fminf(y0, y); y1 = fmaxf(y1, y);
		}
		job.cx = 0.5f * (x0 + x1);
		job.cy = 0.5f * (y0 + y1);
		float span = fmaxf(fmaxf(x1 - x0, y1 - y0), 1e-6f);
		job.k = denZoom * 0.92f * W / span;
	}
	passStep = 0;
	launch();
}

static void densityToFb(){
	uint32_t mx = 1;
	for(int i = 0; i < W * H; i++) if(hist[i] > mx) mx = hist[i];
	const float inv = 255.0f / logf(1.0f + mx);
	const uint16_t* lut = palettes[paletteIdx].lut;
	for(int i = 0; i < W * H; i++){
		uint32_t h = hist[i];
		fb[i] = h ? lut[(int) (logf(1.0f + h) * inv) & 255] : 0;
	}
}

// ---------------------------------------------------------------- 3D flows

static inline void flowDeriv(int f, const float* p, float x, float y, float z, float& dx, float& dy, float& dz){
	switch(f){
		case F_LORENZ: dx = p[0] * (y - x); dy = x * (p[1] - z) - y; dz = x * y - p[2] * z; break;
		case F_AIZAWA: {
			const float a = p[0], b = 0.7f, c = 0.6f, d = p[1], e = p[2], ff = 0.1f;
			dx = (z - b) * x - d * y;
			dy = d * x + (z - b) * y;
			dz = c + a * z - z * z * z / 3.0f - (x * x + y * y) * (1 + e * z) + ff * z * x * x * x;
			break;
		}
		case F_THOMAS: dx = sinf(y) - p[0] * x; dy = sinf(z) - p[0] * y; dz = sinf(x) - p[0] * z; break;
		case F_ROSSLER: dx = -y - z; dy = x + p[0] * y; dz = p[1] + z * (x - p[2]); break;
		case F_HALV: {
			const float a = p[0];
			dx = -a * x - 4 * y - 4 * z - y * y;
			dy = -a * y - 4 * z - 4 * x - z * z;
			dz = -a * z - 4 * x - 4 * y - x * x;
			break;
		}
		case F_CHEN: dx = p[0] * (y - x); dy = (p[2] - p[0]) * x - x * z + p[2] * y; dz = x * y - p[1] * z; break;
		default: dx = dy = dz = 0;
	}
}

static void flowReset(){
	const FlowDef& d = flowDefs[sub()];
	fx = d.start[0]; fy = d.start[1]; fz = d.start[2];
	trailHead = trailCount = 0;
}

static void flowStep(){
	const int f = sub();
	const float* p = fP[f];
	const float h = flowDefs[f].dt * fDtMul;
	float k1x, k1y, k1z, k2x, k2y, k2z, k3x, k3y, k3z, k4x, k4y, k4z;
	flowDeriv(f, p, fx, fy, fz, k1x, k1y, k1z);
	flowDeriv(f, p, fx + h / 2 * k1x, fy + h / 2 * k1y, fz + h / 2 * k1z, k2x, k2y, k2z);
	flowDeriv(f, p, fx + h / 2 * k2x, fy + h / 2 * k2y, fz + h / 2 * k2z, k3x, k3y, k3z);
	flowDeriv(f, p, fx + h * k3x, fy + h * k3y, fz + h * k3z, k4x, k4y, k4z);
	fx += h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x);
	fy += h / 6 * (k1y + 2 * k2y + 2 * k3y + k4y);
	fz += h / 6 * (k1z + 2 * k2z + 2 * k3z + k4z);
	if(!(fx == fx) || fabsf(fx) > 1e4f || fabsf(fy) > 1e4f || fabsf(fz) > 1e4f){ flowReset(); return; }
	trail[trailHead][0] = fx;
	trail[trailHead][1] = fy;
	trail[trailHead][2] = fz;
	trailHead = (trailHead + 1) % TrailLen;
	if(trailCount < TrailLen) trailCount++;
}

static inline void plot(int x, int y, uint16_t c){
	if((unsigned) x < W && (unsigned) y < H) fb[y * W + x] = c;
}

static void line(int x0, int y0, int x1, int y1, uint16_t c){
	int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1, err = dx + dy;
	for(int guard = 0; guard < 512; guard++){
		plot(x0, y0, c);
		if(x0 == x1 && y0 == y1) break;
		int e2 = 2 * err;
		if(e2 >= dy){ err += dy; x0 += sx; }
		if(e2 <= dx){ err += dx; y0 += sy; }
	}
}

static void flowFrame(){
	for(int i = 0; i < flowDefs[sub()].spf; i++) flowStep();
	if(fAutoRotate) fYaw += 0.008f;
	memset(fb, 0, sizeof(fb));
	if(trailCount < 2) return;
	// auto-fit: centre and scale from the trail's bounding box
	float mn[3] = { 1e9f, 1e9f, 1e9f }, mx[3] = { -1e9f, -1e9f, -1e9f };
	for(int n = 0; n < trailCount; n++)
		for(int a = 0; a < 3; a++){ mn[a] = fminf(mn[a], trail[n][a]); mx[a] = fmaxf(mx[a], trail[n][a]); }
	float c[3] = { 0.5f * (mn[0] + mx[0]), 0.5f * (mn[1] + mx[1]), 0.5f * (mn[2] + mx[2]) };
	float span = fmaxf(fmaxf(mx[0] - mn[0], mx[1] - mn[1]), fmaxf(mx[2] - mn[2], 1e-3f));
	const float k = fZoom * 0.8f * W / span;
	const float cy = cosf(fYaw), sy = sinf(fYaw), cp = cosf(fPitch), sp = sinf(fPitch);
	const uint16_t* lut = palettes[paletteIdx].lut;
	int px = 0, py = 0;
	for(int n = 0; n < trailCount; n++){
		int idx = (trailHead - trailCount + n + TrailLen) % TrailLen;
		float X = trail[idx][0] - c[0], Y = trail[idx][1] - c[1], Z = trail[idx][2] - c[2];
		float xr = cy * X + sy * Y, yr = -sy * X + cy * Y;
		float vy = cp * Z - sp * yr;
		int x = (int) (W / 2 + xr * k), y = (int) (H / 2 - vy * k);
		if(n){
			float age = (float) n / trailCount;   // 0 old .. 1 new
			line(px, py, x, y, shade(lut[(int) (age * 200 + 40) & 255], 0.25f + 0.9f * age));
		}
		px = x;
		py = y;
	}
	for(int dy = -1; dy <= 1; dy++)
		for(int dx = -1; dx <= 1; dx++) plot(px + dx, py + dy, swap16(TFT_WHITE));
}

// ================================================================ HUD / panel

static char toast[32] = "";
static uint32_t toastUntil = 0;

static void showToast(const char* msg){
	strlcpy(toast, msg, sizeof(toast));
	toastUntil = now_ms() + 1500;
	needPresent = true;
}

static void formatZoom(char* out, size_t n, double scale, double home){
	double z = home / scale;
	if(z < 1000) snprintf(out, n, "x%.1f", z);
	else snprintf(out, n, "x%.2e", z);
}

static const char* fmt(const char* f, ...){
	static char buf[48];
	va_list ap;
	va_start(ap, f);
	vsnprintf(buf, sizeof(buf), f, ap);
	va_end(ap);
	return buf;
}

enum RowId { R_MODE, R_ITER, R_POWER, R_MSPEED, R_MRAD, R_BITER, R_PRESET, R_PC, R_PD, R_P1, R_P2, R_P3,
			 R_DT, R_ROT, R_STEPS, R_BOXS, R_COLORS };
static int rowIds[12], nRows;

static void buildRows(){
	nRows = 0;
	rowIds[nRows++] = R_MODE;
	switch(fam()){
		case Fam::Escape:
			rowIds[nRows++] = R_ITER;
			if(sub() == E_MULTI) rowIds[nRows++] = R_POWER;
			if(sub() == E_MORPH){ rowIds[nRows++] = R_MSPEED; rowIds[nRows++] = R_MRAD; }
			break;
		case Fam::Density:
			if(sub() == D_BUDDHA) rowIds[nRows++] = R_BITER;
			if(sub() == D_CLIFF) rowIds[nRows++] = R_PRESET;
			if(denDefs[sub()].np >= 3) rowIds[nRows++] = R_PC;
			if(denDefs[sub()].np >= 4) rowIds[nRows++] = R_PD;
			break;
		case Fam::Flow:
			rowIds[nRows++] = R_P1;
			if(flowDefs[sub()].pn[1][0]) rowIds[nRows++] = R_P2;
			if(flowDefs[sub()].pn[2][0]) rowIds[nRows++] = R_P3;
			rowIds[nRows++] = R_DT;
			rowIds[nRows++] = R_ROT;
			break;
		case Fam::March:
			rowIds[nRows++] = R_ITER;
			rowIds[nRows++] = R_STEPS;
			if(sub() == M_BOX) rowIds[nRows++] = R_BOXS;
			rowIds[nRows++] = R_ROT;
			break;
	}
	rowIds[nRows++] = R_COLORS;
	if(panelSel >= nRows) panelSel = nRows - 1;
}

static void rowText(int id, char* out, size_t n){
	const int s = sub();
	switch(id){
		case R_MODE: snprintf(out, n, "mode  %s", modes[mode].name); break;
		case R_ITER:
			if(fam() == Fam::March) snprintf(out, n, "iter  %d", mIter);
			else if(s == E_LYAP) snprintf(out, n, "iter  %d", lyapN);
			else if(s == E_NEWTON) snprintf(out, n, "iter  48 (fixed)");
			else snprintf(out, n, "iter  %d", autoIterations(curView().scale));
			break;
		case R_POWER: snprintf(out, n, "power %d", multiPow); break;
		case R_MSPEED: snprintf(out, n, "speed %.3f", morphSpeed); break;
		case R_MRAD: snprintf(out, n, "rad   %.4f", morphR); break;
		case R_BITER: snprintf(out, n, "iter  %d", buddhaIter); break;
		case R_PRESET: snprintf(out, n, "preset %d/%d", cliffPreset + 1, CliffPresetCount); break;
		case R_PC: snprintf(out, n, "%-5s %+.3f", denDefs[s].pn[2], dP[s][2]); break;
		case R_PD: snprintf(out, n, "%-5s %+.3f", denDefs[s].pn[3], dP[s][3]); break;
		case R_P1: snprintf(out, n, "%-5s %.3f", flowDefs[s].pn[0], fP[s][0]); break;
		case R_P2: snprintf(out, n, "%-5s %.3f", flowDefs[s].pn[1], fP[s][1]); break;
		case R_P3: snprintf(out, n, "%-5s %.3f", flowDefs[s].pn[2], fP[s][2]); break;
		case R_DT: snprintf(out, n, "speed x%.2f", fDtMul); break;
		case R_ROT: snprintf(out, n, "rotate %s", (fam() == Fam::Flow ? fAutoRotate : mAutoRotate) ? "on" : "off"); break;
		case R_STEPS: snprintf(out, n, "steps %d", mSteps); break;
		case R_BOXS: snprintf(out, n, "scale %.2f", boxScale); break;
		case R_COLORS: snprintf(out, n, "colors %s", palettes[paletteIdx].name); break;
		default: out[0] = 0;
	}
}

static void viewChanged();
static void enterMode(int m);

static void rowChange(int id, int dir){
	const int s = sub();
	switch(id){
		case R_MODE: enterMode((mode + ModeCount + dir) % ModeCount); return;
		case R_ITER:
			if(fam() == Fam::March) mIter = constrain(mIter + dir, 2, 16);
			else if(s == E_LYAP) lyapN = constrain(lyapN + 20 * dir, 20, 1000);
			else iterBias += 32 * dir;
			break;
		case R_POWER: multiPow = constrain(multiPow + dir, 2, 8); break;
		case R_MSPEED: morphSpeed = constrain(morphSpeed + 0.005f * dir, 0.0f, 0.1f); break;
		case R_MRAD: morphR = constrain(morphR + 0.005f * dir, 0.3f, 1.2f); break;
		case R_BITER: buddhaIter = constrain(buddhaIter + 50 * dir, 50, 2000); break;
		case R_PRESET:
			cliffPreset = (cliffPreset + CliffPresetCount + dir) % CliffPresetCount;
			dP[D_CLIFF][0] = cliffPresets[cliffPreset].a; dP[D_CLIFF][1] = cliffPresets[cliffPreset].b;
			dP[D_CLIFF][2] = cliffPresets[cliffPreset].c; dP[D_CLIFF][3] = cliffPresets[cliffPreset].d;
			break;
		case R_PC: dP[s][2] += (s == D_GUMO ? 0.005f : 0.02f) * dir; break;
		case R_PD: dP[s][3] += 0.02f * dir; break;
		case R_P1: case R_P2: case R_P3: {
			int k = id - R_P1;
			float step = fmaxf(fabsf(flowDefs[s].def[k]) * 0.02f, 0.001f);
			fP[s][k] += step * dir;
			break;
		}
		case R_DT: fDtMul = constrain(fDtMul + 0.25f * dir, 0.25f, 4.0f); break;
		case R_ROT: if(fam() == Fam::Flow) fAutoRotate = !fAutoRotate; else mAutoRotate = !mAutoRotate; break;
		case R_STEPS: mSteps = constrain(mSteps + 8 * dir, 16, 200); break;
		case R_BOXS: boxScale = constrain(boxScale + 0.1f * dir, -3.0f, 3.0f); break;
		case R_COLORS: paletteIdx = (paletteIdx + PaletteCount + dir) % PaletteCount; break;
	}
	viewChanged();
}

static void resetMode(){
	const int s = sub();
	switch(fam()){
		case Fam::Escape:
			escView[s] = escHome[s];
			iterBias = 0;
			if(s == E_MORPH){ morphR = 0.7885f; morphSpeed = 0.015f; }
			break;
		case Fam::Density: memcpy(dP[s], denDefs[s].def, sizeof(dP[s])); denZoom = 1; break;
		case Fam::Flow:
			memcpy(fP[s], flowDefs[s].def, sizeof(fP[s]));
			fDtMul = 1; fZoom = 1; fYaw = 0.6f; fPitch = 0.35f;
			flowReset();
			break;
		case Fam::March:
			mYaw = 0.7f; mPitch = 0.35f; mDist = marDefs[s].dist; mIter = marDefs[s].iter; mSteps = 72; boxScale = 2.0f;
			break;
	}
	showToast("reset");
	viewChanged();
}

static void present(){
	if(fam() == Fam::Density) densityToFb();
	memcpy(canvas.getBuffer(), fb, sizeof(fb));
	canvas.setTextSize(1);

	if(paused){
		uint16_t* buf = (uint16_t*) canvas.getBuffer();
		for(int i = 0; i < W * H; i++){   // dim the picture behind the panel
			uint16_t c = swap16(buf[i]);
			buf[i] = swap16((c >> 2) & 0x39E7);
		}
		int y = 2;
		auto put = [&](uint32_t color, const char* line){
			canvas.setTextColor(color);
			canvas.drawString(line, 2, y);
			y += 10;
		};
		put(TFT_YELLOW, fmt("%d/%d %s", mode + 1, ModeCount, modes[mode].name));
		switch(fam()){
			case Fam::Escape: {
				const View& v = curView();
				put(TFT_WHITE, fmt("x %+.10f", v.cx));
				put(TFT_WHITE, fmt("y %+.10f", v.cy));
				char zoom[20];
				formatZoom(zoom, sizeof(zoom), v.scale, escHome[sub()].scale);
				put(TFT_WHITE, fmt("zoom %s %s", zoom, job.useDouble ? "dbl" : "flt"));
				break;
			}
			case Fam::Density:
				if(denDefs[sub()].np >= 2) put(TFT_WHITE, fmt("%s %+.3f %s %+.3f", denDefs[sub()].pn[0], dP[sub()][0],
															 denDefs[sub()].pn[1], dP[sub()][1]));
				else if(denDefs[sub()].np == 1) put(TFT_WHITE, fmt("%s %+.3f", denDefs[sub()].pn[0], dP[sub()][0]));
				put(TFT_WHITE, fmt("%.1fM points", denPoints.load() / 1e6f));
				break;
			case Fam::Flow: put(TFT_WHITE, fmt("%+.1f %+.1f %+.1f", fx, fy, fz)); break;
			case Fam::March: put(TFT_WHITE, fmt("dist %.2f yaw %.0f", mDist, mYaw * 57.3f)); break;
		}
		y += 2;
		buildRows();
		char row[32];
		for(int i = 0; i < nRows; i++){
			rowText(rowIds[i], row, sizeof(row));
			put(i == panelSel ? TFT_WHITE : 0x8410, fmt("%c%s", i == panelSel ? '>' : ' ', row));
		}
		y = H - 20;
		put(TFT_GREEN, "U/D sel L/R change");
		put(TFT_GREEN, "A reset  B close");
	}else{
		bool refining = (fam() == Fam::Escape || fam() == Fam::March) && sub() != E_MORPH && (rendering || passStep != 1);
		if(fam() == Fam::Escape && sub() == E_MORPH) refining = false;
		if(refining) canvas.fillRect(W - 4, 1, 3, 3, TFT_WHITE);
		if(toast[0] && now_ms() < toastUntil){
			int tw = canvas.textWidth(toast);
			canvas.fillRect(0, H - 11, tw + 4, 11, TFT_BLACK);
			canvas.setTextColor(TFT_WHITE);
			canvas.drawString(toast, 2, H - 9);
		}
	}
	canvas.pushSprite(0, 0);
}

// ================================================================ input

enum Btn { BUp, BDown, BLeft, BRight, BA, BB, BMenu, BtnCount };
static const int btnPins[BtnCount] = { Pin::Up, Pin::Down, Pin::Left, Pin::Right, Pin::A, Pin::B, Pin::Menu };

struct BtnState {
	bool stable = false;     // debounced: true = pressed
	bool raw = false;
	uint32_t rawSince = 0;
	uint32_t pressedAt = 0;
	uint32_t nextRepeat = 0;
	bool longFired = false;
};
static BtnState btns[BtnCount];

static constexpr uint32_t DebounceMs = 15;
static constexpr uint32_t RepeatDelayMs = 350;
static constexpr uint32_t MenuHoldMs = 700;

static void viewChanged(){
	dirty = true;
	needPresent = true;
	// let the quick coarse pass finish so held buttons still show a preview
	if(rendering && (job.kind == Kind::Density || passStep != 4)) abortFlag = true;
}

static void zoomBy(double f){
	View& v = curView();
	v.scale = constrain(v.scale * f, MinScale, MaxScale);
	char z[24];
	formatZoom(z, sizeof(z), v.scale, escHome[sub()].scale);
	showToast(z);
	viewChanged();
}

static void pan(double dx, double dy){
	View& v = curView();
	v.cx += dx * v.scale;
	v.cy += dy * v.scale;
	viewChanged();
}

static void enterMode(int m){
	stopWorkers();
	const int prev = mode;
	mode = m;
	if(modes[mode].fam == Fam::Escape && modes[mode].sub == E_JULIA && modes[prev].sub == E_MANDEL &&
	   modes[prev].fam == Fam::Escape){
		juliaRe = escView[E_MANDEL].cx;
		juliaIm = escView[E_MANDEL].cy;
		escView[E_JULIA] = escHome[E_JULIA];
		showToast(fmt("Julia %+.3f%+.3fi", juliaRe, juliaIm));
	}else{
		showToast(modes[mode].name);
	}
	if(fam() == Fam::Flow) flowReset();
	if(fam() == Fam::March && modes[prev].fam != Fam::March){ mDist = marDefs[sub()].dist; mIter = marDefs[sub()].iter; }
	else if(fam() == Fam::March){ mDist = marDefs[sub()].dist; mIter = marDefs[sub()].iter; }
	if(fam() == Fam::Density) denZoom = 1.0f;
	memset(fb, 0, sizeof(fb));
	passStep = 0;
	dirty = true;
	needPresent = true;
}

static void onAction(Btn b, bool repeat){
	if(paused){
		buildRows();
		switch(b){
			case BUp: panelSel = (panelSel + nRows - 1) % nRows; break;
			case BDown: panelSel = (panelSel + 1) % nRows; break;
			case BLeft: rowChange(rowIds[panelSel], -1); break;
			case BRight: rowChange(rowIds[panelSel], 1); break;
			case BA: if(!repeat) resetMode(); break;
			case BB: if(!repeat) paused = false; break;
			default: break;
		}
		needPresent = true;
		return;
	}
	constexpr double PanStep = 1.0 / 8;
	const int s = sub();
	switch(fam()){
		case Fam::Escape:
			switch(b){
				case BUp: pan(0, PanStep); break;
				case BDown: pan(0, -PanStep); break;
				case BLeft: pan(-PanStep, 0); break;
				case BRight: pan(PanStep, 0); break;
				case BA: zoomBy(1 / 1.5); break;
				case BB: zoomBy(1.5); break;
				default: break;
			}
			break;
		case Fam::Density: {
			const int np = denDefs[s].np;
			const float st = (s == D_GUMO) ? 0.002f : 0.01f;
			switch(b){
				case BLeft: if(np >= 1) dP[s][0] -= st; break;
				case BRight: if(np >= 1) dP[s][0] += st; break;
				case BUp: if(np >= 2) dP[s][1] += st; break;
				case BDown: if(np >= 2) dP[s][1] -= st; break;
				case BA: denZoom = fminf(denZoom * 1.25f, 30.0f); break;
				case BB: denZoom = fmaxf(denZoom / 1.25f, 0.3f); break;
				default: break;
			}
			if(np >= 2) showToast(fmt("%s %+.3f %s %+.3f", denDefs[s].pn[0], dP[s][0], denDefs[s].pn[1], dP[s][1]));
			else if(np == 1) showToast(fmt("%s %+.3f", denDefs[s].pn[0], dP[s][0]));
			viewChanged();
			break;
		}
		case Fam::Flow:
			switch(b){
				case BLeft: fYaw -= 0.12f; break;
				case BRight: fYaw += 0.12f; break;
				case BUp: fPitch = fminf(fPitch + 0.1f, 1.5f); break;
				case BDown: fPitch = fmaxf(fPitch - 0.1f, -1.5f); break;
				case BA: fZoom = fminf(fZoom * 1.15f, 8.0f); break;
				case BB: fZoom = fmaxf(fZoom / 1.15f, 0.3f); break;
				default: break;
			}
			break;
		case Fam::March:
			switch(b){
				case BLeft: mYaw -= 0.26f; break;
				case BRight: mYaw += 0.26f; break;
				case BUp: mPitch = fminf(mPitch + 0.17f, 1.4f); break;
				case BDown: mPitch = fmaxf(mPitch - 0.17f, -1.4f); break;
				case BA: mDist = fmaxf(mDist * 0.88f, marDefs[s].bound * 0.55f); break;
				case BB: mDist = fminf(mDist / 0.88f, marDefs[s].dist * 2.5f); break;
				default: break;
			}
			viewChanged();
			break;
	}
}

static void scanButtons(){
	const uint32_t now = now_ms();
	for(int i = 0; i < BtnCount; i++){
		BtnState& s = btns[i];
		bool raw = digitalRead(btnPins[i]) == LOW;
		if(raw != s.raw){
			s.raw = raw;
			s.rawSince = now;
		}
		if(s.raw != s.stable && now - s.rawSince >= DebounceMs){
			s.stable = s.raw;
			if(s.stable){
				s.pressedAt = now;
				s.longFired = false;
				s.nextRepeat = now + RepeatDelayMs;
				if(i != BMenu) onAction((Btn) i, false);
			}else if(i == BMenu && !s.longFired){
				if(paused){
					paused = false;
					needPresent = true;
				}else{
					enterMode((mode + 1) % ModeCount);
				}
			}
		}
		if(!s.stable) continue;

		if(i == BMenu){
			if(!s.longFired && now - s.pressedAt >= MenuHoldMs){
				s.longFired = true;
				paused = !paused;
				panelSel = 0;
				needPresent = true;
			}
			continue;
		}
		if(now >= s.nextRepeat){
			bool zoomBtn = i == BA || i == BB;
			bool repeatable = !paused || i == BLeft || i == BRight || i == BUp || i == BDown;
			if(repeatable) onAction((Btn) i, true);
			s.nextRepeat = now + (zoomBtn ? 180 : 110);
		}
	}
}

// ================================================================ setup / loop

void setup(){
	Serial.begin(115200);

	pinMode(Pin::Buzzer, OUTPUT);
	digitalWrite(Pin::Buzzer, LOW);
	pinMode(Pin::CalibVrefEn, OUTPUT);
	digitalWrite(Pin::CalibVrefEn, LOW);

	lcd.init();
	// configure buttons AFTER the display: lcd.init() claims GPIO13 (Down) as SPI MISO
	for(int p : btnPins) pinMode(p, INPUT_PULLUP);
	lcd.fillScreen(TFT_BLACK);
	pinMode(Pin::Backlight, OUTPUT);
	digitalWrite(Pin::Backlight, LOW);   // backlight on

	canvas.setColorDepth(16);
	canvas.createSprite(W, H);
	canvas.setFont(&lgfx::fonts::Font0);
	canvas.setTextDatum(TL_DATUM);

	buildPalettes();
	resetAll();
	memset(fb, 0, sizeof(fb));

	disableCore0WDT();   // the core-0 renderer runs flat out between frames
	xTaskCreatePinnedToCore(workerTask, "frac0", 6144, (void*) 0, 1, &workers[0], 0);
	xTaskCreatePinnedToCore(workerTask, "frac1", 6144, (void*) 1, 1, &workers[1], 1);

	showToast("Fractal Explorer");
}

void loop(){
	scanButtons();
	const uint32_t now = now_ms();

	switch(fam()){
		case Fam::Flow: {
			static uint32_t lastFrame = 0;
			dirty = false;
			if(now - lastFrame >= 33){
				lastFrame = now;
				flowFrame();
				needPresent = true;
			}
			break;
		}
		case Fam::Density: {
			static uint32_t lastShow = 0;
			if(dirty){
				dirty = false;
				stopWorkers();
				startDensity();
			}
			if(now - lastShow >= 120){
				lastShow = now;
				needPresent = true;
			}
			break;
		}
		default: {
			const bool morph = fam() == Fam::Escape && sub() == E_MORPH;
			if(rendering && workersDone.load() == 2){
				rendering = false;
				if(!abortFlag){
					needPresent = true;
					if(fam() == Fam::March && passStep == 1 && mAutoRotate){
						mYaw += 0.08f;
						dirty = true;
					}
				}else{
					passStep = 0;
				}
			}
			if(!rendering){
				if(morph){
					// one full frame per step; c walks around a circle
					if(!paused) morphTheta += morphSpeed;
					dirty = false;
					startPass(1, true);
				}else if(dirty){
					dirty = false;
					startPass(4);
				}else if(passStep == 4 || passStep == 2){
					startPass(passStep / 2);
				}
			}
			break;
		}
	}

	static bool toastShown = false;
	bool toastActive = toast[0] && now < toastUntil;
	if(toastShown && !toastActive) needPresent = true;   // clear an expired toast
	toastShown = toastActive;

	if(needPresent){
		needPresent = false;
		present();
	}

	vTaskDelay(pdMS_TO_TICKS(fam() == Fam::Flow ? 2 : 5));
}
