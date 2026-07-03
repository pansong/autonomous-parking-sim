// berth — shared color tokens for the three.js side, theme-aware.
//
// CSS owns the HUD tokens (style.css :root + :root[data-theme="light"]).
// The 3D scene can't read CSS custom properties at module-init without a
// DOM round-trip, and three.js (r0.160) can't parse oklch() in
// MaterialColor.setStyle, so we mirror both palettes here as OKLCH tuples
// and convert the ACTIVE one to sRGB hex at module load.
//
// Theme selection: read `berth-theme` from localStorage once at load. The
// HUD toggle persists that key and reloads the page (see controls.js), so
// the scene is always built in the correct palette — no live re-theming.
//
// Keep these palettes in sync with the matching CSS blocks in style.css.

// ---------- OKLCH → sRGB hex ----------

function oklchToHex(L, C, hDeg) {
  const h = (hDeg * Math.PI) / 180;
  const a = C * Math.cos(h);
  const b = C * Math.sin(h);

  const L_ = L + 0.3963377774 * a + 0.2158037573 * b;
  const M_ = L - 0.1055613458 * a - 0.0638541728 * b;
  const S_ = L - 0.0894841775 * a - 1.2914855480 * b;

  const l = L_ * L_ * L_;
  const m = M_ * M_ * M_;
  const s = S_ * S_ * S_;

  let r =  4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s;
  let g = -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s;
  let bl = -0.0041960863 * l - 0.7034186147 * m + 1.7076147010 * s;

  const toSrgb = (x) =>
    x <= 0.0031308 ? 12.92 * x : 1.055 * Math.pow(x, 1 / 2.4) - 0.055;

  r  = Math.max(0, Math.min(1, toSrgb(r)));
  g  = Math.max(0, Math.min(1, toSrgb(g)));
  bl = Math.max(0, Math.min(1, toSrgb(bl)));

  const toByte = (x) => Math.round(x * 255);
  return (toByte(r) << 16) | (toByte(g) << 8) | toByte(bl);
}

// ---------- Palettes (OKLCH tuples [L, C, h]) ----------

const PALETTES = {
  dark: {
    bg:          [0.12, 0.005, 240],
    surface:     [0.20, 0.005, 240],
    surfaceElev: [0.24, 0.005, 240],
    line:        [0.34, 0.006, 240],
    lineStrong:  [0.42, 0.006, 240],
    text:        [0.95, 0.005, 240],
    text2:       [0.78, 0.005, 240],
    text3:       [0.62, 0.005, 240],
    signal:      [0.80, 0.17, 148],  // GO-green planned-path line (was amber 70)
    signalDim:   [0.52, 0.11, 148],
    closed:      [0.83, 0.13, 202],  // cyan driven-path line (mirrors HUD --closed)
    alert:       [0.60, 0.22,  15],
    ego:         [0.76, 0.012, 240],  // ego body: light slate (blue-grey), theme-aware
    parkedA:     [0.62, 0.005, 240],
    parkedB:     [0.48, 0.005, 240],
    // Ground reads as dark asphalt, not a void. Base lifted from 0.16; the
    // grid lines sit only ~0.10 L above it so the grid is a subtle
    // reference, not the dominant wireframe.
    groundBase:  [0.24, 0.004, 240],
    groundNoise: [0.30, 0.004, 240],
    wall:        [0.34, 0.005, 240],
    barrier:     [0.64, 0.13,  82],  // amber caution wall (signal is green now)
    caliper:     [0.45, 0.07,  30],
  },
  light: {
    bg:          [0.94, 0.004, 240],
    surface:     [0.985, 0.002, 240],
    surfaceElev: [0.96, 0.003, 240],
    line:        [0.84, 0.006, 240],
    lineStrong:  [0.72, 0.010, 240],
    text:        [0.24, 0.012, 240],
    text2:       [0.42, 0.012, 240],
    text3:       [0.56, 0.012, 240],
    signal:      [0.52, 0.16, 150],  // GO-green planned-path line (was amber 60)
    signalDim:   [0.64, 0.11, 150],
    closed:      [0.50, 0.13, 230],  // cyan driven-path line (mirrors HUD --closed)
    alert:       [0.52, 0.22,  25],
    ego:         [0.70, 0.013, 240],  // ego body: light slate (blue-grey), theme-aware
    parkedA:     [0.58, 0.010, 240],
    parkedB:     [0.46, 0.010, 240],
    // Light concrete with darker grid lines.
    groundBase:  [0.82, 0.004, 240],
    groundNoise: [0.76, 0.004, 240],
    wall:        [0.72, 0.005, 240],
    barrier:     [0.56, 0.14,  80],  // amber caution wall
    caliper:     [0.48, 0.12,  30],
  },
};

// Light-mode grid lines must be DARKER than the base; dark-mode lines
// LIGHTER. The texture builder (world.js) reads `line`/`lineStrong`, which
// already point the right direction within each palette.

function readTheme() {
  try {
    return localStorage.getItem('berth-theme') === 'light' ? 'light' : 'dark';
  } catch (_e) {
    return 'dark';
  }
}

export const THEME = readTheme();

const P = PALETTES[THEME];
export const TOKENS = Object.fromEntries(
  Object.entries(P).map(([k, [L, C, h]]) => [k, oklchToHex(L, C, h)]),
);

export { oklchToHex };
