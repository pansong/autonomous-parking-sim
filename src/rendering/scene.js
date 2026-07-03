import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { ShaderPass } from 'three/addons/postprocessing/ShaderPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { FXAAShader } from 'three/addons/shaders/FXAAShader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { TOKENS } from './tokens.js';

// berth — scene setup.
//
// Lighting rig: a cool overhead key, a low-intensity hemisphere fill, and a
// dim rim from the opposite back. No warm sun, no atmospheric fog, no
// generic AmbientLight — those produced a "sunny outdoor" feel that fights
// the instrument-aesthetic HUD.
//
// `buildScene(canvas)` returns `{ renderer, scene, camera, controls, onResize }`
// — the same shape main.js expects.

export function buildScene(canvas) {
  const renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  // Exposure compensates for the cool-only lighting rig (no warm sun, no
  // AmbientLight). 1.25 lifts mid-tones into the visible range without
  // blowing the bright lane stripes or the signal-colored trajectory.
  renderer.toneMappingExposure = 1.25;

  const scene = new THREE.Scene();
  // Background tracks the CSS --bg token via the shared tokens module.
  scene.background = new THREE.Color(TOKENS.bg);
  // No fog — atmospheric depth fights the instrumentation register.

  // Image-based lighting: a prefiltered studio environment gives every PBR
  // surface realistic reflections + soft ambient irradiance. This is the
  // primary "wireframe → rendered" lever — car paint, glass, and wheels now
  // have something to reflect. The background stays the themed flat color;
  // only reflections/ambient come from the env (we don't set scene.background
  // to the env).
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

  const camera = new THREE.PerspectiveCamera(
    50,
    canvas.clientWidth / canvas.clientHeight,
    0.1,
    200,
  );
  camera.position.set(12, 16, 18);
  camera.lookAt(0, 0, 0);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 6;
  controls.maxDistance = 60;
  controls.maxPolarAngle = Math.PI / 2 - 0.05;
  controls.target.set(0, 0, 0);

  // --- Lights ---------------------------------------------------------
  // The plan called for "cool key + hemi only, no ambient". That left sides
  // and undercarriages near-black in practice — every test screenshot has
  // come back with "I can't see the cars". The compromise: keep the key
  // dominant for shaping and the hemi for sky/ground bias, but add a low
  // AmbientLight so all surfaces have a uniform floor of illumination.
  // Visibility wins.

  // Key: cool overhead directional, carries shaping + casts the main shadow.
  const key = new THREE.DirectionalLight(0xf3f6fb, 1.1);
  key.position.set(8, 24, 6);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.camera.left = -22;
  key.shadow.camera.right = 22;
  key.shadow.camera.top = 22;
  key.shadow.camera.bottom = -22;
  key.shadow.camera.near = 1;
  key.shadow.camera.far = 70;
  key.shadow.bias = -0.0004;
  key.shadow.normalBias = 0.02;
  scene.add(key);

  // Hemisphere fill — reduced now that the IBL environment supplies most of
  // the ambient irradiance; the hemi just keeps a faint sky/ground bias.
  const hemi = new THREE.HemisphereLight(0xc5cdd6, 0x202327, 0.25);
  scene.add(hemi);

  // Tiny ambient floor — IBL carries the rest.
  const ambient = new THREE.AmbientLight(0xa8b0bc, 0.10);
  scene.add(ambient);

  // Rim from the opposite back, low intensity. Gives the ego silhouette a
  // hairline highlight against the dark background.
  const rim = new THREE.DirectionalLight(0x6a7892, 0.20);
  rim.position.set(-12, 14, -10);
  scene.add(rim);

  // --- Post-processing -----------------------------------------------
  // EffectComposer + RenderPass + FXAA. FXAA is a screen-space, single-
  // pass anti-aliasing that's cheap (~5 % of frame cost) and meaningfully
  // smooths the sub-pixel jaggies on the hairline trajectory line and the
  // ego-car silhouette against the dark background. No bloom (would
  // soften the instrumentation register), no vignette.
  //
  // main.js's RAF loop calls `renderer.render(scene, camera)` and main.js
  // is frozen — so we override the renderer's `render` method to route
  // through the composer transparently. The signature ignored args are
  // intentional: composer already holds scene + camera via its RenderPass.
  const composer = new EffectComposer(renderer);
  composer.addPass(new RenderPass(scene, camera));
  const fxaaPass = new ShaderPass(FXAAShader);
  composer.addPass(fxaaPass);
  // Subtle bloom on bright highlights only (high threshold, low strength) —
  // gives reflections and lights a gentle "rendered" glow without washing
  // the scene out. Runs in linear space, before OutputPass.
  const bloomPass = new UnrealBloomPass(
    new THREE.Vector2(canvas.clientWidth, canvas.clientHeight),
    0.35, // strength
    0.6,  // radius
    0.85, // threshold — only the brightest pixels bloom
  );
  composer.addPass(bloomPass);
  // OutputPass applies the renderer's tone-mapping + sRGB color-space
  // conversion at the end of the chain. Without it, intermediate passes
  // work in linear space and the final canvas comes out perceptibly
  // darker than direct `renderer.render(scene, camera)` would yield.
  composer.addPass(new OutputPass());

  function setFxaaResolution(w, h) {
    const pr = renderer.getPixelRatio();
    fxaaPass.material.uniforms.resolution.value.set(1 / (w * pr), 1 / (h * pr));
  }

  // Patch the renderer's render method so main.js's frozen call site
  // `renderer.render(scene, camera)` runs the composer instead.
  //
  // Reentrancy guard: composer.render() internally invokes
  // RenderPass.render(), which calls `this.renderer.render(scene, camera)`
  // — i.e. our overridden method. Without the guard that's infinite
  // recursion. When the call comes from inside the composer (the flag is
  // set), we delegate straight to the original WebGLRenderer.render. When
  // it comes from main.js's RAF loop (the flag is clear), we route the
  // frame through the composer.
  const originalRender = renderer.render.bind(renderer);
  let composing = false;
  renderer.render = function (sceneArg, cameraArg) {
    if (composing) {
      originalRender(sceneArg, cameraArg);
      return;
    }
    composing = true;
    try {
      composer.render();
    } finally {
      composing = false;
    }
  };

  function onResize() {
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    renderer.setSize(w, h, false);
    composer.setSize(w, h);
    bloomPass.setSize(w, h);
    setFxaaResolution(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  // The canvas is a CSS-grid cell now (not full-window), so size off ITS box.
  // A ResizeObserver tracks the cell's own resize — including layout-driven
  // changes (e.g. the rail) a window 'resize' would miss — and fires once on
  // observe for the initial sizing.
  const sceneResizeObserver = new ResizeObserver(onResize);
  sceneResizeObserver.observe(canvas);
  onResize();

  return { renderer, scene, camera, controls, onResize };
}
