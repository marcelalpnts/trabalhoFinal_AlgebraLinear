import * as THREE from 'three';
import { OrbitControls } from '../libs/three/examples/jsm/controls/OrbitControls.js';
import { WORKSPACE_LAYER } from './robot3d.js';

export class SceneManager {
  constructor() {
    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      alpha: true,
      preserveDrawingBuffer: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.autoClear = false;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.1;

    this.entries = new Map(); // slideEl -> entry
    this.activeEntry = null;
    this.rafId = null;
    this.lastTime = 0;
    this.elapsed = 0;
    this.isPrintPdf = window.location.search.includes('print-pdf');

    this._animate = this._animate.bind(this);
    this._onResize = this._onResize.bind(this);
    window.addEventListener('resize', this._onResize);
  }

  /**
   * Registra uma cena 3D associada a um <section> do Reveal.js.
   */
  register({ slideEl, stageEl, cameraPos = [4.2, 2.8, 9.6], target = [2.6, 1.8, 0], setup }) {
    const scene = new THREE.Scene();
    const w = Math.max(stageEl.clientWidth || 640, 320);
    const h = Math.max(stageEl.clientHeight || 420, 240);
    const camera = new THREE.PerspectiveCamera(42, w / h, 0.1, 100);
    camera.position.set(...cameraPos);

    const controls = new OrbitControls(camera, stageEl);
    controls.target.set(...target);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 3.5;
    controls.maxDistance = 24;
    controls.enabled = false;
    controls.update();

    // Impede que interações na cena 3D disparem navegação de slides do Reveal.js
    const stopNav = (e) => e.stopPropagation();
    for (const evt of ['pointerdown', 'mousedown', 'touchstart', 'wheel']) {
      stageEl.addEventListener(evt, stopNav, { passive: true });
    }

    const hooks = setup({ scene, camera, controls, stageEl }) || {};
    const entry = {
      slideEl,
      stageEl,
      scene,
      camera,
      controls,
      defaultCameraPos: [...cameraPos],
      defaultTarget: [...target],
      onUpdate: hooks.onUpdate || null,
      onEnter: hooks.onEnter || null,
      onLeave: hooks.onLeave || null,
    };

    this.entries.set(slideEl, entry);
    return entry;
  }

  activateForSlide(slideEl) {
    if (this.isPrintPdf) return;

    if (this.activeEntry && this.activeEntry.slideEl === slideEl) {
      this._resizeActive();
      return;
    }

    if (this.activeEntry) {
      this.activeEntry.controls.enabled = false;
      this.activeEntry.onLeave?.();
      this.activeEntry = null;
    }

    const next = this.entries.get(slideEl);
    if (!next) {
      this._stopLoop();
      return;
    }

    // Move o único canvas WebGL para o container do slide ativo
    next.stageEl.insertBefore(this.renderer.domElement, next.stageEl.firstChild);
    this.activeEntry = next;
    next.controls.enabled = true;
    this._resizeActive();
    next.onEnter?.();
    this._startLoop();
  }

  resetCamera(slideEl) {
    const entry = this.entries.get(slideEl);
    if (!entry) return;
    entry.camera.position.set(...entry.defaultCameraPos);
    entry.controls.target.set(...entry.defaultTarget);
    entry.controls.update();
  }

  renderPrintSnapshots() {
    if (!this.isPrintPdf) return;
    this._stopLoop();
    for (const entry of this.entries.values()) {
      const w = Math.max(entry.stageEl.clientWidth || 640, 560);
      const h = Math.max(entry.stageEl.clientHeight || 420, 380);
      this.renderer.setSize(w, h, false);
      entry.camera.aspect = w / h;
      entry.camera.updateProjectionMatrix();
      entry.onEnter?.();
      entry.onUpdate?.(0.016, 0.5);
      this._renderScene(entry.scene, entry.camera);
      const img = document.createElement('img');
      img.className = 'pdf-snapshot';
      img.alt = 'Render 3D do manipulador';
      img.src = this.renderer.domElement.toDataURL('image/png');
      entry.stageEl.insertBefore(img, entry.stageEl.firstChild);
    }
  }

  _resizeActive() {
    if (!this.activeEntry) return;
    const { stageEl, camera } = this.activeEntry;
    const rect = stageEl.getBoundingClientRect();
    const w = Math.max(Math.round(rect.width), 300);
    const h = Math.max(Math.round(rect.height), 220);
    this.renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }

  _renderScene(scene, camera) {
    this.renderer.clear();
    camera.layers.set(WORKSPACE_LAYER);
    this.renderer.render(scene, camera);

    this.renderer.clearDepth();
    camera.layers.set(0);
    this.renderer.render(scene, camera);
  }

  _onResize() {
    this._resizeActive();
  }

  _startLoop() {
    if (this.rafId !== null) return;
    this.lastTime = performance.now();
    this.rafId = requestAnimationFrame(this._animate);
  }

  _stopLoop() {
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
  }

  _animate(now) {
    if (!this.activeEntry) {
      this.rafId = null;
      return;
    }
    const dt = Math.min((now - this.lastTime) / 1000, 0.05);
    this.lastTime = now;
    this.elapsed += dt;

    const { scene, camera, controls, onUpdate } = this.activeEntry;
    onUpdate?.(dt, this.elapsed);
    controls.update();
    this._renderScene(scene, camera);

    this.rafId = requestAnimationFrame(this._animate);
  }
}
