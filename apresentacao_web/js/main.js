import Reveal from '../libs/reveal/dist/reveal.esm.js';
import RevealNotes from '../libs/reveal/plugin/notes/notes.esm.js';
import renderMathInElement from '../libs/katex/dist/contrib/auto-render.mjs';
import { SceneManager } from './sceneManager.js';
import { initAll3DSlides } from './slides.js';

function initKaTeX() {
  renderMathInElement(document.body, {
    delimiters: [
      { left: '$$', right: '$$', display: true },
      { left: '$', right: '$', display: false },
      { left: '\\(', right: '\\)', display: false },
      { left: '\\[', right: '\\]', display: true },
    ],
    throwOnError: false,
    strict: false,
  });
}

function initLightbox() {
  const modal = document.getElementById('lightbox-modal');
  const modalImg = document.getElementById('lightbox-img');
  const modalCap = document.getElementById('lightbox-caption');
  if (!modal || !modalImg || !modalCap) return;

  document.querySelectorAll('[data-lightbox]').forEach((wrap) => {
    wrap.addEventListener('click', (e) => {
      e.stopPropagation();
      const img = wrap.querySelector('img');
      if (!img) return;
      modalImg.src = img.src;
      modalCap.textContent = wrap.dataset.lightbox || '';
      modal.classList.add('open');
    });
  });

  modal.addEventListener('click', (e) => {
    e.stopPropagation();
    modal.classList.remove('open');
  });

  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && modal.classList.contains('open')) {
      modal.classList.remove('open');
    }
  });
}

document.addEventListener('DOMContentLoaded', async () => {
  initKaTeX();
  initLightbox();

  const sceneManager = new SceneManager();
  initAll3DSlides(sceneManager);

  // Botões de reset de câmera 3D
  document.querySelectorAll('[data-reset-cam]').forEach((btn) => {
    btn.addEventListener('pointerdown', (e) => e.stopPropagation());
    btn.addEventListener('click', (e) => {
      e.stopPropagation();
      const slideEl = btn.closest('section');
      if (slideEl) sceneManager.resetCamera(slideEl);
    });
  });

  const deck = new Reveal({
    width: 1280,
    height: 720,
    margin: 0.04,
    minScale: 0.2,
    maxScale: 2.0,
    center: false,
    hash: true,
    slideNumber: 'c/t',
    transition: 'fade',
    transitionSpeed: 'fast',
    controls: true,
    progress: true,
    pdfSeparateFragments: false,
    plugins: [RevealNotes],
  });

  await deck.initialize();

  if (sceneManager.isPrintPdf) {
    sceneManager.renderPrintSnapshots();
    return;
  }

  sceneManager.activateForSlide(deck.getCurrentSlide());
  deck.on('slidechanged', (event) => {
    sceneManager.activateForSlide(event.currentSlide);
  });
});
