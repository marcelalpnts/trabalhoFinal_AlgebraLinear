const results = [];
const frame = document.getElementById('deck');
const output = document.getElementById('result');
const waitFor = async (predicate, label, timeout = 15000) => {
  const start = Date.now();
  while (!predicate()) {
    if (Date.now() - start > timeout) throw new Error(`Tempo esgotado: ${label}`);
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
};
const check = (condition, message) => {
  if (!condition) throw new Error(message);
};
const pause = (ms = 180) => new Promise((resolve) => setTimeout(resolve, ms));

(async () => {
  try {
    await waitFor(() => frame.contentWindow.location.pathname.endsWith('/apresentacao_web/index.html'), 'navegação do iframe para a apresentação');
    const win = frame.contentWindow;
    const doc = frame.contentDocument;
    await waitFor(() => doc.querySelector('.reveal.ready'), `inicialização Reveal; classes=${doc.querySelector('.reveal')?.className || 'sem .reveal'}; texto=${doc.body.innerText.slice(0, 180)}; módulos=${doc.defaultView.performance.getEntriesByType('resource').filter((entry) => entry.name.endsWith('.js')).map((entry) => entry.name.split('/').slice(-2).join('/')).join(',')}`);
    await waitFor(() => doc.querySelector('.slides section.present'), 'slide atual Reveal');
    results.push('Reveal inicializa a sequência de slides');

    const ids = [...doc.querySelectorAll('.slides > section')].map((slide) => slide.id);
    check(ids.length === 13 && new Set(ids).size === ids.length, `Esperados 13 slides com IDs únicos; recebidos ${ids.length}`);
    const stages = [...doc.querySelectorAll('[id^="stage-"]')].map((stage) => stage.id);
    check(stages.length === 8 && new Set(stages).size === stages.length, 'IDs das cenas WebGL foram alterados ou duplicados.');
    results.push('Sumário e IDs das cenas são únicos');

    await waitFor(() => doc.querySelectorAll('.katex').length > 0, 'renderização KaTeX');
    check(doc.querySelectorAll('aside.notes').length === 13, 'Notas dos slides não estão presentes.');
    results.push('KaTeX e notas do apresentador estão presentes');

    doc.dispatchEvent(new win.KeyboardEvent('keydown', { key: 'o', code: 'KeyO', keyCode: 79, which: 79, bubbles: true }));
    await waitFor(() => doc.querySelector('.reveal').classList.contains('overview'), 'visão geral por teclado');
    doc.dispatchEvent(new win.KeyboardEvent('keydown', { key: 'o', code: 'KeyO', keyCode: 79, which: 79, bubbles: true }));
    await waitFor(() => !doc.querySelector('.reveal').classList.contains('overview'), 'retorno da visão geral');
    results.push('Visão geral Reveal pode ser alternada pelo teclado');

    const tocTarget = doc.querySelector('.toc-card[href="#/slide-2"]');
    check(Boolean(tocTarget), 'Destino de sumário para contextualização ausente.');
    tocTarget.click();
    await waitFor(() => doc.querySelector('#slide-2').classList.contains('present'), 'navegação do sumário');
    check(doc.querySelector('.slide-number')?.textContent.includes('13'), 'Total de slides não foi atualizado após inserir o sumário.');
    check(doc.querySelector('.progress span') && doc.querySelector('.slide-number')?.textContent.includes('13'), 'Barra de progresso ou número de slides ausente.');
    results.push('Link nomeado do sumário, progresso e numeração Reveal funcionam');

    doc.querySelector('.toc-card[href="#/slide-6"]').click();
    await waitFor(() => doc.querySelector('#slide-6').classList.contains('present'), 'navegação para cinemática direta');
    const coordinateBadge = doc.getElementById('s6-end-coords');
    const originalCoordinates = coordinateBadge.textContent;
    const slider = doc.getElementById('s6-t1');
    slider.value = '60';
    slider.dispatchEvent(new win.Event('input', { bubbles: true }));
    check(coordinateBadge.textContent !== originalCoordinates, 'Slider não atualizou a telemetria da cinemática direta.');
    doc.getElementById('s6-reset').click();
    check(slider.value === '45', 'Botão de reset não restaurou a pose padrão.');
    doc.querySelector('#slide-6 [data-reset-cam]').click();
    results.push('Slider, telemetria, reset e controle de câmera funcionam');

    win.location.hash = '#/slide-7';
    await waitFor(() => doc.querySelector('#slide-7').classList.contains('present'), 'navegação para não comutatividade');
    doc.querySelector('#slide-7 [data-comm-mode="inverted"]').click();
    check(doc.getElementById('s7-status').textContent.includes('Ordem Invertida'), 'Demonstração de não comutatividade não atualizou.');
    results.push('Controle da demonstração de composição funciona');

    win.location.hash = '#/slide-8';
    await waitFor(() => doc.querySelector('#slide-8').classList.contains('present'), 'navegação para IK');
    doc.querySelector('#slide-8 [data-ik-preset="7.0,1.0"]').click();
    check(doc.getElementById('s8-status').textContent.includes('Configuração singular'), 'Preset da singularidade não atualizou a telemetria.');
    doc.querySelector('#slide-8 [data-ik-branch="down"]').click();
    check(doc.getElementById('s8-angles').textContent.includes('θ₂'), 'Alternância de ramo IK falhou.');
    results.push('Presets IK, singularidade e seleção de ramo funcionam');

    check(doc.querySelectorAll('canvas').length === 1, `Esperado um canvas WebGL compartilhado; recebidos ${doc.querySelectorAll('canvas').length}.`);
    results.push('SceneManager mantém um canvas WebGL compartilhado');

    output.textContent = `PRESENTATION_TESTS_PASSED:${results.length}\n${results.join('\n')}`;
  } catch (error) {
    output.textContent = `PRESENTATION_TESTS_FAILED:${results.length}\n${results.join('\n')}\n${error.stack || error}`;
  }
})();
