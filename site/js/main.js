import { initPipeline } from './pipeline.js';
import { initController } from './controller.js';
import { initMissions } from './missions.js';
import { initHex } from './hex.js';

const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];

const sidebar = $('#nav');
$('#topbar').innerHTML = sidebar.innerHTML;
const links = $$('a', sidebar).concat($$('a', $('#topbar')));
const sections = $$('main > section');
const spy = new IntersectionObserver((entries) => {
  for (const e of entries) {
    if (!e.isIntersecting) continue;
    for (const a of links) a.classList.toggle('active', a.getAttribute('href') === '#' + e.target.id);
  }
}, { rootMargin: '-40% 0px -55% 0px' });
sections.forEach((s) => spy.observe(s));

const reveal = new IntersectionObserver((entries) => {
  for (const e of entries) if (e.isIntersecting) { e.target.classList.add('in'); reveal.unobserve(e.target); }
}, { rootMargin: '0px 0px -8% 0px' });
$$('.reveal').forEach((n) => reveal.observe(n));

$$('.tabs[data-tabs]').forEach((tabs) => {
  const panes = $$(`[data-pane="${tabs.dataset.tabs}"] [data-p]`);
  tabs.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    $$('button', tabs).forEach((x) => x.classList.toggle('on', x === b));
    panes.forEach((p) => { p.hidden = p.dataset.p !== b.dataset.t; p.classList.add('in'); });
  });
});

$$('pre.code button').forEach((b) => b.addEventListener('click', async () => {
  const text = b.parentElement.innerText.replace(/^copy\n?/, '').replace(/\s+#.*$/gm, '');
  await navigator.clipboard.writeText(text);
  b.textContent = 'copied';
  setTimeout(() => { b.textContent = 'copy'; }, 1400);
}));

initPipeline(document);
initController(document);
initMissions(document);
initHex(document);

let viewer = null;
let viewerLoading = null;
const mech = $('#viewer');
function loadViewer() {
  if (!viewerLoading) {
    viewerLoading = import('./viewer.js').then((m) => m.initViewer(document)).then((v) => { viewer = v; window.miraViewer = v; return v; }).catch((err) => {
      console.error(err);
      $('#viewer-loading').textContent = 'The 3D viewer needs WebGL, which is not available in this browser.';
    });
  }
  return viewerLoading;
}
new IntersectionObserver(([e]) => { if (e.isIntersecting) loadViewer(); }, { rootMargin: '600px' }).observe(mech);

$$('[data-focus]').forEach((row) => row.addEventListener('click', async () => {
  const v = viewer || await loadViewer();
  if (v) v.focus(row.dataset.focus);
}));
