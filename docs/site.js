'use strict';

const byId = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];

// Keep both blocks readable if scripts are disabled.
const engines = all('[data-engine]');
const world = byId('world');
const combined = byId('combined');
const maps = all('[data-world]');
let engine = 'gazebo';
function showLaunch() {
  for (const button of engines) {
    const current = button.dataset.engine === engine;
    button.setAttribute('aria-pressed', String(current));
    const block = byId(button.dataset.engine);
    block.hidden = !current;
    block.querySelector('span').textContent = combined.checked ? 'all' : button.dataset.engine;
  }
  for (const name of all('#commands em')) name.textContent = world.value;
  for (const map of maps) {
    const current = map.dataset.world === world.value;
    map.toggleAttribute('hidden', !current);
    if (current) {
      byId('spec').textContent = map.dataset.size + (engine === 'mujoco' ? ' · CPU LiDAR' : '');
    }
  }
  resetCopy(document.querySelector('[data-copy="commands"]'));
}
for (const button of engines) {
  button.addEventListener('click', () => {
    engine = button.dataset.engine;
    showLaunch();
  });
}
world.addEventListener('change', showLaunch);
combined.addEventListener('change', showLaunch);
window.addEventListener('pageshow', showLaunch);

// A local file or a restrictive browser may deny clipboard access.
const timers = new WeakMap();
function resetCopy(button) {
  clearTimeout(timers.get(button));
  button.querySelector('span').textContent = button.dataset.label;
}
for (const button of all('[data-copy]')) {
  const label = button.querySelector('span');
  button.dataset.label = label.textContent;
  button.hidden = false;
  button.addEventListener('click', async () => {
    const target = button.dataset.copy === 'commands'
      ? byId(engine).querySelector('code') : byId('bibtex');
    resetCopy(button);
    try {
      await navigator.clipboard.writeText(target.textContent);
      label.textContent = 'Copied';
    } catch {
      const selection = window.getSelection();
      const range = document.createRange();
      range.selectNodeContents(target);
      selection.removeAllRanges();
      selection.addRange(range);
      label.textContent = 'Selected';
    }
    timers.set(button, setTimeout(() => resetCopy(button), 2400));
  });
}
showLaunch();
document.querySelector('.controls').hidden = false;
document.querySelector('.world').hidden = false;
byId('build-note').hidden = true;
document.querySelector('.combined').hidden = false;

// Keep the original fragment URLs useful when arriving from another page.
function reveal(hash) {
  const target = byId(hash.slice(1));
  const section = target?.closest('.notes details');
  if (section) {
    section.open = true;
    target.scrollIntoView({ block: 'start' });
  }
}
window.addEventListener('hashchange', () => reveal(location.hash));
for (const link of all('a[href="#citation"]')) {
  link.addEventListener('click', () => { byId('citation').open = true; });
}
reveal(location.hash);

// Preserve the direct MP4 link when native dialogs are unavailable.
const demo = byId('demo');
if (typeof demo.showModal === 'function') {
  const video = demo.querySelector('video');
  const chapters = all('[data-time]');
  const watch = byId('watch');
  const play = () => video.play().catch(() => { /* Native controls remain available. */ });
  watch.setAttribute('aria-haspopup', 'dialog');
  watch.addEventListener('click', event => {
    if (event.ctrlKey || event.shiftKey || event.altKey || event.metaKey) return;
    event.preventDefault();
    demo.showModal();
    demo.scrollTop = 0;
    play();
  });
  demo.querySelector('.close').addEventListener('click', () => demo.close());
  demo.addEventListener('click', event => {
    if (event.target === demo) demo.close();
  });
  demo.addEventListener('close', () => {
    video.pause();
    watch.focus({ preventScroll: true });
  });
  for (const chapter of chapters) {
    chapter.addEventListener('click', () => {
      video.currentTime = Number(chapter.dataset.time);
      play();
    });
  }
  function markChapter() {
    const elapsed = video.currentTime;
    chapters.forEach((chapter, i) => {
      const next = chapters[i + 1];
      if (elapsed >= Number(chapter.dataset.time) && (!next || elapsed < Number(next.dataset.time))) {
        chapter.setAttribute('aria-current', 'true');
      } else {
        chapter.removeAttribute('aria-current');
      }
    });
  }
  video.addEventListener('timeupdate', markChapter);
  video.addEventListener('seeked', markChapter);
}
