// UI 2.18 (the user, 2 Dec 2026: "can you rearrange the Project Summary section?"): the summary as one compact page.
// - At the top, one strip: the progress bar (n / 22 complete) and filter chips with their counts: All, Complete,
//   In progress, Pending.
// - The task table rearranged (theme.css lays each row out as a grid; the page's own cells are kept): Step, Task and
//   its overall status first, then a LEFT ARM block (image, region, status, approved setup) and a RIGHT ARM block,
//   each tinted, then the action. Smaller region images, so more tasks fit on the screen.
// - A COMPLETE task has View (its latest update, UI 2.17) beside Edit / Redo.

import { el } from './ctx.js';

const $ = (id) => document.getElementById(id);
let filter = 'all';
const FILTERS = [['all', 'All'], ['done', 'Complete'], ['progress', 'In progress'], ['pending', 'Pending']];

function kindOf(tr) {
  const overall = tr.children[10]?.textContent || '';
  if (/COMPLETE/.test(overall)) return 'done';
  if (/IN PROGRESS|CURRENT/.test(overall) || /IN PROGRESS/.test(tr.children[4]?.textContent + tr.children[8]?.textContent)) return 'progress';
  return 'pending';
}

function toolbar() {
  let bar = $('liteSumBar');
  if (bar) return bar;
  const card = document.querySelector('#view-project .summary-table-wrap');
  if (!card) return null;
  bar = el('div', { id: 'liteSumBar', class: 'lite-sum-bar' },
    el('div', { class: 'lite-sum-progress' }, el('div', { id: 'liteSumFill', class: 'lite-sum-fill' })),
    el('b', { id: 'liteSumText', class: 'lite-sum-text' }),
    el('div', { class: 'lite-sum-chips', role: 'group', 'aria-label': 'Show' },
      FILTERS.map(([k, name]) => el('button', { type: 'button', class: 'lite-sum-chip', 'data-k': k, 'aria-pressed': 'false',
        onclick: () => { filter = k; paint(); } }, name, el('span', { class: 'lite-sum-n', text: '' })))));
  card.before(bar);
  return bar;
}

function paint() {
  const rows = [...document.querySelectorAll('#summaryTable > tr')];
  const n = { all: rows.length, done: 0, progress: 0, pending: 0 };
  for (const tr of rows) {
    const k = kindOf(tr);
    tr.dataset.kind = k;
    n[k] += 1;
    tr.hidden = filter !== 'all' && filter !== k;
  }
  if (!toolbar()) return;
  $('liteSumFill').style.width = `${rows.length ? Math.round((100 * n.done) / rows.length) : 0}%`;
  $('liteSumText').textContent = `${n.done} / ${rows.length} tasks complete · ${n.progress} in progress`;
  for (const b of document.querySelectorAll('.lite-sum-chip')) {
    const on = b.dataset.k === filter;
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', String(on));
    b.querySelector('.lite-sum-n').textContent = ` ${n[b.dataset.k]}`;
  }
}

function actions() {
  for (const [i, tr] of [...document.querySelectorAll('#summaryTable > tr')].entries()) {
    const cell = tr.children[11];
    if (!cell || !completed[i] || cell.querySelector('.lite-sum-view')) continue;
    cell.prepend(el('button', { class: 'btn lite-sum-view', type: 'button', text: 'View', title: 'Open it to see its latest update',
      onclick: () => window.jumpTask(i) }));
  }
}

export function installSummary2() {
  const pageSummary = window.renderSummary;       // summary.js's (the Approved Setup), then the page's
  window.renderSummary = function renderSummary(...a) {
    const out = pageSummary.apply(this, a);
    actions();
    paint();
    return out;
  };
  document.querySelector('#view-project')?.classList.add('lite-sum-v2');
}
