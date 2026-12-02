// UI 2.17 (the user, 2 Dec 2026):
// - "If I completed the task, I can click it and view its latest update": a COMPLETE task in the queue opens as it is
//   (no Edit / Redo question first, nothing reopened) at Save & Review, its latest recording for the arm chosen; the
//   banner says it is complete and keeps Edit / Redo for changing it. Either arm can be looked at.
// - "Remove all the mandatory things on Region Teaching, except the pole and hand values and the UGV pose": the only
//   gate left is Prepare's (prepare.js missingForTeaching: the pole Applied, the hand Applied, the UGV standoff saved).
//   Gone: Setup & Safety's five checks as a lock on Region Teaching (they stay as a checklist; a move on the real robot
//   still asks its own confirmation), the arm lock until Real Test (the other arm, an earlier stage or another task can
//   be opened at any time; never while drag teaching runs), and the red stars but those three.

import { el } from './ctx.js';
import { leaveTask } from './progress.js';
import { teachingNow } from './teach.js';

const $ = (id) => document.getElementById(id);

function unlockArm() {
  if (teachingNow()) return;
  armSelectionLocked = false;                     // the page's own (index.html): the arm lock until Real Test
  if (typeof window.updateArmLockUI === 'function') window.updateArmLockUI();
  const sub = $('armRunSubtitle');                // the page's words of the lock, which is gone
  if (sub && /locked/i.test(sub.textContent)) sub.textContent = 'Choose LEFT or RIGHT here. You can switch arms at any time (not while drag teaching runs).';
}

function viewBanner(i) {
  const b = $('approvedEditBanner');
  if (!b) return;
  const words = b.querySelector('div');
  if (words) {
    words.replaceChildren(el('strong', { text: 'This task is complete: you are viewing its latest update.' }), el('br'),
      el('span', { text: 'Save & Review shows the latest recording of the arm chosen above (choose LEFT or RIGHT to see the '
        + 'other). Its other stages can be opened too. Nothing changes until you press Edit / Redo.' }));
  }
  b.style.display = completed[i] ? 'flex' : 'none';
}

async function viewCompleted(i) {
  if (Number(i) !== currentTask) leaveTask();     // the task left is kept, to be resumed
  unlockArm();
  window.loadTask(i);                             // the page's: shows the task, keeps it complete
  window.showView('teach');
  await window.setStage('review');
  viewBanner(i);
  window.toast(`${TASKS[i]?.label || 'Task'}: complete. Showing its latest update (Save & Review).`, 'good');
}

export function installFree() {
  window.isSetupReady = function isSetupReady() { return true; };     // Setup & Safety: a checklist, no longer a lock

  const pageStage = window.setStage;              // prepare.js's (its pole / hand / UGV gate), then the page's
  window.setStage = async function setStage(stage, ...rest) {
    unlockArm();
    const out = await pageStage.call(this, stage, ...rest);
    unlockArm();                                  // the page locks the arm on Drag & Teach
    return out;
  };

  const pageSelect = window.selectArm;
  window.selectArm = function selectArm(a) {
    if (teachingNow() && a !== selectedArm) {
      window.toast(`Drag teaching is running on the ${selectedArm.toUpperCase()} arm: press STOP DRAG first.`, 'warn');
      return undefined;
    }
    unlockArm();
    return pageSelect.call(this, a);
  };

  const pageJump = window.jumpTask;               // progress.js's (the task left kept and resumed)
  window.jumpTask = async function jumpTask(i) {
    i = Number(i);
    if (completed[i] && !teachingNow()) { await viewCompleted(i); return; }
    unlockArm();
    await pageJump.call(this, i);
  };

  const pageLoad = window.loadTask;               // the banner of a complete task, whenever it is shown
  window.loadTask = function loadTask(i) {
    const out = pageLoad.call(this, i);
    viewBanner(Number(i));
    return out;
  };
}
