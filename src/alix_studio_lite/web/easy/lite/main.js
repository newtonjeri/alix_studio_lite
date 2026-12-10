// ALIX Studio Lite's bridge for the designer's page (web/index.html, V19 Project Manager). UI 2.0 (ASL NG): ng.js.
//
// The page is the designer's file, unchanged; it runs first and shows its log-in screen. This
// module then replaces the page's template functions with versions that use the backend, one
// group per file. docs/UI_CONTRACT.md lists every replaced function and what is still a
// template. Each install function keeps the page's own screen updates and adds the backend call.

import { installActivity } from './activity.js';
import { installAdvanced, installAdvancedRuns } from './advanced.js';
import { installCalibration } from './calibration.js';
import { installConnection } from './connection.js';
import { installPerf } from './perf.js';
import { installAlerts } from './alerts.js';
import { installAuth } from './auth.js';
import { installBrand } from './brand.js';
import { installDataManagement } from './datamgmt.js';
import { installFixes } from './fixes.js';
import { installFolder } from './folder.js';
import { installFree } from './free.js';
import { installFullSeq } from './fullseq.js';
import { installLayout } from './layout.js';
import { installManage } from './manage.js';
import { installNeighbours } from './neighbours.js';
import { installNg } from './ng.js';
import { installNotify } from './notify.js';
import { installOptimize } from './optimize.js';
import { installPlacement } from './placement.js';
import { installPrepare } from './prepare.js';
import { installProgress } from './progress.js';
import { installProjects } from './projects.js';
import { installRealTest } from './realtest.js';
import { installRecovery } from './recovery.js';
import { installReview3d } from './review3d.js';
import { installRobotPanel } from './robotpanel.js';
import { installSafety } from './safety.js';
import { installSim } from './sim.js';
import { installStatus } from './status.js';
import { installSummary } from './summary.js';
import { installSummary2 } from './summary2.js';
import { installTasks } from './tasks.js';
import { installTeach } from './teach.js';
import { installTeachView } from './teachview.js';
import { installVoice } from './voice.js';
import { installTransitions } from './transitions.js';
import { installTune } from './tune.js';
import { installViewer } from './viewer.js';
import { installVp } from './vp.js';
import { installEasy } from './easy.js';

installSafety();          // first: STOP must reach the robot before and without a log-in
installLayout();          // ...and stay on the screen (the page's top bar needs 1,610 px)
installNg();              // UI 2.0: the new-generation look, the version, the stand-in warning, the trimmed screens
installRecovery();        // Arm Drag Mode / Normal Mode beside STOP BOTH (the owner, 16 Oct)
installBrand();           // ALIX's brand mark, as ALIX Studio draws it
installNotify();          // notifications stay 15 s (the owner, 14 Oct)
installFixes();
installProjects();
installFolder();          // Save Project Folder with Lite's real files (V32)
installAuth();
installStatus();
installAlerts();          // hardware errors and failures, bottom right, until closed
installRobotPanel();      // Visual sim / Hardware sim / Real, connections, E-stop (D30, R4)
installTasks();           // the 22 tasks tied to the region catalogue (D35), fixtures (D29)
installManage();          // Open / Manage Projects: every project, what it holds, every action on it (the owner, 22 Oct)
installNeighbours();      // the previous and the next task beside the current picture (the owner, 19 Oct)
installPrepare();
installSummary();         // the project summary's Approved Setup: pole, hand, start pose, UGV, room (the owner, 16 Oct)
installReview3d();        // Save & Review: the recording in 3D, its collision check, Trim (the owner, 16 Oct)
installPlacement();       // the room, the commode in it and each task's UGV placement (V32 feedback v2)
installTransitions();     // Prepare's transition trajectories and task start points (V32)
installVoice();           // the spoken timer: each second on its second, in a natural voice (the owner, 16 Oct)
installTeach();           // existing recordings first (D31), drag teach, Save & Review
installTeachView();       // Drag & Teach: an uploaded file in 3D, to check it is the right one (the owner, 21 Oct)
installProgress();        // any task opened at any time, the task left kept and resumed (the owner, 21 Oct)
installSummary2();        // UI 2.18: the Project Summary rearranged: progress, filters, LEFT and RIGHT blocks
installFree();            // UI 2.17: a complete task opens to view; only the pole, the hand and the UGV pose are mandatory
installSim();             // the 3D robot in the simulation pane, on the 5 ms clock
installTune();            // tuning with the optimiser, limits, target time (D24, D36)
installRealTest();
installAdvanced();
installAdvancedRuns();
installPerf();
installViewer();          // taught .txt files: upload, check, replay in 3D
installDataManagement();  // what each arm's controller stores, as RealMan's web page lists it (the owner, 16 Oct)
installCalibration();     // the wrist camera's calibration, below Data Management (the user, 4 Nov)
installConnection();      // each arm's connection details and Test connection, below it (the user, 6 Nov)
installFullSeq();         // Merge + Sequence: tabs S1 Merge & Upload, S2 Sequence (the owner, 16 Oct)
installVp();              // every 3D viewport the same: a maximized one given back when the view changes
installOptimize();        // 06 Optimization: both arms run with the IMU and the force recorded (the user, 10 Dec)
installActivity();        // last: the page's audit trail goes to the server, its Activity Logs page reads it
document.documentElement.dataset.lite = 'ready';
installEasy();            // EASY 1.0 (8 Dec 2026): traffic light, plain words, what to do after every error
