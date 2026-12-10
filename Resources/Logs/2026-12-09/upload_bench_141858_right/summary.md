# Upload bench

- **The right controller's data:** no change found. Read before the first write and after each of 7 steps (the last: after deleting the bench's files): its 30 programs that are not the bench's (name, size, stored speed); its IO default program (0); its 6 global points.
  - A file in the repository could restore 6 of those 30 programs; not these: 1 1_R_DWPUSHIN_2X.txt; 11 11_R_DWPUSHIN_2X.txt; 21 21_R_P1_pl200_cp_imu_v1p1.txt; 22 22_R_P2_pl200_gp_XY_V2p1.txt; 23 23_R_P2_pl200_cp_XY_V2p1.txt; 24 24_1_R_P2_pl50_cp_XY_V2p1.txt; 25 25_R_P3_pl50_gp_XY_V2p1.txt; 71 71_R_P1_pl200_cp_42p8s_20pct.txt; 72 72_R_P2_pl200_gp_10p4s_new_R.txt; 73 73_R_P2_pl200_cp_7p4s_30pct_.txt; 74 74_1_R_P2_pl50_cp_8p3s_new_R.txt; 75 75_R_P3_pl50_gp_31p9s_new_R0.txt; 81 81_R_P1_pl200_cp_34p2s_20pct.txt; 82 82_R_P2_pl200_gp_8p1s_new_R0.txt; 83 83_R_P2_pl200_cp_5p5s_30pct_.txt; 84 84_1_R_P2_pl50_cp_7p2s_new_R.txt; 85 85_R_P3_pl50_gp_27p0s_new_R0.txt; 91 91_R_P1_pl200_cp_34p2s_20pct.txt; 92 92_R_P2_pl200_gp_8p1s_new_R0.txt; 93 93_R_P2_pl200_cp_6p0s_30pct_.txt; 94 94_1_R_P2_pl50_cp_7p2s_new_R.txt; 95 95_R_P3_pl50_gp_27p7s_new_R0.txt; 99 99_R_glove_0812_2125_opt.txt; 100 100_offf_t2_x+25.75_y+7.5_yaw+5..
- **Upload rate, arm idle:** 44.7 KB/s, plus 0.243 s fixed per file (least squares over 9 sends). The program-list reads before and after add the times below.
  - 1000 lines (54.8 KB): send 1.449 s (37.8 KB/s), list read 0.101 s before, read-back 0.17 s after; 3 sends.
  - 4000 lines (218.8 KB): send 5.157 s (42.4 KB/s), list read 0.16 s before, read-back 0.31 s after; 3 sends.
  - 11000 lines (601.6 KB): send 13.69 s (43.9 KB/s), list read 0.174 s before, read-back 0.234 s after; 3 sends.
- **One upload while a Program runs:** NO for 1 of 1: slot 97 ret 0 err_line -1 (program list after the send: the controller's program list could not be read (page 1, ret=-2)). Send time against an idle send of that size: [1.0] x.
- **A batch while a Program runs:** NO for 1 of 2: slot 97 ret 0 err_line -1 (program list after the send: the controller's program list could not be read (page 1, ret=-2)). Send time against an idle send of that size: [1.0, 1.0] x.
- **2 uploads at once to the right controller:** 0 of 2 stored. All were sending together for 13.471 s; together 77.5 KB/s, 1.76 x the idle rate of one (each went at full speed: sending at once saves time); each send against an idle send: [0.98, 1.13] x.
- **Run (baseline):** played 58.879 s (4.907 ms a line, the move to the first point included), complete; no arm error.
- **Run (during):** played 63.421 s (5.285 ms a line, the move to the first point included), +4.54 s against the baseline, complete; no arm error.
- **Run (batch):** played 68.686 s (5.724 ms a line, the move to the first point included), +9.81 s against the baseline, complete; no arm error.
- **SDK library during a send:** the longest write-lock call (tool frame) took 13.379 s and the longest reading 0.161 s, against sends of up to 15.527 s: the library is held for the whole send: a STOP sent from the uploading process (Lite sends an arm's STOP from that arm's own process) would wait for the upload to end.
- **The controller and another client:** the run-state reading from the main process took at most 1.6 s while uploads were sending.
- **Delete:** 3 of 3 of the bench's programs deleted, median 0.24 s each.
