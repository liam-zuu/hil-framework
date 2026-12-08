# S07 fault schedules on the panel

The fault cases of spec S07 v6 (thesis repo `06_SPECS/2026-12-06_Spec_S07_Bom_loi_kiem_co_che_an_toan.md`) as
panel tests (Liam 08/12 at CODE: "mấy cái lỗi mới, mở lại phiên PANEL để nó đưa hết lên PANEL luôn nhé").
`hil_daemon.py` `S07_TESTS` lists them after the demos; every run uses the S07 bench options
`--seed 0 --imu-noise 20 --ground traction --mu 0.436 --swa arm` (luật chung 7, repeat j = 0).
Panel runs are demo runs (L79): no thesis numbers. The DUT runs whatever build is flashed (campaign `f8bd538`,
or the P2 fixed build `s07_p2_pid` / `s07_p2_ladrc`).

Files are byte copies; SHA-256 (`fault_schedule.file_sha256`) checked by `tests/test_hil_daemon_s07.py`
against the plan manifests of the S07 bench runs on plant `a993f22`:

| Files | Copied from (thesis repo `05_DATA/results/`) | Task, window |
|---|---|---|
| `p1_enc_FL`, `p1_imu_loss`, `p1_imu_delay100`, `p1_gyro_s005`, `p1_gyro_s03` | `FAULT_C7/2026-11-14_run01/schedules/<name>.csv` (= `S07/2026-12-08_run14_P1_HIL/ke_hoach/p1_manifest.json`) | A-W1, [3000, 5000) ms |
| `p4_ibus_loss` | `S07/2026-12-08_run15_P4_HIL/ke_hoach/ibus_loss.csv` | A-W1, [3000, 7000) ms |
| `p2_enc_<wheel>_<speed>` (12) | `S07/2026-12-08_run16_P2_CD_HIL/ke_hoach/enc_<wheel>_<speed>.csv` | O1-F02/F05/F08, from 5000 ms to the end of RUN |
| `p3_imu_loss`, `p3_imu_delay`, `p3_gyro_scale` | written as hil `feat/s07-p3` `tools/s07_p3.py` `schedule_text` (P3 had no bench run on 08/12) | O1-F02/F05/F08, [5000, 7000) ms |

Panel names: `S07-P1-ENC-FL`, `S07-P1-IMU-LOSS`, `S07-P1-IMU-D100`, `S07-P1-GYRO-005`, `S07-P1-GYRO-03`,
`S07-P4-RC-LOSS` (listed only while `fault_schedule.IBUS_LOSS_H7`), `S07-P2-<wheel>-<speed>`,
`S07-P3-{IMU,DLY,GYRO}-<speed>`.
