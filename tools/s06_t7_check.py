#!/usr/bin/env python3
"""
s06_t7_check.py — chấm S06 T7 (IMU giả lập so với BNO085 thật; spec S06 v3.7 dòng 125, TS-6 (a), TS-7, TS-9;
file khóa `06_SPECS/2026-12-04_S06_T7_khac_biet_khai_bao.md`, gọi tắt "khóa").

Đầu vào: thư mục lượt của `bno_trace_capture.py` (AGV, vết v2 của env imu_trace_20 / imu_trace_100: raw.txt,
meta.yaml; phía bàn thêm frames.npz của `run_hil.py --imu-profile t4 --frame-log`), 3 lần mỗi env mỗi phía
(hướng dẫn buổi bàn S06 đầy đủ mục 1): S1, S3, S4, S5 lấy từ lượt env imu_trace_20, S2 từ lượt imu_trace_100
(S3–S5 của lượt 100 Hz không chấm). meta.yaml bắt buộc: board, raw_sha256 của raw.txt, trace_format 'v2',
ready_fw khớp fw trên READY, firmware_bin_sha256 (bằng nhau giữa các lượt cùng env), firmware_bin_matches_
ready=true, firmware_bin_elf_sha256 khớp elf trên READY, reset, cold_boot, expect_env khớp env trên READY;
bàn thêm h7_firmware (một giá trị cho mọi lượt), pi_mono_ns_ready/done, frames_sha256 (null khi collector
không chờ được file; có frames.npz thì phải đúng sha nó ghi) và host_uptime_ms cho khởi động nguội.
Thiếu hay sai → lỗi đầu vào, mã 2. Mỗi kịch bản S1–S5 chấm từng lượt bàn so với 3 lượt xe:

  F1  (khóa §1, §3) chuỗi gói kênh 0–2 CÓ THỨ TỰ trong mỗi đoạn giữa hai sự kiện reset (RST chân, lệnh reset
      host): phần tử ('H' ghi host, 'C' gói chip kênh ≤ 2, 'RST', 'RST_HOST', 'TMO'); đoạn bàn phải trùng
      nguyên đoạn trên một kiểu xe. Miễn duy nhất cách đóng gói phản hồi product ID (D10: một gói nhiều
      report 0xF8 hay nhiều gói riêng đều thành một phần tử mỗi report; gói không tách được → 'khong_tach').
      Nội dung không so (D1, D8, D11). S5 bỏ khỏi chữ ký lần ghi của ca rảnh (ghi FD 02 và phản hồi) — TS-12
      ca rảnh chỉ áp cho bàn (R3-1): bàn bỏ lần ghi CHỨNG MINH 'rảnh' theo trạng thái lúc ghi như F7, không
      theo mốc MK_WRITE_IDLE (firmware gắn mốc trước khi worker ghi; lần ghi chứng minh có gói chờ vẫn giữ,
      R4-1); xe bỏ lần ghi 'gioi_han' (mốc MK_WRITE_IDLE, TS-12). S1/S2: khởi tạo thư viện thành công
      (rc = 0). S4: sau mỗi reset được yêu cầu cả 3 report chạy lại sau gói Reset Complete của nó.
  F2  bảng kênh và độ dài 3 report trong advertisement trùng hai phía (D8: phần khác miễn); mọi gói input tách
      đúng theo độ dài đó (không thừa, thiếu byte, không ID lạ).
  F3  raw·2⁻ᵠ (accel Q8, gyro Q9, game RV Q14). Xe: chuẩn quaternion trong [1/√2; √2] luôn kiểm; |a|/9,81 ngoài
      dải không đạt khi meta car_stationary = true; thiếu car_stationary → F3 không đủ điều kiện kể cả khi
      |a| ≈ g (S6T7-14). Bàn: gx, gy, qi, qj phải đúng 0 raw, không dung sai (TS-11, F3_truc_khong_mang;
      hoán đổi các trục này là giới hạn H7). Bàn: ghép
      report với frame nguồn theo khóa (epoch, loại, số thứ tự mở vòng) qua luồng log H7 của frames.npz
      (`s06_frames_decode.decode`), neo epoch trong khoảng [pi_mono_ns_ready, pi_mono_ns_done]; frames.npz
      phải ràng buộc lượt (t_send_ns phủ hết [ready, done]: không phủ → không đạt, ngoài hẳn → mã 2); so
      accel/gyro theo `s06_t4_values` (expected, errors, TOL), game RV so quaternion kỳ vọng
      (0, 0, sin ψ/2, cos ψ/2) sai số cung ngắn nhất ≤ TOL/2; lượt phải chạy hồ sơ t4 (manifest), MOSI đúng
      lịch khóa (`stimulus_check`), S1/S2 phủ mọi mức và đoạn dốc.
  F4  số thứ tự gói theo kênh (byte 3 header), F5 số thứ tự report theo loại (byte 1): sau = (trước + 1) mod
      256 trên cả lượt; ngoại lệ chỉ qua reset ĐÃ XÁC NHẬN (có gói Reset Complete kênh 1 sau sự kiện, trước
      reset kế). Reset phân loại 'pin'/'host' (được yêu cầu), 'tmo' (RST sau bản ghi TMO), 'pin_khac'/
      'host_khac'. Qua reset xác nhận: 255 → 0 là 'mo_ho' (không phân biệt về 0 với đi tiếp), về 0 've_0',
      đi tiếp 'tiep'; D7 (không miễn): ở cùng sự kiện (cùng kịch bản, loại reset, thứ tự, kênh/loại report)
      bàn phải 've_0' và chip thật cũng 've_0' — hai phía cùng 'tiep' vẫn không đạt.
  F6  mỗi lần đọc có dữ liệu có cạnh INT SAU HẲN END giao dịch trước và TRƯỚC CS của lần đọc (so sánh chặt).
  F7  (S5) lần ghi FD 02 đúng interval env sau mốc MK_WRITE_IDLE/PEND (b = 0xFFFF = không ghi được; cần
      MK_WRITE_DONE b = 1, b = 0xFFFE = tác vụ ghi hết hạn): trạng thái chip lúc ghi chứng minh được từ
      vết — bàn: 'rảnh' khi lần đọc có dữ liệu đầu sau ghi là gói kênh 2 mang 0xFC (TS-12); 'có gói chờ'
      khi có cạnh INT chưa phục vụ trước ghi, INT còn thấp ngay trước CS (cờ INT_LOW) và gói đầu sau ghi
      không phải 0xFC (TS-12); xe chỉ chứng minh được 'có gói chờ' (TS-12: chip thật không có ca ghi
      lúc rảnh → MK_WRITE_IDLE phía xe là giới hạn). Lần 'rảnh' cần
      phản hồi 0xFC 02 đủ dài theo advertisement là gói đầu; 'có gói chờ' cần 0xFC 02 đúng VÀ gói chờ còn
      giao đúng số thứ tự (kênh và report).
  S3  (khóa §3) mỗi lần đổi chu kỳ (MK_PERIOD, kỳ mới = b·100 µs) và mỗi loại: ghi FD đúng interval → 0xFC →
      khoảng mới đầu rồi MỌI khoảng sau đều đúng một chu kỳ kỳ vọng mới (bàn kỳ × (1 + RATE_PPM·1e-6); xe
      accel theo D4, gyro/game RV kỳ mới) VÀ chu kỳ trung bình các khoảng sau khoảng mới đầu khớp kỳ vọng
      mới (`period_match`, S6T7-09): bàn trong bất định đo; xe so số khai báo D4 ± 0,6 % theo §4 (đạt chỉ
      khi |sai số| + bất định ≤ 0,6 %; |sai số| − bất định > 0,6 % → không đạt; khoảng bất định chứa ngưỡng
      → chưa kết luận, mã 3). Nhịp mới giữa ghi FD và 0xFC (hai report liền nhau cách một kỳ mới, cùng có
      nguồn sau FD) → sai thứ tự. Nguồn sau FD = đọc sau ghi; phía xe trừ gói đã chờ lúc ghi (TS-12: cạnh
      INT chưa phục vụ + INT_LOW; D3: chip thật chỉ hạ INT khi có gói; R4-2). Phía bàn không trừ: cạnh INT
      trước lần ghi có thể là INT rỗng (G0 §4, D3) nên không quy report đầu sau FD về lịch cũ theo cạnh
      INT (S6T7-R5-1). Thời gian lệnh → chu kỳ mới chỉ báo.
  F8  (tiêu chí (b)) bàn S1 (20 Hz), S2 (100 Hz): chu kỳ trung bình 60 s mỗi loại so chu kỳ RA LỆNH =
      interval (payload[5:9]) của ghi FD <id> cuối trước cửa sổ; cửa sổ mở ở report đầu có lần đọc chan-3 có
      dữ liệu trước nó, chỉ chấm khi còn report của loại ở t ≥ t0 + 60 s; sai số ≤ 0,6 %; bất định =
      (w0 + w1)/khoảng với w = t(report) − END(lần đọc chan-3 trước), cộng chi phí ghi vết từ --trace-cost;
      chứa ngưỡng → chưa kết luận. Không có --trace-cost → thiếu bằng chứng (TS-14, §4.1); host đổi chu kỳ
      trong cửa sổ hay chu kỳ đặt 0 → không đủ điều kiện.
  S5  lớp hành vi INT của lần đọc trễ có dữ liệu ('giu' / 'nha' / 'tha_thu_lai', G0 §7 "chip nhả/giữ INT")
      so hai phía như F1 (S5_INT_doc_tre, S6T7-20).
  F9 (bỏ lần đọc rỗng), F10, khoảng lớn nhất giữa hai report gyro so T_age = 2,5 chu kỳ: chỉ báo cạnh nhau.
  Kích thích L7-15 (thiếu → kịch bản không đủ điều kiện đo): S1/S2 có reset khởi tạo trước gói đầu, ≥ 257
  report liền mỗi loại và ≥ 257 gói liền kênh input (quay vòng 255 → 0), mỗi loại có đoạn report ĐỀU
  (mọi khoảng đúng một chu kỳ kỳ vọng theo chu kỳ host đặt = interval của ghi FD <id> cuối trước
  MK_INIT_DONE, và chu kỳ trung bình của đoạn khớp kỳ vọng đó — `period_match`, S6T7-04: bàn trong bất
  định đo như F8; xe so số khai báo D4 ± 0,6 % theo §4, khoảng bất định chứa ngưỡng → hàng kich_thich
  'chua_ket_luan', mã 3) trải ≥ 60 s sau MK_INIT_DONE cả hai phía, ít nhất một lượt khởi động
  nguội mỗi phía (meta cold_boot ∧ reset 'none' ∧ rst '1'; bàn thêm host_uptime_ms ≤ up_ms + slack — Pi
  trong hộp khởi động cùng lần bật nguồn); S3 hai lần đổi chu kỳ; S4 reset chân RST và reset lệnh host đã
  xác nhận; S5 mọi lần đọc F_DELAYED có CS − cạnh INT đầu ≥ MK_HOST_DELAY·1000 µs, và các lần ghi lúc rảnh
  / lúc có gói chờ (trạng thái chứng minh được như F7; xe chỉ cần 'có gói chờ').
  Quy tắc chip thật tự vi phạm luật bắt buộc (luật F4–F7, thứ tự S3, khởi tạo, chạy lại sau reset; Z13): không
  đạt, lý do "chip thật vi phạm luật bắt buộc (Z13)". Ba lượt xe không cùng hành vi và bàn khớp một kiểu: mã 3.
  Các khác biệt khai báo chấm theo khóa TS-13: D3 bàn INT rỗng mỗi 10 000 µs khi rảnh (S1 bàn phải có lần
  đọc rỗng; TS-13 chỉ khóa cận dưới: từng khoảng < 9 900 µs → không đạt; khoảng không dò lại > 10 100 µs
  chỉ báo, không làm trượt), D3 xe đọc rỗng →
  không đạt (chip chỉ hạ INT khi có gói), D4 accel xe (đo trên đoạn report đều dài nhất ≥ 60 s) so tần số
  khai báo 32,03/128,04 Hz ±0,6 % có xét bất định đo (§4: đạt / không đạt / chưa kết luận như trên, cùng
  luật `period_match`) và D4 bàn so kỳ vọng chu kỳ đặt × (1 + RATE_PPM·1e-6) với RATE_PPM −2240
  trong bất định F8 (không còn ngưỡng 0,6 %), D9 mọi gói input sau gói FC cuối của kịch bản phải gom đủ 3
  loại report.
  Mất dữ liệu vết (thiếu kịch bản, thiếu TRACE END/DONE, STAT thiếu trường hay lệch chỉ số bản ghi, lost/
  bytes_lost/out_err > 0, drained ≠ 1, chỉ số bản ghi hở hay trùng, dòng hỏng, gói thiếu byte) ở bất kỳ phía
  nào: mọi kịch bản của lượt đó mã 1 (spec §4.3 điều 6, Z19).

TS-17 (khóa sửa 10/12/2026 sau lượt 2026-12-10a_T7, đề xuất `06_SPECS/2026-12-10_De_xuat_S06_TS17_T7_Z13_v1.md`;
thay các điểm tương ứng ở trên, phần còn lại giữ nguyên):
  F1  chữ ký chỉ gồm các gói do HOST yêu cầu, có thứ tự: reset được yêu cầu ('RST' pin, 'RST_HOST') và lần ghi
      của host kênh ≤ 2 (product ID, đặt tính năng). Gói chip (phản hồi, gói tự phát `F1` sau reset, `FC` báo
      lại, thứ tự phản hồi kênh 0 / kênh 2) không vào chữ ký (D12, D15). Reset TMO của thư viện nằm trong cùng
      chuỗi khởi tạo với reset trước nó (chưa có report nào từ Reset Complete của reset trước, cùng kịch bản)
      gộp vào reset đó (D14): không cắt đoạn, không thành phần tử; reset TMO ngoài chuỗi vẫn là phần tử riêng.
      S4 "chạy lại sau reset": 3 loại report sau Reset Complete của reset CUỐI chuỗi, trước reset kế ngoài chuỗi.
  F4/F5 không xét: (i) cặp có lần ghi không FAIL của host xen giữa mà số phần tử hụt ≤ số lần ghi đó (D12:
      mỗi lần ghi làm mất hay cắt một gói chờ; về 0 hay nhảy lớn hơn vẫn là vi phạm — "về 0 chỉ tại reset hợp
      lệ" còn nguyên); (ii) lần đọc `FF FF FF FF` cờ FAIL không phải gói; (iii) cặp chạm đoạn đọc trễ của S5 =
      từ mốc MK_HOST_DELAY tới mốc ghi kế (MK_WRITE_IDLE/PEND) hay MK_END (D16). Nhảy ở chỗ khác vẫn trượt.
      Tại reset (D7 giữ nguyên): lệnh reset host có hiệu lực ở advertisement đầu sau lệnh (D15: chip còn gửi
      gói trước khi khởi động lại); phía xe, số thứ tự đầu sau reset khác 0 nhưng ≤ số lần ghi của host từ
      reset tới gói đó thì không xét (D12), về 0 vẫn là bằng chứng 've_0'; hành vi quan sát ở reset TMO trong
      chuỗi gán cho reset gốc của chuỗi (D14) khi phần tử trước nằm trước reset gốc, còn cặp trong chuỗi chỉ
      kiểm ở phía đó (khác 've_0' → không đạt), không đem so hai phía.
  F6  chỉ xét lần đọc có gói hợp lệ (độ dài > 0, không cờ FAIL).
  F7  bàn: mọi lần ghi chứng minh được cần phản hồi 0xFC 02 đúng (D13: bàn luôn trả). Xe: lần ghi ĐỔI cấu hình
      (payload Set Feature khác lần ghi cùng ID gần nhất, hay có reset ở giữa) cần 0xFC đúng; lần ghi không đổi
      gì không cần 0xFC (D13), nhưng gói kênh 2 sai loại vẫn là lỗi. Vế "gói chờ vẫn được giao" bỏ (D12).
  Nhịp "report đều ≥ 60 s" (S1/S2) và "mọi khoảng đúng một chu kỳ mới" (S3) chỉ áp cho gyro và game RV; accel
      chỉ xét chu kỳ trung bình (`period_match`): S1/S2 trên cửa sổ 60 s như F8, S3 trên các khoảng sau khoảng
      mới đầu; D4_accel_xe đo trên cùng cửa sổ 60 s đó (D17).
  D3  lần đọc rỗng đứng ngay sau một lần đọc trễ (F_DELAYED) thực hiện lúc INT đã nhả (không cờ INT_LOW):
      mốc so là lúc nhả = cạnh INT trước + INT_TIMEOUT_US (bno_emu.c:544–556), không phải CS trước.
  D8  bảng kênh so = tập số kênh và độ dài 3 report; tên ứng dụng, tên kênh được miễn.
  F2  gói nối tiếp (bit 15 độ dài) ghép vào gói trước cùng kênh rồi mới tách; phần sau của gói bị lần ghi
      của host cắt (D12) không tách, không tính lỗi; gói nối tiếp không có gói đầu và không có lần ghi → lỗi.

TS-19 (khóa 10/12/2026, D18 và "cách chấm các luật TS-17" (i)–(v) ở khóa §3):
  D18 thứ tự lệnh host sau reset CHÂN giữa chừng (S4, sau mốc MK_RESET_REQ) là khác biệt khai báo: đoạn chữ ký
      F1 mở bằng ('RST', 'pin') của S4 chỉ so tập lệnh (có đếm), không so thứ tự; đoạn sau lệnh reset host và
      reset khởi tạo của S1/S2 vẫn so có thứ tự.
  (i)  D12 chỉ miễn khi số gói hụt ≤ số lần ghi xen giữa (đếm mod 256: 254 → 0 qua một lần ghi là quay vòng hụt
       một gói); seq về 0 ngoài reset vẫn là vi phạm. (ii)–(iv) như mô tả TS-17 ở trên.
  (v)  vết ngắn hơn thời lượng xét 60 s → 'không đủ điều kiện' (mã 3), không chấm 'không đạt': chu kỳ trung
       bình accel (kích thích thoi_luong_60s, D4_accel_xe) chỉ đo khi vết có ≥ 60 s chạy liên tục = giao của
       đoạn 'đều' dài nhất của gyro và của game RV, và đo trên report accel nằm trong khoảng đó.

Giới hạn: (S6T7-06) chép tay một frames.npz khác vào đường dẫn collector đang chờ trước khi collector băm
  là thao tác ngoài quy trình (frames.npz do run_hil.py --frame-log trên Pi ghi), công cụ không phát hiện;
  (S6T7-13) phía xe, bấm EN thay cho tắt/bật công tắc nguồn cũng báo rst=1 (POWERON) nên được đếm là lượt
  nguội; quy trình T7 xe chỉ dùng công tắc nguồn.

Usage:
  python tools/s06_t7_check.py --xe <lượt xe> ... --ban <lượt bàn> ... [--trace-cost cost.json] --out <thư mục>
Mã thoát: 0 đạt; 1 không đạt hoặc mất dữ liệu; 3 chưa kết luận / không đủ điều kiện đo / thiếu bằng chứng (dòng
cuối `#ket_qua,ma=3,ly_do=…`); 2 lỗi đầu vào (không in `#ket_qua`, như các công cụ S06: S6G-13).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import statistics
import struct
import subprocess
import sys
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_stream as stm  # noqa: E402

ENVS = {'imu_trace_20': 50000, 'imu_trace_100': 10000}
SCEN_ENV = {'S1': 'imu_trace_20', 'S2': 'imu_trace_100', 'S3': 'imu_trace_20', 'S4': 'imu_trace_20',
            'S5': 'imu_trace_20'}
BOOT_PHASE = {'imu_trace_20': 'S1', 'imu_trace_100': 'S2'}
SCENARIOS = ('S1', 'S2', 'S3', 'S4', 'S5')
N_RUNS = 3                       # spec dòng 125: mỗi kịch bản 3 lần ở mỗi phía
SIDES = ('xe', 'ban')
BOARD = {'xe': 'car', 'ban': 'hil'}

T_INT, T_RD, T_WR, T_RST, T_TMO, T_MARK = 1, 2, 3, 4, 5, 6
TYPE_NAME = {T_INT: 'INT', T_RD: 'RD', T_WR: 'WR', T_RST: 'RST', T_TMO: 'TMO', T_MARK: 'MARK'}
F_INT_LOW, F_FAIL, F_BYTES, F_DELAYED = 1, 2, 4, 8
MK_PHASE, MK_INIT_DONE, MK_PERIOD, MK_RESET, MK_HOST_DELAY, MK_END = 1, 2, 3, 4, 5, 6
MK_RESET_HOST, MK_WRITE_IDLE, MK_WRITE_PEND, MK_INIT_MS, MK_RESET_REQ, MK_RESET_HOST_REQ, MK_WRITE_DONE = \
    7, 8, 9, 10, 11, 12, 13
HOLD_FAILED = 0xFFFF

CH_COMMAND, CH_EXEC, CH_CONTROL, CH_INPUT = 0, 1, 2, 3
INPUT_CHANNELS = (3, 4, 5)
RPT = {0x01: ('accel', 8, 3), 0x02: ('gyro', 9, 3), 0x08: ('game_rv', 14, 4)}     # id: (loại, Q, số trục)
KIND_ID = {v[0]: k for k, v in RPT.items()}
PROD_ID_REQ, PROD_ID_RESP, SET_FEATURE, GET_FEATURE_REQ, GET_FEATURE_RESP = 0xF9, 0xF8, 0xFD, 0xFE, 0xFC
CMD_REQ, CMD_RESP = 0xF2, 0xF1
RESP_OF = {PROD_ID_REQ: PROD_ID_RESP, SET_FEATURE: GET_FEATURE_RESP, GET_FEATURE_REQ: GET_FEATURE_RESP,
           CMD_REQ: CMD_RESP}
TAG_GUID, TAG_NORMAL_CHANNEL, TAG_WAKE_CHANNEL, TAG_APP_NAME, TAG_CHANNEL_NAME, TAG_SH2_REPORT_LENGTHS = \
    1, 6, 7, 8, 9, 0x81

B_LIMIT = 0.006                  # (b): 0,6 % (spec dòng 125, khóa §3), không nới
B_WINDOW_US = 60e6               # (b): cửa sổ 60 s
WRAP = 256                       # quay vòng 255 → 0 = ≥ 257 phần tử = ≥ 256 bước +1 liền nhau (TS-7)
STAT_FIELDS = ('first', 'last', 'n', 'lost', 'bytes_lost', 'drained', 'out_err')   # v2 STAT, Z19
SPEC = 'S06 v3.7 (TS-6, TS-7, TS-9, TS-11–TS-14, TS-17, TS-19, TS-20) T7; khóa 06_SPECS/2026-12-04_S06_T7_khac_biet_khai_bao.md'
RATE_PPM = -2240                 # khóa D4 TS-13: tốc độ nhịp H7 (bno_emu.c:78–82, :409)
D3_EMPTY_US, D3_TOL_US = 10000, 100   # khóa D3 TS-13: bàn hạ INT rỗng mỗi 10 000 µs, ngưỡng ±100
D3_AFTER_DELAY_US = 9700             # khóa D3 TS-20: INT rỗng kế ngay sau đọc trễ lúc INT đã nhả ≥ 9,7 ms
INT_TIMEOUT_US = 10000              # khóa D3 TS-17: H7 nhả INT sau 10 ms không được đọc (bno_emu.c:544–548)
DECL_ACCEL_HZ_BY_SET = {50000: 32.03, 10000: 128.04}   # khóa D4 cột chip: accel xe theo chu kỳ đặt
WRITE_TIMEOUT = 0xFFFE           # MK_WRITE_DONE: tác vụ ghi chưa xong trong hạn (S6T7-16)
COLD_UPTIME_SLACK_MS = 2000      # S6T7-13: slack host_uptime_ms so up_ms (ngưỡng công cụ, giữ, Sol vòng 3: hợp lý)
T_AGE_PERIODS = 2.5              # imu_fusion.h:24 (spec dòng 125, chỉ báo)
G0 = 9.81                        # khóa F3: |a| / 9,81 m/s²
NORM_LO, NORM_HI = 1.0 / math.sqrt(2.0), math.sqrt(2.0)
B_SHOWN = 1000                   # BNO08xTrace.cpp: dòng B in tối đa 1000 byte


class InputError(Exception):
    """Lỗi đầu vào (mã 2): nhầm file, nhầm phía, nhầm env, N khác định trước."""


# ── 1. đọc một lượt ──────────────────────────────────────────────────────────────────────────────

def kv(line):
    return dict(p.split('=', 1) for p in line.split() if '=' in p)


def read_meta(path):
    """meta.yaml của bno_trace_capture.py: `khóa: giá trị` một dòng (giá trị JSON hoặc chữ trần)."""
    out = {}
    if not os.path.exists(path):
        return out
    with open(path, encoding='utf-8') as fh:
        for raw in fh:
            line = raw.rstrip('\n')
            if not line.strip() or line.lstrip().startswith('#') or ':' not in line or line[0] in ' \t-':
                continue
            k, v = line.split(':', 1)
            v = v.strip()
            try:
                out[k.strip()] = json.loads(v)
                continue
            except ValueError:
                pass
            if ' #' in v:
                v = v.split(' #', 1)[0].strip()
            low = v.lower()
            out[k.strip()] = True if low == 'true' else False if low == 'false' else None if low in ('null', '~') else v
    return out


def parse_raw(lines):
    """raw.txt → READY, các kịch bản (BEGIN, STAT, END, bản ghi R, byte đầy đủ B), COUNTS, INIT, DONE.
    Dòng R/B hỏng (cắt giữa chừng) hay nằm ngoài kịch bản được đếm `bad_lines`."""
    out = dict(ready=None, version=None, done=False, phases={}, order=[], counts={}, init={}, bad_lines=0,
               wait_lines=0, dup_phase=[], errors=[])
    cur = None
    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        if line.startswith('TRACE WAIT'):
            out['wait_lines'] += 1
        elif line.startswith('TRACE ERROR'):
            out['errors'].append(line)
        elif line.startswith('TRACE READY'):
            out['ready'] = kv(line)
            out['version'] = 2 if line.split()[2:3] == ['v2'] else 1
        elif line.startswith('TRACE BEGIN'):
            h = kv(line)
            name = h.get('phase', '?')
            if name in out['phases']:
                out['dup_phase'].append(name)
            cur = dict(begin=h, stat=None, end=False, records=[], bytes={})
            out['phases'][name] = cur
            out['order'].append(name)
        elif line.startswith('TRACE STAT'):
            h = kv(line)
            if h.get('phase') in out['phases']:
                out['phases'][h['phase']]['stat'] = h
            else:
                out['bad_lines'] += 1
        elif line.startswith('TRACE END'):
            name = kv(line).get('phase')
            if cur is not None and name in out['phases'] and out['phases'][name] is cur:
                cur['end'] = True
            else:
                out['bad_lines'] += 1
            cur = None
        elif line.startswith('TRACE COUNTS'):
            c = kv(line)
            out['counts'][c.pop('phase', '?')] = c
        elif line.startswith('TRACE INIT'):
            c = kv(line)
            out['init'][c.pop('phase', '?')] = c
        elif line.startswith('TRACE DONE'):
            out['done'] = True
        elif line.startswith('R,'):
            p = line.split(',')
            try:
                if cur is None or len(p) < 7 or len(p) > 8:
                    raise ValueError(line)
                d = bytes.fromhex(p[7]) if len(p) > 7 and p[7] else b''
                typ = int(p[2])
                if typ in (T_RD, T_WR) and len(d) != 12:
                    raise ValueError('d')
                cur['records'].append(dict(i=int(p[1]), type=typ, t=int(p[3]), a=int(p[4]), b=int(p[5]),
                                           flags=int(p[6]), d=d))
            except ValueError:
                out['bad_lines'] += 1
        elif line.startswith('B,'):
            try:
                if cur is None:
                    raise ValueError(line)
                _, i, n, hx = line.split(',', 3)
                bb = bytes.fromhex(hx)
                if len(bb) != min(int(n), B_SHOWN) or int(n) > B_SHOWN:
                    raise ValueError('B')
                cur['bytes'][int(i)] = bb
            except ValueError:
                out['bad_lines'] += 1
    return out


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


class Run:
    """Một lượt (một lần khởi động ESP32) của một phía."""

    def __init__(self, path, side, frames_name='frames.npz'):
        self.dir, self.side = path, side
        self.name = os.path.normpath(path)      # đường dẫn đã chuẩn hoá như đưa vào (S6T7-12)
        raw = os.path.join(path, 'raw.txt')
        if not os.path.isfile(raw):
            raise InputError(f'{path}: không có raw.txt')
        self.raw_sha256 = sha256_file(raw)
        self.meta = read_meta(os.path.join(path, 'meta.yaml'))
        need = ['board', 'raw_sha256', 'trace_format', 'ready_fw', 'firmware_bin_sha256',
                'firmware_bin_matches_ready', 'firmware_bin_elf_sha256', 'reset', 'cold_boot',
                'expect_env']
        if side == 'ban':
            need += ['h7_firmware', 'pi_mono_ns_ready', 'pi_mono_ns_done', 'frames_sha256']
        for k in need:
            if k not in self.meta:
                raise InputError(f'{path}: meta.yaml thiếu trường {k}')
        if self.meta['raw_sha256'] != self.raw_sha256:
            raise InputError(f'{path}: SHA-256 raw.txt khác meta.yaml (file bị sửa hay chép nhầm)')
        if self.meta['board'] != BOARD[side]:
            raise InputError(f'{path}: meta board={self.meta["board"]}, đưa vào phía {side} (cần {BOARD[side]})')
        if self.meta['trace_format'] != 'v2':
            raise InputError(f'{path}: meta trace_format={self.meta["trace_format"]}, cần v2')
        if self.meta['firmware_bin_matches_ready'] is not True:
            raise InputError(f'{path}: firmware_bin_matches_ready={self.meta["firmware_bin_matches_ready"]}: '
                             'binary khai báo không phải bản đang chạy trên board')
        if side == 'ban':
            if not self.meta['h7_firmware'] or self.meta['h7_firmware'] == 'FILL IN':
                raise InputError(f'{path}: meta h7_firmware rỗng hay FILL IN')
            if not isinstance(self.meta['pi_mono_ns_ready'], int):
                raise InputError(f'{path}: meta pi_mono_ns_ready không phải số nguyên')
        with open(raw, encoding='utf-8', errors='replace') as fh:
            self.p = parse_raw(fh.read().splitlines())
        rd = self.p['ready']
        if rd is None:
            raise InputError(f'{path}: không có dòng TRACE READY (không phải vết imu_trace)')
        try:
            self.period_us = int(rd['period_us'])
        except (KeyError, ValueError):
            raise InputError(f'{path}: TRACE READY không có period_us')
        env = rd.get('env') or self.meta.get('ready_env')
        if env is None:
            env = next((e for e, p in ENVS.items() if p == self.period_us), None)
        if env not in ENVS or ENVS[env] != self.period_us:
            raise InputError(f'{path}: env {env} / period_us {self.period_us} không phải imu_trace_20/100')
        if self.meta['expect_env'] != env:
            raise InputError(f'{path}: meta expect_env={self.meta["expect_env"]}, vết là {env}')
        self.env = env
        self.fw = rd.get('fw')
        if self.meta['ready_fw'] != self.fw:
            raise InputError(f'{path}: meta ready_fw={self.meta["ready_fw"]} khác READY fw={self.fw}')
        if self.meta['firmware_bin_elf_sha256'] != rd.get('elf'):
            raise InputError(f'{path}: meta firmware_bin_elf_sha256='
                             f'{self.meta["firmware_bin_elf_sha256"]} khác READY elf={rd.get("elf")}')
        self.reset = self.meta['reset']
        self.ready_rst = rd.get('rst')
        self.up_ms = rd.get('up_ms')
        # khởi động nguội chỉ khi: cờ của người đo + không xung reset + ESP_RST_POWERON; phía bàn thêm
        # host_uptime_ms ≤ up_ms + slack (Pi trong hộp khởi động cùng lần bật nguồn, S6T7-13)
        self.cold = bool(self.meta['cold_boot']) and self.reset == 'none' and str(self.ready_rst) == '1'
        if side == 'ban':
            hu = self.meta.get('host_uptime_ms')
            try:
                up = int(self.up_ms)
            except (TypeError, ValueError):
                up = None
            self.cold = self.cold and isinstance(hu, (int, float)) and not isinstance(hu, bool) \
                and up is not None and hu <= up + COLD_UPTIME_SLACK_MS
        self.frames = os.path.join(path, frames_name) if side == 'ban' else None
        if side == 'ban':
            done_ns = self.meta['pi_mono_ns_done']
            if not (isinstance(done_ns, int) or (done_ns is None and not self.p['done'])):
                raise InputError(f'{path}: meta pi_mono_ns_done không phải số nguyên '
                                 '(chỉ được null khi vết không có TRACE DONE)')
            if os.path.isfile(self.frames) and self.meta['frames_sha256'] != sha256_file(self.frames):
                raise InputError(f'{path}: frames.npz không phải file collector đã băm cho lượt này '
                                 '(frames_sha256)')
        self.phase_names = (BOOT_PHASE[env], 'S3', 'S4', 'S5')
        self._build()

    def label(self):
        return f'{self.side}:{os.path.normcase(os.path.abspath(self.dir))}'

    # bản ghi của cả lượt theo thứ tự in (vết v2 ghi liên tục qua các kịch bản)
    def _build(self):
        recs = []
        for ph in self.p['order']:
            P = self.p['phases'][ph]
            for r in P['records']:
                r = dict(r, phase=ph)
                full = P['bytes'].get(r['i'])
                r['full'] = full
                recs.append(r)
        for k, r in enumerate(recs):
            r['k'] = k
        self.recs = recs


# ── 2. luồng vết đủ không (§4.3 điều 6) ─────────────────────────────────────────────────────────

def stream_check(run, phases=None):
    """Mất dữ liệu vết → danh sách lý do (rỗng = đủ) và hàng streams_check.csv.
    v2: STAT phải có đủ trường số STAT_FIELDS, drained=1, lost/bytes_lost/out_err=0 (Z19); chỉ số bản ghi của
    kịch bản phải đúng bằng dải STAT first..last và nối tiếp giữa các kịch bản."""
    p, why = run.p, []
    expected = received = gaps = dups = overflow = 0
    prev_last = None
    for ph in run.phase_names if phases is None else phases:
        P = p['phases'].get(ph)
        if P is None:
            why.append(f'thiếu kịch bản {ph}')
            continue
        if not P['end']:
            why.append(f'{ph}: thiếu TRACE END')
        idx = [r['i'] for r in P['records']]
        received += len(idx)
        if p['version'] == 2:
            st = P['stat']
            if st is None:
                why.append(f'{ph}: thiếu TRACE STAT')
                prev_last = None
                continue
            vals = {}
            for key in STAT_FIELDS:
                try:
                    vals[key] = int(st[key])
                except (KeyError, TypeError, ValueError):
                    why.append(f'{ph}: STAT thiếu trường {key}')
            for key in ('lost', 'bytes_lost', 'out_err'):
                if vals.get(key):
                    why.append(f'{ph}: {key}={st.get(key)}')
            if 'drained' in vals and vals['drained'] != 1:
                why.append(f'{ph}: drained={st.get("drained")}')
            overflow += (vals.get('lost') or 0) + (vals.get('bytes_lost') or 0)
            if all(k in vals for k in ('first', 'last', 'n')):
                rng = list(range(vals['first'], vals['last'] + 1))
                expected += len(rng)
                if idx != rng:
                    why.append(f'{ph}: chỉ số bản ghi nhận khác STAT first..last '
                               f'{vals["first"]}..{vals["last"]}')
                    got = set(idx)
                    gaps += sum(1 for x in rng if x not in got)
                    dups += len(idx) - len(got)
                if vals['n'] != len(idx):
                    why.append(f'{ph}: STAT n={st["n"]}, nhận {len(idx)} bản ghi')
                if vals['n'] != vals['last'] - vals['first'] + 1:
                    why.append(f'{ph}: STAT n={st["n"]} ≠ last−first+1')
                if prev_last is not None and vals['first'] != prev_last + 1:
                    why.append(f'{ph}: kịch bản không nối tiếp (first {vals["first"]} ≠ {prev_last}+1)')
                prev_last = vals['last']
            else:
                prev_last = None
        else:
            bg = P['begin']
            if 'n' not in bg or 'lost' not in bg:
                why.append(f'{ph}: BEGIN thiếu n/lost')
            else:
                if bg['lost'] != '0' or bg.get('bytes_lost') not in (None, '0'):
                    why.append(f'{ph}: lost={bg["lost"]}, bytes_lost={bg.get("bytes_lost")}')
                overflow += int(bg.get('lost', 0) or 0) + int(bg.get('bytes_lost', 0) or 0)
                try:
                    if int(bg['n']) != len(idx):
                        why.append(f'{ph}: BEGIN n={bg["n"]}, nhận {len(idx)} bản ghi')
                except ValueError:
                    why.append(f'{ph}: BEGIN n không phải số')
            expected += (idx[-1] + 1) if idx else 0
            gaps += ((idx[-1] + 1) if idx else 0) - len(set(idx))
            dups += len(idx) - len(set(idx))
        for r in P['records']:
            if (r['flags'] & F_BYTES) and r['i'] not in P['bytes']:
                why.append(f'{ph}: bản ghi {r["i"]} báo có byte đầy đủ mà thiếu dòng B')
                break
    if p['dup_phase']:
        why.append(f'kịch bản lặp {p["dup_phase"]}')
    if p['errors']:
        why.append(f'{len(p["errors"])} dòng TRACE ERROR: {p["errors"][0]}')
    if p['bad_lines']:
        why.append(f'{p["bad_lines"]} dòng R/B hỏng hay ngoài kịch bản')
    if not p['done']:
        why.append('thiếu TRACE DONE (vết cắt giữa chừng)')
    row = dict(stream=f'{run.label()} vết SPI', expected=expected, received=received, gaps=gaps, dups=dups,
               overflow=overflow, ok=not why)
    return why, row


# ── 3. phân tích một lượt ────────────────────────────────────────────────────────────────────────

def u16le(b, o):
    return b[o] | b[o + 1] << 8


def packet_bytes(r):
    """Byte của gói SHTP một lần đọc/ghi: dòng B nếu có, không thì d (đủ khi gói ≤ 12 byte); None = thiếu."""
    n = r['b'] & 0x7FFF
    if r['full'] is not None:
        return r['full'][:n]
    if n <= 12:
        return r['d'][:n]
    return None


def is_ff_fail(r):
    """TS-17 (F4, F6): lần đọc lỗi có header `FF FF FF FF` và cờ FAIL — chip không lái MISO, không phải gói."""
    return bool(r['flags'] & F_FAIL) and bytes(r['d'][:4]) == b'\xff\xff\xff\xff'


def split_reports(pl, L):
    """Tách payload gói input theo độ dài advertisement L → ([(vị trí, id, byte report)], lỗi hay None)."""
    out, c = [], 0
    while c < len(pl):
        rid = pl[c]
        ln = L.get(rid, 0)
        if ln == 0:
            return out, f'ID lạ 0x{rid:02X} ở byte {c}'
        if c + ln > len(pl):
            return out, f'report 0x{rid:02X} thiếu {c + ln - len(pl)} byte'
        out.append((c, rid, pl[c:c + ln]))
        c += ln
    return out, None


def parse_advert(payload):
    """Advertisement (payload sau header, byte 0 = 0x00): bảng kênh (GUID, app, tên kênh, số kênh, wake) và độ
    dài report (TAG 0x81), như shtp.c processAdvertisement và sh2.c sensorhubAdvertHdlr."""
    if not payload or payload[0] != 0:
        return None
    chans, lengths = set(), {}
    guid, app, chan_no, wake, c = None, '', None, False, 1
    ok = True
    while c < len(payload):
        if c + 2 > len(payload):
            ok = False
            break
        tag, ln = payload[c], payload[c + 1]
        val = payload[c + 2:c + 2 + ln]
        if len(val) != ln:
            ok = False
            break
        c += 2 + ln
        if tag == TAG_GUID and ln >= 4:
            guid, app = struct.unpack('<I', val[:4])[0], ''
        elif tag == TAG_APP_NAME:
            app = val.split(b'\0', 1)[0].decode(errors='replace')
        elif tag in (TAG_NORMAL_CHANNEL, TAG_WAKE_CHANNEL) and ln >= 1:
            chan_no, wake = val[0], tag == TAG_WAKE_CHANNEL
        elif tag == TAG_CHANNEL_NAME:
            chans.add((guid, app, val.split(b'\0', 1)[0].decode(errors='replace'), chan_no, wake))
        elif tag == TAG_SH2_REPORT_LENGTHS:
            for j in range(0, ln - 1, 2):
                lengths[val[j]] = val[j + 1]
    return dict(channels=tuple(sorted(chans, key=repr)), lengths=lengths, ok=ok)


def quat_euler_deg(q):
    """(i, j, k, real) → (roll, pitch, yaw) độ, công thức ZYX thường dùng (như get_euler của thư viện)."""
    i, j, k, r = q
    roll = math.atan2(2.0 * (r * i + j * k), 1.0 - 2.0 * (i * i + j * j))
    s = max(-1.0, min(1.0, 2.0 * (r * j - k * i)))
    pitch = math.asin(s)
    yaw = math.atan2(2.0 * (r * k + i * j), 1.0 - 2.0 * (j * j + k * k))
    return tuple(math.degrees(x) for x in (roll, pitch, yaw))


def stats(xs):
    if not xs:
        return None
    return dict(n=len(xs), mean=round(statistics.fmean(xs), 1), min=min(xs), max=max(xs))


class Analysis:
    """Mọi sự kiện của một lượt: gói chip, lần ghi của host, reset, report đã tách; luật F4, F5, F6."""

    def __init__(self, run):
        self.run = run
        R = run.recs
        self.loss = []                  # gói cần byte mà thiếu (mất dữ liệu)
        self.packets, self.writes, self.ints, self.marks, self.resets = [], [], [], [], []
        self.ff_reads = []              # TS-17: lần đọc FF FF FF FF cờ FAIL — không phải gói (F4, F6)
        self.skips = {}                 # TS-17: cặp F4/F5 không xét (D12, D16), theo tên luật
        for r in R:
            if r['type'] == T_RD and is_ff_fail(r):
                self.ff_reads.append(r['k'])
            elif r['type'] == T_RD and (r['b'] & 0x7FFF) > 0:
                d = r['d']
                pk = dict(k=r['k'], t=r['t'], phase=r['phase'], chan=d[2], seq=d[3], cont=bool(d[1] & 0x80),
                          n=r['b'] & 0x7FFF, flags=r['flags'], fail=bool(r['flags'] & F_FAIL), bytes=None)
                if not pk['fail']:
                    pk['bytes'] = packet_bytes(r)
                self.packets.append(pk)
            elif r['type'] == T_WR:
                b = packet_bytes(r)
                pl = b[4:] if b is not None else r['d'][4:]
                w = dict(k=r['k'], t=r['t'], phase=r['phase'], chan=r['d'][2], payload=pl, n=r['b'],
                         flags=r['flags'], fail=bool(r['flags'] & F_FAIL))
                self.writes.append(w)
                if w['chan'] == CH_EXEC and pl[:1] == b'\x01' and not w['fail']:
                    self.resets.append(dict(k=r['k'], t=r['t'], phase=r['phase'], kind='host_wr'))
            elif r['type'] == T_INT:
                self.ints.append(r)
            elif r['type'] == T_RST:
                self.resets.append(dict(k=r['k'], t=r['t'], phase=r['phase'], kind='rst'))
            elif r['type'] == T_MARK:
                self.marks.append(r)
        self.tmo = [r for r in R if r['type'] == T_TMO]
        self.trans = sorted((r for r in R if r['type'] in (T_RD, T_WR)), key=lambda r: r['t'])
        self.ints_t = sorted(self.ints, key=lambda r: r['t'])
        self.int_t = [r['t'] for r in self.ints_t]
        self.tr_idx = {r['k']: i for i, r in enumerate(self.trans)}    # TS-20
        self.wr_k =sorted(w['k'] for w in self.writes if not w['fail'])
        self.delay_seg = self._delay_segments()
        self._classify_resets()
        self._adverts()
        self._reports()
        self._chains()
        self.confirmed_resets = [x for x in self.resets if x['confirmed']]
        self.reset_k = [x['eff_k'] for x in self.confirmed_resets]
        self._epochs()

    def writes_between(self, k0, k1):
        """Số lần ghi không FAIL của host có k0 < k < k1 (TS-17, D12)."""
        return bisect.bisect_left(self.wr_k, k1) - bisect.bisect_right(self.wr_k, k0)

    def _delay_segments(self):
        """TS-17 D16: đoạn đọc trễ của S5 = [k mốc MK_HOST_DELAY; k mốc ghi kế (MK_WRITE_IDLE/PEND) hay MK_END
        của S5], không có mốc sau thì tới bản ghi cuối của S5."""
        segs = []
        s5 = [m for m in self.marks if m['phase'] == 'S5']
        last_k = max((r['k'] for r in self.run.recs if r['phase'] == 'S5'), default=None)
        for m in s5:
            if m['a'] != MK_HOST_DELAY:
                continue
            end = next((x['k'] for x in s5 if x['k'] > m['k']
                        and x['a'] in (MK_WRITE_IDLE, MK_WRITE_PEND, MK_END)), last_k)
            segs.append((m['k'], end))
        return segs

    def in_delay(self, k0, k1):
        """Cặp (k0, k1) có chạm một đoạn đọc trễ của S5 không (TS-17, D16)."""
        return any(k1 > a and k0 < b for a, b in self.delay_seg)

    def _chains(self):
        """TS-17. eff_k: lệnh reset host đã xác nhận có hiệu lực ở advertisement đầu sau lệnh (D15: chip còn
        gửi gói rồi mới khởi động lại); reset khác: tại bản ghi của nó. root: reset TMO của thư viện thuộc
        chuỗi khởi tạo của reset đứng ngay trước khi cùng kịch bản và chưa có report nào kể từ Reset Complete
        của reset đó (chưa xác nhận: kể từ chính reset đó) — D14; ngoài ra root là chính nó."""
        rep_k = [r['k'] for r in self.reports]
        for j, ev in enumerate(self.resets):
            ev['eff_k'] = ev['k']
            if ev['kind'] in ('host', 'host_khac') and ev['confirmed']:
                i = bisect.bisect_right(self.advert_k, ev['k'])
                if i < len(self.advert_k) and self.advert_k[i] < ev['rc_k']:
                    ev['eff_k'] = self.advert_k[i] - 0.5
            ev['root'] = ev
            if ev['kind'] == 'tmo' and j > 0:
                prev = self.resets[j - 1]
                lo = prev['rc_k'] if prev['rc_k'] is not None else prev['k']
                i = bisect.bisect_right(rep_k, lo)
                if prev['phase'] == ev['phase'] and not (i < len(rep_k) and rep_k[i] < ev['k']):
                    ev['root'] = prev['root']

    def chain_of(self, root):
        return [e for e in self.resets if e['root'] is root]

    # Phân loại reset (S6T7-03): 'tmo' = RST ngay sau bản ghi TMO (reset của thư viện, không tính); 'pin' =
    # RST trong cửa sổ yêu cầu (S4 sau MK_RESET_REQ; S1/S2 sau MK_PHASE trước MK_INIT_DONE), còn lại 'pin_khac';
    # 'host' = lệnh WR reset sau MK_RESET_HOST_REQ trước MK_RESET_HOST, còn lại 'host_khac'. 'confirmed' = có
    # gói Reset Complete (kênh 1, payload 01, không nối tiếp) sau sự kiện và trước reset kế.
    def _classify_resets(self):
        rc_k = sorted(pk['k'] for pk in self.packets if pk['chan'] == CH_EXEC and not pk['fail']
                      and not pk['cont'] and pk['bytes'] is not None and pk['bytes'][4:5] == b'\x01')
        recs = self.run.recs
        for j, ev in enumerate(self.resets):
            if ev['kind'] == 'host_wr':
                prev_mark = next((m for m in reversed(self.marks)
                                  if m['k'] < ev['k'] and m['a'] in (MK_RESET_HOST_REQ, MK_RESET_HOST)), None)
                ev['kind'] = 'host' if prev_mark is not None and prev_mark['a'] == MK_RESET_HOST_REQ \
                    else 'host_khac'
            else:
                pre = next((r for r in reversed(recs)
                            if r['k'] < ev['k'] and r['type'] in (T_RD, T_WR, T_RST, T_TMO)), None)
                if pre is not None and pre['type'] == T_TMO:
                    ev['kind'] = 'tmo'
                    ev['tmo_k'] = pre['k']
                else:
                    req, done = ((MK_RESET_REQ, MK_RESET) if ev['phase'] == 'S4'
                                 else (MK_PHASE, MK_INIT_DONE) if ev['phase'] in ('S1', 'S2') else (None, None))
                    prev_mark = next((m for m in reversed(self.marks)
                                      if m['k'] < ev['k'] and m['a'] in (req, done)), None)
                    ev['kind'] = 'pin' if (req is not None and prev_mark is not None
                                           and prev_mark['a'] == req) else 'pin_khac'
            end_k = self.resets[j + 1]['k'] if j + 1 < len(self.resets) else math.inf
            ev['rc_k'] = next((k for k in rc_k if ev['k'] < k < end_k), None)
            ev['confirmed'] = ev['rc_k'] is not None

    # advertisement: gói kênh 0 bắt đầu bằng 0x00 cộng các gói nối tiếp
    def _adverts(self):
        self.adverts, cur = [], None
        for pk in self.packets:
            if pk['chan'] != CH_COMMAND or pk['fail']:
                cur = None if pk['chan'] == CH_COMMAND else cur
                continue
            if pk['bytes'] is None:
                self.loss.append(f'{pk["phase"]}: gói kênh 0 (k {pk["k"]}) thiếu byte')
                cur = None
                continue
            pl = pk['bytes'][4:]
            if pk['cont'] and cur is not None:
                cur['payload'] += pl
            elif pl[:1] == b'\x00':
                cur = dict(k=pk['k'], phase=pk['phase'], payload=bytearray(pl))
                self.adverts.append(cur)
            else:
                cur = None
        for a in self.adverts:
            a.update(parse_advert(bytes(a['payload'])) or dict(channels=(), lengths={}, ok=False))
        self.advert_k = [a['k'] for a in self.adverts]

    def lengths_at(self, k):
        i = bisect.bisect_right(self.advert_k, k) - 1
        return self.adverts[i]['lengths'] if i >= 0 else None

    # tách report từ gói input theo độ dài của advertisement gần nhất trước gói (sh2.c sensorhubInputHdlr).
    # TS-17 (F2, D12): gói nối tiếp (bit 15 của độ dài) không tách như gói mới — ghép payload vào gói trước cùng
    # kênh (không có lần ghi của host hay reset ở giữa) rồi tách lại cả cargo; có lần ghi không FAIL của host ở
    # giữa → đó là phần sau của gói bị lần ghi cắt (D12): ghi vào self.cut, không tách, không tính lỗi F2; còn
    # lại (không có gói đầu, không có lần ghi) → lỗi F2.
    def _reports(self):
        self.reports, self.f2_bad, self.cut = [], [], []
        last = {}                       # kênh → trạng thái cargo đang mở của kênh
        for pk in self.packets:
            if pk['chan'] not in INPUT_CHANNELS or pk['fail']:
                continue
            ch = pk['chan']
            if pk['bytes'] is None:
                self.loss.append(f'{pk["phase"]}: gói input (k {pk["k"]}, dài {pk["n"]}) thiếu byte')
                last.pop(ch, None)
                continue
            pl = bytes(pk['bytes'][4:])
            st = last.get(ch)
            if pk['cont']:
                lo = st['k_last'] if st is not None else -math.inf
                if self.writes_between(lo, pk['k']) > 0 or (st is not None and st['cut']):
                    self.cut.append((pk['phase'], pk['k'], pk['n']))
                    last[ch] = dict(k_last=pk['k'], cut=True)
                    continue
                if st is None or any(lo < e['k'] < pk['k'] for e in self.resets):
                    self.f2_bad.append((pk['phase'], pk['k'], 'gói nối tiếp không có gói đầu trong vết'))
                    last.pop(ch, None)
                    continue
                # ghép: bỏ report và lỗi đã tách từ phần trước, tách lại cả cargo
                self.reports = [r for r in self.reports if r.get('_cargo') is not st]
                self.f2_bad = [x for x in self.f2_bad if x[1] not in st['ks']]
                st['parts'].append((pk, len(st['payload'])))
                st['payload'] += pl
                st['ks'].add(pk['k'])
                st['k_last'] = pk['k']
            else:
                st = dict(k_last=pk['k'], cut=False, payload=pl, parts=[(pk, 0)], ks={pk['k']})
                last[ch] = st
            L = self.lengths_at(st['parts'][0][0]['k'])
            if L is None:
                self.f2_bad.append((pk['phase'], pk['k'], 'gói input trước advertisement nào'))
                continue
            pieces, err = split_reports(st['payload'], L)
            if err:
                self.f2_bad.append((pk['phase'], pk['k'], err))
            for c, rid, rep in pieces:
                if rid not in RPT:
                    continue
                kind, q, nax = RPT[rid]
                ln = len(rep)
                # report thuộc mảnh chứa byte cuối của nó (đọc xong ở lần đọc đó)
                src = [x for x, off in st['parts'] if off < c + ln][-1]
                if ln < 4 + 2 * nax:
                    self.f2_bad.append((src['phase'], src['k'], f'report 0x{rid:02X} dài {ln}'))
                else:
                    raw = struct.unpack('<' + 'h' * nax, rep[4:4 + 2 * nax])
                    self.reports.append(dict(k=src['k'], t=src['t'], phase=src['phase'], id=rid, kind=kind,
                                             seq=rep[1], status=rep[2] & 3, raw=raw,
                                             v=tuple(x / float(1 << q) for x in raw), len=ln, _cargo=st))
        self.reports.sort(key=lambda r: r['k'])      # ổn định: thứ tự trong gói giữ nguyên

    # epoch = số gói reset complete (kênh 1, payload 0x01) chip đã gửi tới trước gói đó
    def _epochs(self):
        rc = [pk['k'] for pk in self.packets if pk['chan'] == CH_EXEC and pk['bytes'] is not None
              and pk['bytes'][4:5] == b'\x01' and not pk['cont']]
        self.reset_complete_k = rc
        for r in self.reports:
            r['epoch'] = bisect.bisect_left(rc, r['k'])
        last, n = {}, {}
        for r in self.reports:
            key = (r['epoch'], r['kind'])
            if key not in last:
                n[key] = r['seq']
            else:
                n[key] += (r['seq'] - last[key]) % WRAP or WRAP
            last[key] = r['seq']
            r['n'] = n[key]

    def reset_between(self, k0, k1):
        """Lần reset ĐÃ XÁC NHẬN cuối trong (k0, k1), None nếu không có (chỉ reset xác nhận được ngoại lệ
        số thứ tự)."""
        i = bisect.bisect_left(self.reset_k, k1) - 1
        if i >= 0 and self.reset_k[i] > k0:
            return self.confirmed_resets[i]
        return None

    def reset_ordinal(self, ev):
        same = [x for x in self.resets if x['phase'] == ev['phase'] and x['kind'] == ev['kind']]
        return next(i for i, x in enumerate(same) if x is ev)

    def seq_rule(self, items, key_of, name=''):
        """F4/F5: items theo thứ tự vết. Trả (vi phạm, hành vi tại reset, chuỗi +1 dài nhất theo (kịch bản, khóa)).
        Ngoại lệ chỉ áp khi có reset ĐÃ XÁC NHẬN nằm giữa hai phần tử; số 0 không qua reset xác nhận = vi phạm.
        Qua reset: cur == nxt và cur == 0 (255 → 0) → 'mo_ho' (không phân biệt về 0 với đi tiếp); cur == 0 →
        've_0'; cur == nxt → 'tiep'; còn lại 'khac'.
        TS-17: cặp không qua reset mà lệch +1 không xét khi (D12) số phần tử hụt ≤ số lần ghi không FAIL của
        host xen giữa, hay (D16) cặp chạm đoạn đọc trễ của S5 — ghi vào self.skips[name]. Qua reset: vị trí
        reset là eff_k (D15); phía xe, cur ≠ 0 và cur ≤ số lần ghi của host từ reset tới phần tử → không xét
        (D12); hành vi gán cho reset gốc của chuỗi (D14), 'cross' = phần tử trước nằm trước reset gốc (cặp đem
        so hai phía), 'via' = loại reset cuối đứng giữa."""
        bad, behave, chains = [], [], {}
        skipped = self.skips.setdefault(name, [])
        side = getattr(self.run, 'side', None)
        prev, cur = {}, {}
        for it in items:
            key = key_of(it)
            if key in prev:
                p = prev[key]
                ev = self.reset_between(p['k'], it['k'])
                nxt = (p['seq'] + 1) % WRAP
                if ev is None and it['seq'] == nxt:
                    cur[key] = cur.get(key, 0) + 1
                else:
                    cur[key] = 0
                pk_ = (it['phase'], key)
                chains[pk_] = max(chains.get(pk_, 0), cur[key])
                row = dict(phase=it['phase'], key=key, k=it['k'], prev=p['seq'], cur=it['seq'])
                if ev is None:
                    if it['seq'] != nxt:
                        lost = (it['seq'] - nxt) % WRAP
                        if 0 < lost <= self.writes_between(p['k'], it['k']):
                            skipped.append(dict(row, why='D12'))
                        elif self.in_delay(p['k'], it['k']):
                            skipped.append(dict(row, why='D16'))
                        else:
                            bad.append(row)
                else:
                    b = ('mo_ho' if it['seq'] == nxt and it['seq'] == 0 else
                         've_0' if it['seq'] == 0 else 'tiep' if it['seq'] == nxt else 'khac')
                    if side == 'xe' and b in ('tiep', 'khac') \
                            and 0 < it['seq'] <= self.writes_between(ev['eff_k'], it['k']):
                        skipped.append(dict(row, why='D12'))
                    else:
                        root = ev['root']
                        behave.append(dict(phase=root['phase'], reset=root['kind'], nth=self.reset_ordinal(root),
                                           key=key, behaviour=b, prev=p['seq'], cur=it['seq'],
                                           at_phase=it['phase'], cross=p['k'] < root['eff_k'], via=ev['kind']))
            prev[key] = it
        return bad, behave, chains

    def f4(self):
        return self.seq_rule(self.packets, lambda p: f'kenh{p["chan"]}', 'F4')

    def f5(self):
        return self.seq_rule(self.reports, lambda r: r['kind'], 'F5')

    def f6_f9(self, phase):
        """F6 (S6T7-20): lần đọc có gói hợp lệ cần một bản ghi INT (k < k_đọc) với END(giao dịch trước) < t_INT <
        t_CS, nghiêm ngặt. F9: INT → CS của lần đọc có gói hợp lệ (µs); lần đọc rỗng (D3) không vào thống kê.
        TS-17: gói hợp lệ = độ dài > 0 và không cờ FAIL; lần đọc FAIL không xét (vẫn là giao dịch trước của
        lần đọc sau)."""
        bad, delays = [], []
        prev_end = -math.inf
        for r in self.trans:
            if r['phase'] == phase and r['type'] == T_RD:
                j = bisect.bisect_left(self.int_t, r['t']) - 1
                has = j >= 0 and self.int_t[j] > prev_end and self.ints_t[j]['k'] < r['k']
                valid = (r['b'] & 0x7FFF) > 0 and not (r['flags'] & F_FAIL)
                if has and valid:
                    delays.append(r['t'] - self.int_t[j])
                if valid and not has:
                    bad.append(r['k'])
            prev_end = r['t'] + r['a']
        return bad, delays

    def after_delay_released(self, r):
        """TS-20 (khóa D3, D19): lần đọc rỗng r là lần đọc rỗng ĐẦU TIÊN sau một lần đọc trễ (F_DELAYED, có dữ
        liệu, không FAIL) mà INT đã nhả trong lúc host chờ — không cờ INT_LOW lúc CS, hoặc ≥ 2 cạnh INT trong
        khoảng chờ (H7 nhả rồi hạ lại, D19). Giữa lần đọc trễ và r chỉ có lần đọc FAIL; giao dịch khác → False."""
        i = self.tr_idx.get(r['k'])
        if i is None:
            return False
        j = i - 1
        while j >= 0 and self.trans[j]['type'] == T_RD and self.trans[j]['flags'] & F_FAIL:
            j -= 1
        if j < 0:
            return False
        d = self.trans[j]
        if d['type'] != T_RD or not d['flags'] & F_DELAYED or (d['b'] & 0x7FFF) == 0 or d['flags'] & F_FAIL:
            return False
        if not d['flags'] & F_INT_LOW:
            return True
        prev_end = (self.trans[j - 1]['t'] + self.trans[j - 1]['a']) if j >= 1 else -math.inf
        j0 = bisect.bisect_right(self.int_t, prev_end)
        j1 = bisect.bisect_left(self.int_t, d['t'])
        return sum(1 for q in range(j0, j1) if self.ints_t[q]['k'] < d['k']) >= 2

    def d3_empty(self, phase, with_dl=False):
        """D3 (S6T7-10, TS-13): số lần đọc rỗng (len 0) của kịch bản và danh sách (g, retry) của mỗi lần
        ghép được cạnh INT: g = cạnh INT của lần đọc rỗng (INT cuối k < đọc, t ≤ CS, sau END giao dịch
        trước) − max(cạnh INT trước nó, CS-low của giao dịch trước); retry = cạnh INT liền trước nằm sau
        CS giao dịch trước (INT nhả rồi dò lại).
        TS-17 (D3): giao dịch trước là lần đọc trễ (F_DELAYED) thực hiện lúc INT đã nhả (không cờ INT_LOW) và
        cạnh INT trước nằm trước CS của nó → H7 tính INT rỗng kế từ lúc nhả, không từ CS đó (bno_emu.c:544–556):
        g = cạnh INT của lần đọc rỗng − (cạnh INT trước + INT_TIMEOUT_US).
        TS-20: with_dl=True → mỗi phần tử thêm cờ dl = after_delay_released (INT rỗng kế ngay sau một lần đọc
        trễ lúc INT đã nhả: cận dưới D3_AFTER_DELAY_US thay cho D3_EMPTY_US − D3_TOL_US)."""
        n, pairs = 0, []
        prev = None
        for r in self.trans:
            if r['phase'] == phase and r['type'] == T_RD and (r['b'] & 0x7FFF) == 0:
                n += 1
                prev_end = (prev['t'] + prev['a']) if prev is not None else -math.inf
                prev_cs = prev['t'] if prev is not None else -math.inf
                j = bisect.bisect_right(self.int_t, r['t']) - 1
                if j >= 0 and self.ints_t[j]['k'] < r['k'] and self.ints_t[j]['t'] > prev_end:
                    prev_int = self.ints_t[j - 1]['t'] if j >= 1 else -math.inf
                    late_released = (prev is not None and prev['type'] == T_RD and prev['flags'] & F_DELAYED
                                     and not prev['flags'] & F_INT_LOW and -math.inf < prev_int < prev_cs)
                    if late_released:
                        p = (self.ints_t[j]['t'] - (prev_int + INT_TIMEOUT_US), False)
                    else:
                        p = (self.ints_t[j]['t'] - max(prev_int, prev_cs), prev_int > prev_cs)
                    pairs.append(p + (self.after_delay_released(r),) if with_dl else p)
            prev = r
        return n, pairs

    def phase_recs(self, phase):
        return [r for r in self.run.recs if r['phase'] == phase]

    def phase_marks(self, phase, code=None):
        return [m for m in self.marks if m['phase'] == phase and (code is None or m['a'] == code)]

    # F1 (S6T7-05, TS-17): phần tử CÓ THỨ TỰ theo đoạn giữa hai reset được yêu cầu — không gộp, không đếm
    def control_signature(self, phase, skip=frozenset()):
        """Chữ ký F1 của kịch bản (TS-17): tuple các đoạn, mỗi đoạn là tuple phần tử theo thứ tự vết, chỉ gồm
        gói do host yêu cầu: ('RST', kind) reset chân; ('RST_HOST',) lệnh reset host không FAIL; ('H', kênh,
        loại, mục) lần ghi khác của host kênh ≤ 2 (mục = id cảm biến cho 0xFD/0xFE). Gói chip không vào chữ
        ký (D12, D15). Reset TMO của thư viện thuộc chuỗi khởi tạo của reset trước nó (root khác chính nó,
        D14) cùng bản ghi TMO của nó bị bỏ: không cắt đoạn, không thành phần tử; reset TMO ngoài chuỗi giữ
        ('H', 'TMO') và ('RST', 'tmo'). skip = chỉ số bản ghi bỏ khỏi chữ ký (R3-1)."""
        ev_of = {e['k']: e for e in self.resets}
        chained_tmo = {e['tmo_k'] for e in self.resets if e['root'] is not e and 'tmo_k' in e}
        segs, cur = [], []
        for r in self.run.recs:
            if r['phase'] != phase:
                continue
            if r['k'] in skip:
                continue
            if r['type'] == T_RST:
                ev = ev_of.get(r['k'])
                if ev is not None and ev['root'] is not ev:
                    continue                                    # D14: reset TMO trong chuỗi khởi tạo
                segs.append(cur)
                cur = [('RST', ev['kind'] if ev is not None else 'pin_khac')]
            elif r['type'] == T_TMO:
                if r['k'] not in chained_tmo:
                    cur.append(('H', 'TMO'))
            elif r['type'] == T_WR and r['d'][2] <= CH_CONTROL:
                b = packet_bytes(r)
                pl = b[4:] if b is not None else r['d'][4:]
                typ = pl[0] if pl else None
                if r['d'][2] == CH_EXEC and typ == 0x01 and not (r['flags'] & F_FAIL):
                    segs.append(cur)
                    cur = [('RST_HOST',)]
                    continue
                sub = pl[1] if typ in (SET_FEATURE, GET_FEATURE_REQ) and len(pl) > 1 else None
                cur.append(('H', r['d'][2], typ, sub))
        segs.append(cur)
        # TS-19 (D18): sau reset chân giữa chừng (S4) thứ tự lệnh host là khác biệt khai báo — đoạn đó chỉ so
        # tập lệnh (sắp lại, vẫn đếm từng lệnh); các đoạn khác giữ thứ tự
        out = []
        for seg in segs:
            if phase == 'S4' and seg and seg[0] == ('RST', 'pin'):
                seg = seg[:1] + sorted(seg[1:], key=repr)
            if seg:
                out.append(tuple(seg))
        return tuple(out)


# ── 4. kiểm từng lượt cho một kịch bản ───────────────────────────────────────────────────────────

def init_info(run, A, phase):
    i = run.p['init'].get(phase)
    rc = ms = None
    if i:
        try:
            rc, ms = int(i['rc']), int(i['init_ms'])
        except (KeyError, ValueError):
            pass
    if rc is None:
        m = A.phase_marks(phase, MK_INIT_DONE)
        mm = A.phase_marks(phase, MK_INIT_MS)
        if m and mm and run.p['version'] == 2:
            rc = m[0]['b'] - 65536 if m[0]['b'] >= 32768 else m[0]['b']
            ms = mm[0]['b']
    return rc, ms


def exp_period(side, kind, set_us):
    # bàn: H7 chip_period (bno_emu.c:78–82, khóa D4 TS-13: 50 000 → 49 888, 10 000 → 9 978 µs);
    # xe accel: 1e6 / tần số khai báo D4; xe gyro/game RV: chu kỳ đặt; None khi không có khai báo
    if side == 'ban':
        return set_us + int(set_us * RATE_PPM / 1e6)
    if kind == 'accel':
        hz = DECL_ACCEL_HZ_BY_SET.get(set_us)
        return 1e6 / hz if hz else None
    return float(set_us)


def one_period(dt, exp):
    return 0.5 * exp <= dt < 1.5 * exp   # khoảng làm tròn về đúng một chu kỳ kỳ vọng


def deu_range(ts, exp):
    """(i0, i1) của đoạn report liền nhau dài nhất (theo độ trải) mà mọi khoảng đúng một chu kỳ kỳ vọng
    (one_period); (0, 0) khi không có đoạn ≥ 2 report."""
    best, start = (0, 0), 0
    for i in range(1, len(ts) + 1):
        if i == len(ts) or not one_period(ts[i] - ts[i - 1], exp):
            if i - start >= 2 and (best[1] - best[0] < 2 or ts[i - 1] - ts[start] > ts[best[1] - 1] - ts[best[0]]):
                best = (start, i)
            start = i
    return best


def win60(rr, p3):
    """Cửa sổ 60 s như F8 trên dãy report cùng loại rr: bắt đầu ở report đầu có lần đọc chan-3 có dữ liệu trước
    nó (p3 = prev_input_end), gồm các report có t ≤ t0 + 60 s; None khi không còn report nào ở t ≥ t0 + 60 s
    (chưa đủ 60 s quan sát). TS-17 (D17): accel chỉ xét chu kỳ trung bình trên cửa sổ này."""
    i = next((i for i, r in enumerate(rr) if p3.get(r['k']) is not None), None)
    if i is None:
        return None
    t0 = rr[i]['t']
    if rr[-1]['t'] < t0 + B_WINDOW_US:
        return None
    return [r for r in rr[i:] if r['t'] <= t0 + B_WINDOW_US]


def set_period(A, phase, rid, k0):
    """Chu kỳ host đặt cho report rid = interval của ghi FD <rid> không FAIL cuối trong kịch bản trước bản ghi
    k0 (MK_INIT_DONE); 0 khi không có."""
    wrs = [w for w in A.writes if w['phase'] == phase and w['k'] < k0
           and w['chan'] == CH_CONTROL and not w['fail']
           and w['payload'][:2] == bytes([SET_FEATURE, rid]) and len(w['payload']) >= 9]
    return u32le(wrs[-1]['payload'], 5) if wrs else 0


def accel_window(A, run, phase, k0, p3):
    """TS-17 D17 + TS-19 (v): dãy report accel để đo chu kỳ trung bình 60 s, hay None khi vết không đủ thời
    lượng xét. Vết 'đủ' khi có ≥ 60 s chạy liên tục: giao của đoạn 'đều' dài nhất (deu_range theo chu kỳ host
    đặt) của gyro và của game RV dài ≥ 60 s; cửa sổ = win60 trên report accel nằm trong khoảng giao đó (vết
    ngừng giữa chừng hay ngắn hơn 60 s → None → 'không đủ điều kiện', không phải 'không đạt')."""
    spans = []
    for kind in ('gyro', 'game_rv'):
        set_us = set_period(A, phase, KIND_ID[kind], k0)
        exp = exp_period(run.side, kind, set_us) if set_us else None
        if exp is None:
            return None
        rr = [r for r in A.reports if r['phase'] == phase and r['kind'] == kind and r['k'] > k0]
        i0, i1 = deu_range([r['t'] for r in rr], exp)
        if i1 - i0 < 2:
            return None
        spans.append((rr[i0]['t'], rr[i1 - 1]['t']))
    lo, hi = max(a for a, _ in spans), min(b for _, b in spans)
    if hi - lo < B_WINDOW_US:
        return None
    acc = [r for r in A.reports if r['phase'] == phase and r['kind'] == 'accel' and r['k'] > k0
           and lo <= r['t'] <= hi]
    return win60(acc, p3)


def prev_input_end(A):
    """{k lần đọc: END lần đọc chan-3 có dữ liệu trước nó (None khi chưa có)} — đầu mút bất định của F8."""
    out, last = {}, None
    for r in A.trans:
        if r['type'] == T_RD:
            out[r['k']] = last
            if (r['b'] & 0x7FFF) > 0 and r['d'][2] == CH_INPUT and not (r['flags'] & F_FAIL):
                last = r['t'] + r['a']
    return out


def tol_verdict(err, u, limit=B_LIMIT):
    """Spec §4 (đạt / không đạt / chưa kết luận) cho một sai số tương đối `err` có bất định đo `u` so ngưỡng
    `limit`: 'dat' khi |err| + u ≤ limit; 'khong_dat' khi |err| − u > limit; còn lại khoảng [|err| − u;
    |err| + u] chứa ngưỡng → 'chua_ket_luan' (không nới ngưỡng). Dùng chung cho F8 và số khai báo D4 phía xe."""
    if abs(err) + u <= limit:
        return 'dat'
    if abs(err) - u > limit:
        return 'khong_dat'
    return 'chua_ket_luan'


def period_match(A, reps, side, kind, set_us, cost=None, p3=None):
    """S6T7-04, S6T7-09: chu kỳ trung bình của dãy report liền nhau `reps` (cùng loại) so chu kỳ kỳ vọng theo
    chu kỳ host đặt set_us (exp_period: bàn khóa D4 = đặt × (1 + RATE_PPM·1e-6); xe accel 1e6 / tần số khai
    báo D4, gyro / game RV = đặt). Bất định đo như F8: u = (w0 + w1) / độ trải, w = t(report) − END(lần đọc
    chan-3 có dữ liệu trước), cộng chi phí ghi vết khi có (§4.1, TS-14). Như cửa sổ F8, dãy bắt đầu ở report
    đầu có lần đọc chan-3 có dữ liệu trước nó.
    Bàn: err = trung bình / kỳ vọng − 1; verdict 'dat' khi |err| ≤ u (kỳ vọng đã khóa đúng giá trị, D4),
    ngoài ra 'khong_dat'.
    Xe (khóa D4: "số đo phía xe khớp số khai báo trong 0,6 %", số khai báo tính bằng Hz): err = tần số đo /
    tần số khai báo − 1 = kỳ vọng / trung bình − 1; verdict theo §4 (`tol_verdict`): 'dat' chỉ khi |err| + u
    ≤ 0,6 %; 'khong_dat' khi |err| − u > 0,6 %; khoảng bất định chứa ngưỡng → 'chua_ket_luan' (S6T7-04,
    S6T7-09 vòng 6; một luật cho S1/S2 và S3).
    Trả dict(ok, verdict, mean_us, exp_us, err, u); ok = (verdict == 'dat'); verdict None (ok False) khi thiếu
    kỳ vọng, < 2 report hay thiếu đầu mút."""
    exp = exp_period(side, kind, set_us) if set_us else None
    res = dict(ok=False, verdict=None, mean_us=None, exp_us=exp, err=None, u=None)
    p3 = prev_input_end(A) if p3 is None else p3
    reps = reps[next((i for i, r in enumerate(reps) if p3.get(r['k']) is not None), len(reps)):]
    if exp is None or len(reps) < 2:
        return res
    e0, e1 = p3.get(reps[0]['k']), p3.get(reps[-1]['k'])
    span = reps[-1]['t'] - reps[0]['t']
    if e0 is None or e1 is None or span <= 0:
        return res
    mean = span / (len(reps) - 1)
    u = ((reps[0]['t'] - e0) + (reps[-1]['t'] - e1)) / span + (cost or 0.0)
    if side == 'xe':
        err = exp / mean - 1.0                  # tần số đo / tần số khai báo − 1 (D4 khai báo bằng Hz)
        verdict = tol_verdict(err, u)
    else:
        err = mean / exp - 1.0
        verdict = 'dat' if abs(err) <= u else 'khong_dat'
    res.update(ok=verdict == 'dat', verdict=verdict, mean_us=mean, err=err, u=u)
    return res


def pending_read_k(A, wr, side):
    """S3 phía xe (TS-12): k của lần đọc có dữ liệu đầu sau lần ghi wr khi lúc ghi chip có gói chờ (cạnh INT
    k < ghi, sau END giao dịch trước, t ≤ CS, chưa lần đọc nào phục vụ, và cờ INT_LOW của lần ghi) — report
    của lần đọc đó có nguồn trước lần ghi. Chứng cứ này chỉ đủ ở phía xe: khóa D3 khai báo chip thật chỉ hạ
    INT khi có gói (lần đọc rỗng phía xe làm D3_chip_doc_rong không đạt), nên cạnh INT chưa phục vụ là một
    gói đang chờ. Phía bàn → None (S6T7-R5-1): H7 hạ INT với gói độ dài 0 mỗi 10 ms khi rảnh và host dùng
    đúng lần INT đó để ghi (G0 §4 điểm 2, D3), nên cạnh INT trước lần ghi không chứng minh có gói chờ; không
    quy report đầu sau FD về lịch cũ theo cạnh INT đó. None cả khi không chứng minh được."""
    if side != 'xe' or not (wr['flags'] & F_INT_LOW):
        return None
    last_end = next((x['t'] + x['a'] for x in reversed(A.trans) if x['k'] < wr['k']), -math.inf)
    if not any(x['k'] < wr['k'] and last_end < x['t'] <= wr['t'] for x in A.ints):
        return None
    return next((r['k'] for r in A.trans if r['k'] > wr['k'] and r['type'] == T_RD
                 and (r['b'] & 0x7FFF) > 0 and not (r['flags'] & F_FAIL)), None)


def stimuli(run, A, phase, f4c, f5c, ws=None, cost=None, und=None):
    """Kích thích bắt buộc (L7-15) có trong vết của lượt: {tên: bool}. cost = chi phí ghi vết (bất định).
    Riêng 'thoi_luong_60s' phía xe có ba mức (§4): True, False, hay chuỗi 'chua_ket_luan' khi đoạn đều 60 s
    có nhưng tần số đo so số khai báo D4 rơi vào khoảng bất định chứa ngưỡng 0,6 % (không loại nào ngoài
    hẳn ngưỡng); `und` (list, nếu đưa) nhận mô tả từng loại report chưa kết luận."""
    s = {}
    if phase in ('S1', 'S2'):
        first_pk = next((p['k'] for p in A.packets if p['phase'] == phase), None)
        s['reset_khoi_tao'] = any(r['phase'] == phase and r['kind'] == 'pin' and r['confirmed'] and
                                  (first_pk is None or r['k'] < first_pk) for r in A.resets)
        s['quay_vong_kenh_input'] = f4c.get((phase, f'kenh{CH_INPUT}'), 0) >= WRAP
        for kind in KIND_ID:
            s[f'quay_vong_{kind}'] = f5c.get((phase, kind), 0) >= WRAP
        m = A.phase_marks(phase, MK_INIT_DONE)
        k0 = m[0]['k'] if m else -1
        # G0 §7: mỗi loại report phải có đoạn chạy ĐỀU trải đủ 60 s sau MK_INIT_DONE (cả hai phía, khóa
        # §4 TS-7); 'đều' = mọi khoảng đúng một chu kỳ kỳ vọng theo chu kỳ host đặt = interval của ghi
        # FD <id> cuối trước MK_INIT_DONE (S6T7-04); chu kỳ trung bình của đoạn khớp kỳ vọng theo chu kỳ đặt
        # trong bất định đo như F8 (period_match) — luật đếm [0,5T; 1,5T) riêng không xác nhận được nhịp.
        # Xe (vòng 6, S6T7-04): so số khai báo D4 theo §4 — ngoài hẳn 0,6 % → không có đoạn đều theo số khai
        # báo (thiếu kích thích); khoảng bất định chứa ngưỡng → 'chua_ket_luan', không tính là đạt
        ok_deu, chua = True, False
        p3 = prev_input_end(A)
        for rid, (kind, _, _) in RPT.items():
            set_us = set_period(A, phase, rid, k0)
            exp = exp_period(run.side, kind, set_us) if set_us else None
            if exp is None:
                ok_deu = False
                continue
            rr = [r for r in A.reports if r['phase'] == phase and r['kind'] == kind and r['k'] > k0]
            if kind == 'accel':
                # TS-17 (khóa §3, D17): luật 'đều' chỉ áp cho gyro và game RV; accel xét chu kỳ trung bình
                # trên cửa sổ 60 s như F8; TS-19 (v): chỉ đo khi vết có ≥ 60 s chạy liên tục
                seg = accel_window(A, run, phase, k0, p3)
                if seg is None or len(seg) < 2:
                    ok_deu = False
                    continue
            else:
                i0, i1 = deu_range([r['t'] for r in rr], exp)
                seg = rr[i0:i1]
                if len(seg) < 2 or seg[-1]['t'] - seg[0]['t'] < B_WINDOW_US:
                    ok_deu = False
                    continue
            pm = period_match(A, seg, run.side, kind, set_us, cost, p3)
            if pm['verdict'] == 'chua_ket_luan':
                chua = True
                if und is not None:
                    und.append(f'thoi_luong_60s {kind}: tần số đo lệch số khai báo D4 {100 * pm["err"]:+.3f} %, '
                               f'bất định {100 * pm["u"]:.3f} %, khoảng bất định chứa ngưỡng 0,6 %')
            elif not pm['ok']:
                ok_deu = False
        s['thoi_luong_60s'] = 'chua_ket_luan' if ok_deu and chua else ok_deu
    elif phase == 'S3':
        s['doi_chu_ky_2_lan'] = len(A.phase_marks(phase, MK_PERIOD)) >= 2
    elif phase == 'S4':
        s['reset_chan_RST'] = any(r['phase'] == 'S4' and r['kind'] == 'pin' and r['confirmed'] for r in A.resets)
        s['reset_lenh_host'] = any(r['phase'] == 'S4' and r['kind'] == 'host' and r['confirmed'] for r in A.resets)
    elif phase == 'S5':
        s['doc_tre'] = doc_tre_ok(A, phase)
        if ws is None:
            ws = write_stimuli(A, phase, run.side)
        if run.side == 'ban':                               # TS-12: xe không có ca 'rảnh'
            s['ghi_luc_ranh'] = any(x['proven'] == 'ranh' for x in ws)
        s['ghi_luc_co_goi_cho'] = any(x['proven'] == 'co_goi_cho' for x in ws)
    return s


def doc_tre_ok(A, phase):
    """S5 đọc trễ (S6T7-20): ít nhất một lần đọc F_DELAYED, và MỌI lần đọc F_DELAYED có CS − (cạnh INT đầu sau
    END của giao dịch trước) ≥ MK_HOST_DELAY b × 1000 µs."""
    m = A.phase_marks(phase, MK_HOST_DELAY)
    if not m:
        return False
    need = m[-1]['b'] * 1000
    prev_end = {}
    pe = -math.inf
    for x in A.trans:
        prev_end[x['k']] = pe
        pe = x['t'] + x['a']
    any_d = False
    for r in A.trans:
        if r['phase'] != phase or r['type'] != T_RD or not (r['flags'] & F_DELAYED):
            continue
        any_d = True
        j = bisect.bisect_right(A.int_t, prev_end[r['k']])
        if j >= len(A.ints_t) or A.ints_t[j]['t'] >= r['t'] or A.ints_t[j]['k'] >= r['k']:
            return False
        if r['t'] - A.ints_t[j]['t'] < need:
            return False
    return any_d


def doc_tre_retry(A, phase):
    """Số lần đọc F_DELAYED có ≥ 2 cạnh INT trong khoảng chờ (chip nhả rồi dò lại) — chỉ báo, hai phía."""
    prev_end = {}
    pe = -math.inf
    for x in A.trans:
        prev_end[x['k']] = pe
        pe = x['t'] + x['a']
    n = 0
    for r in A.trans:
        if r['phase'] == phase and r['type'] == T_RD and r['flags'] & F_DELAYED:
            j0 = bisect.bisect_right(A.int_t, prev_end[r['k']])
            j1 = bisect.bisect_left(A.int_t, r['t'])
            if sum(1 for j in range(j0, j1) if A.ints_t[j]['k'] < r['k']) >= 2:
                n += 1
    return n


def doc_tre_class(A, phase):
    """S5 (S6T7-20, G0 §7): tập lớp hành vi INT của các lần đọc F_DELAYED CÓ DỮ LIỆU — 'tha_thu_lai'
    (≥ 2 cạnh INT k < đọc trong (END giao dịch trước, CS): chip nhả INT rồi dò lại), 'giu' (đúng 1 cạnh
    và cờ F_INT_LOW), 'nha' (1 cạnh, không F_INT_LOW)."""
    prev_end = {}
    pe = -math.inf
    for x in A.trans:
        prev_end[x['k']] = pe
        pe = x['t'] + x['a']
    cls = set()
    for r in A.trans:
        if r['phase'] != phase or r['type'] != T_RD or not (r['flags'] & F_DELAYED) \
                or (r['b'] & 0x7FFF) == 0:
            continue
        j0 = bisect.bisect_right(A.int_t, prev_end[r['k']])
        j1 = bisect.bisect_left(A.int_t, r['t'])
        edges = sum(1 for j in range(j0, j1) if A.ints_t[j]['k'] < r['k'])
        if edges >= 2:
            cls.add('tha_thu_lai')
        elif edges == 1:
            cls.add('giu' if r['flags'] & F_INT_LOW else 'nha')
    return tuple(sorted(cls))


def u32le(b, o):
    return struct.unpack_from('<I', b, o)[0]


def fc_ok(A, pk, rid):
    """Phản hồi Get Feature (0xFC <rid>) đủ dài theo advertisement đang dùng (TS-12): byte gói có,
    payload[0:2] == (0xFC, rid) và len(payload) >= L[0xFC]; thiếu L hay thiếu 0xFC → False."""
    if pk is None or pk['bytes'] is None:
        return False
    L = A.lengths_at(pk['k'])
    if not L or GET_FEATURE_RESP not in L:
        return False
    pl = pk['bytes'][4:]
    return pl[:2] == bytes([GET_FEATURE_RESP, rid]) and len(pl) >= L[GET_FEATURE_RESP]


def write_stimuli(A, phase, side):
    """S5 (S6T7-02, TS-12): mỗi mốc ghi (MK_WRITE_IDLE 8 / MK_WRITE_PEND 9; b = 0xFFFF = không ghi
    được): lần ghi FD 02 có interval == chu kỳ env sau mốc và trước mốc MK_WRITE_DONE (phải b == 1,
    b = 0xFFFE = tác vụ ghi hết hạn), trạng thái chip lúc ghi CHỨNG MINH ĐƯỢC từ vết — bàn: 'rảnh' khi
    lần đọc có dữ liệu đầu sau ghi là gói kênh 2 mang 0xFC; 'có gói chờ' khi có cạnh INT trước ghi và
    INT còn thấp ngay trước CS — xe: chỉ 'có gói chờ' (MK_WRITE_IDLE là giới hạn); phản hồi FC 02 và
    gói chờ còn đến đúng thứ tự (F7). wr_k/resp_k = chỉ số bản ghi của lần ghi và phản hồi (R3-1:
    bỏ khỏi chữ ký F1 của ca rảnh)."""
    out = []
    marks = [m for m in A.marks if m['phase'] == phase and m['a'] in (MK_WRITE_IDLE, MK_WRITE_PEND)]
    for m in marks:
        ent = dict(code=m['a'], k=m['k'], attempted=False, proven=None, resp_ok=False, delivered=None,
                   fault=False, reason='', wr_k=None, resp_k=None, changes=None)
        out.append(ent)
        if m['b'] == HOLD_FAILED:
            ent['reason'] = 'mốc b=0xFFFF: lần ghi không được thực hiện'
            continue
        nxt_done = next((x for x in A.marks if x['k'] > m['k'] and x['a'] == MK_WRITE_DONE), None)
        lim = nxt_done['k'] if nxt_done else math.inf
        wr = next((w for w in A.writes if m['k'] < w['k'] < lim and w['chan'] == CH_CONTROL
                   and w['payload'][:2] == bytes([SET_FEATURE, 0x02]) and not w['fail']
                   and len(w['payload']) >= 9 and u32le(w['payload'], 5) == A.run.period_us), None)
        if wr is None:
            ent['reason'] = 'không tìm được lần ghi FD 02 đúng interval sau mốc'
            continue
        next_wr_k = next((w['k'] for w in A.writes if w['k'] > wr['k']), math.inf)
        resp = next((p for p in A.packets if wr['k'] < p['k'] < next_wr_k and p['chan'] == CH_CONTROL
                     and not p['cont'] and not p['fail']), None)
        ent['wr_k'] = wr['k']
        ent['resp_k'] = resp['k'] if resp is not None else None
        # TS-17 (F7, D13): lần ghi ĐỔI cấu hình khi payload Set Feature khác lần ghi FD 02 không FAIL gần nhất
        # trước nó, hay giữa hai lần ghi có sự kiện reset (cấu hình đã mất), hay chưa có lần ghi nào trước
        prev_w = next((w for w in reversed(A.writes) if w['k'] < wr['k'] and not w['fail']
                       and w['chan'] == CH_CONTROL and w['payload'][:2] == bytes([SET_FEATURE, 0x02])), None)
        ent['changes'] = prev_w is None or bytes(prev_w['payload']) != bytes(wr['payload']) \
            or any(prev_w['k'] < e['k'] < wr['k'] for e in A.resets)
        done = next((x for x in A.marks if x['k'] > wr['k'] and x['a'] == MK_WRITE_DONE), None)
        if done is not None and done['b'] == WRITE_TIMEOUT:
            ent['reason'] = 'lần ghi hết hạn (0xFFFE: tác vụ ghi chưa xong, S6T7-16)'
            continue
        if done is None or done['b'] != 1:
            ent['reason'] = 'lần ghi thất bại (WRITE_DONE thiếu hay b ≠ 1)'
            continue
        ent['attempted'] = True
        last_end = next((x['t'] + x['a'] for x in reversed(A.trans) if x['k'] < wr['k']), -math.inf)
        e_w = next((x for x in reversed(A.ints) if x['k'] < wr['k'] and x['t'] <= wr['t'] and x['t'] > last_end),
                   None)
        resp_ok = fc_ok(A, resp, 0x02)
        first_pkt = next((r for r in A.trans if wr['k'] < r['k'] < next_wr_k and r['type'] == T_RD
                          and (r['b'] & 0x7FFF) > 0 and not (r['flags'] & F_FAIL)), None)
        ent['resp_ok'] = resp_ok
        ent['fault'] = resp is not None and not resp_ok
        # gói chờ còn được giao đúng thứ tự (gói dữ liệu đầu sau ghi mà không phải resp) — từ TS-17 chỉ còn là
        # chỉ báo 'delivered' (D12: chip thật làm mất gói chờ), không vào kết luận F7
        last_chan = {}
        last_kind = {}
        for pk in A.packets:
            if pk['k'] < wr['k'] and not pk['cont']:
                last_chan[pk['chan']] = pk['seq']
        for rp in A.reports:
            if rp['k'] < wr['k']:
                last_kind[rp['kind']] = rp['seq']
        cand = next((pk for pk in A.packets if wr['k'] < pk['k'] < next_wr_k and not pk['cont'] and pk is not resp),
                    None)
        if cand is not None:
            ok = last_chan.get(cand['chan']) is not None and cand['seq'] == (last_chan[cand['chan']] + 1) % WRAP
            if ok and cand['chan'] in INPUT_CHANNELS:
                ok = all(last_kind.get(x['kind']) is not None and
                         x['seq'] == (last_kind[x['kind']] + 1) % WRAP
                         for x in A.reports if x['k'] == cand['k'])
            ent['delivered'] = ok
        # trạng thái chứng minh được (TS-12)
        reasons = []
        idle_read = first_pkt is not None and first_pkt['d'][2] == CH_CONTROL \
            and first_pkt['d'][4] == GET_FEATURE_RESP
        if side == 'ban':
            if idle_read:
                ent['proven'] = 'ranh'            # TS-12: gói đầu sau ghi là phản hồi
            elif e_w is not None and wr['flags'] & F_INT_LOW:
                ent['proven'] = 'co_goi_cho'      # TS-12: cạnh INT chưa phục vụ + INT còn thấp trước CS
            else:
                ent['proven'] = 'khong_chung_minh'
            if e_w is None:
                reasons.append('thiếu cạnh INT trước lần ghi')
            if not (wr['flags'] & F_INT_LOW):
                reasons.append('ghi không có cờ INT_LOW')
            if first_pkt is None:
                reasons.append('thiếu gói đầu sau lần ghi')
        else:
            if m['a'] == MK_WRITE_IDLE:
                ent['proven'] = 'gioi_han'        # TS-12: chip thật không có ca ghi lúc rảnh
                reasons.append('TS-12: chip thật không có ca ghi lúc rảnh')
            elif e_w is not None and wr['flags'] & F_INT_LOW:
                ent['proven'] = 'co_goi_cho'      # D3: chip thật chỉ hạ INT khi có gói
            else:
                ent['proven'] = 'khong_chung_minh'
                if e_w is None:
                    reasons.append('thiếu cạnh INT trước lần ghi')
                elif not (wr['flags'] & F_INT_LOW):
                    reasons.append('ghi không có cờ INT_LOW')
        ent['reason'] = '; '.join(reasons)
    return out


def f7_bad(ws, side):
    """F7 (TS-17, D12, D13): các lần ghi S5 không đạt. Bàn: mọi lần ghi chứng minh được ('ranh', 'co_goi_cho')
    cần phản hồi 0xFC 02 đúng (bàn luôn trả). Xe: chỉ lần ghi ĐỔI cấu hình ('changes') mới cần 0xFC đúng —
    lần ghi không đổi gì thì chip thật không trả (D13). Gói kênh 2 sai loại sau lần ghi ('fault') là lỗi ở cả
    hai phía. Vế 'gói đang chờ vẫn được giao' đã bỏ (D12); trường 'delivered' chỉ còn để báo."""
    return [x for x in ws if x['attempted'] and
            ((x['proven'] in ('ranh', 'co_goi_cho') and not x['resp_ok'] and (side == 'ban' or x['changes']))
             or x['fault'])]


def trace_cost_frac(tc, env):
    """cost = |with_us/without_us − 1| của env từ file hiệu chuẩn chi phí ghi vết (§4.1, TS-14); None khi
    không có file. Có file mà không phải dict, thiếu env hay giá trị không phải số dương → InputError
    (main kiểm hai env trước khi chạy)."""
    if tc is None:
        return None
    if not isinstance(tc, dict) or env not in tc:
        raise InputError(f'--trace-cost: thiếu môi trường {env}')
    x = tc[env]
    if not isinstance(x, dict):
        raise InputError(f'--trace-cost {env}: cần {{"with_us":…, "without_us":…}}')
    w, wo = x.get('with_us'), x.get('without_us')
    if not (isinstance(w, (int, float)) and not isinstance(w, bool) and w > 0
            and isinstance(wo, (int, float)) and not isinstance(wo, bool) and wo > 0):
        raise InputError(f'--trace-cost {env}: with_us/without_us phải là số dương')
    return abs(w / wo - 1.0)


def s3_order(run, A, cost=None):
    """S3 (S6T7-09): mỗi mốc đổi chu kỳ (MK_PERIOD, kỳ mới = b·100 µs) và mỗi loại: WR = ghi FD <id> không FAIL
    có interval == kỳ mới trong (m.k, hết đổi kế); FC = gói FC <id> đầu sau WR (fc_ok: đủ dài advertisement).
    Khoảng giữa hai report liền nhau của loại xếp 'mới' khi đúng một chu kỳ kỳ vọng mới (one_period); nhịp kỳ
    vọng = exp_period (bàn new·(1+RATE_PPM·1e-6); xe accel 1e6/tần số khai báo D4 của kỳ — không có khóa → ok
    False; xe gyro/game_rv new). Nhịp mới xuất hiện TRƯỚC FC → sai thứ tự FD → FC → report nhịp mới: chỉ xét
    khoảng giữa hai report đều có nguồn sau FD, đọc trước FC. Nguồn sau FD = đọc sau WR; phía xe trừ thêm
    lần đọc gói đã chờ lúc ghi (pending_read_k, TS-12 + D3 chip chỉ hạ INT khi có gói). Phía bàn không trừ
    (S6T7-R5-1): cạnh INT trước lần ghi có thể là INT rỗng, hai report cách nhau một kỳ mới cùng đọc sau FD
    và trước FC là nhịp mới sớm (H7 đúng thứ tự xếp 0xFC ngay lúc nhận FD nên giữa FD và 0xFC có nhiều
    nhất một gói input đã chờ). R4-2: report cũ đọc muộn TRƯỚC FD rồi report cũ đang chờ đọc ngay sau FD
    không phải nhịp mới (khoảng bắt đầu trước FD). 'ok' khi có WR, FC, exp_new, không có nhịp mới sớm, ít
    nhất một khoảng mới sau FC, MỌI khoảng sau đều mới VÀ chu kỳ trung bình các khoảng sau khoảng mới đầu
    (bỏ khoảng chuyển tiếp) khớp kỳ mới (period_match; S6T7-09: 'gần kỳ mới hơn kỳ cũ' không đủ): bàn
    trong bất định đo; xe theo §4 so số khai báo D4 ± 0,6 % — mọi điều kiện thứ tự đạt mà khoảng bất định
    chứa ngưỡng thì hàng có chua_ket_luan=True (ok False; vòng 6, S6T7-09). t_cmd_to_new_ms chỉ để báo."""
    out = []
    marks = A.phase_marks('S3', MK_PERIOD)
    p3 = prev_input_end(A)
    old = run.period_us
    for j, m in enumerate(marks):
        new = m['b'] * 100
        end_k = marks[j + 1]['k'] if j + 1 < len(marks) else math.inf
        for rid, (kind, _, _) in RPT.items():
            exp_new = exp_period(run.side, kind, new)

            def is_new(dt, _n=exp_new):
                return _n is not None and one_period(dt, _n)

            wr = next((w for w in A.writes if m['k'] < w['k'] < end_k and w['chan'] == CH_CONTROL
                       and not w['fail'] and w['payload'][:2] == bytes([SET_FEATURE, rid])
                       and len(w['payload']) >= 9 and u32le(w['payload'], 5) == new), None)
            fc = None if wr is None else next(
                (p for p in A.packets if wr['k'] < p['k'] < end_k and p['chan'] == CH_CONTROL
                 and not p['cont'] and not p['fail'] and fc_ok(A, p, rid)), None)
            ds, dts, reps_after = [], [], []
            early = False
            # TS-20 (khóa §3): phía xe, FC của lệnh này mất theo D12 — kênh 2 hụt seq giữa gói kênh 2 cuối trước
            # WR và gói kênh 2 đầu sau WR, số gói hụt ≤ số lần ghi xen giữa, và có lần ghi cờ INT_LOW (chip đang
            # có gói chờ) trong khoảng đó → chấm WR → report chu kỳ mới, mốc FC thay bằng lần ghi INT_LOW đầu đó
            fc_d12 = None
            if fc is None and wr is not None and run.side == 'xe':
                c2 = [p for p in A.packets if p['chan'] == CH_CONTROL and not p['cont'] and not p['fail']]
                bef = next((p for p in reversed(c2) if p['k'] < wr['k']), None)
                aft = next((p for p in c2 if wr['k'] < p['k'] < end_k), None)
                if bef is not None and aft is not None:
                    lost2 = (aft['seq'] - bef['seq'] - 1) % WRAP
                    w_low = [w for w in A.writes if wr['k'] < w['k'] < aft['k'] and not w['fail']
                             and w['flags'] & F_INT_LOW]
                    if 0 < lost2 <= A.writes_between(wr['k'], aft['k']) and w_low:
                        fc_d12 = w_low[0]
            fc_ref = fc if fc is not None else fc_d12
            if fc_ref is not None:
                reps = [r for r in A.reports if r['kind'] == kind and r['phase'] == 'S3'
                        and r['k'] < end_k]
                pend_k = pending_read_k(A, wr, run.side)

                def src_after_fd(r, _w=wr['k'], _p=pend_k):
                    return r['k'] > _w and r['k'] != _p

                early = any(is_new(b['t'] - a['t']) for a, b in zip(reps, reps[1:])
                            if src_after_fd(a) and src_after_fd(b) and b['k'] < fc_ref['k'])
                for a, b in zip(reps, reps[1:]):
                    if b['k'] > fc_ref['k']:
                        # TS-17 (D12): cặp report mà F5 không xét vì lần ghi của host làm mất report ở giữa
                        # (hụt ≤ số lần ghi xen giữa) trải hơn một chu kỳ — không phải mẫu của luật 'mọi khoảng
                        # đúng một chu kỳ' (None), vẫn giữ trong dãy tính chu kỳ trung bình
                        lost = (b['seq'] - a['seq'] - 1) % WRAP
                        d12 = 0 < lost <= A.writes_between(a['k'], b['k'])
                        ds.append(None if d12 else is_new(b['t'] - a['t']))
                        dts.append(b['t'] - a['t'])
                        reps_after.append(b)
            first_new = next((i for i, x in enumerate(ds) if x), None)
            # khoảng mới đầu là khoảng chuyển tiếp (lịch đặt lại giữa chừng) → không vào trung bình; các
            # khoảng sau phải theo chu kỳ mới trong bất định đo (S6T7-09)
            steady = reps_after[first_new:] if first_new is not None else []
            pm = period_match(A, steady, run.side, kind, new, cost, p3) if len(steady) >= 2 else None
            # TS-17 (khóa §3, D17): 'MỌI khoảng sau đều đúng một chu kỳ mới' chỉ áp cho gyro và game RV; accel
            # chỉ cần chu kỳ trung bình khớp (pm)
            order_ok = wr is not None and fc_ref is not None and exp_new is not None and not early \
                and first_new is not None and (kind == 'accel' or all(x is not False for x in ds[first_new:]))                 and pm is not None
            ok = order_ok and pm['ok']
            # §4: thứ tự đúng nhưng tần số đo phía xe so số khai báo D4 có khoảng bất định chứa ngưỡng 0,6 %
            chua = order_ok and pm['verdict'] == 'chua_ket_luan'
            t_ms = round((reps_after[first_new]['t'] - wr['t']) / 1000.0, 3) \
                if wr is not None and first_new is not None else None
            note = '' if exp_new is not None else 'không có tần số khai báo D4'
            if exp_new is not None and first_new is not None and pm is None:
                note = 'không đủ khoảng sau khoảng mới đầu để đo chu kỳ mới'
            if chua:
                note = 'khoảng bất định chứa ngưỡng 0,6 % (D4 phía xe, §4)'
            if fc_d12 is not None:
                note = (note + '; ' if note else '') + f'TS-20: FC mất theo D12 (lần ghi INT_LOW k={fc_d12["k"]})'
            out.append(dict(change=j, kind=kind, old_us=old, new_us=new, write=wr is not None, fc=fc is not None,
                            fc_mat_d12=fc_d12 is not None,
                            early=early, new_period=first_new is not None, ok=ok, chua_ket_luan=chua,
                            t_cmd_to_new_ms=t_ms,
                            mean_new_us=round(pm['mean_us'], 3) if pm and pm['mean_us'] is not None else None,
                            exp_new_us=round(exp_new, 3) if exp_new is not None else None,
                            err_pct=round(100 * pm['err'], 4) if pm and pm['err'] is not None else None,
                            u_pct=round(100 * pm['u'], 4) if pm and pm['u'] is not None else None,
                            period_ok=bool(pm and pm['ok']),
                            period_verdict=pm['verdict'] if pm else None, note=note))
        old = new
    return out


def s4_resume(A):
    """S4 (S6T7-03): mỗi reset được yêu cầu ('pin'/'host') trong kịch bản cần gói Reset Complete của nó, rồi cả
    3 loại report với k > k(Reset Complete) trước sự kiện reset kế; thiếu RC → không đạt. 'tmo' = số reset TMO
    của thư viện gộp vào chuỗi (D14)."""
    out = []
    evs = [e for e in A.resets if e['phase'] == 'S4' and e['kind'] in ('pin', 'host')]
    for e in evs:
        # TS-17 (F1, D14): tính tới reset kế tiếp của thư viện trong cùng chuỗi khởi tạo — report phải chạy lại
        # sau Reset Complete của reset CUỐI chuỗi (reset được yêu cầu + các reset TMO gộp vào nó), trước reset
        # kế ngoài chuỗi; reset được yêu cầu và reset cuối chuỗi đều phải có Reset Complete
        last = A.chain_of(e)[-1]
        end = next((x['k'] for x in A.resets if x['k'] > last['k']), math.inf)
        rc = e['rc_k'] is not None and last['rc_k'] is not None
        got = set() if not rc else \
            {r['kind'] for r in A.reports if last['rc_k'] < r['k'] < end and r['phase'] == 'S4'}
        out.append(dict(reset=e['kind'], nth=A.reset_ordinal(e), rc=rc, tmo=len(A.chain_of(e)) - 1,
                        ok=rc and set(KIND_ID) <= got, missing=sorted(set(KIND_ID) - got)))
    return out


def period_b(run, A, phase, cost=None):
    """(b) F8 (S6T7-08, S6T7-15): chu kỳ ra lệnh của loại = interval (payload[5:9] LE) của ghi FD <id> không FAIL
    cuối trong kịch bản trước đầu cửa sổ — thiếu ghi → 'thieu_bang_chung'. Cửa sổ 60 s bắt đầu ở report đầu có
    lần đọc chan-3 có dữ liệu trước nó; chỉ chấm khi còn report của loại đó ở t ≥ t0 + 60 s (đủ 60 s quan sát).
    Bất định mỗi đầu mút = w = t(report) − END(lần đọc chan-3 trước) — giới hạn đầu, cộng chi phí ghi vết.
    Không có file chi phí (cost=None) → 'thieu_bang_chung' (chi phí chưa biết, chưa kết luận được); lệnh đổi
    chu kỳ trong cửa sổ hay chu kỳ đặt 0 → 'khong_du' (R2-4, S6T7-08)."""
    m = A.phase_marks(phase, MK_INIT_DONE)
    k0 = m[0]['k'] if m else -1
    prev3_end = prev_input_end(A)
    rows = []
    for rid, (kind, _, _) in RPT.items():
        rr = [r for r in A.reports if r['phase'] == phase and r['kind'] == kind and r['k'] > k0]
        win0 = next((r for r in rr if prev3_end.get(r['k']) is not None), None)
        wrs = [w for w in A.writes if w['phase'] == phase and w['chan'] == CH_CONTROL and not w['fail']
               and w['payload'][:2] == bytes([SET_FEATURE, rid]) and len(w['payload']) >= 9
               and (win0 is None or w['k'] < win0['k'])]
        row = dict(report=kind, set_us=None, n=0, span_s=None, mean_us=None, err_pct=None, u_pct=None,
                   verdict='khong_du', note='')
        if not wrs:
            row['verdict'] = 'thieu_bang_chung'
        else:
            row['set_us'] = u32le(wrs[-1]['payload'], 5)
            if row['set_us'] == 0:
                row['verdict'] = 'khong_du'
                row['note'] = 'chu kỳ đặt 0 (tắt cảm biến)'
            elif win0 is not None:
                t0 = win0['t']
                inwin = [w for w in A.writes if w['phase'] == phase and w['chan'] == CH_CONTROL
                         and not w['fail'] and w['payload'][:2] == bytes([SET_FEATURE, rid])
                         and len(w['payload']) >= 9 and win0['k'] < w['k'] and w['t'] <= t0 + B_WINDOW_US
                         and u32le(w['payload'], 5) != row['set_us']]
                if inwin:
                    row['verdict'] = 'khong_du'
                    row['note'] = 'host đổi chu kỳ trong cửa sổ 60 s'
                else:
                    win = [r for r in rr if t0 <= r['t'] <= t0 + B_WINDOW_US]
                    row['n'] = len(win)
                    if len(win) >= 2 and rr[-1]['t'] >= t0 + B_WINDOW_US:
                        span = win[-1]['t'] - win[0]['t']
                        mean = span / (len(win) - 1)
                        w0 = win[0]['t'] - prev3_end[win[0]['k']]
                        w1 = win[-1]['t'] - prev3_end[win[-1]['k']]
                        u = (w0 + w1) / span + (cost or 0.0)
                        err = mean / row['set_us'] - 1.0
                        row.update(span_s=round(span / 1e6, 3), mean_us=round(mean, 3),
                                   err_pct=round(100 * err, 4), u_pct=round(100 * u, 4), u_frac=u)
                        if cost is None:
                            row['verdict'] = 'thieu_bang_chung'
                            row['note'] = 'chưa có hiệu chuẩn chi phí ghi vết (§4.1, TS-14)'
                        else:
                            row['verdict'] = tol_verdict(err, u)
                    elif cost is None:
                        row['verdict'] = 'thieu_bang_chung'
                        row['note'] = 'chưa có hiệu chuẩn chi phí ghi vết (§4.1, TS-14)'
            elif cost is None:
                row['verdict'] = 'thieu_bang_chung'
                row['note'] = 'chưa có hiệu chuẩn chi phí ghi vết (§4.1, TS-14)'
        rows.append(row)
    return rows


def gyro_gap(run, A, phase):
    m = A.phase_marks(phase, MK_INIT_DONE)
    k0 = m[0]['k'] if m else -1
    ts = [r['t'] for r in A.reports if r['phase'] == phase and r['kind'] == 'gyro' and r['k'] > k0]
    gap = max((b - a for a, b in zip(ts, ts[1:])), default=None)
    return dict(max_gap_us=gap, t_age_us=T_AGE_PERIODS * run.period_us)


def f3_car(A, phase):
    """F3 xe (S6T7-14): trả (bad_q, bad_a). bad_q = report game_rv có chuẩn quaternion ngoài [1/√2; √2]
    (luôn kiểm, không phụ thuộc chuyển động); bad_a = report accel có |a|/g ngoài dải (chỉ kết luận khi
    meta car_stationary, Z13)."""
    bad_q, bad_a = [], []
    for r in A.reports:
        if r['phase'] != phase or r['kind'] == 'gyro':
            continue
        norm = math.sqrt(sum(x * x for x in r['v']))
        if r['kind'] == 'accel':
            if not (NORM_LO <= norm / G0 <= NORM_HI):
                bad_a.append(dict(k=r['k'], kind=r['kind'], value=round(norm / G0, 4)))
        elif not (NORM_LO <= norm <= NORM_HI):
            bad_q.append(dict(k=r['k'], kind=r['kind'], value=round(norm, 4)))
    return bad_q, bad_a


# ── 5. F3 phía bàn: ghép frame nguồn qua luồng log H7 ────────────────────────────────────────────

def h7_source(path):
    """frames.npz → (báo cáo H7 theo (epoch, loại, n), mosi, manifest, vấn đề giải mã). Dùng nguyên bộ giải mã
    S06 (s06_frames_decode.decode): report H7, chuỗi số thứ tự mở vòng theo (epoch, loại)."""
    import numpy as np
    import s06_frames_decode as dec
    z = np.load(path)
    t, mosi, miso = z['t_send_ns'], z['mosi'], z['miso']
    res = dec.decode(t, mosi, miso)
    man = dec.load_manifest(z)
    reps = {}
    for r in res['_reports']:
        if r['src_frame'] is None or r['src_before_log']:
            continue
        reps.setdefault((r['epoch'], r['kind'], r['n']), r)
    probs = dec.problems(res) + dec.manifest_check(man, t, mosi, miso)
    return dict(reports=reps, mosi=np.asarray(mosi), t_send_ns=np.asarray(t), manifest=man, problems=probs)


def f3_bench(A, phase, src, offset):
    """Giá trị report bàn so với frame nguồn (s06_t4_values: expected, errors, TOL). Trả (hàng, tóm tắt);
    tóm tắt có zero_axes_bad = số report có raw gx, gy hay qi, qj khác 0 (trục frame không mang phải
    bằng 0 nguyên raw, không dung sai, TS-11)."""
    import s06_t4_values as t4v
    from protocol import decode_imu
    rows, bad, unmatched, cover, srcs, zero_axes_bad = [], 0, 0, defaultdict(set), [], 0
    period_us = float(src['manifest'].get('period_us') or 1000.0) if src['manifest'] else 1000.0
    for r in A.reports:
        if r['phase'] != phase:
            continue
        h = src['reports'].get((r['epoch'] - offset, r['kind'], r['n'])) if offset is not None else None
        row = dict(scenario=phase, report=r['kind'], seq=r['seq'], epoch=r['epoch'], n=r['n'],
                   v=';'.join(f'{x:.6g}' for x in r['v']))
        if h is None:
            unmatched += 1
            row.update(ok=False, note='không ghép được frame nguồn')
            rows.append(row)
            continue
        imu = decode_imu(bytes(src['mosi'][h['src_frame']]))
        if r['kind'] == 'game_rv':
            # frame chỉ mang yaw (S6T7-07): gói kỳ vọng (0, 0, sin(yaw/2), cos(yaw/2)); sai số δ rad của yaw
            # đổi sin/cos(yaw/2) nhiều nhất δ/2 → dung sai TOL/2
            exp = (0.0, 0.0, math.sin(imu[4] / 2.0), math.cos(imu[4] / 2.0))
            err = tuple(g - e for g, e in zip(r['v'], exp))
            tol = t4v.TOL['game_rv'] / 2.0
        else:
            exp = t4v.expected(r['kind'], imu)
            err, _ = t4v.errors(r['kind'], r['v'], exp)
            tol = t4v.TOL[r['kind']]
        finite = all(math.isfinite(x) for x in tuple(r['v']) + tuple(exp) + tuple(err))
        ok = finite and max(abs(e) for e in err) <= tol
        bad += 0 if ok else 1
        if ok:
            p = t4v.stimulus_point(r['kind'], h['src_frame'], period_us)
            if p:
                cover[r['kind']].add(p)
        srcs.append(h['src_frame'])
        row.update(src_frame=h['src_frame'], exp=';'.join(f'{x:.6g}' for x in exp),
                   err=';'.join(f'{x:.3g}' for x in err), tol=tol, ok=ok, note='' if finite else 'NaN/Inf')
        rows.append(row)
    for r in A.reports:
        if r['phase'] != phase:
            continue
        if r['kind'] in ('gyro', 'game_rv') and (r['raw'][0] != 0 or r['raw'][1] != 0):
            zero_axes_bad += 1
    missing = {k: sorted(t4v.required_points(k) - cover[k]) for k in t4v.TOL if t4v.required_points(k) - cover[k]}
    n_chk, n_diff, first = t4v.stimulus_check(src['t_send_ns'] / 1e3, src['mosi'], None, srcs, period_us)
    return rows, dict(bad=bad, unmatched=unmatched, coverage_missing=missing, frames_checked=n_chk,
                      frames_differ=n_diff, first_differ=first, zero_axes_bad=zero_axes_bad)


def epoch_offset(A, src):
    """Neo epoch vết ↔ H7 qua số epoch theo thứ tự trong lượt (s06_frames_decode.epoch_offset, dùng nguyên,
    S6T7-06): J = report vết (epoch, t_us); H7 = report nguồn có t_pi_us trong khung lượt [ready, done] (µs,
    cùng đồng hồ Pi monotonic). Trả (độ lệch trace − H7 hoặc None, ghi chú); khóa H7 = trace epoch − độ lệch."""
    import s06_frames_decode as dec
    lo, hi = src.get('pi_us', (-math.inf, math.inf))
    h7 = [r for r in src['reports'].values()
          if r.get('t_pi_us') is not None and lo <= r['t_pi_us'] <= hi]
    J = [dict(epoch=r['epoch'], t_us=r['t']) for r in A.reports]
    return dec.epoch_offset(h7, J)


# ── 6. chấm ──────────────────────────────────────────────────────────────────────────────────────

class Scenario:
    def __init__(self, name):
        self.name = name
        self.fail, self.not_ok = [], []         # mã 1, mã 3 (kèm lý do của bảng mã)
        self.rows = []

    def add(self, side, run, field, status, detail=''):
        self.rows.append(dict(scenario=self.name, side=side, run=run, field=field, status=status,
                              detail=detail))
        if status == 'khong_dat':
            self.fail.append(f'{side}:{run} {field}: {detail}')
        elif status in ('khong_du_dieu_kien', 'thieu_bang_chung', 'chua_ket_luan'):
            self.not_ok.append((status, f'{side}:{run} {field}: {detail}'))

    def code(self):
        return 1 if self.fail else 3 if self.not_ok else 0


def side_rule(sc, side, run, field, ok, detail):
    """Luật bắt buộc áp lên một phía: sai → không đạt; xe sai cũng không đạt vì chứng cứ đo trên chip thật
    (Z13, S6T7-14)."""
    if ok:
        sc.add(side, run, field, 'dat', detail)
    elif side == 'ban':
        sc.add(side, run, field, 'khong_dat', detail)
    else:
        sc.add(side, run, field, 'khong_dat', 'chip thật vi phạm luật bắt buộc (Z13): ' + detail)


def check(runs, out_dir=None, trace_cost=None):
    """runs: {'xe': [Run], 'ban': [Run]}; trace_cost: nội dung file hiệu chuẩn chi phí ghi vết (§4.1) hay None.
    Trả (mã, lý do, tóm tắt, bảng)."""
    tables = defaultdict(list)
    loss = {}
    for side in SIDES:
        for run in runs[side]:
            why, row = stream_check(run)
            loss[run.label()] = why
            tables['streams'].append(row)
    ana = {run.label(): Analysis(run) for side in SIDES for run in runs[side]}
    for lab, A in ana.items():
        if A.loss:
            loss[lab] = loss[lab] + A.loss
    seqs = {lab: (A.f4(), A.f5()) for lab, A in ana.items()}
    sources = {}
    for run in runs['ban']:
        if run.frames and os.path.isfile(run.frames):
            src = h7_source(run.frames)
            # ràng buộc frames ↔ lượt (S6T7-06): khung gửi frame phải phủ [pi_mono_ns_ready, done];
            # mất TRACE DONE (done=None) → chỉ cần phủ READY (R2-1)
            lo = run.meta['pi_mono_ns_ready']
            hi = run.meta['pi_mono_ns_done'] if run.meta['pi_mono_ns_done'] is not None else lo
            ts = src.get('t_send_ns')
            if ts is not None and len(ts):
                if ts[-1] < lo or ts[0] > hi:
                    raise InputError(f'{run.dir}: frames.npz không thuộc lượt này '
                                     f'(khung {ts[0]}..{ts[-1]} ns, lượt {lo}..{hi} ns)')
                src['rang_buoc'] = 'dat' if ts[0] <= lo and ts[-1] >= hi else 'khong_dat'
            else:
                src['rang_buoc'] = None
            # mất TRACE DONE → khung neo tới frame cuối (report sau READY vẫn neo được)
            hi_anchor = run.meta['pi_mono_ns_done'] if run.meta['pi_mono_ns_done'] is not None \
                else (ts[-1] if ts is not None and len(ts) else math.inf)
            src['pi_us'] = (lo / 1e3, hi_anchor / 1e3)
            sources[run.label()] = src
    scen = {}
    for name in SCENARIOS:
        sc = Scenario(name)
        scen[name] = sc
        env = SCEN_ENV[name]
        per = {side: [r for r in runs[side] if r.env == env] for side in SIDES}
        for side in SIDES:
            n = len(per[side])
            if n == 0:
                sc.add(side, '-', 'so_luot', 'thieu_bang_chung', f'không có lượt {env} phía {side}')
            elif n < N_RUNS:
                sc.add(side, '-', 'so_luot', 'khong_du_dieu_kien', f'{n}/{N_RUNS} lượt {env}')
        for side in SIDES:
            for run in per[side]:
                if loss[run.label()]:
                    sc.add(side, run.name, 'mat_du_lieu', 'khong_dat', '; '.join(loss[run.label()][:4]))
        if name in ('S1', 'S2'):
            for side in SIDES:
                if per[side] and not any(r.cold for r in per[side]):
                    # TS-17 mục D: câu báo nêu đủ điều kiện, kể cả host_uptime_ms của phía bàn (S6T7-13)
                    cond = "cold_boot ∧ reset 'none' ∧ rst '1'"
                    if side == 'ban':
                        cond += f' ∧ host_uptime_ms ≤ up_ms + {COLD_UPTIME_SLACK_MS} ms'
                    seen = '; '.join(
                        f'{os.path.basename(os.path.dirname(r.name)) if side == "ban" else os.path.basename(r.name)}: '
                        f'cold_boot={bool(r.meta["cold_boot"])}, reset={r.reset}, rst={r.ready_rst}'
                        + (f', host_uptime_ms={r.meta.get("host_uptime_ms")}, up_ms={r.up_ms}' if side == 'ban' else '')
                        for r in per[side])
                    sc.add(side, '-', 'khoi_tao_tu_bat_nguon', 'khong_du_dieu_kien',
                           f'không lượt nào khởi động nguội ({cond}); thấy: {seen}')
        facts = {}
        for side in SIDES:
            for run in per[side]:
                A = ana[run.label()]
                (b4, h4, c4), (b5, h5, c5) = seqs[run.label()]
                f = facts[run.label()] = {}
                if name not in run.p['phases']:
                    continue
                ws = write_stimuli(A, name, side) if name == 'S5' else None
                und = []
                st = stimuli(run, A, name, c4, c5, ws, cost=trace_cost_frac(trace_cost, env), und=und)
                missing = [k for k, v in st.items() if not v]
                chua = [k for k, v in st.items() if v == 'chua_ket_luan']    # §4: khoảng bất định chứa ngưỡng
                f['stim_ok'] = not missing                # R2-3: thiếu kích thích → không so hai phía
                det = 'thiếu ' + ', '.join(missing) if missing else ', '.join(st)
                if und:
                    det += '; chưa kết luận (§4): ' + '; '.join(und)
                if name == 'S5' and missing and ws:
                    # kèm lý do của các mốc ghi chưa chứng minh được trạng thái còn thiếu (S6T7-02)
                    need = {MK_WRITE_IDLE: 'ghi_luc_ranh', MK_WRITE_PEND: 'ghi_luc_co_goi_cho'}
                    rs = sorted({x['reason'] for x in ws if x['reason'] and need.get(x['code']) in missing})[:3]
                    if rs:
                        det += ' (lý do: ' + '; '.join(rs) + ')'
                sc.add(side, run.name, 'kich_thich',
                       'khong_du_dieu_kien' if missing else 'chua_ket_luan' if chua else 'dat', det)
                bad4 = [x for x in b4 if x['phase'] == name]
                bad5 = [x for x in b5 if x['phase'] == name]

                def khong_xet(rule):
                    # TS-17: số cặp không xét của kịch bản (D12 lần ghi của host xen giữa, D16 đoạn đọc trễ S5)
                    c = Counter(x['why'] for x in A.skips.get(rule, []) if x['phase'] == name)
                    return ('; không xét ' + ', '.join(f'{n} cặp {w}' for w, n in sorted(c.items()))) if c else ''
                side_rule(sc, side, run.name, 'F4', not bad4, f'{len(bad4)} chỗ sai' +
                          (f', đầu tiên {bad4[0]}' if bad4 else '') + khong_xet('F4'))
                side_rule(sc, side, run.name, 'F5', not bad5, f'{len(bad5)} chỗ sai' +
                          (f', đầu tiên {bad5[0]}' if bad5 else '') + khong_xet('F5'))
                hb = [x for x in h4 + h5 if x['phase'] == name]
                # TS-17 (D14): cặp nằm trong chuỗi khởi tạo (phần tử trước đứng sau reset gốc) chỉ kiểm ở phía
                # này — mỗi reset của chuỗi phải đưa số thứ tự về 0; cặp qua reset gốc ('cross') đem so hai phía
                other = [x for x in hb if x['behaviour'] == 'khac'
                         or (not x['cross'] and x['behaviour'] == 'tiep')]
                side_rule(sc, side, run.name, 'F4_F5_reset', not other,
                          f'{len(hb)} điểm qua reset' + (f', sai {other[0]}' if other else ''))
                beh = defaultdict(set)
                for x in hb:
                    if x['cross']:
                        beh[(x['reset'], x['nth'], x['key'])].add(x['behaviour'])
                f['behave'] = {k: next(b for b in ('khac', 'tiep', 'mo_ho', 've_0') if b in v)
                               for k, v in beh.items()}
                f6, delays = A.f6_f9(name)
                side_rule(sc, side, run.name, 'F6', not f6, f'{len(f6)} lần đọc có dữ liệu không có INT trước')
                f['f9'] = stats(delays)
                # D3 (S6T7-10, TS-13): bàn hạ INT rỗng mỗi 10 ms khi rảnh — từng khoảng từ cạnh INT của
                # lần đọc rỗng tới cạnh INT/CS-low trước đó phải ≥ 10 000 − 100 µs (TS-13 chỉ khóa cận dưới;
                # khoảng không dò lại > 10 100 µs chỉ báo); S1 bắt buộc có lần đọc rỗng. Xe: chip chỉ hạ INT
                # khi có gói.
                # TS-20: INT rỗng kế ngay sau đọc trễ lúc INT đã nhả: cận dưới D3_AFTER_DELAY_US (9,7 ms)
                n_d3, trip_d3 = A.d3_empty(name, with_dl=True)
                pairs_d3 = [(g, r_) for g, r_, _ in trip_d3]
                n_dl = sum(1 for *_, dl in trip_d3 if dl)
                if side == 'ban':
                    if n_d3 == 0:
                        if name == 'S1':
                            sc.add(side, run.name, 'D3_INT_rong', 'khong_dat',
                                   'khóa D3: bàn hạ INT rỗng mỗi 10 ms khi rảnh, S1 không có lần đọc rỗng')
                        else:
                            sc.add(side, run.name, 'D3_INT_rong', 'dat', '0 lần đọc rỗng')
                    elif not pairs_d3:
                        sc.add(side, run.name, 'D3_INT_rong', 'khong_du_dieu_kien',
                               f'{n_d3} lần đọc rỗng, không ghép được cạnh INT')
                    else:
                        bad = [g for g, r_, dl in trip_d3
                               if g < (D3_AFTER_DELAY_US if dl else D3_EMPTY_US - D3_TOL_US)]
                        slow = [g for g, r_ in pairs_d3 if not r_ and g > D3_EMPTY_US + D3_TOL_US]
                        if bad:
                            sc.add(side, run.name, 'D3_INT_rong', 'khong_dat',
                                   f'{n_d3} lần đọc rỗng, {len(bad)} khoảng INT rỗng < '
                                   f'{D3_EMPTY_US - D3_TOL_US} µs, đầu tiên {bad[0]} µs (khai báo mỗi '
                                   f'{D3_EMPTY_US} µs, cận dưới D3 TS-13; ngay sau đọc trễ lúc INT đã nhả '
                                   f'{D3_AFTER_DELAY_US} µs, TS-20)')
                        else:
                            sc.add(side, run.name, 'D3_INT_rong', 'dat',
                                   f'{n_d3} lần đọc rỗng, mọi khoảng INT rỗng ≥ {D3_EMPTY_US - D3_TOL_US} µs '
                                   f'(cận dưới D3 TS-13)' +
                                   (f'; {n_dl} khoảng ngay sau đọc trễ lúc INT đã nhả xét cận {D3_AFTER_DELAY_US} µs '
                                    f'(TS-20), nhỏ nhất {min(g for g, _, dl in trip_d3 if dl)} µs' if n_dl else '') +
                                   (f'; chỉ báo: {len(slow)} khoảng không dò lại > {D3_EMPTY_US + D3_TOL_US} µs, '
                                    f'lớn nhất {max(slow)} µs' if slow else ''))
                elif n_d3 == 0:
                    sc.add(side, run.name, 'D3_chip_doc_rong', 'dat', '0 lần đọc rỗng')
                else:
                    sc.add(side, run.name, 'D3_chip_doc_rong', 'khong_dat',
                           f'{n_d3} lần đọc rỗng: khác khai báo D3 "chip chỉ hạ INT khi có gói" (TS-13)')
                # R3-1 (S6T7-02): S5 bỏ khỏi chữ ký lần ghi của ca rảnh (ghi FD 02 và phản hồi) — ca rảnh
                # chỉ áp cho bàn, xe không có chuỗi đó (TS-12). R4-1: bàn theo trạng thái chứng minh lúc ghi
                # ('ranh'), không theo mốc MK_WRITE_IDLE (gắn trước khi worker ghi) — lần ghi chứng minh có gói
                # chờ giữ trong chữ ký; xe bỏ lần ghi 'gioi_han' (mốc MK_WRITE_IDLE, TS-12)
                if name == 'S5':
                    skip = {k for x in ws if x['proven'] in ('ranh', 'gioi_han')
                            for k in (x['wr_k'], x['resp_k']) if k is not None}
                    f['ctrl'] = A.control_signature(name, skip)
                else:
                    f['ctrl'] = A.control_signature(name)
                # F2
                f2 = [x for x in A.f2_bad if x[0] == name]
                n_cut = sum(1 for x in A.cut if x[0] == name)
                side_rule(sc, side, run.name, 'F2_tach_goi', not f2, f'{len(f2)} gói tách sai' +
                          (f', đầu tiên {f2[0]}' if f2 else '') +
                          (f'; {n_cut} gói nối tiếp là phần sau của gói bị lần ghi cắt (D12), không tách'
                           if n_cut else ''))
                adv = [a for a in A.adverts if a['phase'] == name]
                # TS-17 (D8): bảng kênh bắt buộc = tập số kênh và độ dài 3 report; tên ứng dụng, tên kênh miễn
                f['adv'] = sorted({(tuple(sorted({c[3] for c in a['channels']}, key=repr)),
                                    tuple(sorted((i, a['lengths'].get(i)) for i in RPT)))
                                   for a in adv}, key=repr)
                if adv and not all(a['ok'] for a in adv):
                    side_rule(sc, side, run.name, 'F2_advertisement', False, 'TLV advertisement hỏng')
                kinds = {r['kind'] for r in A.reports if r['phase'] == name}
                if name in ('S1', 'S2'):
                    side_rule(sc, side, run.name, 'F2_du_3_report', set(KIND_ID) <= kinds,
                              f'có {sorted(kinds)}')
                    rc, ms = init_info(run, A, name)
                    f['init'] = (rc, ms)
                    if rc is None:
                        sc.add(side, run.name, 'F1_khoi_tao', 'thieu_bang_chung', 'vết không ghi kết quả imu_init')
                    else:
                        side_rule(sc, side, run.name, 'F1_khoi_tao', rc == 0, f'imu_init rc={rc}, init_ms={ms}')
                    pr = period_b(run, A, name, cost=trace_cost_frac(trace_cost, env))
                    f['period'] = pr
                    for row in pr:
                        tables['period'].append(dict(side=side, run=run.name, scenario=name, **row))
                        if side == 'ban':
                            st_b = {'dat': 'dat', 'khong_dat': 'khong_dat', 'chua_ket_luan': 'chua_ket_luan',
                                    'khong_du': 'khong_du_dieu_kien',
                                    'thieu_bang_chung': 'thieu_bang_chung'}[row['verdict']]
                            det = (f'sai số {row["err_pct"]} %, bất định {row["u_pct"]} %, n {row["n"]}, '
                                   f'đặt {row["set_us"]} (READY {run.period_us})')
                            if row['note']:
                                det += '; ' + row['note']
                            sc.add(side, run.name, f'F8_{row["report"]}', st_b, det)
                    f['gyro_gap'] = gyro_gap(run, A, name)
                    # D4 (S6T7-10, TS-13): tần số accel thực tế so số khai báo D4 của file khóa (dung sai
                    # 0,6 %); bàn kỳ vọng chu kỳ đặt × (1 + RATE_PPM·1e-6) của H7
                    k0 = next((x['k'] for x in A.phase_marks(name, MK_INIT_DONE)), -1)
                    if side == 'xe':
                        decl = DECL_ACCEL_HZ_BY_SET.get(run.period_us)
                        # đo trên đoạn report đều dài nhất (S6T7-04): khoảng ngừng không kéo tần số xuống;
                        # vòng 6 (S6T7-04/09): so số khai báo theo §4 bằng cùng luật period_match — sai số tần
                        # số ± bất định đo so 0,6 %, khoảng bất định chứa ngưỡng → chưa kết luận
                        # TS-17 (khóa §3, D17): accel xét tần số trung bình trên cửa sổ 60 s như F8, không còn
                        # lấy đoạn 'đều' dài nhất (khoảng lệch của accel đã khai báo)
                        # TS-19 (v): vết ngắn hơn 60 s chạy liên tục → không đủ điều kiện, không chấm không đạt
                        seg = accel_window(A, run, name, k0, prev_input_end(A)) if decl else None
                        pm = period_match(A, seg, 'xe', 'accel', run.period_us,
                                          trace_cost_frac(trace_cost, env)) \
                            if seg is not None and len(seg) >= 2 else None
                        if pm is not None and pm['verdict'] is not None:
                            sc.add(side, run.name, 'D4_accel_xe', pm['verdict'],
                                   f'{1e6 / pm["mean_us"]:.2f} Hz so khai báo D4 {decl} Hz: sai số '
                                   f'{100 * pm["err"]:+.3f} %, bất định {100 * pm["u"]:.3f} % (dung sai 0,6 %, '
                                   'TS-13' + ('; khoảng bất định chứa ngưỡng, §4)'
                                              if pm['verdict'] == 'chua_ket_luan' else ')'))
                        else:
                            sc.add(side, run.name, 'D4_accel_xe', 'khong_du_dieu_kien',
                                   'vết không có 60 s chạy liên tục (gyro, game RV đều) để đo tần số accel '
                                   '(TS-19 (v))' if decl else
                                   f'không có tần số khai báo D4 cho chu kỳ {run.period_us}')
                    else:
                        pr_a = next((x for x in pr if x['report'] == 'accel'), None)
                        if pr_a is None or pr_a['mean_us'] is None or not pr_a['set_us']:
                            sc.add(side, run.name, 'D4_accel_ban', 'khong_du_dieu_kien',
                                   'thiếu chu kỳ đo được (F8 accel)')
                        elif trace_cost is None:
                            sc.add(side, run.name, 'D4_accel_ban', 'thieu_bang_chung',
                                   'chưa có hiệu chuẩn chi phí ghi vết (TS-14): chưa có bất định F8')
                        else:
                            exp = exp_period('ban', 'accel', pr_a['set_us'])
                            err = pr_a['mean_us'] / exp - 1.0
                            u = pr_a['u_frac']
                            sc.add(side, run.name, 'D4_accel_ban',
                                   'dat' if abs(err) <= u else 'khong_dat',
                                   f'trung bình {pr_a["mean_us"]} µs so kỳ vọng {exp:.1f} µs, '
                                   f'sai số {100 * err:.3f} %, bất định {100 * u:.3f} % '
                                   f'(đặt {pr_a["set_us"]} × (1{RATE_PPM:+d}e-6), D4 TS-13, '
                                   f'bất định F8 TS-14)')
                        # D9 (S6T7-10, TS-13): sau gói FC cuối của kịch bản, mọi gói input phải mang đủ 3
                        # loại (cảm biến cùng chu kỳ đi chung một gói)
                        k_en = max((p['k'] for p in A.packets if p['phase'] == name
                                    and p['chan'] == CH_CONTROL and p['bytes'] is not None
                                    and p['bytes'][4:5] == bytes([GET_FEATURE_RESP])), default=-1)
                        byk = defaultdict(set)
                        for r in A.reports:
                            if r['phase'] == name and r['k'] > k_en:
                                byk[r['k']].add(r['kind'])
                        n_thieu = sum(1 for ks in byk.values() if set(KIND_ID) - ks)
                        if not byk:
                            sc.add(side, run.name, 'D9_gom_goi', 'khong_du_dieu_kien',
                                   'không có gói input sau lần bật cuối')
                        elif n_thieu:
                            sc.add(side, run.name, 'D9_gom_goi', 'khong_dat',
                                   f'{n_thieu}/{len(byk)} gói input thiếu loại: khác khai báo D9 "cảm '
                                   'biến cùng chu kỳ đi chung một gói" (TS-13)')
                        else:
                            sc.add(side, run.name, 'D9_gom_goi', 'dat',
                                   f'{len(byk)} gói input đủ 3 loại (D9 TS-13)')
                if name == 'S3':
                    od = s3_order(run, A, cost=trace_cost_frac(trace_cost, env))
                    f['s3'] = od
                    bad = [x for x in od if not x['ok'] and not x['chua_ket_luan']]
                    chua3 = [x for x in od if x['chua_ket_luan']]
                    if od and not bad and chua3:
                        # §4 (S6T7-09 vòng 6): thứ tự đúng, chu kỳ mới phía xe so số khai báo D4 chưa kết luận
                        sc.add(side, run.name, 'S3_thu_tu', 'chua_ket_luan',
                               f'{len(od)} cặp (lần đổi, loại), thứ tự đúng; {len(chua3)} cặp có tần số mới so '
                               'số khai báo D4 trong khoảng bất định chứa ngưỡng 0,6 % (§4): ' +
                               ', '.join(f'lần {x["change"]} {x["kind"]} sai số {x["err_pct"]} % bất định '
                                         f'{x["u_pct"]} %' for x in chua3[:3]))
                    else:
                        side_rule(sc, side, run.name, 'S3_thu_tu', bool(od) and not bad,
                                  f'{len(od)} cặp (lần đổi, loại), sai {bad[:2]}')
                if name == 'S4':
                    rs = s4_resume(A)
                    bad = [x for x in rs if not x['ok']]
                    side_rule(sc, side, run.name, 'F1_chay_lai_sau_reset', bool(rs) and not bad,
                              f'{len(rs)} reset, thiếu {bad[:2]}')
                if name == 'S5':
                    f['f7'] = ws
                    f['doc_tre'] = doc_tre_class(A, name)
                    n_proven = sum(1 for x in ws if x['proven'] in ('ranh', 'co_goi_cho'))
                    bad = f7_bad(ws, side)
                    side_rule(sc, side, run.name, 'F7_tra_loi', not bad,
                              f'{n_proven} lần ghi chứng minh được, sai {len(bad)}'
                              + (f' (đầu tiên {bad[0]})' if bad else ''))
                # F3
                if side == 'xe':
                    bad_q, bad_a = f3_car(A, name)
                    # S6T7-14: quaternion luôn kiểm; accel chỉ kết luận khi meta car_stationary
                    stationary = run.meta.get('car_stationary') is True
                    if bad_q or (stationary and bad_a):
                        bad = bad_q + bad_a
                        sc.add(side, run.name, 'F3', 'khong_dat',
                               f'{len(bad)} report ngoài [1/√2; √2]' +
                               (f', đầu tiên {bad[0]}' if bad else ''))
                    elif not stationary:
                        sc.add(side, run.name, 'F3', 'khong_du_dieu_kien',
                               'thiếu bằng chứng xe đứng yên (meta car_stationary, --stationary): '
                               '|a|/9,81 chưa kết luận' +
                               (f' ({len(bad_a)} report accel ngoài [1/√2; √2] g)' if bad_a else ''))
                    else:
                        sc.add(side, run.name, 'F3', 'dat', '')
                else:
                    src = sources.get(run.label())
                    if src is None:
                        sc.add(side, run.name, 'F3', 'thieu_bang_chung', f'không có {os.path.basename(run.frames)}')
                    else:
                        if src.get('rang_buoc') is not None:
                            sc.add(side, run.name, 'F3_rang_buoc_luot', src['rang_buoc'],
                                   'frames.npz phủ hết lượt [ready, done]' if src['rang_buoc'] == 'dat'
                                   else 'frames.npz không phủ hết lượt (thiếu frame nguồn, Z19)')
                        man = src['manifest']
                        off, note = epoch_offset(A, src)
                        rows, s3 = f3_bench(A, name, src, off)
                        # S6T7-01 (TS-11): trục frame không mang phải bằng 0
                        sc.add(side, run.name, 'F3_truc_khong_mang',
                               'dat' if s3.get('zero_axes_bad', 0) == 0 else 'khong_dat',
                               'gx, gy, qi, qj phải bằng 0 (TS-11)' +
                               (f': {s3["zero_axes_bad"]} report khác 0' if s3.get('zero_axes_bad') else ''))
                        for row in rows:
                            tables['values'].append(dict(run=run.name, **row))
                        if src['problems']:
                            sc.add(side, run.name, 'F3_nguon', 'khong_dat', '; '.join(src['problems'][:3]))
                        if man is None or man.get('imu_source') != 't4':
                            sc.add(side, run.name, 'F3_ho_so', 'khong_du_dieu_kien',
                                   f'manifest imu_source={None if man is None else man.get("imu_source")}, cần t4 (TS-9)')
                        elif s3['frames_differ']:
                            sc.add(side, run.name, 'F3_ho_so', 'khong_dat',
                                   f'{s3["frames_differ"]} frame nguồn khác lịch t4, đầu tiên {s3["first_differ"]}')
                        if off is None:
                            sc.add(side, run.name, 'F3', 'khong_dat', f'không neo được epoch: {note}')
                        else:
                            sc.add(side, run.name, 'F3',
                                   'dat' if not (s3['bad'] or s3['unmatched']) else 'khong_dat',
                                   f'{len(rows)} report, sai {s3["bad"]}, không ghép {s3["unmatched"]}, '
                                   f'epoch lệch {off}')
                        if name in ('S1', 'S2') and s3['coverage_missing']:
                            sc.add(side, run.name, 'F3_phu_ho_so', 'khong_du_dieu_kien',
                                   f'chưa phủ {s3["coverage_missing"]}')
        # so hai phía (S6T7-05/03): chữ ký F1 (có thứ tự) và F2 advertisement của bàn phải khớp MỘT kiểu xe;
        # xe không cùng kiểu mà bàn khớp một → mã 3. Hành vi tại reset: 'mo_ho' ở đâu cũng → không đủ điều kiện.
        car = [facts[r.label()] for r in per['xe'] if facts.get(r.label()) and facts[r.label()].get('stim_ok')]
        if car:
            for fld, get in (('F1_chuoi_kenh_0_2', lambda f: f['ctrl']), ('F2_advertisement', lambda f: f['adv'])):
                cvals = [get(f) for f in car]
                for run in per['ban']:
                    f = facts.get(run.label())
                    if f and f.get('stim_ok'):
                        bv = get(f)
                        if not any(bv == c for c in cvals):
                            sc.add('ban', run.name, fld, 'khong_dat', f'bàn {bv} | xe {cvals}')
                        elif len({repr(c) for c in cvals}) > 1:
                            sc.add('ban', run.name, fld, 'khong_du_dieu_kien',
                                   'xe không cùng chữ ký; bàn khớp một kiểu')
                        else:
                            sc.add('ban', run.name, fld, 'dat', '')
            keys = set().union(*(f['behave'] for f in car))
            for run in per['ban']:
                f = facts.get(run.label())
                if not f or not f.get('stim_ok'):
                    continue
                keys_b = set(f['behave']) | keys
                for key in sorted(keys_b, key=repr):
                    cvals = [c['behave'].get(key) for c in car]
                    bv = f['behave'].get(key)
                    label = f'F4_F5_tai_reset {key}'
                    # D7 (S6T7-03): bộ giả lập và chip thật phải về 0 tại reset
                    if bv is None or any(c is None for c in cvals):
                        sc.add('ban', run.name, label, 'khong_du_dieu_kien',
                               f'bàn {bv}, xe {sorted(map(str, cvals))}')
                    elif bv == 'mo_ho' or 'mo_ho' in cvals:
                        sc.add('ban', run.name, label, 'khong_du_dieu_kien',
                               '255→0 qua reset: không phân biệt về 0 với đi tiếp')
                    elif bv != 've_0':
                        sc.add('ban', run.name, label, 'khong_dat',
                               f'D7: bộ giả lập phải về 0 tại reset, bàn {bv}, xe {sorted(cvals)}')
                    elif any(c != 've_0' for c in cvals):
                        sc.add('ban', run.name, label, 'khong_dat',
                               'D7: chip thật không về 0 tại cùng sự kiện, kịch bản trượt; '
                               f'bàn {bv}, xe {sorted(cvals)}')
                    else:
                        sc.add('ban', run.name, label, 'dat', f'bàn {bv}, xe {cvals[0]}')
            if name == 'S5':
                # S6T7-20 (G0 §7): lớp hành vi INT của lần đọc trễ — so hai phía như F1
                cvals = [f['doc_tre'] for f in car]
                for run in per['ban']:
                    f = facts.get(run.label())
                    if not f or not f.get('stim_ok'):
                        continue
                    bv = f['doc_tre']
                    if not bv or any(not c for c in cvals):
                        sc.add('ban', run.name, 'S5_INT_doc_tre', 'khong_du_dieu_kien',
                               f'bàn {bv}, xe {cvals}')
                    elif bv == ('tha_thu_lai',) and all(c == ('nha',) for c in cvals):
                        # TS-20 D19: bàn nhả INT sau 10 ms rồi hạ lại (≥ 2 cạnh), chip nhả một lần — khác biệt khai báo
                        sc.add('ban', run.name, 'S5_INT_doc_tre', 'dat',
                               f'khác biệt khai báo D19 (TS-20): bàn {bv}, xe {cvals[0]}')
                    elif not any(bv == c for c in cvals):
                        sc.add('ban', run.name, 'S5_INT_doc_tre', 'khong_dat', f'bàn {bv} | xe {cvals}')
                    elif len({repr(c) for c in cvals}) > 1:
                        sc.add('ban', run.name, 'S5_INT_doc_tre', 'khong_du_dieu_kien',
                               'xe không cùng kiểu; bàn khớp một kiểu')
                    else:
                        sc.add('ban', run.name, 'S5_INT_doc_tre', 'dat', '')
        for r in sc.rows:
            tables['checks'].append(r)
    # F10: init_ms cạnh nhau (chỉ báo); khoá: 3 lần khởi động nguội mỗi phía
    init_rows = []
    for side in SIDES:
        for run in runs[side]:
            A = ana[run.label()]
            ph = BOOT_PHASE[run.env]
            rc, ms = init_info(run, A, ph)
            init_rows.append(dict(side=side, run=run.name, env=run.env, cold_boot=run.cold, reset=run.reset,
                                  ready_rst=run.ready_rst, up_ms=run.up_ms,
                                  host_uptime_ms=run.meta.get('host_uptime_ms'), init_rc=rc, init_ms=ms))
    tables['init'] = init_rows
    extra_not_ok = []
    for side in SIDES:
        n_cold = sum(1 for r in init_rows if r['side'] == side and r['cold_boot'] and r['init_ms'] is not None)
        if n_cold < N_RUNS:
            extra_not_ok.append(('thieu_bang_chung', f'F10: {n_cold}/{N_RUNS} lần khởi động nguội phía {side}'))
    codes = {n: s.code() for n, s in scen.items()}
    reasons = [st for s in scen.values() for st, _ in s.not_ok] + [st for st, _ in extra_not_ok]
    code = 1 if 1 in codes.values() else 3 if (3 in codes.values() or extra_not_ok) else 0
    gioi_han = [
        'TS-11: gx, gy, qi, qj chỉ kiểm bằng 0, bàn không bắt hoán đổi gx↔gy, qi↔qj (giới hạn H7, '
        'bno_emu_port.c:111–118)',
        'TS-12: ca ghi lúc rảnh chỉ áp cho bàn, chip thật không có ca này (giới hạn)',
        'TS-12: phía bàn, report H7 dựng trong lúc CS của lần ghi đang thấp (sau cạnh INT rỗng) không '
        'phân biệt được với gói chờ có trước CS từ vết ESP32; theo định nghĩa TS-12 tính là có gói chờ',
        "S6T7-13: phía xe, khởi động nguội chỉ dựa trên cờ người đo + reset 'none' + rst=1 (EN và bật "
        'nguồn cùng báo POWERON)',
        'neo epoch F3 chỉ trong khung lượt [pi_mono_ns_ready, done] (mất TRACE DONE: tới frame cuối, R2-1) '
        'và bắt buộc frames.npz phủ lượt (S6T7-06)',
    ]
    gioi_han += [
        'TS-17 D12: cặp F4/F5 có lần ghi của host xen giữa không xét khi số phần tử hụt ≤ số lần ghi; phía xe, '
        'report nằm trong gói bị lần ghi cắt không tách được',
        'TS-17 D16: mọi cặp F4/F5 chạm đoạn đọc trễ của S5 (mốc MK_HOST_DELAY tới mốc ghi kế) không xét',
        'TS-17 F1: gói chip (phản hồi, gói tự phát) không vào chữ ký; phản hồi chỉ còn kiểm qua khởi tạo (rc), '
        'S3 (0xFC) và F7',
    ]
    if trace_cost is None:
        gioi_han.append('chưa có hiệu chuẩn chi phí ghi vết (§4.1, TS-14): F8 thiếu bằng chứng')
    summary = dict(
        tool='s06_t7_check.py', spec=SPEC, tool_sha256=sha256_file(os.path.abspath(__file__)),
        tool_commit=tool_commit(), trace_cost=trace_cost,
        scenarios={n: dict(ma=codes[n], khong_dat=s.fail[:20],
                           chua_du=[x[1] for x in s.not_ok][:20]) for n, s in scen.items()},
        f10_init_ms=init_rows, f10_note=[x[1] for x in extra_not_ok],
        runs={lab: dict(env=ana[lab].run.env, fw=ana[lab].run.fw, cold_boot=ana[lab].run.cold,
                        trace_version=ana[lab].run.p['version'], raw_sha256=ana[lab].run.raw_sha256,
                        mat_du_lieu=loss[lab][:6]) for lab in ana},
        indicators=indicators(runs, ana),
        gioi_han=gioi_han,
        dirty_fw=sorted({lab for lab, A in ana.items() if str(A.run.p['ready'].get('dirty')) == '1'}),
        exit_code=code, reasons=sorted(set(reasons)))
    return code, reasons, summary, tables


def tool_commit():
    """commit ngắn của thư mục công cụ (+ '-dirty' khi có thay đổi); 'UNKNOWN' khi không đọc được."""
    try:
        c = subprocess.run(['git', '-C', HERE, 'rev-parse', '--short', 'HEAD'],
                           capture_output=True, text=True, check=True).stdout.strip()
        if subprocess.run(['git', '-C', HERE, 'status', '--porcelain'],
                          capture_output=True, text=True, check=True).stdout.strip():
            c += '-dirty'
        return c
    except (OSError, subprocess.CalledProcessError):
        return 'UNKNOWN'


def indicators(runs, ana):
    """F9 INT → CS, khoảng lớn nhất giữa hai report gyro so T_age, chu kỳ trung bình xe (bối cảnh), TMO, số lần
    đọc trễ có ≥ 2 cạnh INT trong khoảng chờ (chip nhả/dò lại, S6T7-20): cạnh nhau."""
    out = defaultdict(dict)
    for side in SIDES:
        for run in runs[side]:
            A = ana[run.label()]
            for ph in run.phase_names:
                if ph not in run.p['phases']:
                    continue
                _, d = A.f6_f9(ph)
                o = dict(int_to_cs_us=stats(d), tmo=sum(1 for r in A.tmo if r['phase'] == ph))
                ph_k = {r['k'] for r in A.phase_recs(ph)}
                o['doc_FF_FAIL'] = sum(1 for k in A.ff_reads if k in ph_k)             # TS-17: không phải gói
                o['goi_bi_cat_D12'] = sum(1 for x in A.cut if x[0] == ph)
                o['khong_xet'] = {rule: dict(Counter(x['why'] for x in rows if x['phase'] == ph))
                                  for rule, rows in A.skips.items()}
                if ph in ('S1', 'S2'):
                    o['gyro_gap'] = gyro_gap(run, A, ph)
                if ph == 'S3':
                    o['s3_lenh_toi_chu_ky_moi_ms'] = [x['t_cmd_to_new_ms'] for x in s3_order(run, A)]
                if ph == 'S5':
                    o['doc_tre_2_canh_INT'] = doc_tre_retry(A, ph)
                out[f'{side}:{run.name}'][ph] = o
    return out


# ── 7. ghi đầu ra ────────────────────────────────────────────────────────────────────────────────

def write_csv(path, rows, cols):
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=['idx'] + cols, extrasaction='ignore')
        w.writeheader()
        for i, r in enumerate(rows):
            w.writerow(dict(r, idx=i))


def write_outputs(out, summary, tables, runs):
    os.makedirs(out, exist_ok=True)
    write_csv(os.path.join(out, 'T7_kiem.csv'), tables['checks'], ['scenario', 'side', 'run', 'field', 'status', 'detail'])
    write_csv(os.path.join(out, 'T7_chu_ky_b.csv'), tables['period'],
              ['side', 'run', 'scenario', 'report', 'n', 'span_s', 'mean_us', 'set_us', 'err_pct', 'u_pct',
               'verdict', 'note'])
    write_csv(os.path.join(out, 'T7_init_ms.csv'), tables['init'],
              ['side', 'run', 'env', 'cold_boot', 'reset', 'ready_rst', 'up_ms', 'host_uptime_ms', 'init_rc',
               'init_ms'])
    write_csv(os.path.join(out, 'T7_gia_tri_ban.csv'), tables['values'],
              ['run', 'scenario', 'report', 'seq', 'epoch', 'n', 'src_frame', 'v', 'exp', 'err', 'tol', 'ok', 'note'])
    write_csv(os.path.join(out, 'streams_check.csv'), tables['streams'],
              ['stream', 'expected', 'received', 'gaps', 'dups', 'overflow', 'ok'])
    scen_rows = [dict(scenario=n, ma=s['ma'], khong_dat=' | '.join(s['khong_dat'][:5]),
                      chua_du=' | '.join(s['chua_du'][:5])) for n, s in summary['scenarios'].items()]
    write_csv(os.path.join(out, 'T7_kich_ban.csv'), scen_rows, ['scenario', 'ma', 'khong_dat', 'chua_du'])
    with open(os.path.join(out, 'T7_summary.json'), 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=1, ensure_ascii=False, default=str)


def report_text(summary):
    L = []
    for n, s in summary['scenarios'].items():
        L.append(f'{n}: mã {s["ma"]}')
        L += [f'   không đạt: {x}' for x in s['khong_dat'][:6]]
        L += [f'   chưa đủ:   {x}' for x in s['chua_du'][:6]]
    L.append('F10 init_ms (chỉ báo, D6): ' + ', '.join(
        f'{r["side"]}:{r["run"]}={r["init_ms"]}{"*" if r["cold_boot"] else ""}' for r in summary['f10_init_ms'])
             + '   (* khởi động nguội)')
    L += [f'   {x}' for x in summary['f10_note']]
    return '\n'.join(L)


def load_runs(xe, ban, frames_name='frames.npz'):
    runs = {'xe': [Run(p, 'xe') for p in xe], 'ban': [Run(p, 'ban', frames_name) for p in ban]}
    seen = {}
    seen_dir = {}
    for side in SIDES:
        for r in runs[side]:
            if r.raw_sha256 in seen:
                raise InputError(f'{r.dir} và {seen[r.raw_sha256]}: cùng một raw.txt')
            seen[r.raw_sha256] = r.dir
            if r.label() in seen_dir:
                raise InputError(f'{r.dir} và {seen_dir[r.label()]}: cùng một thư mục lượt')
            seen_dir[r.label()] = r.dir
        for env in ENVS:
            n = sum(1 for r in runs[side] if r.env == env)
            if n > N_RUNS:
                raise InputError(f'phía {side}: {n} lượt {env}, N định trước là {N_RUNS} (không thêm lượt)')
    fws = {r.fw for side in SIDES for r in runs[side] if r.fw}
    if len(fws) > 1:
        raise InputError(f'các lượt chạy firmware khác nhau: {sorted(fws)}')
    h7s = {r.meta['h7_firmware'] for r in runs['ban']}
    if len(h7s) > 1:
        raise InputError(f'các lượt bàn ghi h7_firmware khác nhau: {sorted(h7s)}')
    for env in ENVS:
        bins = {r.meta.get('firmware_bin_sha256') for side in SIDES for r in runs[side]
                if r.env == env and r.meta.get('firmware_bin_sha256')}
        if len(bins) > 1:
            raise InputError(f'{env}: SHA-256 binary khác nhau giữa các lượt {sorted(bins)}')
    return runs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Chấm S06 T7: IMU giả lập (bàn) so với BNO085 thật (xe)')
    ap.add_argument('--xe', nargs='*', default=[], help='thư mục lượt phía xe (chip thật)')
    ap.add_argument('--ban', nargs='*', default=[], help='thư mục lượt phía bàn (H7), có frames.npz')
    ap.add_argument('--frames-name', default='frames.npz', help='tên frame log của Pi trong thư mục lượt bàn')
    ap.add_argument('--trace-cost', metavar='FILE', help='JSON hiệu chuẩn chi phí ghi vết (§4.1): '
                    '{"imu_trace_20": {"with_us":…,"without_us":…}, "imu_trace_100": {…}}')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    for st in (sys.stdout, sys.stderr):
        if hasattr(st, 'reconfigure'):
            st.reconfigure(encoding='utf-8')
    if not a.xe and not a.ban:
        print('lỗi đầu vào: không có lượt nào', file=sys.stderr)
        return 2
    tc = None
    if a.trace_cost:
        try:
            with open(a.trace_cost, encoding='utf-8') as fh:
                tc = json.load(fh)
            for env in ENVS:
                trace_cost_frac(tc, env)
        except (InputError, OSError, ValueError, KeyError, TypeError, ZeroDivisionError) as e:
            print(f'lỗi đầu vào: --trace-cost {a.trace_cost}: {e}', file=sys.stderr)
            return 2
    try:
        runs = load_runs(a.xe, a.ban, a.frames_name)
        code, reasons, summary, tables = check(runs, trace_cost=tc)
    except InputError as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2
    write_outputs(a.out, summary, tables, runs)
    print(report_text(summary))
    return stm.report_result(code, reasons)


if __name__ == '__main__':
    sys.exit(main())
