# 毛筆校正資料索引

原始照片與處理後資料分開保存；每次新增紀錄應寫明測試條件、執行日誌及原始檔路徑。

| 測試 | 原始照片 | 軌跡 / 執行紀錄 | 備註 |
| --- | --- | --- | --- |
| Sheet A | `sheet_A_photo.jpg` | `sheet_A_latin_H.csv`; `../../tmp/rl_waypoint_logs/rl_20261122T175401_194327Z.csv` | 水平 0/1/2 mm |
| Sheet B | `sheet_B_photo.jpg` | `sheet_B_latin_V.csv`; `../../tmp/rl_waypoint_logs/rl_20261122T180522_814621Z.csv` | 垂直 0/1/2 mm |
| Sheet C | `sheet_C_photo.jpg` | `sheet_C_validation.csv`; `../../tmp/rl_waypoint_logs/rl_20261122T182156_155519Z.csv` | 成對線及斜線 |
| Sheet D | 對話中可見；尚未取得原始檔 | `sheet_D_backlash_verify.csv`; `../../tmp/rl_waypoint_logs/rl_20261122T184742_991579Z.csv` | 2° 空中預載 |
| Sheet E | 對話中可見；尚未取得原始檔 | `sheet_E_control.csv`, `sheet_E_preload.csv`; `../../tmp/rl_waypoint_logs/rl_20261122T185326_518918Z.csv`, `../../tmp/rl_waypoint_logs/rl_20261122T185518_799208Z.csv` | 同紙交錯排列，1 mm；控制 0°、預載 2° |

注意：對話中其他照片尚未逐一保存；資料夾中的 overlay 為衍生影像，不是原始照片。

## 「永」字低深度試寫

- 照片：`yong_s0_scaled_0_2_preload2_photo.jpg`（下載資料夾原檔的逐位元相同副本）
- 來源：`yong_s0_depth_scaled_0_2.csv`；僅縮放 z_mm，XY 與筆序保留。
- 執行記錄：`../../tmp/rl_waypoint_logs/rl_20261122T191600_777942Z.csv`；Z 接觸基準 -29 mm，最大下壓 2 mm，空中 J3 預載 2°。
- 5 筆最大下壓依序約 0.657、2.000、1.497、0.993、1.259 mm。實際墨跡細；筆毛形狀、吸墨及紙面接觸尚未獨立量測。

- 永字 0.75～2 mm：`yong_s0_depth_075_2_photo.jpg`（來源下載檔名 0-2.jpg），執行 `../../tmp/rl_waypoint_logs/rl_20261122T192349_443592Z.csv`。
- 永字 0～3 mm：`yong_s0_depth_0_3_photo.jpg`，執行 `../../tmp/rl_waypoint_logs/rl_20261122T193053_857217Z.csv`。
- 上述深度目標和模型回授核對：`yong_depth_log_audit.md`。

## 紙面接觸基準確認

2026-11-23，使用者觀察書寫中心 X=0、Y=200 mm，模型筆尖 Z=-29.02 mm 時剛好接觸紙面。維持同一支毛筆、安裝位置和紙面條件時，沿用 Z=-29 mm，不需反覆確認。此觀察只在中心，並非整個紙面的高度量測；若安裝或紙面狀況改變、出現異常，需重新檢查。

- 永字 0～4 mm：軌跡 `yong_s0_depth_scaled_0_4.csv`，執行 `../../tmp/rl_waypoint_logs/rl_20261122T194335_571877Z.csv`；完成，照片待保存。

- 永字 0～4 mm：`yong_s0_depth_0_4_photo.jpg`；`../../tmp/rl_waypoint_logs/rl_20261122T194335_571877Z.csv`。
- 永字 0～5 mm：`yong_s0_depth_scaled_0_5.csv`；`../../tmp/rl_waypoint_logs/rl_20261122T200037_935559Z.csv`，軌跡完成，照片及紙面狀況待確認。

- 永字原曲線等比例 0～5 mm：`yong_s0_depth_0_5_photo.jpg`；執行 `../../tmp/rl_waypoint_logs/rl_20261122T200037_935559Z.csv`。使用者回報沒有刮紙，但筆跡不夠粗。
- 待驗證候選：`yong_s0_depth_boost_0_5.csv`，非線性增加較淺中間深度，最大仍 5 mm；離線規劃通過，尚未實機。`yong_s0_depth_sqrt_0_5.csv` 未通過動態限制，不可執行。

- 永字非線性 0～5 mm：`yong_s0_depth_boost_0_5_photo.jpg`，使用者確認來源下載照片 `0-5-1.jpg`；執行 `../../tmp/rl_waypoint_logs/rl_20261122T201659_673080Z.csv`。
- 新候選非線性 0～8 mm：`yong_s0_depth_boost_0_8.csv`，五筆理論最大深度分別 3.51、8.00、6.74、4.97、5.97 mm；離線通過，尚未實機測試。紙在先前 6 mm 垂直線測試破損過，保留安全限制及現場監看。

- 永字非線性 0～8 mm：`yong_s0_depth_boost_0_8_photo.jpg`；執行 `../../tmp/rl_waypoint_logs/rl_20261122T203720_051968Z.csv`，使用者回報仍不夠深。
- 永字非線性 0～10 mm 候選：`yong_s0_depth_boost_0_10.csv`，深淺曲線為 0～8 版等比例放大 1.25 倍，XY 與筆序不變；離線預檢通過，尚未實機。

- 永字非線性 0～10 mm：`yong_s0_depth_boost_0_10_photo.jpg`；`../../tmp/rl_waypoint_logs/rl_20261122T205727_195879Z.csv`。照片觀察主豎、左折與捺有較明顯粗細；未做透視註冊，不能精確定量跨照片比較。

- 橫折鉤速度測試：同紙 2×2、使用永字第二筆 0～10 mm 曲線、2° 空中預載。紙上方遠離手臂時左上及右下 8 mm/s，右上及左下 4 mm/s。軌跡 `hook_speed_normal.csv` / `hook_speed_slow.csv`；日誌 `../../tmp/rl_waypoint_logs/rl_20261122T212130_948463Z.csv` / `../../tmp/rl_waypoint_logs/rl_20261122T212228_509923Z.csv`。兩組已完成，無新增 MCU 故障或拒收；照片與紙面狀況待確認。
- 橫折鉤雙速度照片 `hook_speed_comparison_photo.jpg`；分析 `hook_speed_audit.md`。

- 橫折鉤 8 格同紙速度測試：`hook_speed_grid8_normal.csv` / `hook_speed_grid8_slow.csv`；分組位置見 `hook_speed_grid8_manifest.json`；執行 `../../tmp/rl_waypoint_logs/rl_20261122T213456_844799Z.csv` / `../../tmp/rl_waypoint_logs/rl_20261122T213654_651633Z.csv`，兩組完成且記錄無丟失。照片待保存。
- 八格橫折鉤照片 `hook_speed_grid8_photo.jpg`；初步稽核 `hook_speed_grid8_audit.md`、影像標記 `hook_speed_grid8_cv_overlay.png`。

- 隊友提供的 s0 軌跡/灰色區域參考圖 `teammate_s0_reference_plot.png`；主豎影像探索 `teammate_s0_width_audit.png`、`teammate_s0_width_exploratory.json`；解釋與限制 `teammate_s0_comparison_report.md`。
- 0～12 mm 候選 `yong_s0_depth_boost_0_12.csv`：離線通過，尚未實機。
