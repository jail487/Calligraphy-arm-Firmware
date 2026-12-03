# 書法手臂接手說明

更新：2026-12-04。這份文件整理截至目前的工作與實測條件，硬體現況可能隨重新安裝、歸零或調整而變化。舊文件保留當時的實驗紀錄，當設定互相矛盾時請先核對時間及實際程式。

## 目前做到哪裡

- 三軸 STM32 手臂透過 Windows ST-Link VCP bridge、micro-ROS Agent 和 ROS 2 控制，已有實際毛筆書寫紀錄。
- 可讀取含 `step`、`stroke`、`x_mm`、`y_mm`、`z_mm` 的隊友 waypoint CSV，依筆畫順序產生寫字路徑及抬筆、筆畫間移動。
- 已實寫「永、機、清、華、動」；「永」也測過不同深度及約 3 × 3 cm 的 XY 縮小版本。實際效果仍需看紙上成果，不能只根據程式完成判定。
- 軌跡、照片與校正分析位於 [`outputs/brush_calibration_20261123/`](../../outputs/brush_calibration_20261123/)；其他點陣資料在 `outputs/dab_test_share/` 及 `outputs/dab_grid_for_agent/`。
- 最新一次提交前，軌跡規劃、筆尖高度保護及紅格校正的指定單元測試共 12 項通過；這不是完整系統驗證。

## 「永」字與深度版本

錄影時選用的是 [`yong_s0_depth_boost_0_10.csv`](../../outputs/brush_calibration_20261123/yong_s0_depth_boost_0_10.csv)，對應照片 [`yong_s0_depth_boost_0_10_photo.jpg`](../../outputs/brush_calibration_20261123/yong_s0_depth_boost_0_10_photo.jpg)。它使用隊友 s0 的 XY 與筆序，深度映射為 0～10 mm，並非線性加強中間深度；實際筆尖軌跡約 57.7 × 55.1 mm。12 × 12 cm 是使用者安排的書寫區域，不是該字軌跡大小。

其他重要檔案：

| 檔案 | 說明 |
| --- | --- |
| [`yong_s0_teammate_original_76513943.csv`](../../outputs/brush_calibration_20261123/yong_s0_teammate_original_76513943.csv) | 隊友 s0 原始檔的逐位元副本，原始最大下壓約 9.651 mm。 |
| [`yong_s0_depth_linear_0_10.csv`](../../outputs/brush_calibration_20261123/yong_s0_depth_linear_0_10.csv) | 將原始深度等比例換算至 0～10 mm；與錄影所選的非線性加強版不同。 |
| [`yong_s0_boost_0_10_size30mm.csv`](../../outputs/brush_calibration_20261123/yong_s0_boost_0_10_size30mm.csv) | 只縮小 XY，筆尖軌跡約 30 × 28.7 mm，保留加強版 0～10 mm 深度；曾有筆尖未碰紙的現場回報。 |
| [`yong_s0_boost_0_8_size30mm.csv`](../../outputs/brush_calibration_20261123/yong_s0_boost_0_8_size30mm.csv) | 同樣縮小 XY，再將上一版深度乘 0.8，最大 8 mm。 |
| `qing_multi_m2_original.csv`、`hua_multi_m2_original.csv`、`dong_multi_m2_original.csv`、`ji_multi_m2_original_depth.csv` | 曾實寫的「清、華、動、機」原始深度 waypoint 副本，均在校正輸出資料夾。 |

這些 CSV 中若修改過 `x_mm`、`y_mm` 或 `z_mm`，pixel 等其他欄位可能仍保留原始資料，不能當成修改後的座標。深度指模型中相對紙面基準的指令位移，不是直接量測的壓力。

## 實機設定與限制

- 近期測試的書寫中心是手臂座標 X=0、Y=200 mm；紙面接觸基準在中心實測約 Z=-29 mm（相對 J1/J2 軸心）。`robot_constants.py` 的預設值是 -33 mm，近期指令用 `--paper-z-mm -29` 明確覆蓋。更換筆、紙或平台後應重新確認接觸高度；單點接觸不代表整個紙面水平。
- 模型參數包含軸心距底座 158.55 mm、筆尖向下偏移 60 mm、向前偏移 45.3 mm；這些是模型設定，需依實機校正。書寫流程的模型筆尖最低高度為距底座 100 mm，不要移除或削弱保護；模型回授並非獨立量測實際筆毛或碰撞。
- 選定的「永」曾以 `--timing-mode legacy`、書寫速度上限 8 mm/s、加速度 80 mm/s²、J3 空中預載 2° 執行。這使用我們的舊速度規劃，**不等於**依隊友原始每 step 0.05 秒的時序執行；空中預載也不能保證消除筆畫中途的反向背隙。
- 已觀察到字跡偏歪、深度／接觸與模型不一致、曾有紙張破損；J3 背隙、筆毛變形、夾具或紙面高度均可能影響成品，現有資料不足以把所有偏差歸因於單一原因。不要把編碼器經模型計算的追蹤誤差視為紙上墨跡誤差。
- 操作前確認手臂、紙張、毛筆、馬達供電與現場停止方式；測試時由人在旁監看。若出現 fault、通訊中斷或不預期移動，先停止並排查，不繞過保護。

## 控制入口

入口為 [`rl_waypoint_trajectory.py`](../../Software/ros2_ws/rl_waypoint_trajectory.py)。選定的「永」字可在已建置並正確啟動的 ROS 2 容器內先做離線檢查（以下**不會移動手臂**）：

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/Software/ros2_ws/install/setup.bash
python3 Software/ros2_ws/rl_waypoint_trajectory.py \
  --csv outputs/brush_calibration_20261123/yong_s0_depth_boost_0_10.csv \
  --timing-mode legacy --legacy-write-speed-mm-s 8 --legacy-write-accel-mm-s2 80 \
  --paper-z-mm -29 --preload-j3-deg 2 --guard-j3
```

實機執行是在同一命令加上 `--execute`，會移動手臂；必須先確認 MCU 就緒、紙面高度及現場條件。`--guard-j3` 是診斷紀錄模式，不可把它理解為獨立的實體位置感測器。部分其他字先前使用 `STEP_S=0.1` 做前置規劃，再使用 legacy 書寫速度規劃；不能假設每份新 CSV 都能直接以同一時序安全執行，需先離線檢查。

## 尚待處理與資料位置

1. 重新核對接觸高度和毛筆安裝，特別是小字軌跡曾出現未碰紙的情況；再比較實際照片、不同深度及字形。
2. 用可配準的照片和可靠紙面參考量化偏移；隊友圖中的灰色區域是否等同理想墨跡尚待確認。
3. 通訊曾出現回授逾時、ST-Link 拔插後橋接未恢復；依照故障狀態處理，保留逾時與故障保護。曾有未上馬達電源造成追蹤故障的案例，但不能假設所有同類故障原因相同。
4. [`result_index.md`](../../outputs/brush_calibration_20261123/result_index.md) 是校正資料索引；部分條目記錄的是當時狀態，後續有新的測試。原始照片和處理圖應分開保存。
5. `tmp/` 依 `.gitignore` 不上傳；部分歷史報告中的 `tmp/` 日誌路徑因此在新 clone 不存在。建置產物、容器狀態及本機 COM 埠也不會隨 Git 提交；請依各自環境重新建立與確認。
