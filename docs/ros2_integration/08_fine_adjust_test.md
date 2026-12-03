# 關節與筆尖微調測試

`Software/ros2_ws/fine_adjust_test.py` 提供單一關節絕對角度、三關節絕對角度，以及筆尖 XYZ 三種測試。角度是減速機輸出端的**關節角度**，單位為度；XYZ 為包含工具偏移的筆尖座標，單位為毫米。XYZ 指令會先做逆運動學，再同步移動關節，筆尖路徑不保證是直線。

畫面會分別顯示推算的筆尖 XYZ（Z 以 J1／J2 軸心為零）和筆尖距底座高度（軸心 Z 加上軸心離底座高度）。輸入 XYZ 時仍使用軸心座標，不是距底座的高度；數值皆依關節回授和工具偏移推算，並非直接測量。

選單 `[4]` 的連續速度測試因直驅模式的限位與回授保護尚未驗證，現已停用。若關節回授超出範圍，工具也不再自動透過速度模式恢復；請先停止並檢查歸零和機構。

新韌體預設也封鎖啟用速度測試與除錯直驅，停用命令與 STOP 保留。主機 driver 同樣預設拒絕啟用速度測試；此變更需更新並重啟 driver，韌體端保護則必須在建置與燒錄後才會生效。`bypass_homing` 預設關閉；開啟時會將當前位置當成歸零角，不可視為開關實測位置。

工具使用現有的 `/doghead/driver/arm`、`/doghead/driver/stop` 與 `/doghead/command/joint_setpoint`。執行前需要 Windows VCP bridge、micro-ROS Agent、ROS 容器及 driver；MCU 必須有有效回授、無故障且處於 READY 或 RUNNING。一次只使用一個控制程式。工具不會自動歸零、清除故障或更改韌體硬體輸出設定。

driver 以 5 Hz 發布 ROS session 心跳；微調工具容許最多 5 秒的 session 狀態間隔，並獨立保留 MCU 回授 0.5 秒逾時與命令 150 ms 時效檢查。Best-Effort session 訂閱會忽略時間戳未前進的狀態；若 session 超時或變更，工具仍要求停止。

若 driver 尚未啟動，可在使用者選擇的互動式終端執行：

```powershell
docker exec -it doghead_ros2_dev bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/Software/ros2_ws/install/setup.bash && ros2 run doghead_driver driver_node --ros-args --params-file /workspace/Software/ros2_ws/src/doghead_bringup/config/safety_limits.yaml'
```

保持 driver 運行，再從另一個使用者選擇的終端，在專案根目錄執行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\fine_adjust.ps1
```

這個 `Bypass` 只套用於該次啟動的 PowerShell 程序，不會變更系統的執行原則。

選單 `[5]` 可設定選項 1、2、3 使用的關節位置軌跡速度上限，範圍為 0.1–30 度/秒，啟動時預設 5 度/秒；加速度上限維持 10 度/秒²。此設定不影響選項 4 的關節 RPM，也不會自行啟動馬達；重新啟動程式後恢復預設值。速度是軌跡上限，實際速度受加減速與控制器影響。

選單 `[6]` 可選擇單軸一度微調，畫面持續顯示三軸編碼器回授。輸入 `+` 或 `-` 並按 Enter，會以最新回授為起點移動該軸一度；`q` 返回選單，Ctrl+C 要求停止。每次步進使用選項 `[5]` 的速度與既有位置 PID，並對三軸送出位置目標，其他軸目標取自目前回授。若關節回授已超出允許範圍或步進目標超限，則不執行步進。回授角度與外部量測的實際角度可能有差異，需自行確認實體姿態。

位置運動期間，工具會檢查各軸回授速度與規劃位置的偏差；速度超過 60 度/秒或追蹤誤差超過 10 度時要求停止。這是主機側的暫定保護，受通訊與排程延遲影響，並非獨立急停，也不保護其他控制程式。曾觀察到 J2 大幅振盪與回授停滯；實體編碼器、驅動與控制迴路尚未查明前，不應重新通電移動。

選擇 1、2、3 後輸入目標，工具會顯示關節與筆尖目標、速度上限與預估軌跡時間，必須輸入 `yes` 才開始移動。完成或中止後要求 driver 停止並解除啟用。工具檢查有限數值、關節極限、回授時效、MCU 故障、session 及 command rejection；MCU 的硬體輸出與安全狀態仍由韌體決定。請觀察實際回授與 physical enable mask，不能只憑「軌跡已送出」認定到達位置。

工具不會檢查手臂、工作台或筆尖之間的碰撞，請在測試前確認整段移動路徑。若關節回授超出範圍，工具會拒絕位置運動，不會自動速度恢復。回授不新鮮、故障、session 改變或追蹤保護觸發時會要求停止。

歸零開關或編碼器可能讓回授略微超出關節邊界。最多 0.25° 的邊界誤差會容許位置軌跡啟動，起始命令仍會限制在合法範圍內；更大的偏差會拒絕移動。目標角度必須在設定範圍內。微動開關為韌體單方向限制，尚未確認實機接線與停止效果，不能視為獨立的硬體急停。

Docker 設定將 driver 的 session 計數儲存在 `/workspace/tmp/doghead_session_epoch.json`，以便 driver 重啟後沿用 MCU 同一次開機的計數；MCU 仍通電時不要刪除或回退這個檔案。其他直接向 MCU 送 session 的程式不會更新此檔案，應避免與 driver 混用。若檔案遺失或 MCU 拒絕 session，應先停止測試並確認 MCU 的開機與歸零狀態。
