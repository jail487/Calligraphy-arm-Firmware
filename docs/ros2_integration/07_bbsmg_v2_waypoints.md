# bbsmg.v2 筆畫檔

`scripts/write_yong.ps1` 預設讀取 Downloads 中最後修改的 `waypoints*.json`，也可用 `-JsonPath` 指定檔案。Docker 容器必須已啟動。

未指定 anchor 時，bbsmg.v2 視為 1024×1024 模擬畫布，寫字中心線使用 `PAPER_CENTER_DIRECTION_DEG`（目前 90°），並用目前 `robot_constants.py` 的機構尺寸及關節範圍檢查每個轉換點和規劃樣本。紙面位置、傾斜和尺寸是歷史設定，不是新機構的實測校正；實際落筆前必須量測。`h` 是模擬筆刷參數，尚無實際筆尖高度換算，模擬映射暫時使用固定紙面高度，並不模擬筆壓。`alpha`、`beta` 也未套用。

可選用 `--map-h-depth-mm 0.5 1.5` 開啟實驗映射：預設把 h=0～1600 線性映射為相對紙面下壓 0.5～1.5 mm，超出範圍截限；使用 `--h-input-range MIN MAX` 可明確修改參考區間。此功能預設關閉，僅用於 bbsmg.v2 模擬畫布，不能和直接 XYZ anchors 合併。h 越大下壓越深是待實測驗證的假設，不是筆壓量測或已校正數值；提筆高度仍相對最高紙面計算。紙面基準與最低筆尖限制仍分開。

2026-11-19 單點接觸紀錄：使用者在 J1=65.85°、J2=134.08°、J3=90.09° 附近觀察筆尖接觸紙面，回授推算 Z=-32.82 mm，並指定約 -33 mm 作為接觸基準。`robot_constants.py` 的 `PAPER_CONTACT_Z_MM` 因此設為 -33 mm（軸心座標）；依軸心離底座 158.55 mm 的模型換算為 125.55 mm，這是模型推算值，不是實際平台高度的量測結果。實體平台高度約 120 mm；筆尖向下偏移仍暫設 60 mm，單點接觸不代表校準整張紙或精確筆尖偏移。更換筆、平台、歸零或調整筆尖偏移後需重新確認接觸基準。水平紙面預設 tilt=0，抬筆保持高於紙面 10 mm；明確載入的紙面平面標定檔會覆蓋此固定高度，舊檔不要沿用。

寫字流程的筆尖最低高度為底座上方 100 mm，即軸心座標 Z = -58.55 mm，與紙面接觸基準分開。規劃會拒絕低於此界線的點；第一筆起始關節移動會在啟用前取樣檢查，移動和寫字期間檢查命令及回授角度的筆尖 FK，違反時要求停止。這是主機軟體保護，依賴正確的歸零、幾何、筆尖偏移及及時回授，不保證慣性或回授延遲下物理筆尖絕不越界，也不檢查碰撞。獨立的手動微調、速度測試及其他控制入口不受此寫字專用保護約束。若起始筆尖已低於限制，寫字流程會拒絕開始。舊紙面標定檔即使通過機構參數檢查，也不代表對應新平台；換平台後必須重新標定，不要載入舊檔。

預設一次寫三個完整字，依序為原位置、水平向右 7 cm、水平向左 7 cm（中心距離）；字形保持相同方向與大小。所有位置與字間抬筆轉移會先完整規劃、檢查工作空間，任一位置不可達則整次不執行。PowerShell 可用 `-SpacingCm` 調整間距，`-SinglePosition` 回復只寫原位置；Python 對應 `--spacing-cm` 與 `--single-position`。直接 XYZ anchors 與舊格式須使用單位置模式。

目前完整畫布為 60 × 60 mm，X、Y 使用相同倍率，保留原始模擬字形比例。舊斜板的 53.5 × 84.85 mm 非等比例縮放已取消。預設傾斜與舊格式筆壓下壓量均為 0，新格式也不套用 h、alpha、beta 筆刷參數。紙面標定只有明確指定 `-PaperPlane` 才生效，普通寫字命令不會自動載入標定檔。書寫中心線仍為 J3 90°、中心距底座 200 mm；機構尺寸、筆尖偏移、PID、安全限位、加減速與提筆動作仍保留。

圖像座標 Y 向下，轉換時紙面上方對應遠離底座、下方對應靠近底座。J3=90° 時圖像 X 增加對應手臂 +X，圖像 Y 增加對應手臂 -Y；這個方向轉換用於修正畫面座標與紙面座標的手性，不是字形補償。新舊格式的寫字流程使用相同方向。

## 紙面五點接觸標定

`calibrate_paper_plane.py` 只訂閱 MCU 回授，不啟用或控制馬達。用原有微調工具讓同一支筆尖在書寫範圍的近左、近右、遠左、遠右、中心「輕觸」紙面，每點停穩後在標定工具按 Enter。請避免毛筆壓縮量不同造成測量誤差；取樣範圍應涵蓋整個字。

```powershell
docker exec -it doghead_ros2_dev bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/Software/ros2_ws/install/setup.bash && python3 /workspace/Software/ros2_ws/calibrate_paper_plane.py --output /workspace/Software/ros2_ws/paper_plane_calibration.json'
```

工具用五點擬合 `Z=aX+bY+c`；拒絕共線、未停穩、過期回授、跨 reset 的資料。最大殘差超過 1 mm 時不儲存平面，需檢查筆尖接觸、機構尺寸、角度校正或撓曲；不應用一個平面掩蓋這些誤差。換筆、移動紙面或修改機構後需重做，輸出檔案不會自動覆寫。

載入標定檔會覆蓋固定高度和傾斜設定。先只規劃：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\write_yong.ps1 -PaperPlane .\Software\ros2_ws\paper_plane_calibration.json -DryRun
```

檢查通過後，移除 `-DryRun` 並加上 `-SingleStroke` 做單筆驗證。標定使用回授角度經 FK 計算的筆尖座標，並非外部感測器量測；若獨立檢查點仍有高度誤差，需檢查連桿與工具偏移、歸零角及負載撓曲，不能保證單靠平面修正全部解決。

bbsmg.v2 的每個 `strokes[].points[]` 使用 `x`、`y`、`h`。每筆之間，筆尖先垂直上升到所有書寫點最高 Z 加上抬筆高度，再水平移動到下一筆起點上方，最後垂直下筆。預設抬筆高度 10 mm，可用 `-LiftMm` 調整。

只有明確同時指定 `-JsonAnchorMm` 與 `-ArmAnchorMm` 時，才使用毫米座標平移模式；此模式不適用無單位的模擬檔案。執行格式：

```powershell
.\scripts\write_yong.ps1 -SingleStroke
```

執行前會檢查路徑點與軌跡取樣點的逆運動學；任何點無法求解時整段規劃失敗，不會以跳點方式繼續。這不取代實機定位、抬筆高度及碰撞檢查。舊版 `waypoints` JSON 的載入方式仍保留。

逆運動學通過不代表紙面定位、實際碰撞或實機追蹤已驗證。

寫字程式使用 `/doghead/driver/arm`、`/doghead/command/joint_setpoint` 和 `/doghead/driver/stop`，記錄於 `tmp/fine_adjust_logs`。運動期間檢查 MCU 回授、拒絕次數、driver session 及命令確認；收到異常後要求停止。到第一筆起點使用微調工具的 5 度/秒關節軌跡，起點誤差超過 2 度時不開始書寫。這些保護不提供碰撞檢查；M2 歸零回授故障的原因仍在調查。
