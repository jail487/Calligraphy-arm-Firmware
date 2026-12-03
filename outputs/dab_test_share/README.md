# 點測資料說明

- dab_points_R_to_M4.csv 每列是一個點，point_id 是紙張組別與執行順序。共 174 點：R 30 點，M1～M4 各 36 點。CSV 採 UTF-8 BOM。
- 每張紙的上方是遠離手臂方向；paper_row_1based、paper_col_1based 從左上角開始，由左到右、由上到下；未列出的格子沒有安排點。paper_x_mm_from_left、paper_y_mm_from_far_edge 是原始紙面位置，不是從第一個點計算。點距 15 mm。
- 原始 CSV 欄位原樣保留。depth_mm 為指令下壓深度；hold_s 為目標深度停留時間；contact_time_s 是規劃值，不是實測的接觸時間。phi_deg、psi_deg 依原 CSV 保留，不代表本次已獨立量測筆姿。
- 本次 Z 接觸基準 -33 mm（馬達軸心座標），各點的目標 Z = -33 - depth_mm；robot_x = x_mm - 60、robot_y = 260 - y_mm。
- hold_mean_model_* 是 hold 階段角度回授經模型計算的筆尖位置平均值（mm），不是外部量測；hold_mean_j*_deg 是同期間關節回授平均角度（度）。時間相對各次軌跡開始；hold_start/end 是取樣時間，不等同精確接觸時間。原始逐筆資料見 raw_logs。
- reink_before 為原始計畫標記，但實際沒有按標記暫停補墨；reink_paused_actual=no。R 的 noink 是原始分類，並未自動清墨。所有深度是指令，實際墨跡仍需目視檢查。
- M3 結束後觀察到控制器重新啟動及歸零，原因未確認；M4 完成後控制器無故障。
- 原始計畫 SHA256: 817b03362c877d5b7a30aa15db746ad1bc1322a92e4be37ea18d899c58a757fc。
