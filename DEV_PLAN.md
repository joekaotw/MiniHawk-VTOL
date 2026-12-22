# MiniHawk Gazebo

## MH01 — 靜態幾何

基準為 master 3dc854bc22d319947e0dab601a1a06ca1a766f4c。沿用既有 sitl-stage17 容器。
交付 MH5 LOD-2 靜態模型、檢視場景、尺寸檢查與重建說明。
在單一 Compose dev 容器驗證五個網格、翼展 800 ± 1 mm、機頭朝前、
機背朝上、左右對稱位置（容差 1 mm）及 Gazebo 場景載入。
必須拒絕錯誤比例、缺件和左右顛倒。機長另列與 README 的差異。
MH02 才加入關節。動力、飛控及飛行驗證不屬於 MH01。
