# MH01 靜態模型

![MH5 幾何投影](../reports/mh01.png)

從 MiniHawk-VTOL 根目錄在 WSL 執行。使用同一個 Docker 引擎上的
`ai-brain-for-drone:sitl-stage17`。先停止其他開發容器。只掛載網格、
Gazebo 資料夾及報告目錄，前兩個唯讀。不要在外層 D:\jk 執行這組命令。

```sh
cd /mnt/d/jk/MiniHawk-VTOL
docker compose build
docker compose up -d
docker compose exec dev python -u gazebo/check.py
docker compose exec dev python gazebo/preview.py
docker compose down
```

看到 `PASS MH01` 代表五個網格的座標與 Gazebo 場景檢查通過。
預覽使用網格正投影，並非 Gazebo 螢幕截圖。要持續執行無畫面場景，
在 down 前執行 `docker compose exec dev gz sim -s -r gazebo/mh01.sdf`。
按 Ctrl+C 結束。此設定沒有掛載顯示器。

## 模型與限制

- [model.sdf](minihawk/model.sdf) 使用 Stephen Carlson 的 MiniHawk MH5 LOD-2 原始網格。
  沿用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。
  只加上顏色、單位轉換與姿態。青色為升降副翼，橘色為前方傾轉座。
- 保留原始共同原點。毫米轉公尺後繞 X 軸轉 180°，得到 X 向前、Y 向左、Z 向上。
  場景把原點放在 Z = 0.2 m。原點不代表重心。
- 機身外框為 395.747 × 800 × 102.516 mm。README 列出整機長 520 mm。
  差異尚未釐清。不要拉長 MH5，也不要據此推算 MH7 安裝位置。
- 這是單一靜態連桿。沒有碰撞、動力、關節、螺旋槳或飛控。
  左右零件外框對稱不能證明鉸鏈位置或運動間隙。

## 基底映像

本機基底 ID 為 `sha256:62753879bd322cb188efea72a9a64c07531b1751403a59ed35ed884176f0d2f3`。
Dockerfile 不安裝新套件。若缺少本機映像，請先參考
[原始建置檔](https://github.com/joekaotw/ai-brain-for-drone/blob/3f8014aa516ad605913377e1d925d6d17f2a9146/docker/sitl17.Dockerfile)
與同版 docker 目錄的鎖檔，在獨立的乾淨工作目錄重建。
這次只驗證既有映像。

## MH02 固定式測試架

沿用上方 Compose 設定及既有映像。先在 MiniHawk 目錄啟動 dev。
MH02 使用容器內附 Gazebo Transport 的系統 Python。MH01 繼續使用虛擬環境。

```sh
docker compose up -d
docker compose exec dev /usr/bin/python3 gazebo/check_bench.py
docker compose exec dev /usr/bin/python3 gazebo/bench.py
docker compose exec dev gz sim -s -r /tmp/mh02.sdf
```

最後一行持續執行。在同目錄另一個終端操作同一容器。

```sh
docker compose exec dev /usr/bin/python3 gazebo/bench.py 5 45
docker compose exec dev /usr/bin/python3 gazebo/bench.py 2 -60
docker compose exec dev gz topic -e -t /mh02/state --json-output -d 0.1
docker compose exec dev /usr/bin/python3 gazebo/bench.py 2 0
docker compose exec dev /usr/bin/python3 gazebo/bench.py 5 0
```

第一個終端按 Ctrl+C 後執行 `docker compose down`。
每次新建容器後要重新產生 /tmp/mh02.sdf。指令持續有效直到新指令或模擬停止。

| 通道 | 動作 | 命令列輸入 |
| --- | --- | --- |
| M1 / M2 | 右前 / 左前馬達，隨各自傾轉座轉動 | 0 至 100 / −100 至 0 rad/s |
| M4 | 後馬達 | 0 至 100 rad/s |
| M5 / M6 | 左 / 右傾轉座 | 0° 朝前，90° 朝上 |
| M7 / M8 | 左 / 右升降副翼 | −15° 至 15°，正值後緣上抬 |

沿用 SpeedyBee 分支 de19d24 的通道配置，略過 M3。命令主題為
`/mh02/m1` 等，訊息為 gz.msgs.Double。直接發送時角度用弧度。
回讀 axis1.position 為弧度，axis1.velocity 為 rad/s。JSON 省略的數值欄位為零。
測試以獨立 GZ_PARTITION 執行，避免干擾手動命令。

相對於 MH5 原點，左右傾轉軸估在 (76, ±120, −8) mm，副翼軸估在
(−110, ±220, 1) mm，後馬達估在 (−170, 0, 20) mm。
紅色短條只指示軸轉動。世界固定機身，重力為零。
無碰撞、推力、氣動、飛控或實機校準。位置控制增益和力矩上限只供此架測試。

## MH03 無約束推進模型

沿用單一開發容器。如果外層 jk 的 dev 已啟動，從 WSL 執行下列命令。
若使用本專案獨立的 Compose，先停止外層服務，再於本專案啟動 dev，
把下方容器內路徑改為 /work。兩者不要同時運行。

```sh
cd /mnt/d/jk
docker compose exec -w /workspace/MiniHawk-VTOL dev bash
# 以下在容器內執行
export GZ_SIM_RESOURCE_PATH=$PWD:$PWD/gazebo SDF_PATH=$PWD:$PWD/gazebo GZ_IP=127.0.0.1
sh gazebo/build03.sh
python -u gazebo/check_power.py
python gazebo/power.py --speed 1600 1600 1400 --tilt 45 90 --out reports/example03
```

每次使用不同輸出目錄。程式寫入 mh03.sdf 和 power.csv。容器重建後重新編譯。
模型使用 /tmp/minihawk03/libmh03.so。SDF 的紀錄路徑指向產生時的目錄。
主機只需 Git、WSL 和 Docker。測試會在隔離的 Gazebo 通訊分區執行。

- speed 依 M1 右前、M2 左前、M4 後方排列。輸入轉速大小 0–2600 rad/s。
  程式自動反轉 M2。tilt 依 M5 左、M6 右排列，0° 朝前，90° 朝上。
  soc 為初始剩餘電量比例 0–1。dt 可選 0.001 或 0.0005 秒。每次模擬 0.7 秒。
- power.py 以均勻長方體及平行軸定理計算各連桿與前飛姿態的整機慣量。
  重量配置為翼 500 g、電池 160 g、機身設備 280 g、後馬達定子 30 g、
  兩個前座各 40 g、三個轉子各 10 g、兩個副翼各 10 g。
  以 MH5 翼面前緣約 X=40 mm 及原說明前緣後 28 mm 作為配重目標。
- mh03.cc 以 40 ms 一階轉速響應驅動旋翼。讀取關節角速度 ω 和實際軸向。
  推力為 kω²，前後 k 分別為 1.0 和 1.5 × 10⁻⁶ N/(rad/s)²。
  反扭矩方向與旋轉相反，大小為推力乘以前 0.010 m 或後 0.012 m。
  力與力矩施加於各自的轉子。CSV 的 fx 至 mz 是機體座標下相對網格原點的合力及力矩，
  不含重力。px 至 pz 是世界座標的更新前總動量，wf 開頭為世界座標推力。
- 4S 1.4 Ah 等效電池開路電壓為 13.2 + 3.6 × SOC，內阻 0.055 Ω。
  估計電功率為 4 W 加上各軸反扭矩乘轉速的絕對值總和除以 0.78。
  由端電壓乘電流求負載，再積分電流。低於 12.8 V、無實數解或剩餘電量不足一步時，
  模擬會切斷電力和推力，直到本次結束。截止後回報開路電壓。
- 上述係數、慣量與截止條件都是未校準的模型假設。未建模伺服負載、啟動電流、
  馬達電壓限速、槳流、翼面氣動和碰撞。不可用於預測實機續航、懸停或安全界限。
