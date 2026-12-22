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
