# Changelog

## v2.10.0 — MH10

- Test wind, measurement errors, feedback delay and battery placement on the MH09 route.
- 在相同五航點航線驗證風場、雜訊、回授延遲及重心變化。 [重跑說明](gazebo/MH10.md) · [測試報告](reports/tests/stage-MH10-20261222-01.md)

## v2.9.0 — MH09

- Reduce peak height errors during both transitions. Keep MH08 defaults available.
- 新增轉換排程、中央載重及電量測試。 [重跑說明](gazebo/MH09.md) · [測試報告](reports/tests/stage-MH09-20261222-01.md)

## v2.8.0 — MH08

- Add a five-waypoint AUTO simulation with tuned fixed-wing PID, energy control and earlier braking.
- 新增固定翼 PID、TECS 與進場減速設定。沿用 MH07 C 垂直增益及原有動力。[重跑說明](gazebo/MH08.md) · [測試報告](reports/tests/stage-MH08-20261222-01.md)

## v2.7.0 — MH07

- Add an optional VTOL rate PID profile and paired step tests. Keep the previous simulation defaults.
- 新增模擬專用的垂直模式增益與階躍測試。保留舊版預設。[重跑說明](gazebo/MH07.md) · [測試報告](reports/tests/stage-MH07-20261222-01.md)

## v2.6.0 — MH06

- Add a continuous ground takeoff, fixed-wing flight, hover and vertical landing test. Keep the MH05 propulsion model.
- 新增垂直起飛、雙向轉換、懸停及就地降落的連續任務。沿用 MH05 動力。[操作說明](gazebo/MH06.md) · [測試報告](reports/tests/stage-MH06-20261222-01.md)

## v2.5.0 — MH05

- Add fixed-wing aerodynamic loads and ArduPlane FBWA tests. The MH04 vertical configuration remains separate.
- 新增固定翼前飛與滑翔測試，保留 MH04 垂直任務。[操作說明](gazebo/MH05.md) · [測試報告](reports/tests/stage-MH05-20261222-01.md)

## v2.4.0 — MH04

- Add ArduPlane 4.7.3 SITL and vertical flight checks. Keep the MH03 open-loop entry point.
- 新增 MiniHawk 閉迴路起降及懸停測試。保留 MH03 原介面。[重現步驟](gazebo/MH04.md) · [測試報告](reports/tests/stage-MH04-20261222-01.md)

## v2.3.0 — MH03

- Add a free-body Gazebo model with rotor thrust, reaction torque and a synthetic 4S battery. Retain the MH01 and MH02 entry points.
- 新增無約束機體、三馬達推進與模擬電池。保留靜態與關節測試。[測試報告](reports/tests/stage-MH03-20261222-01.md)

## v2.2.0 — MH02

- Add a fixed seven-joint Gazebo fixture. Retain the static MH01 scene and the existing Docker image.
- 新增七路關節測試架，保留 MH01 場景及 Docker 環境。[測試報告](reports/tests/stage-MH02-20261222-01.md)

## v2.1.0 — MH01

- Add a static MH5 Gazebo scene and geometry checks. Keep the original meshes and firmware unchanged.
- 新增 MH5 靜態場景與幾何驗證。原始網格和韌體不變。[測試報告](reports/tests/stage-MH01-20261222-01.md)
