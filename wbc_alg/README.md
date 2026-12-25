# 方案五＋手臂長度限制

每一步只用目前和過去的目標求解。目前只用錄製資料離線測試，尚未在機器人上測試。

| 檔案 | 用途 |
|---|---|
| `robot.py` | 機器人模型、運動學與評分限制 |
| `make_urdf.py` | 產生評分用的 URDF |
| `urdf/Gento_Skye_wbc.urdf` | 評分用的模型 |
| `scheme5_reach.py` | 方案五及手臂長度限制 |
| `run.py` | 執行資料、評分及比較 |
| `test_scheme5.py`、`test_robot.py` | 方法與模型測試 |

## 共用部分

執行時需保留 repo 中的 `scripts/tcp_ik`、`SDK/00040701`、`控制器/00040701/cfg_default_040701`、根目錄原始 URDF，以及對應的軌跡資料與 Python 環境。

輸入是雙手 TCP 的位置與旋轉目標，以及第一幀的關節位置。每一步輸出 17 個關節速度並更新關節位置。順序為升降、pitch、yaw、左手 J1～J7、右手 J1～J7。升降以 m、m/s 表示；其他關節以 rad、rad/s 表示。頭部固定為零。

SDK 的位置以 mm 表示。轉成模型座標時，位置為 `p / 1000 + [0.18048, 0, 0.36213]`，旋轉不變。方案五呼叫 SDK 前會反向轉換。

| URDF | 內容與用途 |
|---|---|
| 原始 `Gento_Skye_v1_mj_sdk.urdf` | 位於 repo 根目錄，來自合作者的 commit `ac90932`。由 `sim/apex_urdf.py` 從 Apex 模型產生：加入 SDK INI 的關節限位與速度、設定 mesh 路徑，並在法蘭外 7 mm 加入 `TCP_Link_L/R`。這裡不修改原檔。 |
| 修改後 `wbc_alg/urdf/Gento_Skye_wbc.urdf` | 只移除 `<visual>` 和 `<collision>`；關節、尺寸、限制與慣性不變。評分載入此檔。 |

Apex 來源模型 `sim/apex/Gento_Skye_v1_mj.urdf` 不在此 repo。方案五求解時不使用 URDF，而是使用 SDK 與手臂 INI。根目錄 URDF 更新後，重新產生並測試：

```bash
.venv/bin/python wbc_alg/make_urdf.py
.venv/bin/python wbc_alg/test_robot.py
```

## 方法（`scheme5_reach.py`）

方案五是合作者的方法，本身沒有修改。這裡在外層加入軀幹投影，讓雙手目標盡量保持在手臂可達距離內，再由方案五追蹤雙臂。

每一步：

1. 用 SDK 從目前軀幹和雙手目標求軀幹；失敗時沿用目前軀幹。
2. 將結果裁到軀幹範圍，並以 0.3 低通得到期望軀幹。
3. 加入手臂長度限制做投影，並限制軀幹單步變化。
4. 在投影後的軀幹下追蹤雙臂。若失敗，用前一個軀幹重試；仍失敗則保持全部關節。

投影的目標與限制為：

$$
\min_b\;\|S^{-1}(b-\hat b)\|^2,\qquad D_L(b),D_R(b)\le 570\ \mathrm{mm}.
$$

$b$ 是軀幹位置，$\hat b$ 是低通後的期望，$S=\operatorname{diag}(10,2,2)$ 是軀幹尺度；$D_L,D_R$ 是左右手由目標推算的肩腕距離。投影也受軀幹範圍和單步限制約束。距離限制允許鬆弛，但有很重的懲罰，並以局部線性化迭代求解。

預設 570 mm 小於完整伸長的 602.08 mm，依七個失敗資料集選定。以下是既有測試：570、575、595 為 200 Hz，共 61,789 步；580、585 為原始時間，共 56,557 幀；僅運動學。

| 限制 | 失敗 | 手臂單步最大變化 |
|---|---:|---:|
| 570 mm（預設） | 0 | 9.1° |
| 575 mm | 0 | 6.9° |
| 580 mm | 157 | 21.4° |
| 585 mm | 444 | 15.3° |
| 595 mm | 951 | 34.3° |

```bash
.venv/bin/python wbc_alg/run.py hard --method reach --hz 200
.venv/bin/python wbc_alg/run.py hard --method scheme5 --hz 0
```

`reach` 使用投影，`scheme5` 不加長度限制；`--reach` 可設定長度，預設 570 mm。手臂仍可能跳動；此方法沒有加速度限制，也沒有自碰撞限制。

## 比較與測試

```bash
.venv/bin/python wbc_alg/test_robot.py
.venv/bin/python wbc_alg/test_scheme5.py
.venv/bin/python wbc_alg/run.py hard --jobs 7
.venv/bin/python wbc_alg/run.py compare --out wbc_alg/out
```

`hard` 使用指定的困難資料，`regression` 使用回歸資料。`--method` 可選 `reach`（預設）或 `scheme5`；`--data` 指定 hard 資料目錄或 regression 的 HDF5 glob；`--jobs` 指定進程數；`--out` 指定輸出目錄；`--tag NAME` 在摘要與 NPZ 目錄名稱後加入標籤。

`--hz` 預設 200：位置線性插值、旋轉球面插值至固定時間網格，每點執行一步。設為 0 使用原始時間，每幀一步。

任一手的位置誤差超過 1 mm 或旋轉誤差超過 0.5°，該幀計為失敗。位置誤差、失敗幀與關節餘量用同一模型及限制衡量；加速度超限比例分別以升降、pitch、yaw 與手臂硬體加速度計算，相對容差為 1e-6。摘要存為 `{mode}_{method}_summary.json`，每集 NPZ 存於 `{mode}_{method}/`，包含時間、關節、速度、誤差、肩腕距離及可操作度。`compare` 印出輸出目錄中已有摘要的比較。
