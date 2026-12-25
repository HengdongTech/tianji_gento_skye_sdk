# 雙手全身運動控制

這裡有兩種方法：WBC-QP，以及方案五加手臂長度限制。兩者每一步只用目前和過去的目標求解。到目前為止只用錄製資料離線測試，尚未在機器人上測試。

| 檔案 | 用途 |
|---|---|
| `robot.py` | 共用機器人模型、運動學與評分限制 |
| `target_filter.py` | 雙手目標的因果輸入濾波 |
| `solver.py` | WBC-QP 求解 |
| `make_collision.py`、`urdf/collision_hulls.npz` | 產生及儲存各部件凸包 |
| `collision.py` | 自碰撞距離與梯度 |
| `scheme5_reach.py` | 方案五及手臂長度限制 |
| `make_urdf.py` | 產生求解與評分用的 URDF |
| `run.py` | 執行資料、評分及比較 |
| `realtime.py`、`run_robot.py` | 即時控制器與真機執行程式，操作方式見 `ROBOT.md` |
| `test_robot.py`、`test_solver.py`、`test_scheme5.py`、`test_target_filter.py`、`test_collision.py`、`test_realtime.py` | 測試模型、控制器及濾波器 |

## 共用部分

輸入是雙手 TCP 的位置與旋轉目標，以及第一幀的關節位置。每一步輸出 17 個關節速度並更新關節位置。順序為升降、pitch、yaw、左手 J1～J7、右手 J1～J7。升降以 m、m/s 表示；其他關節以 rad、rad/s 表示。頭部固定為零。

SDK 的位置以 mm 表示。轉成模型座標時，位置為 `p / 1000 + [0.18048, 0, 0.36213]`，旋轉不變。方案五呼叫 SDK 前會反向轉換。

| URDF | 內容與用途 |
|---|---|
| 原始 `Gento_Skye_v1_mj_sdk.urdf` | 位於 repo 根目錄，來自合作者的 commit `ac90932`。由 `sim/apex_urdf.py` 從 Apex 模型產生：加入 SDK INI 的關節限位與速度、設定 mesh 路徑，並在法蘭外 7 mm 加入 `TCP_Link_L/R`。這裡不修改原檔。 |
| 修改後 `wbc_alg/urdf/Gento_Skye_wbc.urdf` | 只移除 `<visual>` 和 `<collision>`；關節、尺寸、限制與慣性不變。WBC-QP 與評分都載入此檔。 |

Apex 來源模型 `sim/apex/Gento_Skye_v1_mj.urdf` 不在此 repo。方案五求解時不使用 URDF，而是使用 SDK 與手臂 INI。根目錄 URDF 更新後，重新產生並測試：

```bash
.venv/bin/python wbc_alg/make_urdf.py
.venv/bin/python wbc_alg/test_robot.py
```

## 輸入濾波（`target_filter.py`）

濾波器在控制器之前處理雙手目標，是輸入訊號處理而非 WBC 的一部分。它只使用目前及過去的目標，從第一個目標靜止開始。令 $`w=2\pi f_c`$、$`\zeta=1/\sqrt2`$，每個時間步依序更新：

```math
v\mathrel{+}=dt\,[w^2(p_t-p)-2\zeta wv],\quad p\mathrel{+}=dt\,v,
```
```math
\omega\mathrel{+}=dt\,[w^2\mathrm{rotvec}(R_tR^T)-2\zeta w\omega],\quad R\leftarrow\exp(dt\,\omega)R.
```

預設截止頻率為 10 Hz；`--filter 0` 關閉濾波。以下為連續系統對恆速輸入的理論延遲 $`2\zeta/w`$：

| 截止頻率 | 理論延遲 |
|---|---:|
| 5 Hz | 45 ms |
| 7 Hz | 32 ms |
| 10 Hz | 22.5 ms |

`wbc` 誤差比較手部與濾波後目標，失敗幀由此判定；`total` 比較手部與原始目標，包含濾波引入的偏差，因此兩者都需要。摘要也記錄使位置誤差 p99 最小的整數樣本延遲（0～20 個樣本）及對齊後 p99；非等間隔資料以對齊時間差的中位數換算毫秒。NPZ 的 `errors` 和 `errors_total` 分別保存兩種誤差。

## 方法一：WBC-QP（`solver.py`）

第一層先讓雙手追蹤目標。第二層只在不改變第一層任務速度的方向，調整姿態並平滑速度。兩層都考慮關節限制。

令 $`q`$ 是 17 個關節位置，$`\dot q`$ 是要求的速度，$`\dot q_{prev}`$ 是上一步速度。$`J`$ 是雙手 TCP 的雅可比，$`v`$ 是目標前饋速度與姿態誤差回授之和。位置與旋轉列分別乘 `pos_scale` 和 `rot_scale`；以下用 $`A`$、$`v_s`$ 表示縮放後的雅可比和速度。

第一層求 $`\dot q_1`$：

```math
\min_{\dot q}\; \tfrac12\|A\dot q-v_s\|^2+\tfrac{\epsilon}{2}\|\dot q\|^2+\tfrac{w_1}{2}\|\dot q-\dot q_{prev}\|^2.
```

第一項追蹤雙手，第二項是正則化，第三項減少速度變化。回授增益為 `kp`，實際增益不超過 $`1/dt`$。

第二層令 $`\dot q=\dot q_1+Nz`$，其中 $`N`$ 是 $`A`$ 的零空間，求：

```math
\min_z\; \tfrac12\|\dot q-v_{pref}\|_D^2+\tfrac{w_2}{2}\|\dot q-\dot q_{prev}\|_D^2-g^T\dot q,\qquad
v_{pref}=k_{pref}(1-s_{max})(q_{pref}-q).
```

$`D`$ 是關節權重。$`q_{pref}`$ 是該軌跡第一幀的關節位置，軀幹先裁到允許範圍，之後固定。$`g`$ 是可操作度梯度；只計算各手臂自身的雅可比，低可操作度時才推動手臂。第二項平滑速度；另外以加速度盒約束限制速度變化。第一層平滑權重較小，主要平滑放在第二層。

$`s_{max}`$ 是雙手臂的最大低可操作度權重。手臂接近伸直時，姿態偏好拉力會減弱。碰撞迴避作用時，或目標接近靜止且手已到位（或手臂已伸直、構不到）時，加速度在 0.1 秒內逐漸增加；一般追蹤不受影響。煞車不會因此變慢。

| 限制 | 值與來源 |
|---|---|
| 手臂位置 | J1/3/5 ±170°、J2 ±98°、J4 −145°～60°、J6 ±60°、J7 ±90°；各端縮 1.5°。來源是 SDK 手臂 INI 與 URDF。 |
| 自碰撞 | 身體 20 mm、雙手 5 mm 的安全距離；詳見下方。 |
| 手腕耦合 | $`1.025\lvert J6\rvert+\lvert J7\rvert\le109°`$；原限制 110.5°，縮 1.5°。 |
| 升降 | 0.430～0.665 m，來自方案五。 |
| pitch、yaw | −60°～0°、±28°；由方案五的 −50°、±24° 放寬；URDF 為 −90°、±30°。 |
| 速度 | 手臂 144°/s；升降 0.25 m/s；pitch 75°/s；yaw 55°/s。 |
| 加速度 | 手臂 J1–J7 為 450、450、900、900、900、900、900°/s²；升降 1.5 m/s²；pitch、yaw 各 400°/s²。來源：SDK 手臂與軀幹 INI 的 AccMax。 |
| 位置與手腕 CBF | $`\gamma=20/s`$，要求 $`\gamma dt\le1`$。 |

距離邊界 $`h`$、最大減速度 $`a`$ 時，朝邊界的速度上限在 $`h\le a/\gamma^2`$ 為 $`\gamma h`$，更遠時為 $`\sqrt{2a(h-a/(2\gamma^2))}`$，再與速度上限取較小值；$`h\le0`$ 時 $`\gamma h`$ 會拉回範圍。公式使用 $`a=\mathrm{brake\_scale}\,(0.9)`$ 乘以硬體加速度限制，因為離散的 5 ms 步進比連續公式最多需要多 5% 的減速度。手腕耦合列也使用此公式，$`a=0.9\times900°/s²`$。加速度限制開啟時，兩式在接點的值與斜率相同，並為煞車保留距離。`acc_scale` 同時縮放關節及手腕的加速度，設為 0 停用並恢復原本的線性位置界限。

若某關節的加速度區間與位置／速度區間不相交，取後者中最接近上一步速度的值，並記入 `acc_relaxed`。停用碰撞時若 QP 無解會移除加速度盒重試；啟用碰撞時則保留加速度盒並使用下述煞車後備。每隻手的位置與旋轉回授分別限制在 $`\min(k_p\|e\|,\sqrt{2a_{fb}\|e\|})`$，預設線性 $`a_{fb}=2`$ m/s²、旋轉 $`a_{fb}=6`$ rad/s²。

每步最多求解兩次（`passes=2`）。第一次用目前姿態的雅可比；第二次用預測姿態的雅可比修正線性化誤差，保留實際回授所要求的剩餘誤差。修正誤差小於 `pass_tol` 時可提早結束。

主要參數來自 `Params`：

### 自碰撞

執行 `make_collision.py` 從根目錄 URDF 的網格建立各部件的凸包，儲存為 body 座標下的 float32 頂點；執行時不讀 STL。

| 部件 | 幾何 |
|---|---|
| 底座 | base_link 拆為 chassis、column、mast 凸包 |
| 軀幹及頭部 | carriage、torso2/3、head1/2 各自凸包 |
| 左右手臂 | Base 與 Link1～7 各自凸包 |
| 夾爪 | Link7 座標下的支架與攝影機、掌部及手指盒；手指盒涵蓋所有開口 |

夾爪尺寸量自 main 分支舊模型「Gento Skye urdf(gripper)」，仍須確認。固定配對分為手臂與身體、同一手臂、左右手臂、軀幹與立柱，以及雙手與雙手。雙手類包含 Link6/7 與夾爪；其他配對歸為身體。使用包圍球篩選，再求凸包帶符號距離及最近點雅可比。

每一步都確認還煞得住：預設關閉自碰撞，以 `--collision` 啟用。查詢 150 mm 內配對，距離 $`d`$、梯度 $`g`$、安全距離 $`d_{safe}`$，令 $`h=d-d_{safe}`$，前一步速度為 $`p`$，各關節煞車加速度 $`a=\mathrm{brake\_scale}\,\mathrm{acc}`$。$`h>0`$ 時有兩列：

```math
-g^T\dot q\le\gamma h,\qquad
-[g\odot(dt+|p|/a)]^T\dot q\le h-g^T(p\odot|p|/(2a)).
```

第二列是下一步加完整煞車位移的線性化。$`h\le0`$ 時只使用推出列，右側為 $`\max(\mathrm{col\_push}\,h,-\mathrm{col\_push\_speed})`$；`acc_scale=0` 時只使用接近列。若無解，將推出列提高至零，並移除右側為負的停止列後重試；仍無解時各關節以自己的煞車加速度減速，不擴大加速度盒。

接受 QP 結果前，先模擬「走這一步、再全力煞停」會實際執行的每一格 5 ms 姿態，並檢查所有配對，不論目前相距多遠。每段關節位移不超過 2°、升降不超過 7 mm；任何配對在一段的兩端只比底線多出不到 50 mm 時，這段的每一格都檢查。每個姿態不得低於身體 10 mm、雙手 3 mm，或目前距離（取較小者）。同一條煞車路徑也必須留在關節限位與手腕耦合限制內；手腕另以停止距離約束提早減速。不通過則執行前一步已確認的煞車，計入 `col_stop`。此模型不涵蓋環境與手持物體。

這採用 viability／煞車安全的想法，參見關節限制的 Del Prete, RA-L 2018，doi [10.1109/LRA.2017.2738321](https://doi.org/10.1109/LRA.2017.2738321)，以及碰撞迴避 QP IK 的 Zhang & Kikuuwe, J. Intell. Robot. Syst. 2026，doi [10.1007/s10846-025-02335-z](https://doi.org/10.1007/s10846-025-02335-z)。此處是較簡單的取樣版本，沒有形式證明。

| 名稱 | 預設值 | 意義 |
|---|---:|---|
| `collision`, `d_act`, `d_safe`, `d_safe_hand` | false, 0.150, 0.020, 0.005 | 啟用、作用距離及身體／雙手安全距離（m） |
| `d_stop`, `d_stop_hand`, `brake_scale` | 0.010, 0.003, 0.9 | 最終停止距離（m）與煞車加速度縮放 |
| `kp`, `gamma` | 40, 20 | 姿態回授與限制增益（1/s） |
| `pos_scale`, `rot_scale` | 10, 1 | 位置與旋轉任務列的縮放 |
| `passes`, `pass_tol` | 2, 1e-6 | 每步最多求解次數、提早結束誤差（m 或 rad） |
| `eps`, `w1`, `w2` | 1e-6, 0.01, 1 | 第一層正則化、兩層平滑權重 |
| `w1_far`, `v_fb_lin`, `v_fb_rot` | 10, 0.3, 1 | 手被擋住或搆不到時的第一層平滑權重、追趕目標的最大速度（m/s、rad/s） |
| `k_pref`, `k_m` | 2, 1 | 姿態偏好增益（1/s）、可操作度增益 |
| `m_ref`, `m_low`, `m_high` | 0.04, 0.015, 0.030 | 可操作度梯度正規化及作用範圍 |
| `svd_tol`, `relax`, `det_guard` | 1e-6, 1e-7, 1e-16 | 零空間相對截斷、第二層限制鬆弛、梯度行列式下限 |
| `lift_weight`, `torso_weight`, `arm_weight` | 12, 1, 0.1 | 升降、pitch/yaw、手臂的姿態權重 |
| `brake_scale` | 0.9 | 煞車規劃使用的硬體加速度限制比例 |
| `acc_scale`, `a_fb_lin`, `a_fb_rot` | 1, 2, 6 | 加速度縮放、位置與旋轉回授煞車上限 |
| `ramp_time`, `guard_hold` | 0.1, 0.2 | 加速度漸增時間、碰撞迴避後的淡出時間（s）；`ramp_time` 為 0 時停用 |
| `still_lin`, `still_rot` | 0.01, 0.05 | 目標接近靜止的線速度與角速度（m/s、rad/s） |
| `arm_acc_deg`, `lift_acc`, `pitch_acc_deg`, `yaw_acc_deg` | (450, 450, 900, 900, 900, 900, 900), 1.5, 400, 400 | 上表加速度限制 |
| `arm_speed_deg`, `lift_speed`, `pitch_speed_deg`, `yaw_speed_deg` | 144, 0.25, 75, 55 | 上表速度限制 |
| `arm_margin_deg`, `wrist_limit_deg`, `wrist_margin_deg`, `wrist_ratio` | 1.5, 110.5, 1.5, 1.025 | 手臂邊界及手腕耦合限制 |
| `lift_min/max`, `pitch_min/max_deg`, `yaw_min/max_deg` | 0.430/0.665, −60/0, −28/28 | 軀幹位置限制 |
| `arm_min_deg`, `arm_max_deg` | (−170, −98, −170, −145, −170, −60, −90), (170, 98, 170, 60, 170, 60, 90) | 手臂原始位置上下限 |

執行 WBC-QP：

```bash
.venv/bin/python wbc_alg/run.py hard --method wbc-qp
.venv/bin/python wbc_alg/run.py regression --method wbc-qp
```

尚未實作動力學或硬體控制。

## 方法二：方案五＋手臂長度限制（`scheme5_reach.py`）

方案五是合作者的方法，本身沒有修改。這裡在外層加入軀幹投影，讓雙手目標盡量保持在手臂可達距離內，再由方案五追蹤雙臂。

每一步：

1. 用 SDK 從目前軀幹和雙手目標求軀幹；失敗時沿用目前軀幹。
2. 將結果裁到軀幹範圍，並以 0.3 低通得到期望軀幹。
3. 加入手臂長度限制做投影，並限制軀幹單步變化。
4. 在投影後的軀幹下追蹤雙臂。若失敗，用前一個軀幹重試；仍失敗則保持全部關節。

投影的目標與限制為：

```math
\min_b\;\|S^{-1}(b-\hat b)\|^2,\qquad D_L(b),D_R(b)\le 570\ \mathrm{mm}.
```

$`b`$ 是軀幹位置，$`\hat b`$ 是低通後的期望，$`S=\mathrm{diag}(10,2,2)`$ 是軀幹尺度；$`D_L,D_R`$ 是左右手由目標推算的肩腕距離。投影也受軀幹範圍和單步限制約束。距離限制允許鬆弛，但有很重的懲罰，並以局部線性化迭代求解。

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
.venv/bin/python wbc_alg/test_collision.py
.venv/bin/python wbc_alg/test_solver.py
.venv/bin/python wbc_alg/test_scheme5.py
.venv/bin/python wbc_alg/test_target_filter.py
.venv/bin/python wbc_alg/run.py hard --jobs 7
.venv/bin/python wbc_alg/run.py stress --collision
.venv/bin/python wbc_alg/run.py random --collision
.venv/bin/python wbc_alg/run.py compare --out wbc_alg/out
```

`stress` 使用六個合成碰撞目標，2 秒到目標、停留 1 秒、2 秒返回；輸出目標與返回誤差。`random` 使用 seed 0 的 40 集，每手依序前往四個隨機位置與旋轉目標，再返回。`--collision` 啟用 WBC-QP 自碰撞限制，預設關閉。各方法均在計時外計算兩類最小距離，NPZ 的 `clearance` 儲存每幀距離（m）；摘要記錄最小距離、低於門檻的步數及碰撞限制啟用／停止次數。

`hard` 使用指定的困難資料，`regression` 使用回歸資料。`--method` 可選 `wbc-qp`（預設）、`reach`、`scheme5`。`--data` 指定 hard 資料目錄或 regression 的 HDF5 glob；`--jobs` 指定進程數；`--out` 指定輸出目錄；`--tag NAME` 在摘要與 NPZ 目錄名稱後加入標籤，方便並列比較。`--set kp=40` 等可覆寫 WBC-QP 的數值參數；`--no-pref`、`--no-manip`、`--no-smooth` 分別停用姿態偏好、可操作度項與平滑項。

`--hz` 預設 200：位置線性插值、旋轉球面插值至固定時間網格，每點執行一步。設為 0 使用原始時間；WBC-QP 保留子步，方案五每幀一步。

任一手的位置誤差超過 1 mm 或旋轉誤差超過 0.5°，該幀計為失敗。位置誤差、失敗幀與關節餘量用同一機器人模型及限制衡量；加速度超限比例分別以升降、pitch、yaw 與手臂硬體加速度計算，相對容差為 1e-6。摘要存為 `{mode}_{method}_summary.json`，每集 NPZ 存於 `{mode}_{method}/`，包含時間、關節、速度、誤差、肩腕距離及可操作度。`compare` 印出輸出目錄中已有摘要的比較。
