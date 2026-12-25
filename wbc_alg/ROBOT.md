# 真機操作

`run_robot.py` 播放錄製的 episode，以 200 Hz 傳送關節命令。目前只在 PC 上計算過，也只用假機器人測試過；尚未在真機或 Orin 上執行。先完成 Orin 空跑及夾爪測量，通過後才能進入真機步驟。程式不知道桌面、物件或手持物的存在。操作時須有人握住緊急停止按鈕。

## 功能與第一次上機的設定

| 功能 | 怎麼開關 | 第一次上機 | 說明 |
|---|---|---|---|
| 加速度限制 | 預設開；`run_robot.py` 沒有開關 | 開 | 手臂 J1～J7 為 450、450、900、900、900、900、900 deg/s²；升降 1.5 m/s²；pitch、yaw 各 400 deg/s²。來自 SDK INI。 |
| 10 Hz 輸入濾波 | `run_robot.py` 固定開啟；`realtime.py` 的 Controller 使用 `cutoff=10.0` | 開 | 平滑雙手目標，雙手約延遲 23 ms。七條困難軌跡的離線測試中，不使用時 61,789 步有 205 步未到目標；使用時為 0 步。 |
| 防抖 | 預設開；沒有開關 | 開 | `ramp_time` 為 0.1 s。只在碰撞迴避作用或雙手靜止時逐漸增加加速度，煞車不會變慢。手臂接近伸直時，姿態拉力會減弱。 |
| 自碰撞 `--collision` | 預設關；加 `--collision` 開啟 | 關 | 身體保持 20 mm，底線 10 mm；雙手保持 5 mm，底線 3 mm。關閉時沒有自碰撞保護。確認夾爪尺寸並測量 Orin 時間前保持關閉。PC 上開啟時最慢一步為 4.95 ms，可用時間為 5 ms；平均約 2～2.8 ms。關閉時平均約 1.5 ms。 |
| 速度 `--speed` | 預設 0.5 | 0.5 | 設定播放速度。 |
| 頭與夾爪 | 保持啟動時的值 | 保持 | 不控制頭與夾爪。 |

## 準備

1. 將 `wbc_alg/` 整個目錄（包含 `urdf/`）、`scripts/tcp_ik/` 中的 `replay_wholebody_ik_v6.py`、`replay_collected_hdf5.py` 及其依賴一起複製到機器人電腦，維持原有相對位置。準備 HDF5 episode。
2. 在機器人電腦的 Python 環境安裝 `mujoco`、`daqp`、`numpy`、`scipy`、`h5py`；aarch64 尚未測試。以下環境指令和第 3 步的服務指令來自 `docs/Gento真机全身实时逆解测试指令_20261221.md`：

```bash
ssh nvidia@6.6.7.100
source /etc/apex/apex_ros_env.sh
PY=~/Projects/openpi_tj_data_collector/Collector/collect_env/bin/python
export PYTHONPATH=~/tcp_ik_replay:$PYTHONPATH
cd ~/tcp_ik_replay
EP=episode_MoveFlipOneNewHome_ep71_recorded.hdf5
```

將 `EP` 設為選用的 episode。

## 上機步驟

前一步沒通過就不要做下一步。

1. **Orin 空跑。** 不加 `--execute`，機器人不動。先執行測試，再分別在不開及開啟自碰撞的情況下空跑：

   ```bash
   $PY wbc_alg/test_realtime.py
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5 --collision
   ```

   通過條件是 missed ticks 為 0，最大單步時間小於 5 ms。若只有 `--collision` 空跑未通過，後續不加 `--collision`，並跳過第 5 步。

2. **量夾爪。** 記錄型號、外部尺寸、從法蘭面到指尖的長度，以及夾爪數值的單位。目前模型使用機器人 TCP 到指尖 169 mm；TCP 在法蘭外 7 mm。

3. **真機，關閉自碰撞。** 使用雙手保持距離的 `MoveParcelNew_20261027_2100` 的 `raw_episode_000071`。離線測試中，開關自碰撞的結果相同。不要從 `FlipMoveLeft_20261029_1520` 的 `raw_episode_000005` 開始，該軌跡的雙手會接觸。先將機器人移回 episode 的起始姿態，確認資料和機器人的姿態相符。接著讓機器人進入可動狀態（空跑不需要）：

   ```bash
   ros2 service call /tj/control/clear_fault std_srvs/srv/Trigger "{}"
   ros2 service call /tj/control/set_ready std_srvs/srv/Trigger "{}"
   ros2 service call /tj/control/set_mode marvin_msgs/srv/Int "{data: 3}"
   ```

   依序執行半速 5 秒、半速整段、全速整段。每次使用新的日誌檔，並在提示時輸入 `MOVE`：

   ```bash
   $PY wbc_alg/run_robot.py "$EP" --execute --log half5.npz --speed 0.5 --seconds 5
   $PY wbc_alg/run_robot.py "$EP" --execute --log half_all.npz --speed 0.5
   $PY wbc_alg/run_robot.py "$EP" --execute --log full_all.npz --speed 1.0
   ```

4. **測停止。** 半速執行時按一次 Ctrl+C，確認平順停止。

5. **真機，開啟自碰撞。** 只有第 1、2 步都通過才執行。先用相同 episode 加 `--collision` 半速執行，再選一條雙手緩慢靠近的 episode 半速執行。觀察是否提早停止、抖動或有異音。每次使用新的日誌檔。

## 停止行為

Ctrl+C、SIGTERM、目標逾時、電腦卡頓超過 20 ms 或求解器異常會規劃減速至停止，再切回輸入 0。回授缺失或過期、追蹤誤差過大、傳送失敗，或再次按 Ctrl+C，會立即停止傳送並嘗試切回輸入 0。這些功能不能取代緊急停止按鈕。

## 帶回的資料

另開終端錄製資料：

```bash
source /etc/apex/apex_ros_env.sh
ros2 bag record -o ~/tcp_ik_replay/bag_wbc \
  /tj/joint_states /tj/control/user/joint_cmd_A \
  /tj/control/user/joint_cmd_B /tj/control/user/joint_cmd_body
```

帶回每次執行的 `--log` 檔、rosbag、影片，以及振動、異音和意外停止的紀錄，包含時間和原因。

## 目前不支援

資料收集或策略推論的即時雙手輸入尚未實作，目前只能播放錄製的 episode。保留的介面是提供 `first`、`poll(now)` 和 `done` 的來源物件。目標使用模型座標；座標轉換見 `wbc_alg/README.md`。
