# Architecture Fixes and Decisions (`robot-infra` / `robot-skill` / `robot-curobo`)

本文件記錄 Rootless Podman 環境下整合 **Isaac Sim 6.2**、**ROS 2 Jazzy + MoveIt 2** 與 **cuRobo v2** 實作過程中所遇到的架構限制、安全與權限分析、關鍵修正方案以及實測驗證數據。

---

## 1. Isaac Sim 6.2 RTX 無頭渲染與唯讀 PVC（`:ro`）及多租戶 `ROX` PVC 安全性分析

### 1.1 問題背景
- 在多租戶 Kubernetes / Rootless Podman 環境中，大型共享資產（如 Isaac Sim 6.2 基礎映像與資產 PVC）通常以 **`ReadOnlyMany` (`ROX`)** 或 **`:ro` bind-mount** 掛載給各使用者容器，以防止單一使用者污染共用資產或引發跨租戶寫入風險。
- 然而 Isaac Sim 6.2 RTX 無頭渲染啟動時，預設會嘗試在映像/套件目錄下寫入 shader cache、OV cache 或暫存設定，若直接掛載 `:ro` 會導致啟動失敗。
- 此外，舊版 `robot_skill` / `isaac_ros` 腳本曾出現硬編碼 `/home/<user>` 路徑，導致在不同使用者或容器掛載路徑下無法可攜執行。

### 1.2 安全性分析與 `--portable-root` 修正
- **為何必須維持 `:ro` / `ROX`**：
  - 唯讀掛載確保共用的 Isaac Sim 資產與基礎環境不可被任意容器修改，避免供應鏈污染與跨租戶資料外洩。
  - 所有可寫入的 cache（如 Warp cache、cuRobo cache、ROS logs、`/tmp/curobo_e2e`）必須導向容器內部的可寫層或使用者專屬的暫存目錄（如 `$HOME/.cache` 或 `/tmp`）。
- **`--portable-root` 與零硬編碼路徑規範**：
  - 所有驗證工具與腳本（包含 `validate_isaac_ros.py`、`validate_curobo_skill.py`、`curobo_ros2_demo.py`）禁止硬編碼 `/home/<user>` 路徑，一律使用 `/workspace/...`、`Path.home()` 或 `--portable-root` 參數解析工作區。

---

## 2. 單一 UID（Single-UID）Rootless Podman 限制與 5 層修正方案

### 2.1 問題背景
- 在無 `newuidmap` / 受限 `/etc/subuid` 的 Single-UID Rootless Podman 環境中，容器內只有單一 UID 映射（host UID -> container root UID 0）。
- 這會導致 `apt-get` 嘗試切換至 `_apt` 使用者失敗、`podman build` 預設網路隔離無法解析外部套件庫，以及共享目錄權限對齊問題。

### 2.2 5 層修正方案
1. **APT Sandbox 停用**：在 `docker/Dockerfile.curobo` 加入 `APT::Sandbox::User "root";` 至 `/etc/apt/apt.conf.d/99sandbox`，避免 `apt-get` 切換 `_apt` UID 失敗。
2. **`mig-podman build` 自動 `--network=host`**：在 `robot-infra/scripts/mig-podman` 中，當執行 `build` 子命令時自動注入 `--network=host`（無需手動傳入），解決 Rootless Podman build 期間 slirp4netns/pasta 網路解析問題。
3. **PyTorch CUDA 記憶體配置更新**：將已棄用的 `PYTORCH_CUDA_ALLOC_CONF` 全面替換為 `PYTORCH_ALLOC_CONF=expandable_segments:True`，消除 PyTorch 啟動警告。
4. **使用者層級可寫 Cache 目錄**：將 `WARP_CACHE_DIR=/root/.cache/warp` 與 `CUROBO_CACHE_DIR=/root/.cache/curobo` 設於容器內可寫路徑，避免寫入唯讀掛載。
5. **共享工作區掛載與清理**：透過 `/workspace/robot-curobo` 掛載程式碼，並於 build 後執行 `podman image prune -f` 清理 dangling images。

---

## 3. MoveIt 2 Jazzy 缺口與雙層解耦架構

### 3.1 `isaac_ros_cumotion` 缺口分析
- 目前 `isaac_ros_cumotion` 尚未提供完整的 ROS 2 Jazzy 官方二進位套件與 cuRobo v2 原生支援，若強行將 cuRobo v2 塞入 `robot-infra` 的 MoveIt 2 Jazzy 容器，會造成 Python / CUDA / PyTorch 相依衝突。

### 3.2 Outer ↔ Inner 雙層解耦架構（FastDDS `127.0.0.1` UDPv4-only）
```text
+-------------------------------------------------------------------+
| Host (--network=host, FastDDS 127.0.0.1 UDPv4-only)               |
|                                                                   |
|  +-----------------------------+   +---------------------------+  |
|  | Outer: robot-infra          |   | Inner: robot-curobo       |  |
|  | (ROS 2 Jazzy + MoveIt 2 +   |   | (cuRobo v2 + PyTorch CUDA |  |
|  |  Isaac Sim 6.2 Bridge)      |   |  + curobo_planner_server) |  |
|  +--------------+--------------+   +-------------+-------------+  |
|                 |                                |                |
|                 |  /curobo/plan_request (JSON)   |                |
|                 +------------------------------->|                |
|                 |                                | GPU Plan       |
|                 |  /curobo/plan_response (JSON)  | (no re-warmup) |
|                 |<-------------------------------+                |
|                 |  /curobo/joint_trajectory      |                |
|                 |<-------------------------------+                |
+-------------------------------------------------------------------+
```

- **取捨（Trade-offs）**：
  - 優點：完全隔離 cuRobo v2 / PyTorch CUDA 與 ROS 2 Jazzy / MoveIt 2 的系統套件；`curobo_planner_server.py` 只需在啟動時 warmup 一次 `MotionPlanner`，後續每次規劃查詢皆可在毫秒級完成。
  - 限制：需透過 `--network=host` 與 FastDDS `127.0.0.1` UDPv4-only 設定（`FASTRTPS_DEFAULT_PROFILES_FILE`）確保雙容器間 DDS 通訊穩定，避免多網卡 multicast 探測失敗。

---

## 4. 三倉庫分層修正對照表

| 倉庫 | 職責層級 | 關鍵修正項目 |
| :--- | :--- | :--- |
| **`robot-infra`** | 基礎設施與雙容器執行環境 | `mig-podman build` 自動注入 `--network=host`；FastDDS `127.0.0.1` UDPv4 profile；Outer MoveIt 2 / Isaac Sim 6.2 橋接 |
| **`robot-skill`** | 技能規範與嚴格驗證閘門 | `validate_isaac_ros.py --strict`、`validate_curobo_skill.py --strict`；零硬編碼 `/home/<user>` 檢查；skill 文件與參考同步 |
| **`robot-curobo`** | cuRobo v2 容器與運動規劃 | `PYTORCH_ALLOC_CONF` 替換；`curobo_ros2_demo.py` 軌跡裁切（`get_interpolated_plan()` / `dt`）與真實 GPU `--probe-advanced`；`curobo_planner_server.py` 持久化服務 |

---

## 5. 實測數據與驗證後仍需改進項目

### 5.1 實測數據（2026-12-16 Live GPU 驗證結果）
- **`mig-podman build` 自動 `--network=host` 與零警告**：`mig-podman build -t localhost/robot-curobo:v2-jazzy ...` 自動偵測 `/dev/net/tun` 缺失並注入 `--network=host`（略過 `pasta`），且 `PYTORCH_ALLOC_CONF=expandable_segments:True` 零棄用警告（PyTorch `2.9.1+cu128`）。
- **`ffmpeg` 原生 H.264 MP4 轉檔**：`robot-infra` 內建 `ffmpeg 6.1.1` 成功產出 `doc/assets/e2e-curobo/e2e_curobo_arm.mp4`（`yuv420p`, `libx264`）。
- **軌跡裁切與進階模組探測（`curobo_ros2_demo.py --mode plan-only --probe-advanced`）**：
  - 裁切後真實航點：`Target1_Red` `34` pts（`7.13 ms`）、`Target2_Green` `37` pts（`182.48 ms`）、`Target3_Blue` `21` pts（`6.74 ms`）。
  - 進階模組：`TrajectoryTimeOpt` / `TrajectoryTimeOptCfg` 可用（`available: true`）；`ModelPredictiveControl` 需先呼叫 `mpc.setup()`；`MapperCfg` 需傳入 `extent_meters_xyz`。
- **常駐規劃服務（`curobo_planner_server.py --self-test`）**：單次 warmup `21,885.35 ms` 後，連續 3 次 ROS 2 主題查詢零重啟延遲：`q1_Target1_Red` `8.57 ms`（`34` pts）、`q2_Target2_Green` `187.2 ms`（`37` pts）、`q3_Target3_Blue` `7.32 ms`（`21` pts）。
- **嚴格閘門**：`robot-infra` `verify-helm-scope.sh`（13/13 PASS）、`robot-skill`（49/49 unittest PASS，`validate_isaac_ros.py --strict` 0 errors/0 warnings）、`robot-curobo`（7/7 unittest PASS，`validate_curobo_skill.py --strict` & `validate_isaac_ros.py --strict` 0 errors/0 warnings）。

### 5.2 目前狀態與接下來改進項目
1. **動態場景障礙物熱更新**：目前以靜態 SSOT `CentralPillar` 為主，下一步將 `curobo.perception.Mapper`（傳入 `extent_meters_xyz`）接入 Isaac Sim RTX 深度相機，實現即時 GPU ESDF 避障。
2. **ROS 2 型別化介面**：`curobo_planner_server.py` 目前使用 `std_msgs/String` JSON 傳輸，下一步可升級為自訂 ROS 2 Action / Service 以支援搶佔與取消。
3. **氣隙預熱映像**：將已編譯的 Warp 1.20.1 PTX 快取直接打包進 `localhost/robot-curobo:v2-jazzy` 或獨立 OCI tarball，進一步壓低冷啟動時間。

---

## 6. `robot-infra` v2.1.0 架構同步修正

1. **Multi-Arch `mig-podman` 與 `entrypoint_curobo.sh`**：`mig-podman` 自動偵測 multi-arch `LIB_DIR` 與 `XAUTHORITY`；`docker/entrypoint_curobo.sh` 亦同步改為透過 `dpkg-architecture -qDEB_HOST_MULTIARCH`（fallback `uname -m`）動態設定 `TRITON_LIBCUDA_PATH` 與 `LD_LIBRARY_PATH`，不再硬編碼 `x86_64-linux-gnu`。
2. **Isaac Sim 6.2 可寫路徑覆寫**：支援 `ISAAC_CACHE_ROOT`、`ISAAC_KIT_PORTABLE_ROOT` 與 `ISAAC_XDG_ROOT` 環境變數覆寫，確保唯讀 `:ro` PVC 下可獨立導向可寫快取。
3. **FastDDS SHM 與 Podman 邊界規範**：`ROS_FASTDDS_PROFILE=shm` 僅適用於 **outer 同 Pod** ROS 2 節點間的高頻傳輸；**outer ↔ inner `mig-podman` 跨容器通訊必須維持 `/etc/ros/fastdds-localhost.xml`（`127.0.0.1` UDPv4-only，停用 SHM）**。
4. **`mountTun: false` 下的 `docker compose` 網路**：在預設 `mountTun: false`（無 `/dev/net/tun`）環境中，rootless `docker compose` 應使用 `network_mode: host`；僅在明確需要 bridge 網路時才將 `mountTun` 設為 `true`。
