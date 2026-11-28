# panda_fzi_motion — Panda実機 / FZI Cartesian Motion Controller

## このZIPの位置づけ

過去のPanda実機試験で使った `panda_fzi_motion` を、閲覧可能な**実ファイル本文**から再構成したROS1 catkinパッケージです。
2026-11-03頃の実機試験記録を参考にしています。現環境に実機は接続されていないため、**この再構成ZIP自体の実機動作検証は未実施**です。

- `launch/panda_fzi_motion.launch` — 保存済みの元launch本文を復元。
- `config/panda_cartesian_motion.yaml` — 保存済み元設定を復元。**デフォルトで読み込まれるのはこれだけ**です。
- `rviz/panda_fzi_motion.rviz` — 保存済みRViz設定本文を復元。
- `archive/panda_controllers_variant_a.yaml` — 過去の `panda_controllers(1).yaml` を保存（比較用）。
- `archive/panda_controllers_variant_b.yaml` — 過去の `panda_controllers.yaml` を保存（比較用、ゲインが大きいため安易に使わない）。
- `package.xml`, `CMakeLists.txt`, `README.md`, `PROVENANCE.md` — 今回作成したパッケージ管理・説明用ファイル。

FZI本体（`cartesian_motion_controller` / `cartesian_controller_handles`）や `franka_ros` のソースはZIPに含めません。事前に同じROS1ワークスペース等で使用可能にしてください。**ROS2版のFZIリポジトリを混ぜない**でください。

## 想定環境

- Ubuntu + ROS1 Noetic / catkin
- `franka_ros` 0.8.x系の既存実機環境、ROS制御用ネットワーク
- FZI `cartesian_controllers` **ROS1版**（`position_controllers/CartesianMotionController`, `cartesian_controllers/MotionControlHandle`）
- 実機 `robot_ip=172.16.0.2`、`arm_id=panda`、`panda_joint1..7`、`panda_link0`から`panda_link8`
- 例: `~/watanabe_ws/src`

## 配置とビルド

```bash
cd ~/watanabe_ws/src
unzip ~/Downloads/panda_fzi_motion_recovered_20261123.zip
cd ~/watanabe_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
rospack find panda_fzi_motion
```

`src/panda_fzi_motion` ができる構成です。すでに `panda_fzi_motion` が存在する場合は上書き前に退避してください。

## 起動（実機）

実機周辺の人・物を確認し、緊急停止手段、フランカ側安全設定、関節限界、設置姿勢、通信を点検してから起動してください。特に横向き取付の実機では、重力補償・モデルと外力推定が妥当かを別途確認してください。

```bash
roslaunch panda_fzi_motion panda_fzi_motion.launch robot_ip:=172.16.0.2
```

既に同じ `/controller_manager` に対して `franka_control` が起動している場合は二重起動を避け、次を利用（名前空間やRobotHWの状態は確認すること）。

```bash
roslaunch panda_fzi_motion panda_fzi_motion.launch bringup_franka:=false rviz:=true
```

本launchは **2つのcontrollerをロードのみ（`--stopped`）** で、起動直後にはロボットを動かしません。別の関節位置コントローラ等とリソースが競合する場合、現在の制御を安全に停止・切替できる状態であることを確認してください。

## 起動後の点検

```bash
rosservice call /controller_manager/list_controllers "{}"
rosservice call /controller_manager/list_controller_types "{}"
rostopic list | grep -E 'target_frame|my_motion_control_handle'
rosparam get /my_cartesian_motion_controller/type
rosparam get /my_motion_control_handle/type
```

正常にロードされていれば `my_cartesian_motion_controller`（PositionJointInterfaceを使用）と `my_motion_control_handle` が **stopped** として見えます。

## 操作の考え方

1. `RViz` のFixed Frameを `panda_link0` にして、実際のTCP / `panda_link8`位置を目視・TFで確認します。
2. モーション用のInteractive Markerは `FZI motion handle` 表示を使います。Update Topicは `/my_motion_control_handle/update`。位置姿勢指令のトピックは `/my_cartesian_motion_controller/target_frame` (`geometry_msgs/PoseStamped`)。
3. 既存コントローラとの関節リソース競合がないことを確認し、実機の安全担当者がマーカーの初期位置と起動直後の目標位置を確認してから、`/controller_manager/switch_controller` でハンドルとモーション制御を開始します。
4. まず小さい変位で様子を見ます。高いgainの過去版に差し替える必要はありません。

`switch_controller` のサービス型とパラメータは実機で `rosservice info /controller_manager/switch_controller` と `rossrv show controller_manager_msgs/SwitchController` で確認してください。停止している別コントローラの種類・状態により `stop_controllers` の指定が異なるため、このZIPから無条件にモーションを開始するスクリプトは付属しません。

確認用の一例（**制御中のPandaへそのまま流さず、現行controllerと競合を確認**）：

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: ['my_motion_control_handle'], stop_controllers: [], strictness: 2, start_asap: false, timeout: 5.0}"
# マーカー初期位置、現目標、セーフティを確認し、必要な既存制御器を停止させた後のみ：
# rosservice call /controller_manager/switch_controller "{start_controllers: ['my_cartesian_motion_controller'], stop_controllers: ['<current_position_controller>'], strictness: 2, start_asap: false, timeout: 5.0}"
```

動作停止（サービスでの停止は**安全停止装置の代替ではありません**）：

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: [], stop_controllers: ['my_cartesian_motion_controller'], strictness: 2, start_asap: false, timeout: 5.0}"
```

## 含まないもの

- `cartesian_force_controller`、`cartesian_compliance_controller`、Gazebo、MoveIt、力試験用 `panda_force_test` は含みません。
- FZI/Frankaの外部ソース、および実機固有の安全・通信・ロボット設定一式は含みません。
- 過去に別件で制作した `panda_stiffness_gui` と初期姿勢移動スクリプトも含みません。

## 静的検証

このZIPはXML（launch, package.xml）、YAML文法、RViz topic参照、パッケージ構造を作成時に静的確認しています。**実機接続・catkin_make実行・コントローラの通信試験は行っていません**。
