# GazeboによるFZI軌道再生試験（ROS1 Noetic）

既存の `panda_fzi_motion` に launch/ と scripts/ のファイルを追加する。既存の実機設定は変更しない。ROS1版FZI、franka_gazebo (0.8.0以降)、Gazebo Classic、既存のCSV再生Python、最適化時の展開済みURDFが必要。catkin devel環境を想定。

## 1. 隔離環境

この版は franka_gazebo 0.10.1 の実測ログに基づくルート名前空間 (`/controller_manager`) 用。旧版の `/panda` 配下の設定と混在させない。旧Gazebo起動を終了し、隔離した11321番のROS masterも再起動して古いパラメータを消す。実機用masterには触れない。
実機ネットワークに接続しないシミュレーションPCで、各端末でワークスペースをsourceし、以下を実行する。

```bash
export ROS_MASTER_URI=http://127.0.0.1:11321
unset ROS_IP ROS_HOSTNAME
export ROS_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11346
```

端末1: `roscore -p 11321`。端末2: `roslaunch panda_fzi_motion panda_fzi_gazebo.launch`。
`franka_gazebo/panda.launch` が対応している引数は `roslaunch franka_gazebo panda.launch --ros-args` で事前確認。Gazeboが停止中の場合はシミュレーションを再開する。

## 2. 状態確認（端末3）

```bash
rosnode list
rosservice call /controller_manager/list_controllers
rostopic info /my_cartesian_motion_controller/target_frame
rostopic hz /franka_state_controller/joint_states
rosparam get /my_cartesian_motion_controller/type
rosparam get /position_joint_trajectory_controller/type
rosparam get /robot_description >/dev/null
rosrun tf tf_echo panda_link0 panda_link8
```

FJTとfranka_state_controllerがrunning、FZIがinitializedまたはstopped、target_frameのPublisherがNone。手先姿勢を記録する。`/franka_control`が存在する場合やcontroller managerがGazebo以外に所属する場合は再生しない。

## 3. 再生

```bash
CSV="$(rospack find panda_fzi_motion)/config/optimized_trajectory.csv"
URDF=/absolute/path/to/optimizer_expanded.urdf
ls -l "$CSV" "$URDF"
roslaunch panda_fzi_motion run_csv_gazebo.launch csv_path:="$CSV" source_urdf:="$URDF" execute:=false
```

プレビューが成功しGazeboだけに接続していることを確認してから、同じGazebo専用launchで `execute:=true` にする。既存のRunnerがFJTからFZIへ切り替え、現在姿勢→CSV始点を直線/SLERP/5次補間し、46点の軌道を再生する。位置/姿勢の進入上限はこの専用入口でのみ0.20 m/1.70 radとし、既定ではその他の監視は既存のまま。第5節の引数で動作評価の閾値を切り替えられる。起動姿勢は既存設定値であって実測関節角度とは限らない。開始姿勢は起動引数 `initial_joint_positions` で指定可能。

## 4. 記録・再試験

```bash
rosbag record -O gazebo_csv_test.bag /clock /tf /tf_static /franka_state_controller/joint_states /my_cartesian_motion_controller/target_frame
```

記録は再生前に開始し、終了後にCtrl-C。FZIは終了後もrunningのため、同じ初期状態の再試験にはGazebo側launchを終了・再起動する。単腕・グリッパなし・床のみの試験であり、双腕架台・テーブル・工具の衝突、実機の安全性は未検証。元のURDFとモデルのTCP差や関節角度を確認する。シミュレーションの実行速度が遅いと、既存Runnerの壁時計基準の監視が働く場合がある。

## 5. 動作評価の閾値を一括切替（Gazebo限定）

`run_csv_gazebo.launch` の `enforce_motion_thresholds` は既定で true。false の場合、進入距離・姿勢差、切替前の静止速度・関節余裕、切替前後の手先変位、再生中の関節余裕・速度・手先追従誤差、および到達判定は診断ログに変更する。保持は `settle_duration` 秒間の固定時間とし、残差を記録して次へ進む。したがって完走は精度の合格や到達の保証を意味しない。目標速度・補間・CSV入力検証・実関節角度のURDF上下限・通信鮮度・コントローラー競合・Gazebo隔離確認は維持する。FJT初期移動はこの入口の対象外。実機用 `fzi_csv_trajectory.py` は変更不要。

前回の失敗で FZI が running のままの場合、Gazebo専用の起動を終了して再起動し、FJT が running、FZI が initialized/stopped であることを確認する。同じ初期条件で再試験する。

```bash
roslaunch panda_fzi_motion run_csv_gazebo.launch \
  csv_path:="$CSV" source_urdf:="$URDF" world_z_offset:=0.05 \
  enforce_motion_thresholds:=false execute:=false
```

隔離したGazeboでのみ、確認後に `execute:=true` で再生する。`GAZEBO switch measured`、`GAZEBO threshold exceeded (continuing)`、`GAZEBO hold residual` を確認する。警告は項目ごとに最大2秒に1回に抑制する。既存Runnerの時間基準（壁時計）は維持している。実機には転用しない。

## 6. 進入ウェイポイントのCSV出力（Gazebo限定）

`run_csv_gazebo.launch` は、現在のGazeboの `panda_link0 -> panda_link8` のTFを読み、コントローラー切替前にCSV開始姿勢までの目標姿勢列を保存する。`execute:=false` でも出力する（切替・目標姿勢送信なし）。TFは実測の開始姿勢であり、設定上の `joint_pose` をそのまま順運動学した値ではない。CSVの始点は既存の座標変換と `world_z_offset` を適用した後の値。

```bash
roslaunch panda_fzi_motion run_csv_gazebo.launch \
  csv_path:="$CSV" source_urdf:="$URDF" world_z_offset:=0.05 \
  approach_output:="$HOME/approach_waypoints.csv" execute:=false
head -n 5 "$HOME/approach_waypoints.csv"
tail -n 3 "$HOME/approach_waypoints.csv"
wc -l "$HOME/approach_waypoints.csv"
```

`approach_output` を省略すると `$HOME/.ros/fzi_gazebo/approach_waypoints.csv` に保存する。空文字で出力を無効化できる。出力先は絶対パスを推奨。同名の既存出力は正常な生成完了時に置換する。入力CSV・URDF・進入CSVへの上書きは拒否する。TFが取得できない場合は中断するため、Gazeboを起動し時間が進行している状態で実行する。

列: `index`, `segment`, `time_from_start_s`, `frame_id`, `start_tf_stamp_s`, `base_x_m`, `base_y_m`, `base_z_m`, `base_qx`, `base_qy`, `base_qz`, `base_qw`。index=0 は現在姿勢、最終行は座標変換後のCSV開始姿勢。`segment` は0が開始点、1以降は補間区間（通常は1区間）。別の進入CSVが既存設定にあればその経由点も含む。時刻は既存 `segment()` の壁時計50 Hzを想定した相対時刻で、実測時刻ではない。`start_tf_stamp_s` は開始TFのシミュレーション時刻。既存の `duration`, `interpolate`, `smooth` を再利用する。位置は直線、姿勢はSLERP、時間則は5次多項式。点数は `ceil(T * publish_rate) + 1`（1区間、開始点込み）、Tは既存のduration関数が求める値。

出力は切替前の計画値で、切替後に実際に配信した目標値の記録ではない。現在の実装は切替後の実測姿勢を起点に再補間するため、切替時に姿勢変化があれば異なる。rosbagで `target_frame` を記録して実指令と比較すること。関節角度の逆運動学、衝突回避、特異点回避は実施していない。今回の変更は出力機能のみで、切替時の急激な動作は修正していない。実機用ファイルは変更しない。
