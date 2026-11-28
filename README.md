# cartesian_motion_controller_test（ROSパッケージ名: panda_fzi_motion）

添付の `cartesian_motion_controller_test.zip` をベースに、CSV軌道再生用アドオン v2 の機能を統合した完全な catkin パッケージ。ROS1 Noetic / Franka Panda / FZI ROS1 / franka_ros 0.8.x を想定。フォルダ名と ROS パッケージ名は元のまま。`roslaunch` には `panda_fzi_motion` を指定する。旧アドオンを別パッケージとして配置する必要はない。既存の `panda_cartesian_motion.yaml`、単腕・双腕のRViz、実機制御と表示ブリッジのPythonを維持し、設定・launch・テストを整理した。FZI本体・franka_ros・最適化URDFは別途必要。既存の config/optimized_trajectory.csv を保持すること。

**実機安全上の前提:** 本コードは衝突回避・力制御・安全認証された停止機構を持たない。Franka の許可する設置姿勢、ペイロード、エンドエフェクタ、ケーブル、周囲のクリアランスを確認し、まず同一モデルのシミュレーションで実行すること。既知の横向き設置がメーカーの許容範囲外の場合、実機で実行しない。物理的停止手段を準備し、人を作業域から離す。実機の制御・追従・停止は未試験。

**今回の更新適用:** 前回の `csv_preview_update.zip` を適用済みの現行13ファイル構成に、`rviz_csv_update.zip` をパッケージルートで上書き展開する。CSV、制御Python、再生launch、既存ゲインは変更しない。ローカル変更は先にバックアップし、Git差分を確認する。

```bash
cd ~/watanabe_ws/src/cartesian_motion_controller_test
unzip -o ~/Downloads/rviz_csv_update.zip -d .
chmod +x scripts/dual_display_joint_state_bridge.py
python3 tests/test_offline.py
```

## 1. ファイル構成

```
cartesian_motion_controller_test/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── panda_cartesian_motion.yaml
│   └── fzi_csv_trajectory.yaml
├── launch/
│   ├── panda_fzi_motion.launch
│   └── run_csv_trajectory.launch
├── rviz/
│   ├── panda_fzi_motion.rviz
│   └── panda_fzi_motion_dual.rviz
├── scripts/
│   ├── fzi_csv_trajectory.py
│   └── dual_display_joint_state_bridge.py
└── tests/
    └── test_offline.py
```

- `panda_fzi_motion.launch`: 長寿命のbringup。FZI・FJTを停止状態でロードし、既定でDual Arm RVizを起動。表示用パラメータもこのlaunch内に集約。
- `run_csv_trajectory.launch`: `mode:=initial` は初期姿勢のみ、`mode:=csv`（既定）はCSVプレビューまたは再生。どちらも `execute:=false` が既定。
- `panda_cartesian_motion.yaml`: 元のFZIプラグイン設定。グローバルなcontroller名でロード。ゲイン・solverは変更なし。
- `fzi_csv_trajectory.yaml`: 操作ノードのprivate parameter。初期姿勢 `joint_pose`、関節限界・再生速度・監視値等を一元管理。外部の `joint_pose` YAMLで上書きする場合は `start_pose_file:=/path/to/pose.yaml` を指定。
- `scripts/`: 実機へ指令を出す操作ノードと、表示用topicしかpublishしない読み取り専用ブリッジは別プロセスとして維持。
- `rviz/`: 双腕表示専用と単腕Interactive Marker操作用の設定を維持。
- `tests/test_offline.py`: 以前の2つのテストファイルを統合。既存テストにURDFプレビューとCSV表示のテストを追加。
- 旧 `archive/` の2設定は未使用のため配布対象外。元の `cartesian_motion_controller_test_dual.zip` に原本を残す。出典は本README末尾に統合。

## 2. 配置とビルド

既存パッケージはワークスペース外へバックアップする。旧アドオンや旧パッケージを `src` 以下に残すと同名パッケージが重複するため、同時に配置しない。以下は提示されたPCのパス例（実機PCではそのワークスペースに読み替える）。

```bash
cd ~/work/panda_dual_prin3/ros_ws/src/tests
# 既存版がある場合だけ実行。バックアップ先が存在しないことを確認。
mv cartesian_motion_controller_test ~/cartesian_motion_controller_test_backup
unzip ~/Downloads/cartesian_motion_controller_test_compact.zip
cd ~/work/panda_dual_prin3/ros_ws
source /opt/ros/noetic/setup.bash
catkin_make  # catkin build を使っている場合はそちらを使用。混用しない。
source devel/setup.bash
rospack find panda_fzi_motion
```

`rospack find` が今回配置したディレクトリを指すことを確認する。

必要 ROS パッケージ: rospy, actionlib, actionlib_msgs, rosgraph, geometry_msgs, sensor_msgs, trajectory_msgs, control_msgs, controller_manager_msgs, tf2_ros、Python3 NumPy。既存環境を使用し、不足時のみインストールする。

```bash
sudo apt install python3-numpy ros-noetic-tf2-ros ros-noetic-controller-manager-msgs ros-noetic-control-msgs
source ~/work/panda_dual_prin3/ros_ws/devel/setup.bash
rospack find panda_fzi_motion
```

`CMakeLists.txt` に `catkin_install_python`、`package.xml` に実行時依存を追加済み。追加の手編集は不要。標準FJTプラグイン `joint_trajectory_controller` も必要。

## 3. 実機側の既存bringupを起動し確認

元の実機bringupの引数 `robot_ip`, `load_gripper`, `bringup_franka`, `rviz` を維持し、`load_joint_controller` を追加した。既にロボットbringupが動いている場合、二重起動しない。シミュレーションではこの実機launchを使用せず、シミュレータ側で同じcontroller名・TF・joint_statesを用意する（本launchは `/use_sim_time=false` を設定する）。

```bash
roslaunch panda_fzi_motion panda_fzi_motion.launch robot_ip:=172.16.0.2
```

別端末で環境を source して:

```bash
rosservice call /controller_manager/list_controllers
rostopic echo -n 1 /franka_state_controller/joint_states
rostopic info /my_cartesian_motion_controller/target_frame
rosparam get /my_cartesian_motion_controller/robot_base_link
rosparam get /my_cartesian_motion_controller/end_effector_link
rosparam get /my_cartesian_motion_controller/joints
rosrun tf tf_echo panda_link0 panda_link8
```

通常起動後の期待状態：

| Controller | bringup直後 | 初期姿勢完了 | CSV完了 |
|---|---|---|---|
| `franka_state_controller` | running | running | running |
| `position_joint_trajectory_controller` | stopped | running | stopped |
| `my_cartesian_motion_controller` | stopped | stopped | running |
| `my_motion_control_handle` | stopped | stopped | stopped |

FJTは `panda_dual_arm/launch/franka_control.launch` が読み込む既存設定を使用し、このパッケージでは再定義しない。`rosparam get /position_joint_trajectory_controller/type` が `position_controllers/JointTrajectoryController` であり、jointsがpanda_joint1〜7であることを確認する。`load_joint_controller` は通常のbringupではtrue、`bringup_franka:=false` の場合は既定false。外部bringupでFJTが未ロードの場合に限り `load_joint_controller:=true` とする（標準FJTパラメータのロード済みを確認）。FZI側も既にロード済みなら二重にspawnerを起動しない。

初期姿勢ノードは、FJTが停止状態の場合は他の関節指令controllerが動作していないことを確認し、STRICTでFJTのみ開始する。未知のcontrollerや動作中のFZIを自動停止しない。すでにFJTがrunningならそのまま利用する。`move_to_initial:=false` ではFJTがrunningでなければ拒否する。すべてのspawnerは長寿命のbringup側にあり、操作launch終了後も維持する。RViz handleや別のtarget_frame publisherを動かさない。コントローラ名・TF・topicは元の単腕設定と一致させる。

RVizによる手動操作（従来の機能）では `dual_display:=false` で起動し、Fixed Frame `panda_link0`、Interactive MarkerのUpdate Topic `/my_motion_control_handle/update` を使う。CSV動作と併用しない。FJTやCSVノードが動作中の状態からの手動切替は停止・静止を確認し、明示的に行う。

### 3.1 Panda Dual Arm モデルの表示（既定）

`panda_fzi_motion.launch` の実機bringupを、添付 `move_to_start(7).launch` と同じ `panda_dual_arm/launch/franka_control.launch` に変更した。実機の `arm_id=panda`、controller名、関節名、ベース・手先フレーム、目標topicは従来のまま。実機1台にのみ接続する。両腕実機制御やGazebo起動ではない。

デフォルトのRVizは `panda_dual_arm/urdf/robots/dual_panda_stiffness.urdf.xacro` を `arm_id_1:=panda_1 arm_id_2:=panda_2 gazebo:=false` で展開したモデルを使用する。過去のモデル名・引数に基づくため、現地で確認すること。

```bash
rospack find panda_dual_arm
ls "$(rospack find panda_dual_arm)/urdf/robots/dual_panda_stiffness.urdf.xacro"
roslaunch panda_fzi_motion panda_fzi_motion.launch robot_ip:=172.16.0.2
```

別ファイルにある場合は `dual_xacro:=/absolute/path/to/dual_panda_stiffness.urdf.xacro` を追加する。このxacroは上記引数に対応し、`world` と `panda_1_link0` および `panda_1_joint1..7`, `panda_2_joint1..7` を含むこと。

| 用途 | ROS interface |
|---|---|
| 制御用URDF | `/robot_description` |
| 表示専用dual URDF | `/dual_display/robot_description` |
| 実測関節角度 | `/franka_state_controller/joint_states` |
| dual用関節角度 | `/dual_display/joint_states` |
| 表示専用TF | `/dual_display/tf`, `/dual_display/tf_static` |
| 表示専用目標姿勢 | `/dual_display/target_frame` |

Panda 1は実測値 `panda_joint1..7` を `panda_1_joint1..7` に対応付ける。Panda 2は `launch/panda_fzi_motion.launch` の `dual_display/joint_state_bridge` 内の `panda2_positions` の固定姿勢であり、実測値ではない。未計測の手の関節も表示用の仮値。dual TFは実機TFと別topicに隔離し、制御用URDFを上書きしない。目標姿勢は同じローカル基準軸を仮定して表示するだけで、実機への指令は元のtopicのみ。dual RVizではInteractive Markerによる指令を無効にしている。従来の手動操作には `dual_display:=false` を指定する。RViz不要なら `rviz:=false`。

```bash
rosparam get /dual_display/robot_description >/tmp/panda_dual_display.urdf
rostopic echo -n 1 /dual_display/joint_states
rosparam get /my_cartesian_motion_controller/robot_base_link
```

CSV実行時の `source_urdf` は従来通り最適化時に使用したURDFであり、表示用xacroに置き換えない。今回の表示変更は物理的な設置条件・衝突・座標整合性を保証しない。メーカーが許容する設置条件で検証すること。現地の `panda_dual_arm` 本体は未添付のため、FJT設定および今回のMarker表示は未検証。ユーザーのログでXacro展開と数値プレビューは正常終了済み。

### 3.2 CSV軌道をRVizで表示（実機なし）

既存の実機bringupや同名のRViz/bridgeを停止した、専用のROS masterで確認する。

```bash
roslaunch panda_fzi_motion panda_fzi_motion.launch display_only:=true
```

`display_only:=true` は Franka接続、FZI/FJT spawner、制御パラメータのロードをスキップする。Panda 1は `fzi_csv_trajectory.yaml` の `joint_pose`、Panda 2は従来の固定姿勢で表示する。表示専用 `/dual_display/joint_states` と隔離TFのみを使用し、実測関節値ではない。FJT、実機指令、Gazeboによる物理演算は行わない。`/use_sim_time` は false に設定するため、Gazeboと同じmasterでは起動しない。

`/dual_display/optimized_trajectory`（visualization_msgs/MarkerArray、latched）をRVizが自動購読。水色の軌道線、黄色の全CSV点、緑のSTART、赤のEND、点数とオフセットを表示する。CSVは `config/optimized_trajectory.csv` が既定。元CSVのworld座標にZオフセットのみ加算し、ベースへの変換を二重に行わない。再生launchと同じ既定値 +0.05 m（現在の軌道ではZ=0.80m）。元の軌道（Z=0.75m）を見る場合:

```bash
roslaunch panda_fzi_motion panda_fzi_motion.launch display_only:=true world_z_offset:=0.0
```

別CSVは `csv_path:=/absolute/path/to/optimized_trajectory.csv`、非表示は `show_csv_path:=false`。通常の双腕表示でも同じ軌道を表示する。再生launch側でオフセット・CSVを変更する場合は表示側にも同じ値を指定する。CSV変更後は表示launchを再起動する。表示用worldと最適化用worldが一致することが前提で、IKや衝突判定、実機追従の確認にはならない。

```bash
rostopic info /dual_display/optimized_trajectory
rostopic echo -n 1 /dual_display/optimized_trajectory
```

## 4. 初期姿勢のみ動かす場合

旧 `move_to_relaxed_start.launch` は廃止。代わりに `run_csv_trajectory.launch mode:=initial` を使う。CSVとURDFの指定は不要。

添付 `move_to_start(7).launch` から、`joint_pose` のrosparam読み込み、`~follow_joint_trajectory` と `~joint_states` のremap、`max_dq=0.05` を継承した。過去ログで元のJ1は -2.896 rad と限界に近かったため、元の `start_pose.yaml` を直接使用せず、J1を+0.300 rad修正した `config/fzi_csv_trajectory.yaml` 内の `joint_pose` を使用する。元のYAMLは変更しない。

添付の `move_to_start.py` 自体は今回添付されていないため、前版の監視付きFJT処理を共通ノードとして残す。添付にある `panda_dual_arm/launch/franka_control.launch` のincludeとcontroller spawnerはここでは再起動しない。独立した既存bringup側で維持する。追加launchの `required=false` と、ノード内でcontrollerをstop/unloadしない設計により、移動完了でbringupを巻き込まない。spawnerが終了するとcontrollerを停止・unloadする構成があり得るため、bringup端末は終了しない。

| launch引数 | 既定値 |
|---|---|
| `mode` | `initial` を指定（launchの既定は `csv`） |
| `config` | `$(find panda_fzi_motion)/config/fzi_csv_trajectory.yaml` |
| `start_pose_file` | 空（既定の `joint_pose` を利用。任意の外部YAMLで上書き可能） |
| `max_dq` | `0.05`（rad/s、これより大きな指定は拒否） |
| `joint_action` | `/position_joint_trajectory_controller/follow_joint_trajectory` |
| `joint_states` | `/franka_state_controller/joint_states` |

緩和姿勢 [rad]:

| Joint | Target |
|---|---:|
| 1 | -2.596 |
| 2 | 1.353 |
| 3 | 2.031 |
| 4 | -2.414 |
| 5 | 0.204 |
| 6 | 2.720 |
| 7 | 1.084 |

公称関節1下限 -2.8973 rad との差は 0.3013 rad。実際のURDFの上下限との共通範囲で確認する。目標値は関節限界から離す目的であり、特異点・衝突がないことの保証ではない。

```bash
# 設定確認のみ：一切制御しない
roslaunch panda_fzi_motion run_csv_trajectory.launch mode:=initial

# 同一モデルのシミュレーションで、経路・周囲安全を確認後に実行
roslaunch panda_fzi_motion run_csv_trajectory.launch mode:=initial \
  execute:=true confirm_workspace:=true
```

FollowJointTrajectory に開始・終端の速度と加速度が0の2点を送る。標準の quintic 補間を想定し、最大目標関節速度0.05 rad/s と加速度0.10 rad/s²から動作時間を計算。近接限界から退避する初期移動については、物理限界内かつ開始時の余裕より悪化しないことを監視する（2 mradの計測許容、物理限界チェックは別）。目標到達と速度の収束を0.5秒連続で確認して終了。**FJTはstop/unloadしない。**

## 5. CSV軌道のプレビュー（必ず先に実施）

前回の `csv_preview_update.zip` を適用済みなら、以下だけで数値プレビュー可能（実機・RViz不要）。

```bash
roslaunch panda_fzi_motion run_csv_trajectory.launch preview_output:=/tmp/fzi_base_preview.csv
```

自動展開した表示用Xacroは数値プレビュー専用。実行時は検証済みの最適化URDFを明示指定する。以下は明示指定の例。

```bash
# 実ファイルの絶対パスに変更
CSV=/path/to/panda_cartesian_z075_package/optimized_trajectory.csv
URDF=/path/to/panda_dual_arm_gazebo.urdf
roslaunch panda_fzi_motion run_csv_trajectory.launch \
  csv_path:="$CSV" source_urdf:="$URDF" \
  world_z_offset:=0.05 preview_output:=/tmp/fzi_base_preview.csv
```

`execute` のデフォルトは false。ROS master は必要だが、controller_manager への呼び出し・action送信・PoseStamped配信は行わない。ログで始終点・base座標範囲・元のIK関節限界余裕・隣接関節差を確認。必要に応じ `/tmp/fzi_base_preview.csv` を確認する。

期待する `optimized_trajectory.csv` ヘッダ（他列があっても可）:

```text
index,distance_m,x,y,z,tool_qx,tool_qy,tool_qz,tool_qw,q_1,q_2,q_3,q_4,q_5,q_6,q_7
```

位置[m]・姿勢quaternion XYZW は最適化側 world 基準。`q_1`～`q_7` は元のIK解の参考値・検証用であり、FZIに直接指令しない。CSVのファイル順を維持し、index増加、distance_m非減少、有限値、単位quaternion、隣接点の飛びを検査する。

### 座標変換

シミュレーションで使った展開済み URDF の `world -> panda_1_link0` の固定チェーンから `T_world_base` を読む（過去の例: xyz=(0,-0.02,1.0835), rpy=(1.57,0,0)）。固定チェーンが見つからない、可動関節がある、CSV不正なら動作しない。

```
p_base = R_world_base.T @ (p_world + [0, 0, world_z_offset] - t_world_base)
q_base_tool = inverse(q_world_base) * q_world_tool
```

配信は `frame_id=panda_link0`、実機 `panda_link8` を制御する想定。`panda_1_link8` と `panda_link8` の座標軸・原点・TCPが物理的に対応するか別途確認する。URDFのシミュレーション変換は実機キャリブレーションの代替ではない。

**デフォルトは空中試験を想定した world Z +0.05 m**（Z=0.75なら0.80 m）。50 mmという距離は安全保証ではない。TCP/工具寸法を考慮する。元のZを再現する場合は `world_z_offset:=0.0`。この場合、テーブルへの接触力は制御されないため、接触条件での実行を推奨しない。オフセット後の軌道に対しIKを再計算していない点にも注意。

## 6. 初期姿勢 → 切替 → CSV再生

まず同一のシミュレーション環境で全経路を検証する。設置・校正・物理安全条件を満たしていない実機では実行しない。

```bash
roslaunch panda_fzi_motion run_csv_trajectory.launch \
  csv_path:="$CSV" source_urdf:="$URDF" \
  world_z_offset:=0.05 \
  execute:=true confirm_workspace:=true confirm_frames:=true
```

初期姿勢移動済みなら `move_to_initial:=false` で省略できる（関節軌道コントローラがrunningかつ静止・余裕ありであることが必要）。

### 始点が離れている場合

初期姿勢から最初の点まで 0.10 m または 0.35 rad を超えると、**切替前に拒否**する。初期姿勢の関節角と最適化開始点のIK解は異なるため、この拒否が起こり得る。闇雲に制限を広げない。障害物・特異点・関節制限を検証した進入軌道を、同じCSVヘッダ・world基準・正しいIK参照値で用意する。

```bash
roslaunch panda_fzi_motion run_csv_trajectory.launch \
  csv_path:="$CSV" source_urdf:="$URDF" \
  approach_csv:=/path/to/validated_approach.csv \
  approach_world_z_offset:=0.0 world_z_offset:=0.05 \
  execute:=true confirm_workspace:=true confirm_frames:=true
```

進入CSVのZオフセットは独立。最初の点と実測姿勢の差、進入終点と本軌道始点の差、進入CSV内部の連続性を検査する。進入CSV自体は本パッケージでは生成しない。シミュレーションと物理クリアランスを検証できるまで進めない。

### 内部処理

1. CSV、元URDF、設定検証。execute時にlive URDF、コントローラ、競合publisherを検証。
2. 初期姿勢へ移動する場合、ロード済みFJTが停止状態なら競合・静止確認後にSTRICTで開始。runningなら再利用。FJTを使用して緩和初期姿勢へ。省略時はFJT runningを要求。
3. 実測TFと軌道始点を比較。許容範囲外なら拒否。
4. `SwitchController` STRICTでFJTをSTOP、FZIをSTART。同一サービス要求で切替。RViz handleは停止状態。
5. FZIのstarting()は現在姿勢で目標を初期化する。切替前後の実測姿勢差を確認し、現在姿勢を配信、収束を確認。
6. 初期姿勢から始点へ低速移動し、収束確認。
7. 全CSV点を順番に位置線形補間・姿勢SLERPでサンプリング。各区間に5次時間則を適用し、指令速度上限から配信点数を計算。公称50 Hz。処理遅延時に目標を飛ばさない。各区間端で指令速度はゼロに近づくが中間点で収束待ちは入れない（一定速度拭き取りの評価を行う場合は後述）。
8. 終点で収束確認後に終了。FZIはrunning、最後の目標が内部に残る。自動でFJTに戻さない。

## 7. 監視と停止・終了

| 設定 | 初期値 | 意味 |
|---|---:|---|
| joint_margin | 0.15 rad | 再生中の実関節上下限余裕 |
| max_dq | 0.05 rad/s | FJT計画速度上限 |
| max_actual_joint_speed | 0.20 rad/s | 実測関節速度の監視閾値 |
| publish_rate | 50 Hz | PoseStampedの公称配信周期 |
| path_speed | 0.01 m/s | 本軌道の目標位置速度ピーク上限 |
| approach_speed | 0.005 m/s | 進入時の目標位置速度ピーク上限 |
| angular_speed | 0.10 rad/s | 目標姿勢角速度ピーク上限 |
| tracking_position_limit | 0.025 m | 実測と直前指令の最大許容位置差 |
| tracking_angle_limit | 0.15 rad | 同・姿勢差 |
| state_timeout | 0.3 s | JointState/TF鮮度閾値 |
| min_reference_joint_margin | 0.10 rad | 元CSVのIK解の余裕（再計算ではない） |

これらは検証前の暫定値。ハードウェアの速度/力制限や安全機能ではない。`/franka_state_controller/joint_states` は速度とタイムスタンプを含むこと。動的TFは`robot_state_publisher`等で正しく配信されていること。controller_managerの監視・ROS master競合確認は公称4 Hz、関節状態・TF・追従確認は各配信サンプルで行う（通信や処理に依存）。

異常時はFJTのgoal cancel、または新鮮なフィードバックかつFZIがrunning・競合publisherなしの場合のみ実測姿勢の保持を数回配信する。ベストエフォートであり安全停止ではない。通信断・reflex・Ctrl+C/ROS shutdown・node crash時は保持指令を出せないことがある。ROS1 FZI は最後の目標を保持するため、publisher停止だけでは停止しない。異常時は認可された停止手段で停止し、原因を確認する。reflexを無効化せず自動リカバリもしない。

正常終了後に、静止状態と次の操作の安全を確認してから必要に応じ手動で切り戻す。

```bash
rosservice call /controller_manager/list_controllers
rosservice call /controller_manager/switch_controller \
  "{start_controllers: ['position_joint_trajectory_controller'], stop_controllers: ['my_cartesian_motion_controller'], strictness: 2, start_asap: false, timeout: 5.0}"
rosservice call /controller_manager/list_controllers
```

## 8. 検証範囲・改善事項

```bash
cd ~/work/panda_dual_prin3/ros_ws/src/tests/cartesian_motion_controller_test
python3 tests/test_offline.py
python3 -m py_compile scripts/*.py
```

整理版ではPython構文、launch XML、YAML、20件のオフラインテスト（joint_pose辞書の順序・欠落・非有限値の確認、仮想CSVでの座標変換、Zオフセット、quaternion符号、時間則、異常値拒否、preview、FJT開始のモックテスト5件、双腕表示4件）を確認した。ROS Noetic上のcatkinビルド、サービス・Action通信、実機、実際の最適化CSV/URDFとの組み合わせは未検証。元のCSVが別形式なら明示的な列変換が必要。今回の更新では既存24件と表示用4件の計28件が合格。添付済みCSVの46点を読み込み、Z=0.75/0.80mの表示座標も確認した。ROS/RVizでのMarker描画と実機は未検証。

- FZIは目標Poseを受け取って独自に関節指令を計算するため、最適化CSVの q_1..q_7、可操作度、condition6 の再現を保証しない。実際の関節余裕、特異点、追従、力を別途評価する。
- 接触面に対する力制御なし。面への押付け実験には別途接触力監視・適切な制御器と安全な設置が必要。
- 初期姿勢・進入・本軌道いずれも衝突チェックなし。単なる補間・関節余裕監視で代用できない。
- 5次時間則を各CSV区間に適用するため、密な点列では速度が周期的に上下する。一定速度の拭き取りを比較したい場合、直線区間をまとめた連続時間パラメータ化等に拡張する。
- 試験中は `rosbag record /franka_state_controller/joint_states /tf /tf_static /my_cartesian_motion_controller/target_frame` 等で記録することを推奨（実機のfranka_states topicも確認し追加）。

FZI ROS1実装参照:
https://github.com/fzi-forschungszentrum-informatik/cartesian_controllers/blob/ros1/cartesian_motion_controller/include/cartesian_motion_controller/cartesian_motion_controller.hpp


## 9. 出典・変更履歴

### Provenance / 復元の出典

- 2026-11-03頃に使用・作成された `panda_fzi_motion` 一式から、閲覧可能な保存済みファイル本文を基に再構成。
- 原文本文を保持: `launch/panda_fzi_motion.launch` (`panda_fzi_motion.launch`)
- 原文本文を保持: `config/panda_cartesian_motion.yaml` (`panda_cartesian_motion.yaml`)
- 原文本文を保持: `rviz/panda_fzi_motion.rviz` (`panda_fzi_motion.rviz`)
- 原文本文を保持: `archive/panda_controllers_variant_a.yaml` (原題: `panda_controllers(1).yaml`)
- 原文本文を保持: `archive/panda_controllers_variant_b.yaml` (原題: `panda_controllers.yaml`)
- 新規作成: `package.xml`, `CMakeLists.txt`, `README.md`, `PROVENANCE.md`

注: 以前の`panda_fzi_motion.zip`アーカイブのバイト単位の復元ではありません。保存されたテキストからファイル構成を復元したものです。ゲイン等の実機使用時の最終版を断定するものではありません。

### 2026-11-28 統合版

- ベース: 今回添付された `cartesian_motion_controller_test.zip`。ディレクトリ名およびROSパッケージ名 `panda_fzi_motion` を維持。
- 原本のまま: `config/panda_cartesian_motion.yaml`, `rviz/panda_fzi_motion.rviz`, `archive/` 内の2ファイル。
- 更新: `launch/panda_fzi_motion.launch` に停止状態でFJTをロードするspawner、`CMakeLists.txt` にPythonインストール、`package.xml` に依存・version、`README.md` に統合手順。
- 前回の `panda_fzi_motion_csv_addon_v2.zip` から6ファイルを統合。PythonのFJT開始手順を既存bringupに整合させ、未使用arm_id引数を削除。
- FJT設定はインストール済みfranka_controlの標準設定を再利用する。参考: https://github.com/frankarobotics/franka_ros/issues/286 （標準launchと設定の掲載例。実機のインストール済みバージョンは未確認）。
- 実CSV・元のmove_to_start.pyは未添付のため、前回の実装・設定を継承。実機試験は未実施。

### 2026-11-28 dual display版

- `panda_dual_arm/launch/franka_control.launch` を添付 move_to_start(7).launch に従ってinclude。arm_id=panda を維持。
- 過去の dual_panda_stiffness.urdf.xacro のパス・引数・表示専用Panda2方式を参照し、別URDF・別TF・実測関節変換のRViz構成を追加。現物xacroとROS環境は未検証。
- 既存の制御設定・軌道スクリプト・単腕RViz設定は変更なし。

### ファイル整理版

- 元の dual ZIP を基準とし、実行Python2本、FZI設定、RViz2本をバイト単位で維持。
- 初期姿勢YAMLを軌道ノード設定へ、初期姿勢launchをCSV launchへ統合。dual表示launch・YAMLをbringupへ移設。
- 旧初期姿勢launch名は廃止。`run_csv_trajectory.launch mode:=initial` に置き換える。単独dual表示launchも廃止。
- 元ZIP内の未使用の旧ゲイン設定2本は配布対象から除外（元ZIPを保存すること）。PROVENANCEの記載は上記に保持。
- 実機・ROS環境での検証は未実施。設定値と制御ロジックは変更していない。
