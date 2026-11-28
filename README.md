# cartesian_motion_controller_test（ROSパッケージ名: panda_fzi_motion）

添付の `cartesian_motion_controller_test.zip` をベースに、CSV軌道再生用アドオン v2 の機能を統合した完全な catkin パッケージ。ROS1 Noetic / Franka Panda / FZI ROS1 / franka_ros 0.8.x を想定。フォルダ名と ROS パッケージ名は元のまま。`roslaunch` には `panda_fzi_motion` を指定する。旧アドオンを別パッケージとして配置する必要はない。既存の `panda_cartesian_motion.yaml`、RViz、archive の設定は変更していない。FZI本体・franka_ros・実際の最適化CSV/URDFは含まない。

**実機安全上の前提:** 本コードは衝突回避・力制御・安全認証された停止機構を持たない。Franka の許可する設置姿勢、ペイロード、エンドエフェクタ、ケーブル、周囲のクリアランスを確認し、まず同一モデルのシミュレーションで実行すること。既知の横向き設置がメーカーの許容範囲外の場合、実機で実行しない。物理的停止手段を準備し、人を作業域から離す。実機の制御・追従・停止は未試験。

## 1. ファイル構成

```
cartesian_motion_controller_test/
├── archive/
│   ├── panda_controllers_variant_a.yaml
│   └── panda_controllers_variant_b.yaml
├── CMakeLists.txt
├── config/
│   ├── panda_cartesian_motion.yaml
│   ├── fzi_csv_trajectory.yaml
│   └── relaxed_start_pose.yaml
├── launch/
│   ├── panda_fzi_motion.launch
│   ├── move_to_relaxed_start.launch
│   └── run_csv_trajectory.launch
├── package.xml
├── PROVENANCE.md
├── README.md
├── rviz/panda_fzi_motion.rviz
├── scripts/fzi_csv_trajectory.py
└── tests/test_csv_trajectory.py
```

- `panda_fzi_motion.launch`: 元の実機bringup。FZI 2種および初期姿勢用FJTのロード（停止状態）。この端末を維持する。
- `panda_cartesian_motion.yaml`: 元のFZI設定。ゲイン・solver設定は変更なし。archiveは比較用でロードしない。
- `move_to_relaxed_start.launch`: 初期姿勢への移動のみ。FJT controller は running のまま終了。
- `run_csv_trajectory.launch`: CSV検証 → 初期姿勢（省略可能）→ STRICT切替 → 低速進入 → 連続再生 → 終点保持。
- `fzi_csv_trajectory.py`: 両操作の共通ノード。CSV読み込み、固定URDF変換、FJT、切替、PoseStamped、監視。
- `relaxed_start_pose.yaml`: 添付 `move_to_start(7).launch` の `joint_pose` 形式に合わせた緩和初期姿勢。
- `fzi_csv_trajectory.yaml`: 関節名・限界・許容誤差・ROS名。FZIゲインとは別の再生ノード用設定。
- `tests`: ROSなしの単体テスト（controller startのモックテストを含む）。

## 2. 配置とビルド

既存パッケージはワークスペース外へバックアップする。旧アドオンや旧パッケージを `src` 以下に残すと同名パッケージが重複するため、同時に配置しない。以下は提示されたPCのパス例（実機PCではそのワークスペースに読み替える）。

```bash
cd ~/work/panda_dual_prin3/ros_ws/src/tests
# 既存版がある場合だけ実行。バックアップ先が存在しないことを確認。
mv cartesian_motion_controller_test ~/cartesian_motion_controller_test_backup
unzip ~/Downloads/cartesian_motion_controller_test_integrated.zip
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
source ~/watanabe_ws/devel/setup.bash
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

FJTは `franka_control` の標準設定（通常 `config/default_controllers.yaml`）を使用し、このパッケージでは再定義しない。`rosparam get /position_joint_trajectory_controller/type` が `position_controllers/JointTrajectoryController` であり、jointsがpanda_joint1〜7であることを確認する。`load_joint_controller` は通常のbringupではtrue、`bringup_franka:=false` の場合は既定false。外部bringupでFJTが未ロードの場合に限り `load_joint_controller:=true` とする（標準FJTパラメータのロード済みを確認）。FZI側も既にロード済みなら二重にspawnerを起動しない。

初期姿勢ノードは、FJTが停止状態の場合は他の関節指令controllerが動作していないことを確認し、STRICTでFJTのみ開始する。未知のcontrollerや動作中のFZIを自動停止しない。すでにFJTがrunningならそのまま利用する。`move_to_initial:=false` ではFJTがrunningでなければ拒否する。すべてのspawnerは長寿命のbringup側にあり、操作launch終了後も維持する。RViz handleや別のtarget_frame publisherを動かさない。コントローラ名・TF・topicは元の単腕設定と一致させる。

RVizによる手動操作（従来の機能）では Fixed Frame `panda_link0`、Interactive MarkerのUpdate Topic `/my_motion_control_handle/update` を使う。CSV動作と併用しない。FJTやCSVノードが動作中の状態からの手動切替は停止・静止を確認し、明示的に行う。

## 4. 初期姿勢のみ動かす場合

添付 `move_to_start(7).launch` から、`joint_pose` のrosparam読み込み、`~follow_joint_trajectory` と `~joint_states` のremap、`max_dq=0.05` を継承した。過去ログで元のJ1は -2.896 rad と限界に近かったため、元の `start_pose.yaml` を直接使用せず、J1を+0.300 rad修正した `config/relaxed_start_pose.yaml` を使用する。元のYAMLは変更しない。

添付の `move_to_start.py` 自体は今回添付されていないため、前版の監視付きFJT処理を共通ノードとして残す。添付にある `franka_control.launch` のincludeとcontroller spawnerはここでは再起動しない。独立した既存bringup側で維持する。追加launchの `required=false` と、ノード内でcontrollerをstop/unloadしない設計により、移動完了でbringupを巻き込まない。spawnerが終了するとcontrollerを停止・unloadする構成があり得るため、bringup端末は終了しない。

| launch引数 | 既定値 |
|---|---|
| `start_pose_file` | `$(find panda_fzi_motion)/config/relaxed_start_pose.yaml` |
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
roslaunch panda_fzi_motion move_to_relaxed_start.launch

# 同一モデルのシミュレーションで、経路・周囲安全を確認後に実行
roslaunch panda_fzi_motion move_to_relaxed_start.launch \
  execute:=true confirm_workspace:=true
```

FollowJointTrajectory に開始・終端の速度と加速度が0の2点を送る。標準の quintic 補間を想定し、最大目標関節速度0.05 rad/s と加速度0.10 rad/s²から動作時間を計算。近接限界から退避する初期移動については、物理限界内かつ開始時の余裕より悪化しないことを監視する（2 mradの計測許容、物理限界チェックは別）。目標到達と速度の収束を0.5秒連続で確認して終了。**FJTはstop/unloadしない。**

## 5. CSV軌道のプレビュー（必ず先に実施）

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
python3 tests/test_csv_trajectory.py
python3 -m py_compile scripts/fzi_csv_trajectory.py
```

作成環境ではPython構文、launch XML、YAML、16件のオフラインテスト（joint_pose辞書の順序・欠落・非有限値の確認、仮想CSVでの座標変換、Zオフセット、quaternion符号、時間則、異常値拒否、preview、FJT開始のモックテスト5件）を確認した。ROS Noetic上のcatkinビルド、サービス・Action通信、実機、実際の最適化CSV/URDFとの組み合わせは未検証。元のCSVが別形式なら明示的な列変換が必要。

- FZIは目標Poseを受け取って独自に関節指令を計算するため、最適化CSVの q_1..q_7、可操作度、condition6 の再現を保証しない。実際の関節余裕、特異点、追従、力を別途評価する。
- 接触面に対する力制御なし。面への押付け実験には別途接触力監視・適切な制御器と安全な設置が必要。
- 初期姿勢・進入・本軌道いずれも衝突チェックなし。単なる補間・関節余裕監視で代用できない。
- 5次時間則を各CSV区間に適用するため、密な点列では速度が周期的に上下する。一定速度の拭き取りを比較したい場合、直線区間をまとめた連続時間パラメータ化等に拡張する。
- 試験中は `rosbag record /franka_state_controller/joint_states /tf /tf_static /my_cartesian_motion_controller/target_frame` 等で記録することを推奨（実機のfranka_states topicも確認し追加）。

FZI ROS1実装参照:
https://github.com/fzi-forschungszentrum-informatik/cartesian_controllers/blob/ros1/cartesian_motion_controller/include/cartesian_motion_controller/cartesian_motion_controller.hpp
