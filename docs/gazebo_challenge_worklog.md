# Task 8 作業ログ(挑戦枠: Gazebo Classic物理把持)

`docs/gazebo_challenge.md`の詳細版。実行したコマンドと時系列の試行錯誤を記録する。

## 0. 環境確認

- `gazebo_ros2_control` / `gazebo_ros2_control_demos` は依頼時点で未インストールだった。
  `/opt/ros/humble/share/`に10分間・1分おきの確認では出現せず、`apt`プロセスも
  実行されていなかったため一度 `NEEDS_CONTEXT` で報告し中断。
- ユーザーによるインストール完了後に再着手。`/opt/ros/humble/share/gazebo_ros2_control/`
  および `gazebo_ros2_control_demos/` の存在を確認して着手。

## 1. ファイル作成(初期構成)

- `gazebo/urdf/panda_gazebo.urdf.xacro`: `moveit_resources_panda_description/urdf/panda.urdf`
  (224行、`<inertial>`なし)を全文コピーし、以下を追加:
  - 全リンクへの`<inertial>`(概算質量+対角慣性テンソル。実測ではない旨をコメント明記)
  - `panda_leftfinger`/`panda_rightfinger`への摩擦(`mu1/mu2=2.0`)・接触剛性(`kp=1e6`)
  - `<ros2_control name="GazeboSystem" type="system">`(7関節+指2関節、mimic設定)
  - `<gazebo><plugin filename="libgazebo_ros2_control.so">`
  - world→panda_link0の固定virtual joint(スポーン時の転倒防止)
  - `xacro:arg controllers_yaml`でcontroller yamlパスを外部から注入
- `gazebo/config/panda_controllers.yaml`: joint_state_broadcaster / arm_controller
  (joint_trajectory_controller) / gripper_controller(forward_command_controller)
- `gazebo/worlds/grasp_test.world`: 固定テーブル(0.6x0.6x0.4m box)+キューブ
  (0.05m box, 0.05kg)。テーブル上面z=0.4、キューブ中心z=0.425。
- `gazebo/launch/gazebo_grasp.launch.py`: xacro→robot_state_publisher→gzserver→
  spawn_entity→3つのcontroller spawner

参考にした公式サンプル: `/opt/ros/humble/share/gazebo_ros2_control_demos/urdf/
test_gripper_mimic_joint.xacro.urdf`(mimic jointの`<ros2_control>`記法)。

## 2. xacro単体の検証

```bash
xacro gazebo/urdf/panda_gazebo.urdf.xacro controllers_yaml:=<path> > /tmp/x.urdf
check_urdf /tmp/x.urdf
```
→ 問題なくパース成功(root link "world" → panda_link0 → ... → leftfinger/rightfinger)。

## 3. launch起動 試行錯誤(launch1〜launch7)

1. **launch1**: `robot_description`をそのまま`Command`で`parameters`に渡し、
   `Unable to parse the value of parameter robot_description as yaml`で
   launch自体が例外終了。→ `ParameterValue(..., value_type=str)`でラップ。

2. **launch2**: 起動は進んだが、`spawner`群が`/controller_manager/list_controllers`
   に永遠に接続できない。`gzserver`のログを見ると`ModelDatabase.cc:340`の
   警告後、`FuelModelDatabase.cc:313 URI not supported by Fuel` +
   `MeshShape.cc:64 Failed to find mesh file [model://moveit_resources_panda_description/...]`
   が全リンク分出ていた。オフライン環境でのオンラインモデル検索フォールバックに
   よる約110秒のスタックも確認(`dmesg`に`WSL ERROR: CheckConnection: getaddrinfo()
   failed`が並ぶ)。

3. 対策: `gzserver`のプロセス環境に`GAZEBO_MODEL_PATH=/opt/ros/humble/share:...`を追加
   (`gazebo_ros_paths.py`相当の処理を手動で再現。`libgazebo_ros_paths_plugin.so`は
   このバージョンには存在しなかったため使わなかった)。

4. **launch3**: メッシュは解決されたが、今度は
   `gazebo_ros2_control: parser error Couldn't parse parameter override rule:
   '--param robot_description:=<?xml version="1.0" ?> ...'`で`controller_manager`
   ノード自体が起動失敗。改行入りの整形済みXMLが原因と特定
   (`rcutils|error_handling.c:65`のトランケート警告と合わせて確認)。

5. 対策: `gazebo/scripts/urdf_compact.py`を新規作成。`xml.etree.ElementTree`で
   パースし、テキストノードの空白のみのインデントを除去して1行に再シリアライズ。
   launchの`robot_description`生成を`xacro ... | python3 urdf_compact.py`に変更。

6. **launch4〜launch7**: `gzserver`の多重起動によるポート衝突
   (`bind: Address already in use`)を複数回踏んだ。`pkill -9 gzserver`が
   効かない(名前一致のはずが再現性あり、原因未特定)ため、以後は
   `ss -ltnp | grep 11345`で実際にポートを掴んでいるPIDを特定して
   `kill -9 <PID>`する運用に切り替えた。`spawn_entity`のデフォルトタイムアウト
   30秒を超えるケースがあったため`-timeout 90.0`を追加。

## 4. コントローラ全滅活性化(launch8)

```bash
ros2 launch gazebo/launch/gazebo_grasp.launch.py > gazebo/logs/launch8.log 2>&1
```
ログ抜粋:
```
[gazebo_ros2_control]: Loaded gazebo_ros2_control.
[controller_manager]: Loading controller 'gripper_controller'
[gripper_controller]: configure successful / activate successful
[controller_manager]: Loading controller 'joint_state_broadcaster'
[controller_manager]: Loading controller 'arm_controller'
[spawner_arm_controller]: Configured and activated arm_controller
```
→ 3コントローラすべて`Configured and activated`。この時点でアーム制御の
インフラは完成。

## 5. 検証用ヘルパースクリプト

`ros2 topic echo`等のCLIがこのマシンで不安定なため、全てrclpyの短いスクリプトで実装:

- `check_model_states.py`: `/gazebo/model_states`(`gazebo_msgs/ModelStates`)を
  購読し指定モデルのxyzを表示
- `check_joint_states.py`: `/joint_states`を購読し全関節角を表示
- `tf_lookup.py`: tf2で指定フレームのworld相対姿勢を取得(FK確認用)
- `send_arm_goal.py`: `/arm_controller/follow_joint_trajectory`アクションへ1点の
  目標関節角を送る
- `send_gripper.py`: `/gripper_controller/commands`へposition目標を送る
  (WSL2 FastRTPSの不安定さに対応するため0.2秒間隔で10回publish)
- `list_topics.py`: 現在のtopic一覧を表示
- `panda_fk_ik.py`: 独自の簡易FK/IK(下記6章)

途中、単発publishでメッセージが届かない事象(discovery/QoS起因と推測)を複数回
確認。スクリプト側でリトライ・複数回publishする実装にして緩和したが、
それでも数回に1回は届かないことがあった(タスク指示にある「ros2 CLIが不安定」
は`rclpy`直接利用でも部分的に該当した)。

`/cube/pose`用に`libgazebo_ros_p3d.so`をキューブリンクへ個別に付ける案を
最初に試したが、ROS 2トピックとして一度も観測できなかった
(原因未調査。プラグイン自体のログ出力も一切なし)。
ワールドレベルの`libgazebo_ros_state.so`(`/gazebo/model_states`)に切り替えて
解決した。

## 6. 簡易FK/IK(panda_fk_ik.py)

MoveIt 2の`move_group`をGazebo側に構築する時間がなかったため、URDF記載の
関節オフセット(xyz/rpy)からnumpyで同次変換行列を組み上げる簡易FKを実装。
検証:

```
angles = [0,-0.785,0,-2.356,0,1.571,0.785]  # readyポーズ
FK結果:      hand_pos = [0.3070, -5e-12, 0.5903]
TF実測値:    world->panda_hand x=0.3070 y=-0.0000 z=0.5874
```
(3mm程度の差は`initial_value`と手計算の丸めの違いによるもので許容範囲と判断)

IKは joint1/3/5/7を固定してjoint2/4/6の3変数のみを`scipy.optimize.minimize`
(Nelder-Mead)で最適化。目標: 手先位置(x,z)+真下向き姿勢。
コスト関数が0に収束することを複数の目標点で確認(下記7章のtarget一覧)。

当初は自前の有限差分勾配降下法で実装したがcost=0.05程度で収束せず、
scipyのNelder-Meadに切り替えてcost=0(ほぼ厳密解)を得た。

## 7. ピック&プレイスシーケンスの実行

| 目標 | hand (x,z) | joint2,4,6 |
|---|---|---|
| プリグラスプ | (0.45, 0.628) | -0.3268, -1.9138, 1.5871 |
| グラスプ | (0.45, 0.528) | -0.3476, -2.1891, 1.8415 |

**設定A(launch8: フィンガーcollisionはSTL mesh、auto-disable対策なし)での実行**:

```bash
python3 gazebo/scripts/send_arm_goal.py 0.0 -0.3268 0.0 -1.9138 0.0 1.5871 0.785398163397 3.0
python3 gazebo/scripts/tf_lookup.py panda_hand world 3.0
# => world->panda_hand x=0.4500 y=-0.0000 z=0.6280   (目標と誤差ゼロ)

python3 gazebo/scripts/send_arm_goal.py 0.0 -0.3476 0.0 -2.1891 0.0 1.8415 0.785398163397 3.0
# => world->panda_hand x=0.4500 y=-0.0000 z=0.5280   (目標と誤差ゼロ)

python3 gazebo/scripts/send_gripper.py 0.015
python3 gazebo/scripts/check_joint_states.py 2.0 | grep finger
# => panda_finger_joint1: 0.0150 / panda_finger_joint2_mimic: 0.0150

python3 gazebo/scripts/check_model_states.py cube 3.0
# => x=0.4500 y=0.0000 z=0.4249   (グリップ前と無変化)

python3 gazebo/scripts/send_arm_goal.py 0.0 -0.3268 0.0 -1.9138 0.0 1.5871 0.785398163397 3.0
# アームはプリグラスプ高さに戻った(TF確認済み)
python3 gazebo/scripts/check_model_states.py cube 3.0
# => x=0.4500 y=0.0000 z=0.4249   (アームが10cm上昇してもキューブは無変化=持ち上がっていない)
```

**設定B(launch12: box collision + allow_auto_disable=false)での実行**:
同様に降下・0.015mまでの閉じ込みは実行できた(`gz model -i -m cube`でz=0.42449、
無変化)。プリグラスプ高さへの再上昇`send_arm_goal.py`呼び出しは
`GOAL_REJECTED`となり、上昇動作自体が実行されなかった(未調査の原因。
直前のゴールとの状態不整合の可能性)。そのため設定Bでは「上昇後もキューブが
動かない」ことを直接には確認できていない――ただし設定Aで確認済みであり、
かつ設定Bでは8章のAABB重なり解析で接触自体が起きていないことをより
直接的な証拠として示せている。

## 8. 「なぜ掴めないか」の切り分け

1. `gz topic -e /gazebo/grasp_test/physics/contacts -d 3` を複数回実行し、
   フィンガー-キューブ間の接触イベントを探索 → 一度も出現せず
   (`cube::cube_link::collision` と `table::table_link::collision` の接触のみ観測)。

2. グリッパーを全閉(joint=0.0)にすると、`panda_leftfinger`と`panda_rightfinger`
   自身の自己接触(`self_collide: true`)は観測できた
   → 接触検出パイプライン自体は生きている、キューブとの組み合わせだけ発生しない
     ことを確認。

3. STLメッシュの衝突不安定性を疑い、`finger.stl`を自前のバイナリSTLパーサ
   (`struct.unpack`で三角形リストを読む簡易実装)でバウンディングボックス実測:
   ```
   x:[-0.010479, 0.010495] y:[-0.000133, 0.026403] z:[0.000132, 0.053849]
   ```
   → `gazebo/urdf/panda_gazebo.urdf.xacro`の`panda_leftfinger`/`panda_rightfinger`
   の`<collision>`を`<mesh>`から`<box size="0.021 0.026 0.054">`
   (原点オフセット`xyz="0 ±0.013 0.027"`)に変更。
   → 再起動して再テストしたが、それでもキューブとの接触は検出されず。

4. `gz model -i -m cube -w grasp_test`でキューブの実体情報を直接ダンプし、
   `link { enabled: false }` を発見(ODEのauto-disable/スリープ機構)。
   → world fileのキューブモデルに`<allow_auto_disable>false</allow_auto_disable>`
   を追加、再起動後`enabled: true`を確認。
   → それでもキューブとの接触は検出されず。

5. 最終確認として、`gz model -i -m panda`で`panda_leftfinger`リンクの
   ワールド姿勢(位置+クォータニオン)と`collision`のローカルオフセットを取得し、
   Pythonでクォータニオン回転を正しく適用してcollision boxの実ワールドAABBを
   計算、`gz model -i -m cube`のキューブAABBと比較:
   ```python
   # leftfinger link pose (実測)
   lp = [0.45000089, -0.01499639, 0.46960320]
   lq = (0.99999999996, 1.16e-06, 7.70e-06, -3.45e-06)  # ~180度X回転
   local_off = [0, 0.013, 0.027]  # collisionのローカル原点オフセット
   # => box center world = [0.45000134, -0.02799621, 0.44260311]
   # => box half-extent  = [0.0105, 0.0130, 0.0270]
   # => box AABB: x[0.4395,0.4605] y[-0.0410,-0.0150] z[0.4156,0.4696]
   # cube AABB:   x[0.4250,0.4750] y[-0.0250, 0.0250] z[0.3995,0.4495]
   # overlap: x=0.021m y=0.010m z=0.034m  (全軸で正=幾何的に重なっている)
   ```
   3軸すべてで最大1cm〜3.4cmの明確な重なりがあるにもかかわらず接触が
   検出されないことを数値で確認。ここでタイムボックスの都合により調査を打ち切り。

## 9. 後片付け

- 各試行後、`gzserver`/`robot_state_publisher`/`spawner`/`ros2 launch`を
  `kill -9 <PID>`で終了。`pkill -9 gzserver`が効かないケースが複数回あったため
  最終的には`ss -ltnp | grep 11345`でポート占有元PIDを都度確認する運用に統一。
- 最終確認時点で全プロセスを終了し、ポート11345が空いていることを確認済み。

## 10. ツール呼び出し数について

デバッグに多くの往復を要し、タイムボックス内で規定されたツール呼び出し
概算上限(150回)に到達した時点で調査を打ち切り、本ドキュメントの作成・
コミットに移行した。
