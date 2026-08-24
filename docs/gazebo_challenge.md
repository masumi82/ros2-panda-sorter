# 挑戦枠 Task 8: Gazebo Classicでの物理把持

対象ブランチ: `feature/gazebo-grasp`(`feature/sorter`から分岐)。
関連ファイルは全て新規の `gazebo/` ディレクトリ配下にあり、ステージ1の成果物
(`panda_sorter/`, `scripts/run_sorter.sh`, `config/scene.yaml`)は一切変更していない。

## 1. 結果サマリ

**結果: 失敗(把持成功の定義を満たせず)。ただし途中までの物理シミュレーション基盤は動作した。**

成功の定義は「キューブ(5cm角・質量0.05kg)をグリッパーで挟み、10cm以上持ち上げて
3秒以上保持できる(座標で数値確認)」。これは達成できなかった。

判定根拠(実測値。2種類の設定で確認したため、それぞれ明記する):

**設定A(アプローチ1完了時点。フィンガーcollisionはSTL mesh、キューブのauto-disable対策なし。
`gazebo/logs/launch8.log`に対応)**。値は`/gazebo/model_states`購読(`check_model_states.py`)で取得:

| 段階 | キューブ位置 z [m] |
|---|---|
| シーン初期状態(テーブル上で静止) | 0.4249 |
| アームがグラスプ姿勢まで降下・グリッパー0.015mまで閉じた直後 | 0.4249 |
| アームをプリグラスプ高さ(z+0.10m)まで再上昇させた後 | **0.4249(無変化)** |

この設定では「降下→グラスプ→上昇」のフルサイクルを実行できたが、**キューブの
z座標はアームの昇降と無関係に不動**だった。つまりキューブは一度も持ち上がっていない。

**設定B(アプローチ2の最終形。フィンガーcollisionをboxプリミティブに置換+
`allow_auto_disable=false`を適用。`gazebo/logs/launch12.log`に対応)**。値は
`gz model -i -m cube -w grasp_test`(Gazebo自身のトランスポート、ROS経由ではない)で取得:

| 段階 | キューブ位置 z [m] |
|---|---|
| シーン初期状態(テーブル上で静止、`enabled: true`を確認) | 0.4245 |
| アームがグラスプ姿勢まで降下・グリッパー0.015mまで閉じた直後 | 0.4245(無変化) |
| プリグラスプ高さへの再上昇コマンド | **`GOAL_REJECTED`(アクションサーバに拒否され実行されず)** |

設定Bでは再上昇のtrajectoryゴールがcontroller側に拒否され、実際には上昇動作
そのものが行われていない(直前のゴールとの整合性か何らかのバリデーションに
起因すると推測されるが未調査)。そのため「上昇してもキューブが動かない」ことを
設定Bで直接は確認できていない――ただし設定Aで既にそれは確認済みであり、
かつ設定Bでは後述のAABB重なり解析により**そもそも接触自体が起きていないこと**を
より強い証拠として示せている。

いずれの設定でも、`gz topic -e .../physics/contacts` でグリッパーの指
(`panda_leftfinger` / `panda_rightfinger`)とキューブの接触イベントは最後まで
一度も観測できなかった(指どうしの自己接触は観測できたので、接触検出の
仕組み自体は機能している)。

一方で、以下は達成できた:
- `gazebo_ros2_control`(`GazeboSystem`)によるPandaの位置制御(7軸+平行グリッパー)
- `joint_trajectory_controller`によるFK通りの高精度な到達(手先目標との誤差 <1mm)
- テーブル・キューブを含む物理ワールドの安定動作(重力・摩擦・接触が機能)
- `/gazebo/model_states` 等ROS 2トピック経由での数値検証パイプライン

## 2. 試したアプローチ

### アプローチ1: gazebo_ros2_control + 公式ros2_controllersでの疎通

**構成**:
- `gazebo/urdf/panda_gazebo.urdf.xacro`: `moveit_resources_panda_description/urdf/panda.urdf`
  (元URDFは`<inertial>`が一切無い)を全リンクにコピーし、質量・慣性(概算値)、
  `<ros2_control>`ブロック(`gazebo_ros2_control/GazeboSystem`、7関節+指2関節を
  mimic設定)、`<gazebo><plugin>gazebo_ros2_control`を追加
- `gazebo/config/panda_controllers.yaml`: `joint_state_broadcaster` +
  `arm_controller`(`joint_trajectory_controller`, position command) +
  `gripper_controller`(`forward_command_controller`, position)
- `gazebo/worlds/grasp_test.world`: 固定テーブル(box)+キューブ(box, 0.05kg)+
  `libgazebo_ros_state.so`(`/gazebo/model_states`用)
- `gazebo/launch/gazebo_grasp.launch.py`: `gzserver`をheadless起動 → `robot_state_publisher`
  → `spawn_entity.py` → 3つのcontroller `spawner`

**実行コマンド**:
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml
export ROS_DOMAIN_ID=42
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch gazebo/launch/gazebo_grasp.launch.py
```

**観測とハマりどころ**(発生順。詳細コマンド履歴は `docs/gazebo_challenge_worklog.md`):

1. **`robot_description`をROSパラメータとして`launch_ros`に渡すとエラー**:
   `Command`の戻り値をそのまま`parameters`に渡すと
   `Unable to parse the value of parameter robot_description as yaml`。
   → `ParameterValue(..., value_type=str)`で明示的に文字列指定して解決。

2. **package://メッシュが解決できない**: `gzserver`をhandで起動する場合、
   `gazebo.launch.py`が内部で行っている「ROSパッケージのshareディレクトリを
   `GAZEBO_MODEL_PATH`に積む」処理が働かない。ログには
   `Failed to find mesh file [model://moveit_resources_panda_description/...]`。
   Gazebo内部では`package://`が`model://`に機械的に置換されるだけで、
   実体の探索はGAZEBO_MODEL_PATHに依存する。
   → `GAZEBO_MODEL_PATH=/opt/ros/humble/share:$GAZEBO_MODEL_PATH`を
   `gzserver`のプロセス環境に追加して解決。

3. **オフラインでのModelDatabaseフェッチが2分近くスタックする**: メッシュ解決に
   失敗すると、GazeboはオンラインのFuel/ModelDatabase(`models.gazebosim.org`)への
   フォールバックを試みる。このマシンはインターネットに出られないため、
   DNS失敗を繰り返しながら約110秒スタックしてからようやく次へ進む。
   → 上記のGAZEBO_MODEL_PATH修正でそもそも到達しないようにした
     (`GAZEBO_MODEL_DATABASE_URI=''`で無効化する案も試したが、今度は
     `sun`/`ground_plane`の読み込み自体が別の経路で止まる副作用が出たため不採用)。

4. **`gazebo_ros2_control`が`robot_description`の再パースに失敗**:
   ```
   [ERROR] [gazebo_ros2_control]: parser error Couldn't parse parameter
   override rule: '--param robot_description:=<?xml version="1.0" ?> ...'
   ```
   プラグインは`robot_state_publisher`から取得した`robot_description`パラメータ値を
   `--param robot_description:=<xml>`という文字列に組み立て、rclの引数パーサで
   再度読み込む。この文字列に**改行が含まれるとrcl(`arguments.c`)がルールとして
   パースできず**失敗する(整形されたxacro出力はコメント込みで改行だらけ)。
   → `gazebo/scripts/urdf_compact.py`でXMLコメント・インデント空白を全て除去し
     1行のXML文字列にしてから`robot_description`として渡すようにした。

5. **`spawn_entity`のタイムアウト(30秒)超過**: メッシュ解決やモデル読み込みに
   30秒以上かかる回があり、`Service /spawn_entity unavailable`で失敗。
   → `spawn_entity.py`に`-timeout 90.0`を追加。

6. **`gzserver`の多重起動によるポート衝突**: `pkill -9 gzserver`が期待通りに
   全プロセスを倒せず(原因未特定。プロセス名一致のはずだが再現あり)、
   `bind: Address already in use`で新プロセスが即死する事象が複数回発生。
   → 都度`ss -ltnp | grep 11345`でポート占有PIDを直接特定し`kill -9 <PID>`。

この段階で `joint_state_broadcaster` / `arm_controller` / `gripper_controller`
すべてが `Configured and activated` になり、`FollowJointTrajectory`アクション経由で
アームを目標関節角へ動かせることを確認した。

### アプローチ2: 摩擦・接触パラメータ/グリッパー幾何のチューニング

ここからが本題の「掴めない」問題への対応。

**手先姿勢の計算方法**: MoveIt 2の`move_group`をGazebo側に別途構築する時間が
無かったため、URDFに記載の関節オフセットから独自の簡易FK/IKを実装
(`gazebo/scripts/panda_fk_ik.py`)。joint1/3/5/7を固定してXZ平面内3自由度問題に
単純化し、`scipy.optimize.minimize`(Nelder-Mead)でjoint2/4/6を目標のhand位置
+真下姿勢に数値最適化。ready姿勢(`[0,-0.785,0,-2.356,0,1.571,0.785]`)で
FK結果(0.307, 0, 0.590)が実機TF実測値(0.307, -0.0000, 0.5874)と約3mm差(許容範囲)で
整合することでFKモデルを検証済み。

これによりプリグラスプ(手先z=0.628)・グラスプ(手先z=0.528)姿勢を計算し、
`FollowJointTrajectory`アクションで送ると**TF実測との誤差はゼロ**
(`world->panda_hand x=0.4500 y=-0.0000 z=0.5280`)——アーム制御自体は非常に正確。

**問題発覚**: グリッパーを0.04(全開)→0.015(閉)→0.0(全閉)まで閉じても
キューブの位置・向きが完全に無変化。`gz topic -e physics/contacts`で
フィンガー-キューブ間の接触が一度も出ない一方、フィンガー同士(全閉時)の
自己接触は観測できた → 接触検出パイプライン自体は生きているのに、
フィンガーとキューブの間だけ接触しない、という切り分けができた。

**原因調査1: STLメッシュ衝突の不安定性**:
`finger.stl`の実バウンディングボックスをバイナリSTLパーサで自前計測したところ
(local frame): x:[-0.0105,0.0105] y:[0,0.0264] z:[0.0001,0.0538]。
Gazebo Classic(ODE)は薄いSTL trimeshどうしの衝突判定が不安定であることが
知られているため、フィンガーのcollisionジオメトリを`<mesh>`から実測寸法の
`<box size="0.021 0.026 0.054">`に置き換えた(visualはmeshのまま)。
→ それでもキューブとの接触は検出されず。

**原因調査2: ODEのauto-disable(スリープ)**:
`gz model -i -m cube -w grasp_test`でキューブの実体情報を直接問い合わせたところ、
`link { ... enabled: false }` を確認。ODEは静止し続ける剛体を一定時間後に
自動的にスリープさせ、以降の接触計算をスキップすることがある。
→ ワールドファイルのキューブモデルに`<allow_auto_disable>false</allow_auto_disable>`
  を追加。再起動後`enabled: true`を確認。
→ それでもキューブとの接触は検出されず。

**幾何オーバーラップの直接検証**: `gz model -i -m panda`でフィンガーのリンク姿勢
(world座標+クォータニオン)とcollisionのローカルオフセットを取得し、Pythonで
クォータニオン回転を正しく適用して**フィンガーcollision boxの実ワールドAABB**を
算出、`gz model -i -m cube`で得たキューブAABBと突き合わせた結果:

```
leftfinger box AABB: x[0.4395,0.4605] y[-0.0410,-0.0150] z[0.4156,0.4696]
cube AABB:           x[0.4250,0.4750] y[-0.0250, 0.0250] z[0.3995,0.4495]
overlap per axis:    x=0.021m  y=0.010m  z=0.034m   (全軸で正=重なりあり)
```

**3軸すべてで最大1cm〜3.4cmの明確な幾何的重なりがあるにもかかわらず、
接触が一切検出されなかった**。これは「掴む位置がズレていた」という単純な原因では
説明がつかない、Gazebo Classicの接触検出パイプライン側の未解明の問題である
可能性が高い(box-box衝突自体は本来ODEで最も安定するはずの組み合わせであり、
実際フィンガー同士の自己接触は同じbox-box構成で検出できている)。

この時点でタイムボックス・ツール呼び出し予算の両方が上限に近づいたため、
原因の完全特定は断念し記録に切り替えた。

### アプローチ3: Gazebo grasp fix plugin等の補助手段

**未着手**。タイムボックスの都合でアプローチ1・2に時間を使い切ったため、
`libgazebo_grasp_fix.so`(Gazebo公式ではなく`sdformat`/`osrf`コミュニティ製の
補助プラグインで、指の間に物体が挟まったことをヒューリスティックに検出して
固定ジョイントを一時的に張る、いわば「掴んだふりを物理的に保証する」仕組み)の
導入は試していない。次にやるなら最有力の選択肢(§4参照)。

## 3. なぜGazebo Classicでの物理把持は難しいのか

実際にこのタスクで遭遇した要因を中心に整理する。

1. **URDFにGazebo用の情報が最初から欠けている**: MoveItのデモ用URDFには
   `<inertial>`が無い、`<ros2_control>`が無い、摩擦・接触パラメータが無い。
   RViz+mock_componentsのステージ1では物理演算をしないため困らなかったが、
   物理シミュレータでは全リンクに質量・慣性テンソルを補完しないと動かない。
   実測値ではなく概算値で埋めるしかなく、実機と挙動が乖離する。

2. **`package://`メッシュ解決という「ROSの外側」の変換レイヤー**:
   GazeboはROSパッケージの概念を知らず、`gazebo_ros`が`package://`→
   `GAZEBO_MODEL_PATH`探索という変換を裏で行っている。`gazebo.launch.py`を
   経由しない自作launchではこの変換を自分で再現する必要があり、素で使うと
   延々とオンラインのModelDatabaseへのフォールバックでスタックする
   (オフライン環境では特に深刻)。

3. **`gazebo_ros2_control`のURDF再パース経路が壊れやすい**:
   プラグイン内部で`robot_description`をコマンドライン引数文字列として
   再構築・再パースする実装になっており、改行を含む「普通に整形された」
   URDF/xacro出力を渡すと`rcl`の引数パーサが壊れる。これは今回のような
   複雑な多リンクロボットでは踏みやすい落とし穴で、URDFを1行に圧縮するという
   非直感的な対処が必要だった。

4. **接触物理はメッシュ形状に弱い**: STLの薄いtrimesh同士(特に指のような
   細長い形状)はODEの衝突検出で見逃されやすい。box等のプリミティブに
   置き換えるのが定石だが、今回はそれでも解決しなかった
   (下記5とも絡む複合要因の可能性)。

5. **剛体のスリープ(auto-disable)**: 静止した物体は一定時間後に物理更新から
   除外される。掴む対象が「テーブルの上でしばらく待機している」状態から
   始まる仕分けタスクのようなシナリオでは、気づかないうちに対象がスリープし、
   接触してもすり抜けることがある。`allow_auto_disable=false`で対策できるが、
   今回はこれだけでは解決しなかった(=単独の犯人ではなかった)。

6. **接触検出そのもののブラックボックス性**: 幾何的に明確な重なり(最大3.4cm)が
   あるにもかかわらず`physics/contacts`トピックに一切イベントが出ない、という
   今回の現象は、GUIなしのheadless実行・`gazebo_ros2_control`のposition
   command interfaceの内部実装(ODEのjoint motorとcollisionの相互作用)・
   mimic jointの実装など複数の要因が絡んでいる可能性があり、ログやトピックの
   観測だけでは完全な原因特定に至らなかった。**「動いているように見えても
   実際には掴めていない」ことを検出するには、関節角度やRVizの見た目だけでなく
   対象物体自身の座標を独立に確認する必要がある**、というのがこのタスクの
   最大の教訓。

7. **実効グリップ力・PIDゲイン・シミュレーション時間刻み**: 今回は接触自体が
   発生しなかったため確認できなかったが、一般に位置制御インタフェースの
   フィンガーはPIDゲイン次第で「柔らかすぎて滑る」「硬すぎて振動する」の
   どちらにも転びやすく、`max_step_size`(本タスクでは0.001s)を大きくしすぎると
   接触の貫通・発散が起きやすい。これらも本来チューニングが必要な軸である。

## 4. 次にやるなら何をすべきか

1. **`libgazebo_grasp_fix.so`(grasp fix plugin)の導入**: 指とキューブの間に
   一定条件(接近・接触ヒューリスティック)を満たしたら固定ジョイントを張って
   「掴んだこと」を物理的に保証する補助プラグイン。今回未着手のアプローチ3。
   接触検出自体が信頼できない場合の実務的な回避策として最有力。
2. **`gz topic -e .../pose/local/info`や`ContactManager`のC++/Pythonバインディングで
   より低レベルにAABB/接触判定をリアルタイム監視**し、`physics/contacts`
   トピックが本当に発火していないのか、DDS/gztransport側の購読タイミング
   問題なのかを切り分ける(今回は`gz topic -e`のCLIでの数秒間サンプリングに
   留まったため、常時記録するロガーを別プロセスで先に立ち上げてから
   グリッパーを閉じる、という順序に改善する余地がある)。
3. **MoveIt 2の`move_group`をGazebo向けにも構築**し、正式なIKソルバー
   (KDL/pilz等)でグラスプ姿勢を計算する。今回の自前FK/IKは位置は正確だったが、
   姿勢(特にfingertipオフセットの実測)に頼った推定が必要だった。
4. **Gazebo Ignition(gz-sim)やIsaac Simへの移行検討**: Gazebo ClassicはEOL済み
   (2025年1月)であり、公式にも新Gazebo(Ignition系)への移行が推奨されている。
   新エンジン(DART/Bullet featherstone)は接触安定性がODEより高いとされ、
   今回のような「幾何的に重なっているのに接触しない」問題は再発しにくい
   可能性がある。ただし`gazebo_ros2_control`相当のブリッジ(`ign_ros2_control`)
   の学習コストが別途発生する。

## 5. 実行しなかったこと・未検証事項(正直なリスト)

- **grasp fix plugin等の補助手段(アプローチ3)は完全に未着手**。
- **GUI(`gzclient`)による目視確認は一度も行っていない**(WSLg負荷回避のため
  headless運用に統一。数値ログのみで検証)。そのため「本当に指とキューブが
  視覚的に重なっているか」を目で見た確認はできていない(AABB計算による
  間接検証のみ)。
- **摩擦係数・接触剛性(kp/kd)・PIDゲインの体系的な掃引は行っていない**
  (今回は接触自体が起きなかったため、力学的なチューニングの効果を
  検証する段階に到達しなかった)。
- **`gazebo_ros2_control`のposition command interfaceがODEのjoint motorを
  どう実装しているか(ソースコードレベル)は未調査**。接触が検出されない
  根本原因として、この実装がkinematic的にモータードライブされたリンクを
  一部の衝突判定パスから除外している可能性を疑っているが、確証はない。
- **`allow_auto_disable`修正単体の効果測定は行っていない**(box collision化と
  ほぼ同時に適用したため、どちらがどこまで寄与したかは切り分けられていない)。
- **複数キューブ・複数回試行での再現性は未検証**(1個のキューブ・1回の
  グラスプ試行のみ)。
- **アームやシミュレーションのクラッシュ・異常終了時の後始末(gzserverの
  多重起動・ポート衝突)は手動対応に頼っており、自動化していない**。

## 6. 成果物ファイル一覧

- `gazebo/urdf/panda_gazebo.urdf.xacro`: Gazebo用Pandaオーバーレイ(慣性・ros2_control・collision box)
- `gazebo/config/panda_controllers.yaml`: controller_manager設定
- `gazebo/worlds/grasp_test.world`: テーブル・キューブ・状態publishプラグインを含むワールド
- `gazebo/launch/gazebo_grasp.launch.py`: 統合起動launch(headless)
- `gazebo/scripts/`: 検証用ヘルパースクリプト群(urdf_compact.py, panda_fk_ik.py,
  send_arm_goal.py, send_gripper.py, tf_lookup.py, check_model_states.py,
  check_joint_states.py, check_cube_pose.py, list_topics.py)
- `gazebo/logs/launch8.log`, `gazebo/logs/launch12.log`: 起動ログの抜粋
  (それぞれ「コントローラが初めて全部activateした回」「allow_auto_disable修正後の最終回」)
- `docs/gazebo_challenge_worklog.md`: 詳細な作業ログ(コマンド履歴・ハマりどころ)
