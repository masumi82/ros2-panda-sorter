# ros2-panda-sorter — Panda(Franka)アームで色別キューブ仕分け

ROS 2 Humble + MoveIt 2 + `pymoveit2` で、**テーブル上の色付きキューブ3個を
色ごとに決まったトレイへ完全自動で仕分ける**ピック&プレイスのプロジェクトです。
アームは7自由度のPanda(Franka)、駆動はros2_controlのモックハードウェア
(指令どおりに関節が動くシミュレーション)、可視化はRVizです。

> 最終成果: **3/3個を正しい色のトレイへ仕分け(スキップ0)**。
> 詳細は [docs/sorter_result.md](docs/sorter_result.md) を参照。

学習テーマ(移動ロボットとは別ジャンルのROS): 逆運動学と軌道計画(MoveIt 2 / OMPL)、
プランニングシーンと衝突回避、ros2_control(モックハードウェア)とコントローラの構造、
グリッパー制御と物体のattach/detach。

## 何ができるか

- `scripts/run_sorter.sh` の1コマンドで「既存デモ停止 → MoveItデモ起動 →
  起動完了待ち → 3キューブ連続仕分け → レポート出力」まで全部やる
- キューブは「掴む」= プランニングシーン上の衝突オブジェクトをグリッパーへattach、
  「置く」= detach、というMoveIt標準のピック&プレイス表現で扱う(ステージ1)
- 軌道計画が一過性に失敗してもリトライ(最大3回試行)で吸収し、それでも失敗した
  キューブはスキップして次へ進む。終了時に成功数・スキップ・各キューブの
  最終座標をMarkdownレポート(`~/ros2_ws/sorter_report/report.md`)へ出力

## システム構成

```mermaid
flowchart LR
    MoveGroup["move_group (MoveIt 2)<br>+ ros2_control (mock hardware)"]
    RViz["RViz<br>プランニングシーン可視化"]
    Sorter["sorter_node<br>(本リポジトリのノード, pymoveit2)"]
    Scene["config/scene.yaml<br>テーブル・キューブ・トレイ座標(正解表)"]

    Scene -- "起動時に読込" --> Sorter
    Sorter -- "move_to_pose / attach / detach<br>(アクション・サービス)" --> MoveGroup
    MoveGroup -- "プランニングシーン" --> RViz
    Sorter -- "report.md" --> Report["~/ros2_ws/sorter_report/report.md"]
```

自作は実質1ノード(`sorter_node`)+設定ファイル(`config/scene.yaml`)。
土台(move_group、コントローラ、RViz)は`moveit_resources_panda_moveit_config`の
公式デモ設定をそのまま使う。

## 仕分けシーケンス(1キューブあたり)

```mermaid
flowchart LR
    Open["グリッパー開"] --> Approach["キューブ上空へ移動"] --> Grasp["降下"]
    Grasp --> Close["グリッパー閉 + attach"] --> Lift["持ち上げ"]
    Lift --> PlaceApproach["対応色トレイ上空へ移動"] --> Place["降下"]
    Place --> Detach["detach + グリッパー開"] --> Retreat["退避"]
```

失敗時は同じステップを最大3回まで試行(初回+リトライ2回)。それでも失敗したら
そのキューブをスキップし、退避move専用にホーム姿勢へ復帰してから次のキューブへ進む。

## クイックスタート

```bash
# 前提: ROS 2 Humble + moveit / moveit-resources-panda-moveit-config / ros2-control 導入済み、
# pymoveit2をソース導入・ビルド済み(手順は docs/setup.md 参照)
export ROS_DOMAIN_ID=42   # 必須。同一マシン上の他プロジェクトとのトピック混線を防ぐ
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml
cd ~/ros2_ws/src && git clone <このリポジトリ> ros2-panda-sorter
ln -s ~/ros2_ws/src/ros2-panda-sorter/panda_sorter ~/ros2_ws/src/panda_sorter
cd ~/ros2_ws && colcon build --packages-select panda_sorter --symlink-install
source install/setup.bash

# 一発実行(既存デモ停止→起動→起動完了待ち→3個仕分け→レポート出力)
bash src/ros2-panda-sorter/scripts/run_sorter.sh
```

観戦したい場合は別ターミナルでRVizを開いてください(`demo.launch.py`が自動で
RVizも起動しますが、手動で追加確認したい場合):

```bash
export ROS_DOMAIN_ID=42
rviz2
```

## 検証結果

- 判定: 3/3個を正しい色のトレイへ仕分け(スキップ0)。判定ロジック・突き合わせ結果・
  実測ログ・チューニング内容・実行しなかった経路まで、詳細は
  [docs/sorter_result.md](docs/sorter_result.md) を参照
- エビデンス:
  - 仕分け動画(18秒): [docs/images/evidence_sorter_run.mp4](docs/images/evidence_sorter_run.mp4)
  - 運搬中(attach中のキューブは紫色で表示される): ![運搬中](docs/images/evidence_sorter_grasp.png)
  - 仕分け前後: [before](docs/images/evidence_sorter_before.png) / [after](docs/images/evidence_sorter_after.png)

## リポジトリ構成

| パス | 内容 |
|---|---|
| `panda_sorter/` | ROS 2パッケージ(ament_python)。`sorter_node`(統合ノード)、`poses.py`(姿勢計算、純粋関数)、`sequencer.py`(仕分け状態遷移、純粋クラス) |
| `panda_sorter/test/` | pytest(`poses.py`/`sequencer.py`のユニットテスト) |
| `config/scene.yaml` | シーン定義(テーブル・キューブ3色・トレイ座標)=検証時の正解表 |
| `scripts/run_sorter.sh` | 統合実行スクリプト(既存デモ停止→起動→起動完了待ち→3個仕分け) |
| `docs/setup.md` | 環境構築とPanda疎通確認の手順・ハマりどころ |
| `docs/sorter_result.md` | 検証結果(判定・実測・チューニング・未実施経路) |
| `docs/specs/` `docs/plans/` | 設計書・実装計画 |

## 教訓ハイライト

実際に踏んだ罠と対策の完全版は [docs/sorter_result.md](docs/sorter_result.md) の
「チューニング・ハマりどころ」にあります。代表例:

1. **`pymoveit2`同梱のPanda定義は別のMoveIt config前提**(グループ名`arm`/`gripper`)。
   実際に使う`moveit_resources_panda_moveit_config`のSRDFは`panda_arm`/`hand`で不一致
2. **`ROS_DOMAIN_ID`を分けないと同一マシン上の他プロジェクトとトピックが混線する**
   (別プロジェクトのlatchedな`/robot_description`をcontroller_managerが誤って掴む)
3. **グリッパーのアクション名もライブラリのデフォルトと実際のコントローラ名が不一致**
   だと、正規経路が使われず「掴んだ扱いなのに実は掴んでいない」状態になりうる
4. **同じノードを2つのexecutorに同時登録すると非決定的にハングする**。
   バックグラウンドexecutorを廃止し、spinを1箇所に統一して解決
5. **`is_closed`は「閉じ動作の完了」を意味しない**(`not is_open`の意味)。
   `/joint_states`の実測値収束を直接見る方式に変更
6. **OMPLのサンプリングベース計画は同じ姿勢間でも一過性に失敗しうる**。狭い通路には
   直線経路(Cartesian path)の方が安定する

## ライセンス

Apache-2.0(`panda_sorter/package.xml` / `setup.py` の宣言に合わせて統一。前プロジェクト
`ros2-auto-mapper` はMITだが、本リポジトリはApache-2.0)
