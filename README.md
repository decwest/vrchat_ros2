# vrchat_ros2

URDFで記述した移動ロボットを既存のVRChatワールドに持ち込み、ROS 2から走らせるためのプロジェクトです。Gazeboで使っている機体記述、コントローラー、Nav2のノードを共用し、実験者と参加者が同じワールドでロボットを観察できることを目指します。

主開発環境は **ROS 2 Lyrical** です。JazzyとHumbleも互換性の検証対象とします。初期構成では、この3環境で4パッケージをビルドし、両バックエンド向けに展開したURDFを `check_urdf` で検証しました。

## サンプルの機体記述を試す

現在は差動二輪のサンプル機 `diffbot` のXacroを展開できます。`backend:=vrchat` と `backend:=gazebo` で生成結果を比較すると、左右の車輪ジョイント、速度指令・状態インターフェース、LiDAR取付位置は共通で、選択するハードウェアプラグイン名だけが変わります。車輪半径・車輪間隔・ジョイント名は [controllers.yaml](ros2/vrchat_ros2_examples/config/controllers.yaml) から読み込みます。

ROS 2、colcon、xacroを導入した環境で、リポジトリ直下から実行します。

```bash
source /opt/ros/lyrical/setup.bash
colcon build --base-paths ros2
source install/setup.bash

model="$(ros2 pkg prefix --share vrchat_ros2_examples)/urdf/diffbot.urdf.xacro"
xacro "$model" backend:=vrchat -o /tmp/diffbot-vrchat.urdf
xacro "$model" backend:=gazebo -o /tmp/diffbot-gazebo.urdf
diff -u /tmp/diffbot-gazebo.urdf /tmp/diffbot-vrchat.urdf
```

差分には `gz_ros2_control/GazeboSimSystem` と `vrchat_ros2_control/VRChatSystem` が表示されます。ここで確認できるのは機体記述の生成までです。VRChat用ハードウェアプラグイン、仮想センサー、Unityのモデル生成ツールは今後実装します。

## リポジトリ構成

| ディレクトリ | 担当する機能 |
| --- | --- |
| [ros2/vrchat_ros2_control](ros2/vrchat_ros2_control) | `ros2_control` のハードウェアプラグイン。左右車輪の速度指令を受け、台車モデルから車輪の状態を返す。 |
| [ros2/vrchat_ros2_bridge](ros2/vrchat_ros2_bridge) | VRChatとの通信、ROSとUnityの座標変換、観測時刻の取り扱い。 |
| [ros2/vrchat_ros2_plugins](ros2/vrchat_ros2_plugins) | 差動二輪の運動モデルや、VRChat内の距離観測から `sensor_msgs/msg/LaserScan` を生成するセンサー処理。 |
| [ros2/vrchat_ros2_examples](ros2/vrchat_ros2_examples) | サンプル機のURDF/Xacroとコントローラー設定。 |
| [unity/VRChatROS2](unity/VRChatROS2) | 展開済みURDFからアバター上のロボットを生成するUnityパッケージ。`Editor/` に生成ツール、`Runtime/` に組み込み用PrefabとAnimatorを置く。 |

## 最初に実現する実験

1. 研究室のロボットのURDFから、車体の外観とセンサー取付位置を反映したアバター用モデルを生成する。
2. 実験者が対応アバターで既存ワールドに入室する。実験者が横を歩いても、ロボットは自分の位置と向きを保って走行する。
3. Nav2の速度指令を既存の `diff_drive_controller` で車輪指令に変換する。車輪状態からオドメトリを更新し、ロボットの `laser_link` で観測した壁や人を `/scan` に反映する。
4. 参加者が通路を横切ると、その観測に応じてNav2が減速・停止または迂回する。RVizの記録と、別の参加者から見えた停止位置を比較する。

ツクヨミを含む既存ワールドへの通常の入室を想定しています。新しいワールドに移るときは、その場所の地図や初期姿勢を設定し、機体の記述とROS 2側のアプリケーションを再利用します。
