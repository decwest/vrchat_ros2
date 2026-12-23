# センサーと位置・姿勢の検証

最初の課題は、**実験者が動いても、停止中のロボットから見える景色と機体の座標が変わらないこと**を確かめることです。次にロボットだけを動かし、姿勢、距離、映像が同じ移動を示すかを調べます。

| 観測 | 状態 | ROS 2に渡すもの |
| --- | --- | --- |
| 前方の2D距離 | diffbotで動作確認済み | `/scan`、`laser_link` |
| VRChat内での機体の位置・姿勢 | [2方式の比較](pose_results.md)からシェーダーを採用 | [PosePublisher](pose_publisher.md)から `/vrchat/pose`、`vrchat_world` |
| RGB・深度 | [80 × 60 pxで走行試験済み](camera_trial.md) | `Image`、`CameraInfo`。[光学フレームのTFと色付き点群](points.md)も利用可能 |
| 全周観測・プレイヤー検出 | 未検証 | 死角と更新性能を評価してからNav2に接続 |

[Phase 5の前方監視](front_monitor.md)では、19方向のOSC受信をWindows側で計測し、継続して更新されるRGB-Dの点群をNav2の減速・停止判断に使います。

## Phase 7.5　2種類のLaserScan

[一括起動](lifecycle.md)でセンサー付き機体のURDFを渡します。既存のRGB-D付きHybridはそのまま使えます。ROS 2のイメージは更新してください。

| 入力 | PR2 | カステラちゃん（共通Xacroの例） | RViz2 |
|---|---|---|---|
| VRCRaycast | `/base_scan` | `/lrf_1/scan` | Scan・オレンジ |
| RGB-D | `/vrchat/camera/depth/scan` | `/camera_2/depth/scan` | Depth scan・水色 |

距離計のみに対応したBurgerなどでは上段だけを使用します。両スキャンともReliable、Volatile、履歴1件で、Best Effortの購読にも対応します。画像と点群のQoSは従来どおりです。

### 静止中の観測

RGB-D付きの機体では、モデルに設定したカメラの新しい深度画像ごとに中央2行をカメラ取付リンクのXY平面へ投影します。画像の右が負角、左が正角です。各等角度区間で最も近い有効点までの平面距離を採用します。画素の奥行き上限は光軸方向の値なので、斜めの測距値はこれを超えることがあります。無効な方向はNaNです。深度画像と同じタイムスタンプを使い、入力が止まれば配信も止まります。

PR2は水平画角90°、160×120で125方向です。頭部の傾きもTFに含まれます。台座と観測高さや向きが異なり、床や天井が映る場合があります。点群や台座LiDARを自動で置き換えたり、Nav2の停止判定に混ぜたりはしません。

### 距離計の診断

一括起動したコンテナ内で次を実行します。後半2行はPR2の例です。

```bash
source install/setup.bash
ros2 run vrchat_ros2_bridge sim status
ros2 topic echo /base_scan --once
ros2 topic hz /vrchat/camera/depth/scan
```

`/diagnostics` の `scan_state` は初回受信前が `waiting`、直近の更新が期限内なら `receiving`、期限切れなら `stale` です。`scan_hits`、`scan_misses`、`scan_unknown` は順に有限距離、最大距離相当、未受信・期限切れ・近すぎる方向の数です。合計は19です。静止中は `/base_scan` が届かずechoが待ち続ける場合があります。

更新停止だけでは通信断と静止を区別できません。`scan_age_s` と `scan_ttl_s`（既定0.25秒）を比較し、機体の固定応答 `lock_age_s` や、カメラ搭載時の `depth_age_s` も確認してください。セッションの `ready` は全方向に有効な距離があることを保証しません。

### 静止時の検証条件

LyricalのPR2 Sensors用URDFに、光軸方向2 mの平面を表す一定深度と、正面1方向のOSC応答（Ratio 0.4）を入力しました。機体をPAUSEDにした3秒間の模擬試験では、台座のスキャンは1件、頭部の深度スキャンは83件（各125方向）でした。これは入力頻度に依存する例です。全画素を無効にすると深度スキャンの全方向がNaNになり、入力停止後は再配信されませんでした。VRChat内の実測値とは区別してください。

Docker内の `python3 tests/ros_plugins.py` は同じ深度の連続フレームから新しいスキャンが生成されることを検査します。`python3 tests/ros_lifecycle.py` は台座の値が期限切れになることを検査します。`--viewer rviz` または `--viewer rviz_panel` を後者に追加すると対応するGUIの購読と終了も確認できます。

## VRCRaycastの2D距離計

[Editorの生成処理](../unity/VRChatROS2/Editor/RobotInstaller.cs)は `laser_link` に19本のRayを取り付けます。計測対象は `Hit Worlds` のコライダーです。見えている面とコライダーの位置は異なる場合があります。

| 項目 | 仕様 |
| --- | --- |
| 配列 | 右から左へ−90°〜+90°、10°間隔。`ranges[9]` が正面 |
| OSC | `/avatar/parameters/VRCROS_R00_Ratio` 〜 `VRCROS_R18_Ratio`（Float） |
| 有効距離 | `0.02 m ≤ 5 m × Ratio < 5 m` のとき、その距離を返す |
| `+Inf` | `Ratio = 1`。`Snap To End` での未ヒットと最大距離ちょうどのヒットを区別できない |
| `NaN` | 未受信、期限切れ、0.02 m未満。空き領域と判断しない |
| 更新 | 有効な比率を受信したときだけ配列を生成。ビームごとの保持時間 `scan_ttl` は既定0.25秒 |

[OSCの出力](https://docs.vrchat.com/docs/osc-avatar-parameters)はパラメーターの変化に応じて届きます。[受信処理](../ros2/vrchat_ros2_bridge/vrchat_ros2_bridge/node.py)の20 ms周期はセンサーの計測周期を示しません。静止して値が変わらなければ、新しいスキャンが届かないことがあります。

[距離バッファ](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/scan.py)は単調時計で各値の経過時間を管理し、アバター変更時には記録を破棄します。`header.stamp` はROS側で配信処理を行う時刻です。配列には異なる時点の観測が混在し、最初のRayの計測時刻や全19方向の同時計測は保証できません。

[2026-12-12の走行記録](../README.md#走行記録)では、左旋回後に約0.597 m進むと正面距離が1.617 mから1.020 mに縮まり、後退後は1.615 mに戻りました。これは壁との相対距離の変化を裏付けます。ワールド絶対座標の精度はこの結果だけでは評価できません。

### 拡張する場合

[VRCRaycastの公式仕様](https://creators.vrchat.com/avatars/avatar-components/raycast/)では、アバターあたりの上限はFinalIKと合わせて80個です。全方位移動では真横や後方も見る必要があります。候補は全周36本（10°間隔）と、取付位置の異なる3台に各19本を配分する構成です。既存の使用数、死角、移動時の欠測率、描画負荷を比べます。

プレイヤー検出はRayのバージョン1.1以降と対応する衝突モードで別に試験します。協力者のいる環境で壁だけの計測と比較し、検出した距離だけで人と壁を分類できるとは仮定しません。

## 機体の位置・姿勢を独立に測る

[現在の送信値](architecture.md)を読み返すだけでは、VRChatで生じた表示のずれを検出できません。`base_link` を対象に、次の方式を比較しました。[計測手順](pose_trial.md)と[実際の走行結果](pose_results.md)を参照してください。

| 候補 | 取得方法 | 確認する点 |
| --- | --- | --- |
| シェーダー | 機体に固定した描画用オブジェクトの `unity_ObjectToWorld` から位置と基底を読み、画素に符号化してPC側で復号する | プレイヤーのカメラ姿勢との取り違え、描画の省略、スケール、画面効果、破損フレームの検出 |
| ContactとOSC | 実験原点に固定した受信側に対して、機体上の送信点の相対位置を測る。前後2点を識別できれば平面の向きも求められる | 有効範囲、点の取り違え、両点の時刻差、静止時の無更新、座標精度 |

[Box形状と面からの距離](https://creators.vrchat.com/releases/release-3-10-4/)はSDK 3.10.4、[送信点の相対位置を含む追加パラメーター](https://creators.vrchat.com/releases/release-3-10-6/)は3.10.6で追加されました。試作時の3.10.3で確認したのはRayによる距離計測です。Contactの相対座標をワールド座標に変換するには[受信側の位置と向き](https://creators.vrchat.com/common-components/contacts/)も必要です。

### 評価手順

1. Unityの検証シーンで既知の位置・角度を与え、復号値と直接読めるTransformを比較します。計測点から機体基準への取付変換を適用し、軸、符号、単位を確認します。
2. VRChatで原点を固定します。機体を止めたまま実験者だけが横に歩き、視線を変えます。機体の座標に実験者の動きが混ざらないか、欠測で静止して見えていないかを確認します。
3. 実験者を止め、機体を1 m前進、左90°旋回、短距離往復させます。開始時の機体姿勢を共通の原点に変換し、同じ時点のオドメトリと観測を比較します。観測の時刻が分からなければ停止区間を使います。
4. 位置差、角度差、受信間隔、欠測、再固定時のずれを記録します。同期していない時計の差を片道遅延と解釈しません。欠測区間にオドメトリを補って観測成功として扱いません。

計測できる座標系と精度を明記できるまでは、観測値は評価用とします。`/ground_truth/pose` の採用はこの検証後に判断します。別の参加者から見える姿勢の一致は別試験です。

## RGBとRGB-D

カステラちゃんへの導入に向け、diffbotの前方1視点を[カメラ版](camera_trial.md)で試験しました。機体に同じ画角のCameraを2台重ね、姿勢マーカーと同じ画面から読み取ります。

```text
機体に固定したCamera → 色・深度のRenderTexture → ローカル画面のパネル
  → Windows側で復号 → UDP 9010 → ROS 2
```

[ローカルアバターのCamera](https://creators.vrchat.com/avatars/whitelisted-avatar-components/whitelisted-avatar-components/)で取得できます。[Spout版](spout.md)では手持ちカメラにだけパネルを描き、操作画面を閉じたまま姿勢とRGB-Dを取得できます。

| 検証段階 | 判断材料 |
| --- | --- |
| RGB | 静止した機体の前に目印を置く。視線を動かしても画角が保たれ、機体を旋回したときだけ目印が移動するか確認する。 |
| 深度 | 既知の複数距離にある正面向きの平面で中央・周辺の誤差を測る。欠測、透明物体、輪郭、色変換による影響を記録する。 |
| RGB-D | RGBと深度の画素位置、視野角、解像度、対応する時刻を照合する。受信フレーム率、欠落率と描画負荷も測る。 |

色画像は `rgb8`、深度は [REP-118](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst) に沿った `32FC1` です。深度はカメラ光学軸方向の距離（m）で、無効値は `NaN` です。各画像に対応する `CameraInfo` を配信し、右・下・前を正のx・y・zとする光学フレームを指定します。両画像のROS時刻は同一ですが、両カメラの描画時刻には差があり得ます。

[開発計画](roadmap.md) · [プラグイン設計](plugins.md) · [README](../README.md)
