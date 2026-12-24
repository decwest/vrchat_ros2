# URDFでカメラを設定し、色付きの機体を確認する

2026-12-16に、diffbotのRGB-D設定を共通化しました。別の検証として、カステラちゃんの外観をUnity Editorに読み込みました。以下の2つのメニューは用途が異なります。

| Unityの Tools → VRChat ROS 2 | 入力 | 出力 |
| --- | --- | --- |
| Create configured Spout avatar from URDF | 展開済みdiffbot URDF | 機体カメラと走行系を持つローカルテスト用アバター |
| Preview mesh URDF in scene | メッシュを参照するURDF | シーン内に外観だけを再現したGameObject |

## カステラちゃんの外観

検証対象は [ytlab_castella の main、df336bf](https://github.com/Takahashi-Lab-Keio/ytlab_castella/tree/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules) です。モデルのファイルは元のリポジトリから取得してください。

1. 作業用のUnityプロジェクトに[パッケージ](../unity/VRChatROS2/package.json)を追加し、空のシーンを用意します。
2. **Preview mesh URDF in scene** を実行し、[ytlab_castella_modules/urdf/urdf.urdf](https://github.com/Takahashi-Lab-Keio/ytlab_castella/blob/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules/urdf/urdf.urdf) を選択します。親パッケージのフォルダー名とメッシュ・画像の相対位置を保ちます。
3. 生成されたルートを選択してSceneビューでFを押します。メッシュ、材質、テクスチャはプロジェクト内の `Assets/VRChatROS2_Preview_…` に保存されます。元ファイルを更新した場合は再生成します。

[プレビュー処理](../unity/VRChatROS2/Editor/MeshPreview.cs)はリンクの親子関係と各visualのxyz・rpyを反映します。STLはscaleを適用し、ROSの前・左・上をUnityの前・左・上に変換して三角形の頂点順を反転します。ルートの `base_footprint` から `base_link` までの高さは0.243 mです。

- 外装は `body_panels`、天板・スカート・LiDARカバーは共有材質 `top_board`、筐体フレームは `anodized_aluminum` です。顔は [face.dae](https://github.com/Takahashi-Lab-Keio/ytlab_castella/blob/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules/urdf/meshes/face.dae) のUVとURDF指定の `castella_neutral.png` を使います。
- Unity 2022.3.22f1の[描画試験](../tests/unity/MeshPreviewCheck.cs)で13個のvisual、743,098三角形、外形約0.82 × 0.50 × 0.84 m（前後・左右・高さ）を確認しました。この原寸プレビューから[軽量版の作成とローカル走行](castella.md)に進みました。
- 現在の対象は同一パッケージ内のバイナリSTL、単一の固定パネルを表すZ_UP・メートル単位のDAE、不透明RGBAとPNGです。全visualに名前付き材質が必要です。複数ノードのDAE、関節アニメーション、衝突形状の再現は対象外です。

## 同じカメラ設定でdiffbotを動かす

[diffbot.urdf.xacro](../ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro) の `camera_link` と `<gazebo reference="camera_link">` の `rgbd_camera` を使います。[カステラちゃんのXacro](https://github.com/Takahashi-Lab-Keio/ytlab_castella/blob/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules/urdf/castella.urdf.xacro) と同じ水平画角の指定方法です。ROS 2とUnityが同じ展開済みURDFを読みます。

| Xacro引数 | 既定値 | 単位・制約 |
| --- | --- | --- |
| `camera_xyz` / `camera_rpy` | 各 `0 0 0` | `laser_link` 基準のmとrad。前・左・上 |
| `camera_width` | 80 | 80または160、縦は60または120 |
| `camera_hfov` | 1.3121067481206794 | 水平画角、rad。既定の垂直画角は60° |
| `camera_near` / `camera_far` | 0.05 / 8 | 0.05 ≤ near < far ≤ 8 m |

### 1. WSL 2でURDFを生成

リポジトリ直下で実行します。例はカメラの位置をずらし、左へ0.3 rad回した検証モデルです。

```bash
docker build -t vrchat-ros2 .
docker run --rm vrchat-ros2 xacro ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro \
  backend:=vrchat camera_width:=160 camera_hfov:=1.518 camera_near:=0.4 camera_far:=7.8 \
  'camera_xyz:=0.04 0.02 0.1' 'camera_rpy:=0 0 0.3' > configured.urdf
```

`backend:=gazebo` の出力も同じリンク・センサーを持ちます。Dockerビルドで両方のURDFを検査し、ハードウェアプラグイン名以外の差があれば失敗します。Gazebo本体での描画と配信は未検証です。

### 2. Unityで生成

[アバター作成手順](diffbot_trials.md#1-windowsでテスト用アバターを作る)で **Create configured Spout avatar from URDF** を選び、上記の `configured.urdf` を指定します。Build & Testで `(ROS 2 Configured)` を装着し、OSCと[Spout](spout.md)を有効にします。従来のメニューは既存の取付位置と画角を使います。

### 3. ROS 2で起動

WSL 2で次を実行します。別途 `pose_publisher` や光学フレームの静的TF配信を起動する必要はありません。

```bash
docker run --rm --name vrchat-view -v "$PWD/configured.urdf:/ws/configured.urdf:ro" \
  -p 127.0.0.1:9001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2 \
  bash -lc 'source /ws/install/setup.bash && exec ros2 launch vrchat_ros2_examples diffbot.launch.py model_file:=/ws/configured.urdf observations:=true compensate_yaw:=true osc_host:=host.docker.internal listen_host:=0.0.0.0'
```

WindowsのPowerShellで実際の送信元名を指定します。

```powershell
python tools/shader_stream.py --spout VRCSender1 --urdf configured.urdf --publish 9010
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 tools/camera_topics.py --large --points --seconds 10'
```

2行目は別端末で実行します。終了時は読み取りとコンテナーを停止し、Spout Streamをオフにします。[RViz2の起動例](points.md)を使う場合も同じURDFをマウントし、`observations:=true` を指定したときは受信ノードの二重起動を避けます。

### 検証範囲

[Unityの検証](../tests/unity/ConfiguredCheck.cs)では取付位置が (−0.02, 0.10, 0.04) m、垂直画角70.85704°となり、色と深度の焦点距離は[ROS 2のCameraInfo](../tests/ros_model.py)と同じ84.33926 pxでした。0.5〜7.5 mの平面で最大差1 mm、赤い目印の540画素で色と深度の位置が一致しました。新しい設定のVRChat実走は未検証です。

1台のRGB-Dを対象にし、取付姿勢は固定ジョイントで表します。配信時の解像度がURDFと異なると画像・点群を止めて姿勢だけを配信します。同じ解像度で画角の異なる取り違えは転送データから判定できないため、必ず同じファイルを使ってください。カステラちゃんのD555の896 × 504、遠端9 mにはまだ対応していません。VRChat用の設定と実機との差を明示したうえで、今後対応を進めます。

[README](../README.md) · [開発計画](roadmap.md)
