# Phase 7　URDFからHybridアバターを作る

TurtleBot3 Burger、PR2、WHILL CR2、カステラちゃんを共通の手順でPC版VRChatへ導入します。まずWindows上でこのリポジトリのルートに移動します。成果物はリポジトリの外に置きます。

## Burgerで始める

以下はセンサーなしの例です。[Gazebo共通Xacroとセンサーの選択](plugins.md)では同じHybridメニューを使い、変換済みURDFからROS 2の走行方式も自動選択できます。

Python 3.12、Unity 2022.3.22f1、Avatars SDK 3.10.7で確認しました。WindowsのPowerShellで専用のPython環境を作ると、ほかのプロジェクトの依存関係に影響しません。以下は `python` がPython 3.12を指している場合の手順です。

```powershell
python -m venv ../burger-env
$python = "../burger-env/Scripts/python.exe"
& $python -m pip install numpy pymeshlab==2025.7.post1 xacro==2.2.0
& $python samples/turtlebot3_burger.py ../robots-lite
```

[サンプル](../samples/turtlebot3_burger.py)は[ROBOTISの固定リビジョン](https://github.com/ROBOTIS-GIT/turtlebot3/tree/0def6a8d61f169a5727846a6aa7d79ebf4406b0a/turtlebot3_description)からURDF、STL 4点、ライセンスをダウンロードし、各ファイルのSHA-256を確認して変換します。外部モデルはこのリポジトリに同梱しません。出力は `../robots-lite/turtlebot3_description/urdf/turtlebot3_burger.urdf` です。再実行時は新しい出力先を指定します。

1. Unityの作業用コピーに[パッケージ](../unity/VRChatROS2)を導入し、メニューに1枠空きのあるロボット未搭載のアバターを選びます。
2. **Tools → VRChat ROS 2 → Create Hybrid avatar from mesh URDF** から変換後のURDFを選びます。元アバターを無効にし、別シーンに保存してPC向けBuild & Testを実行します。
3. SDK Test Avatarsから装着し、**Expressions → Burger → 固定・実演 → 固定** を選びます。最初は機体メニューのOSCをオフにします。1階層戻って前進、旋回、STOPを試します。終了時は「追従に戻す」を選びます。

## PR2

Burgerと同じPython環境とGitを使います。Burgerのモデルを先に生成する必要はありません。

```powershell
& $python samples/pr2.py ../robots-lite
$model = "../robots-lite/pr2_description/urdf/pr2.urdf"
& $python tools/bringup.py $model --dry-run
```

[PR2サンプル](../samples/pr2.py)は[固定リビジョンのpr2_description](https://github.com/PR2/pr2_common/tree/9a8e4fbcf66523ca14faf651c23513ee1ac29ccb/pr2_description)を一時取得し、ROS 1のXacroを展開します。上流のSTL版に独自の白・青・銀・濃灰の配色を適用し、背面の蛇腹と加速度計の箱形状を省略します。出典と上流のパッケージ情報は出力先の `SOURCE.txt` と `upstream-package.xml` に保存します。モデルは同梱しません。

Unityでは上記のHybrid作成メニューで `$model` のファイルを選びます。Expressions → PR2 からカステラちゃんと同じ全方向移動を使えます。肘を曲げて両手を少し内向きにした固定姿勢です。センサーや腕の制御は含みません。ROS 2から操作する場合は[一括起動](lifecycle.md)にも同じURDFを指定します。

### PR2にLiDARとRGB-Dを追加する

同じサンプルで `--lidar` と `--rgbd` を個別に選べます。両方を使う場合は次のように生成します。

```powershell
& $python -m pip install SpoutGL==0.1.2
& $python samples/pr2.py ../pr2-sensors --lidar --rgbd
$model = "../pr2-sensors/pr2_description/urdf/pr2.urdf"
```

UnityでこのURDFから別のHybridを作り、Build & Testで装着します。[RViz2用イメージ](rviz.md)を用意し、VRChat本体のOSCとSpout Streamを有効にしてから `& $python tools/bringup.py $model --rviz` を実行します。機体の固定後、PAUSEDのままで観測できます。

| 観測 | 取り付け位置・仕様 | ROS 2 |
|---|---|---|
| LiDAR | `base_laser_link`、前方180°を10°間隔で19本、0.02〜5 m | `/base_scan` |
| RGB-D | `wide_stereo_l_stereo_camera_frame`、水平90°、160×120、0.1〜8 m | `/vrchat/camera/color/image_raw`、`/vrchat/camera/depth/image_raw` |
| 色付き点群 | `vrchat_camera_optical_frame` | `/vrchat/camera/points` |

台座のGazebo Classic `ray` と頭部の広角左カメラを選択しています。深度は左カメラの視点でUnityが描画します。左右画像からの視差計算は行いません。LiDARは値が変わった方向だけOSCが届くため、静止時はスキャンが途切れることがあります。

### ほかのロボットにも固定姿勢を指定する

`tools/prepare_robot.py` に例えば `--joint shoulder_joint:=0.6 --joint lift_joint:=0.10` を追加します。展開後の関節名を使い、回転はrad、直動はmで指定します。1件でも指定すると、全可動関節を固定します。未指定の独立関節はゼロ、mimic関節は連動元と倍率・オフセットから求めます。重複、範囲外、連動先への直接指定、未対応の関節形式はエラーになります。

元のURDFは変更せず、関節のローカル軸に沿った変位を出力URDFのoriginに反映します。UnityとRViz2で同じリンク座標系を使えるため、固定姿勢の表示にjoint_statesは不要です。自己干渉は自動判定しません。

## Unityを開く前にROS 2との接続経路を試す

任意の確認手順です。上のPowerShellで距離計付きの機体を別の出力先に生成し、Docker DesktopのLinuxコンテナ内で模擬OSCと通信します。VRChatへのログインやアバター操作は不要です。

```powershell
& $python samples/turtlebot3_burger.py ../robots-scan --lidar
docker build -t vrchat-ros2:desktop .
$model = (Resolve-Path ../robots-scan/turtlebot3_description/urdf/turtlebot3_burger.urdf).Path
docker run --rm -v "${model}:/model.urdf:ro" vrchat-ros2:desktop bash -c 'source install/setup.bash && check_urdf /model.urdf && python3 tests/ros_plugins.py /model.urdf'
```

`PASS: ROS/OSC round trip` が出れば前進指令、オドメトリ、OSC出力、模擬距離計の読み取りまで通っています。この検査には距離計が必要です。Unityでも距離計を使うときは `robots-scan` 側のURDFを選び、[一括起動](lifecycle.md)にも同じファイルを渡します。

2026年12月23日に新規の作業コピーとPython 3.12.14の仮想環境から両方の生成を確認しました。どちらも154,434三角形から29,994三角形に削減され、距離計付きはLyricalで上の検査に合格しました。

## 手元のモデルを同じ方法で変換する

[共通変換ツール](../tools/prepare_robot.py)の入力は `パッケージ名/urdf/ファイル名` です。出力は `出力先/パッケージ名/urdf/指定名.urdf` です。同じ出力先の既存パッケージは上書きしません。以下はそれぞれ独立した例です。

```powershell
# ROBOTISのソースを既に持っている場合。拡張子が.urdfでもXacroを使用
python tools/prepare_robot.py ../turtlebot3/turtlebot3_description/urdf/turtlebot3_burger.urdf ../local-lite --name turtlebot3_burger --menu Burger --xacro

# WHILL_CR2_clean_URDF.zipを展開し、package://形式のバスケットなし標準版を使用
python tools/prepare_robot.py ../whill_cr2_clean_description/urdf/whill_cr2_clean.urdf ../robots-lite --name whill_cr2 --menu WHILL

# カステラちゃんの元モデル
python tools/prepare_robot.py ../ytlab_castella/ytlab_castella_modules/urdf/urdf.urdf ../robots-lite --name castella --menu Castella --drive omni
```

Unity側は上記と同じです。`--menu` がExpressionsの表示名になります。入力モデルの取得と利用条件の確認は各自で行ってください。`--xacro` は信頼できる入力にのみ使います。ROSパッケージの検索を伴うXacroは必要な環境で事前に展開してください。

## 操作とROS 2

- `--drive differential`（既定）ではメニューから横移動を除きます。`--drive omni` は横移動も可能です。車輪の角度や接地力は計算しません。
- [Hybridの操作方法](hybrid.md)を共用します。外部制御はPilotまたはROS 2の片方だけを起動します。
- ROS 2から動かすには、VRChat本体のOSCを有効にし、追従中に機体メニューのOSCもオンにします。静止してから次のコマンドで起動します。ブリッジは起動すると固定を指令します。外部制御中の停止はROS 2側で行ってください。障害物の自動検出はありません。

```powershell
docker build -t vrchat-ros2:mesh .
docker run --rm -it --name mesh-robot vrchat-ros2:mesh bash -c 'source install/setup.bash && ros2 launch vrchat_ros2_examples sync.launch.py drive:=differential osc_host:=host.docker.internal'
```

別の端末からコンテナ内の `/cmd_vel`（TwistStamped）に時刻付き指令を送ります。ROS 2側にも同じ走行方式を指定してください。カステラちゃんは `drive:=omni` です。差動走行時は横速度を含む指令全体を拒否して停止します。機体メニューの設定はROS 2へ自動転送されません。

## 検証した範囲

| 機体 | 元の三角形数 | 軽量版 | Unityの描画メッシュ数 | 幅 × 高さ × 奥行き（概算） |
|---|---:|---:|---:|---|
| Burger | 154,434 | 29,994 | 2 | 0.18 × 0.19 × 0.14 m |
| PR2（STL版） | 27,561 | 27,561 | 4 | 0.82 × 1.44 × 0.98 m |
| WHILL CR2 | 470,702 | 29,901 | 22 | 0.55 × 0.86 × 0.99 m |
| カステラちゃん | 743,098 | 29,966 | 6 | 0.50 × 0.83 × 0.83 m |

3機種でUnityの描画と[HybridCheck](../tests/unity/HybridCheck.cs)を確認しました。BurgerとWHILLはSDK Build & Testで作ったローカル版をPC版VRChatで走行させました。両機種とも他の参加者からの見え方は未確認です。

PR2はUnityのBuild & Test、Lyricalのcheck_urdf、RViz2表示、固定TF 87本、模擬OSCでの全方向走行指令と指令途絶停止を確認しました。

### 2026-12-23　PR2のセンサーとRViz2

PC版VRChatのローカルテストアバターで、LyricalとWSLgのRViz2を使用しました。静止時の12秒間に色付き点群を352フレーム受信し、PR2とワールドの点群をRViz2上で目視しました。各フレームの有効深度は19,200画素中17,721画素でした。

同じ場所で左約15°、正面、右約15°、正面の順に旋回してリセットしました。約13.4秒の観測中に `/base_scan` を254件受信し、全期間で19方向中14方向に有限の距離がありました。点群は389フレーム、平均17,879点が有効でした。正面で無効だった中央画素は右旋回後に約6.01 mを返しました。LiDARの上限は5 mなので、同じ距離までは観測できません。材質、描画と衝突判定の違いもあり、両者の一致や距離精度は未検証です。

起動直後にスキャンのQoS警告が出ました。起動後の `ros2 topic info /base_scan -v` では送信側とRViz2がともにBEST_EFFORTでした。スキャン受信数は別のROS 2購読ノードで測定しました。停止時に固定解除と外部制御オフの応答を確認しました。

### 2026-12-23　PC版VRChatでのPR2走行

SDK Test AvatarsのPR2 Hybridで、着用者がStandalone（機体のOSCオフ）の固定・前進・横移動・旋回・追従復帰を確認しました。続いて同じURDFを使い、Docker Desktop上のROS 2 Lyricalで[一括起動](lifecycle.md)しました。外部制御と固定の応答を待って再生し、前進・後退・左移動・右移動・左旋回・右旋回を着用者がすべて目視しました。他者側の表示は未検証です。

並進は0.20 m/s、旋回は30°/sを各2秒間指令し、動作間に1.8秒の停止を入れました。以下はROS 2の速度指令を積分したオドメトリです。センサーなしのため、ワールド内での移動量は独立に測定していません。

| 動作直後 | 前方 x | 左方 y | ヨー角 |
|---|---:|---:|---:|
| 前進 | 0.4068 m | 0 m | 0° |
| 左移動（前後往復後） | 0.0061 m | 0.4054 m | 0° |
| 左旋回（左右往復後） | 0.0061 m | −0.0030 m | 60.817° |
| 右旋回（リセット前） | 0.0061 m | −0.0030 m | 0.747° |

一時停止してリセットするとオドメトリが原点に戻りました。停止時にVRChatから `VRCROS_Lock=false` と `VRCROS_External=false` を受信し、コンテナを終了しました。

### 2026-12-20　PC版VRChatでの走行

着用者がBurgerとWHILLの両方でStandaloneの前進を目視しました。続いて機体のOSCをオンにし、Docker Desktop上のROS 2 Lyricalで `sync.launch.py drive:=differential` を起動しました。[走行試験](../tools/sync_trial.py)のmotionから横移動2区間を除き、前進50 cm、後退50 cm、左90°、右90°を各2秒、間に2秒の停止を挟んで実行しました。Burgerは2回目、WHILLは1回目に着用者が4動作を確認しました。

| 機体 | 前進最大 | 左旋回最大 | 終了時の前後位置 | 終了時のヨー角 | 固定解除 |
|---|---:|---:|---:|---:|---|
| Burger（2回目） | 0.500 m | 90.16° | −1.2 mm | +0.16° | 確認 |
| WHILL CR2 | 0.501 m | 90.00° | +0.4 mm | −0.23° | 確認 |

数値はVRChatからOSCで返ったアバターのZ、Yaw、Lockを使用しました。Zは5倍してメートルに換算し、YawはFXの45°刻みの補間を反映して左正に換算しました。ワールド内の座標や走行精度を独立に測定した値ではありません。

- 単一パッケージ内の `package://`、ルート `base_footprint`、名前付きの不透明な材質、バイナリSTLと従来の顔パネル用DAE・PNGが対象です。任意のCOLLADAや複数パッケージの参照には未対応です。
- 表示用に衝突形状と慣性情報を除き、関節は指定姿勢（既定はゼロ位置）で固定します。Unityでは同じ材質の部品を統合します。リンクツリーは残りますが、関節のアニメーションには使えません。Nav2の前方監視を再現する場合は[従来の専用手順](castella.md)を使います。
- 三角形数はインスタンスごとに数え、既定の上限は機体単体で30,000です。各STLの外接箱の変化を3 mm以内に制限します。表面の細部、アバター全体の描画負荷や他者側の表示は保証しません。
