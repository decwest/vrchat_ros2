# Phase 6　PC版VRChatでカステラちゃんの同期を確認する

目的は、普段のアバターで参加した人にも、カステラちゃんが同じ床の目印に固定され、同じ軌道を走って見えるかを確かめることです。既存ワールドの招待制インスタンスを使い、観察者のPCには追加ソフトを入れません。[観察者向け案内](sync_observer.md)を用意しました。

## 構成と制約

[Sync版](../unity/VRChatROS2/Editor/RobotInstaller.cs)は[軽量版](castella.md)の外観と[移動・固定用FX](../unity/VRChatROS2/Editor/RobotFx.cs)を使います。機体にカメラ、姿勢パネル、Contact、Raycastを追加しません。Spout、距離の中継、Nav2は不要です。**自動回避はありません。** 前方3 m以上と左側に余裕がある平らな場所を選びます。アバターの倍率を標準に戻します。

| 同期パラメーター | 内容 | 標準設定での理論上の刻み |
| --- | --- | --- |
| VRCROS_X | 右方向 ±5 m（ROSの左が負） | 約39.4 mm |
| VRCROS_Z | 前方向 ±5 m | 約39.4 mm |
| VRCROS_Yaw | 時計回り ±180° | 入力角換算で約1.42° |
| VRCROS_Lock | 固定するか | Bool |

[Animator Parameters](https://creators.vrchat.com/avatars/animator-parameters/)の標準符号付きFloatは遠隔で1/127刻みです。追加分は8ビット×3＋1ビットで25ビットです。最近傍に丸めると仮定した場合、位置の量子化誤差は各軸約19.7 mm以内、平面距離で約27.8 mm以内です。角度にはヨー補正とFX補間も影響します。これらは通信遅延、姿勢やスケールの差、原点ずれを含む実測精度ではありません。

通常のPlayable同期は変化に応じて約0.1〜1秒間隔です。0.25 m/sの直進ではその間に2.5〜25 cm進みます。ローカルのOSC送信周期だけでは相手側の滑らかさを判断できません。実験中の速度と停止後の位置を分けて記録します。

[Freeze To World](https://creators.vrchat.com/common-components/constraints/)で各クライアントのアンカーを固定します。4項目には固定時の絶対座標が含まれません。参加者へのロードの遅れ、固定時の実験者の動き、途中入室によって原点がずれる可能性があります。たとえば向きが5°異なると、原点から3 m先で約26 cmずれます。最初は双方のロード完了後に静止して固定します。

## 実験者の準備

1. Unityの作業用コピーに[パッケージ](../unity/VRChatROS2)を導入し、ロボットのないアバターを選びます。**Tools → VRChat ROS 2 → Create Castella sync avatar from URDF** で[生成済みの軽量URDF](castella.md)を選びます。元アバターを無効にして別シーンに保存します。
2. PC向けのBuild & Testで外観と下記のmotionを確認します。[SyncCheck.cs](../tests/unity/SyncCheck.cs)はビルド前のIDが空の保存済みシーン用です。Assets/Editorにコピーし、Unityのバッチモードで `-executeMethod SyncCheck.Run -syncScene Assets/SyncReady.unity -quit` を指定します。SDKがビルド時にIDを付けることがあります。
3. [公式のローカル試験とアップロードの違い](https://creators.vrchat.com/avatars/creating-your-first-avatar/)を確認します。SDK Test Avatarは本人用です。二人で試すには、本人が利用条件とアップロード先を確認したうえで新規の **Private** アバターとしてアップロードし、オンライン版を装着します。既存のアバターを上書きしないようにします。モデルやビルド成果物をGitに登録しません。
4. 招待制インスタンスで、フレンドがアバターを表示できているか確認します。非表示や代替表示のときは、その参加者の表示設定、アバターの読み込み状況、負荷制限を確認します。全体の安全設定を変える必要はありません。

## 操作手順

VRChatのOSCをオンにして、ほかの走行ノードとOSC送信を終了します。リポジトリのルートからPowerShellで実行します。最初にイメージを作成します。

```powershell
docker build -t vrchat-ros2:sync .
docker run --rm vrchat-ros2:sync bash -lc 'source install/setup.bash && python3 tests/ros_sync.py'
```

[自動試験](../tests/ros_sync.py)はコンテナ内でOSCを受信し、両走行の移動量と符号、原点への復帰、固定と解除を調べます。VRChatやフレンドへの通信はありません。

**固定開始**　床の目印が実験者の約1 m前に来るように立ち、二人ともアバターが見えてから実行します。起動前後は数秒動かず、両者の見え方を確認するまで走行を開始しません。

```powershell
docker run --rm -d --name vrchat-sync vrchat-ros2:sync bash -lc 'source install/setup.bash && exec ros2 launch vrchat_ros2_examples sync.launch.py osc_host:=host.docker.internal'
docker logs vrchat-sync
```

**この時点から別のPowerShellでいつでも中止できます。** 中止すると固定解除も要求します。機体が実験者についてくる状態に戻るので、停止位置の比較は解除前に行います。UDPの解除が届かないときはアバターを切り替えます。

```powershell
docker stop --signal SIGINT --timeout 10 vrchat-sync
```

固定中に実験者だけが左右に歩き、向きを変えます。機体が両者の画面で固定されていれば、同じコンテナで以下を一つずつ実行します。

```powershell
docker exec vrchat-sync bash -lc 'source install/setup.bash && python3 -u tools/sync_trial.py motion'
```

3秒後に前後・左右へ各0.5 m、左右に各90°。動作ごとに2秒停止します。出力は実験者のローカルodomです。観察者の見え方は別に記録します。

```powershell
docker exec vrchat-sync bash -lc 'source install/setup.bash && python3 -u tools/sync_trial.py pass'
```

3秒後に前進2 m、3秒静止、後退2 m、3秒静止。参加者の進路を横に分けてから合図します。試験終了後もコンテナを動かしたまま、実験者は元の立ち位置から約2 m離れて静止し、観察者だけが再入室します。ずれを記録した後、上記の停止コマンドで必ず終了します。再固定は双方のロード完了後、実験者が元の目印に戻ってから起動し直します。

## 記録用シート

日付、ワールド、PCデスクトップまたはPCVR、アバター倍率、両者が選んだ目印、コミットを記録します。各自が相手の回答を聞く前に位置を答えます。目視で判別できないものは未確認とし、目印の実寸が不明ならcmに換算しません。名前や録画は不要です。

| 確認項目 | 実験者 | 観察者 | 一致・差・未確認 |
| --- | --- | --- | --- |
| 顔・配色・大きさ | | | |
| 固定直後の車体中心・向き | | | |
| 実験者の横移動と振り向き後 | | | |
| 前後・左右の向きと停止位置 | | | |
| 左右の旋回と復帰 | | | |
| すれ違い時の動き・引っ掛かり | | | |
| 再入室後の中心・向き | | | |

固定直後の差、走行中だけの差、再入室だけの差を分けます。初期位置からずれていたら停止して再固定し、差が消えるかを確認します。再入室後に差があれば、再固定前の結果も残します。

## ローカル確認

2026-12-18、Unity 2022.3.22f1、SDK 3.10.7で保存シーンの機体13メッシュ、24,390三角形、同期4項目、FX、固定解除を検査しました。Starlight HomeでPC版の本人が移動を目視確認しました。Docker内のループバックだけにソケットをバインドするとWindows宛ての送信に失敗したため、送信元を全インターフェースの動的ポートに変更しました。Dockerの受信ポート公開は不要です。二人の画面の一致、すれ違いの印象、途中入室は未検証です。

## 既存ワールドでの観察

2026-12-20、ツクヨミでHybrid DのStandalone走行を観察しました。初回は3名中2名が走行を確認し、1名には機体が常に着用者の前に追従し、前進も旋回も見えませんでした。着用者が別のアバターに着替えてからHybrid Dを再装着すると、3名とも走行を確認できました。原因は未特定です。再現時にはこの手順を試し、全員の読み込み後に固定し直してください。観察者側の滑らかさや座標差は測定していません。ROS 2からの走行指令を使う試験とは区別します。
