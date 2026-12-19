# Hybrid版でStandaloneとOSCを切り替える

PC版VRChat向けのカステラちゃんです。ここでいうStandaloneは外部の制御プログラムなしでアバターだけで動くモードです。Questを使用する場合はPCに接続します。Quest単体用のビルドは含みません。[Pilot版](pilot.md)は別のアバターとして残せます。

## 操作

TurtleBot3 BurgerとWHILL CR2は[共通の導入手順](mesh_robots.md)を参照してください。以下のCastellaをBurgerまたはWHILLに読み替えます。差動走行の機体には横移動ボタンがありません。

**Expressions → Castella → 固定・実演 → OSC** で切り替えます。初期値はオフです。VRChat本体のOSC設定は別にあります。

| OSCスイッチ | 操作の準備 |
| --- | --- |
| オフ（Standalone） | そのまま「固定」。PC側のプログラムは不要です。 |
| オン（外部制御） | VRChat本体のOSCを有効にし、[Pilotドライバー](pilot.md)または外部ブリッジを1つ起動します。 |

平坦で周囲に余裕がある場所で静止して固定し、1階層戻ります。機体基準で前後左右に50 cmずつ進み、左右に45°ずつ旋回できます。「固定・実演」には前後2 mの動作もあります。**自動回避はありません。** メニューを閉じても動くので、中断するときはSTOPを押します。移動後は「追従に戻す」で位置と向きを初期化します。

切り替える前には追従に戻し、外部からの走行指令を止めてください。OSCへの切り替え時には外部の固定解除を待ちます。外部の送信元は最初に X・Z・Yaw をゼロ、Lock を false にしてください。切り替えたら改めて固定します。外部のROS 2ノードを使う場合、移動と停止はそのノード側で制御します。メニューボタンを処理するのはPilotドライバーです。

## 実装と検証

Unityの作業用コピーでルートメニューに1枠空きがあるロボット未搭載のアバターを選び、**Tools → VRChat ROS 2 → Create Castella Hybrid avatar from URDF** で[軽量URDF](castella.md)を指定します。元アバターを無効にし、別のシーンに保存してBuild & Testします。同期試験には[Sync版と同じ注意事項](sync.md)が適用されます。

- StandaloneではFX AnimatorとAvatar Parameter Driverが着用者側で位置と角度を更新します。直進は1 cmずつ50回または200回、旋回は1.8°ずつ25回です。所要時間はフレームレートにも依存します。固定時の原点から各軸±5 mで停止します。旋回途中にSTOPした場合は直近の45°刻みの方向に沿って移動します。
- 着用者のStandalone表示では直近6フレームの姿勢を重み `[1, 2, 3, 3, 2, 1] / 12` で合成します。等間隔の2・3・4フレームごとのステップを平滑化し、角度は回転として合成します。フィルターの遅れは2.5フレーム相当です。STOPの直後も最後の目標位置まで表示がわずかに動きます。OSCと観察者の表示にはこの処理を適用しません。
- 外部制御には既存の `VRCROS_X/Z/Yaw/Lock` を使います。Standaloneの `VRCROS_Builtin_*` は別系統です。使用中の系統を示す `VRCROS_External` を含めて、ロボット用に9項目（標準設定51ビット）を同期します。ボタン入力はローカル専用です。
- [HybridCheck.cs](../tests/unity/HybridCheck.cs) を作業用プロジェクトの Assets/Editor にコピーし、Unityで `-batchmode -quit -executeMethod HybridCheck.Run -hybridScene Assets/HybridLab.unity` を指定します。実際のAnimatorを進め、SDKのSet、Add、Copyをテスト側で模擬します。クライアントでの操作、OSC送受信、他者からの見え方は別途確認します。
