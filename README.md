# spike-ultrasonic-scan

LEGO SPIKE Prime / MINDSTORMS 対応の [spike-rt (RasPike-ART)](https://github.com/ETrobocon/spike-rt-RasPike-ART) SDK 上で動作する、走行体をその場旋回させながら超音波センサで周囲をスキャンするプログラムです。

TOPPERS/ASPカーネル上で動くCアプリケーションとして実装しています。

## 機能

- フォースセンサー押下でスキャン開始
- 左右モータへ逆向きパワーを与えてその場で360度旋回
- 旋回しながら `heading_deg,distance_mm` をCSV形式でUSBシリアルに出力（PCでの後解析用）
- 360度を5方向(72度ずつ)に分割し、各方向の最短距離をハブ内蔵5x5ディスプレイに棒グラフとしてリアルタイム表示(近いほど棒が高い)
- 360度回転し終えると自動停止。棒グラフはそのまま表示され続ける

## ファイル構成

| ファイル | 内容 |
|---|---|
| `app.c` | メインタスク。旋回・センシング・シリアル出力・ハブ表示のロジック |
| `app.h` | タスク優先度・スタックサイズの定義 |
| `app.cfg` | カーネルへのタスク登録(コンフィギュレータ用) |
| `Makefile.inc` | このアプリ用のビルド設定 |

## 使い方

[spike-rt (RasPike-ART)](https://github.com/ETrobocon/spike-rt-RasPike-ART) をクローンし、`sdk/workspace/` 以下にこのリポジトリの内容を `sample_scan` などの名前で配置してください。

```bash
# spike-rt-RasPike-ART のクローン先で
cp -r /path/to/spike-ultrasonic-scan sdk/workspace/sample_scan

cd sdk/workspace
make img=sample_scan
make upload   # 実機がDFUモードで接続されている状態で書き込み
```

## ポート設定

`app.c` 内の以下の定義を、実機の接続に合わせて変更してください。

```c
static const pbio_port_id_t left_motor_port        = PBIO_PORT_ID_B;
static const pbio_port_id_t right_motor_port       = PBIO_PORT_ID_A;
static const pbio_port_id_t force_sensor_port      = PBIO_PORT_ID_D;
static const pbio_port_id_t ultrasonic_sensor_port = PBIO_PORT_ID_F;
```

## 調整可能なパラメータ

| 定数 | 内容 |
|---|---|
| `SPIN_POWER` | その場旋回のモータパワー(-100〜100) |
| `SCAN_ANGLE_DEG` | 走査を終了する回転角度 |
| `SAMPLE_INTERVAL` | センサのサンプリング周期[usec] |
| `SERIAL_LOG_DIVIDER` | USBシリアルへのCSV出力を何サンプルに1回行うか(負荷軽減用の間引き) |
| `BAR_NEAR_CM` / `BAR_FAR_CM` | ハブディスプレイの棒グラフに変換する際の距離レンジ[cm] |

## 既知の注意点

- `hub_imu_is_ready()`(IMUの静止キャリブレーション完了待ち)はハングの原因になりやすいためスキップしており、起動後500msの固定待機のみでheadingの取得を開始します。精度より安定動作を優先した設計です。
- 旋回中はハブを動かしたり持ち上げたりしないでください（headingの精度が落ちます）。

## ライセンス

MIT
