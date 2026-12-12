# vsensors — embedded-hal 向け仮想センサー

English: [../README.md](../README.md)

**実チップと同様に振る舞うセンサーを使い、ハードウェアを接続せずに `cargo test` で組み込み Rust ドライバーをテストできます。**

> 実センサーの挙動をレジスター単位で再現するモデルを使い、embedded-hal 1.0 のドライバーやファームウェアのロジックを手元の PC でテストできます。ハードウェアは不要です。

`vsensors` は `embedded_hal::i2c::I2c` (1.0) を実装する仮想 I²C バスと、レジスター単位で実チップと同様に応答するデバイスモデルを提供します。レジスターポインターの自動インクリメントや、読み取り専用レジスターと設定レジスター、スリープとリセットの挙動を再現します。データシートでバスの挙動が規定されていない場合、各モデルは採用した前提を文書化しています（[デバイスの再現性](#デバイスの再現性)を参照）。

加速度（m/s²）、角速度（°/s または rad/s）、温度（°C）、傾斜角、仮想時間の関数などの**物理量**を入力すると、ドライバーが読み取る生のレジスター値が得られます。

| ツール | 検証対象 |
|---|---|
| [`embedded-hal-mock`](https://github.com/rust-embedded/embedded-hal-mock) | ドライバーが指定どおりの順序でバストランザクションを発行すること |
| [Renode](https://renode.io/) | エミュレートした SoC 上で動くファームウェアバイナリー全体 |
| **vsensors** | 実デバイスと同様に*振る舞う*デバイスから、通信手順にかかわらずドライバーが正しい値を得ること |

手順を指定するモックでは、ドライバーを 14 バイトのバースト読み取り 1 回から 2 バイト読み取り 3 回に変えると、どちらも正しくてもテストが失敗します。`vsensors` ではデバイスが状態を保持するため、どちらも動作します。ファームウェア全体の統合テストには Renode が適しています。`vsensors` はホスト側での単体テストとドライバーテスト向けの軽量クレートで、外部依存は `embedded-hal` と `libm` の 2 つです。

## 使用例
```rust
use core::cell::RefCell;
use embedded_hal::i2c::I2c;
use vsensors::prelude::*;

// A virtual MPU6050, tilted 30° about its Y axis.
let imu = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(30.0)));
let mut bus = VirtualI2cBus::new().with_device(Mpu6050::DEFAULT_ADDRESS, &imu);
// `bus` implements embedded_hal::i2c::I2c — hand it to any driver.

bus.write(0x68, &[0x6B, 0x00]).unwrap();           // PWR_MGMT_1: wake up
let mut raw = [0u8; 6];
bus.write_read(0x68, &[0x3B], &mut raw).unwrap();  // ACCEL_XOUT_H.., 6-byte burst
let ax = i16::from_be_bytes([raw[0], raw[1]]);
assert_eq!(ax, 8192);                               // sin(30°) g at ±2 g (16384 LSB/g)

// Change the physics while the driver keeps the bus.
imu.borrow_mut().set_imu(Imu::tilted_deg(0.0));
```

`embedded_hal::i2c::I2c` だけを使って書いた小さなドライバーで、複数の角度における仮想センサーの値を読み取る傾斜デモを実行します。

```console
$ cargo run --example tilt
set tilt  -> measured tilt
    0.0°  ->    0.00°
   15.0°  ->   15.00°
   ...
ok: measured tilt matches within 0.1°
```

サードパーティーのドライバーは変更せずに動きます。テストスイートでは [`mpu6050-dmp`](https://crates.io/crates/mpu6050-dmp) で仮想 MPU6050 を操作します（加速度、ジャイロ、温度、14 バイトの `motion6`、フルスケールの変更、仮想 200 ms の遅延を伴うソフトリセット）。

## クレート

| クレート | 内容 | `no_std` |
|---|---|---|
| `vsensors-core` | `VirtualI2cBus`、`I2cTarget` トレイト、`RegisterFile`、`SimClock` / `VirtualDelay`、単位 | 対応 |
| `vsensors-stimulus` | `Stimulus` トレイト、`Constant`、`from_fn` | 対応 |
| `vsensors-devices` | デバイスモデル（デバイスごとに feature） | 対応 |
| `vsensors` | 上記すべてと `prelude` を再エクスポートするファサード | 対応 |

### デバイスモデルの実装

`I2cTarget` を実装します。バスが embedded-hal のトランザクション仕様（START、同種操作の区間、方向変更時の REPEATED START、STOP、存在しないデバイスのアドレスへの NACK）を処理し、バス上の順序でフックを呼び出します。`RegisterFile` は、最初のバイトでレジスターを選択し、その後は自動インクリメントする一般的な挙動と、レジスターごとのアクセス規則（読み書き、読み取り専用、1 の書き込みでクリア、読み取りでクリア）を提供します。

## デバイスの再現性

### MPU6050（`mpu6050` feature、デフォルト）

| モデル化済み | 未モデル化 |
|---|---|
| 0x00～0x75 のレジスター（128 バイトのレジスターファイル）、任意の開始レジスターと長さでのポインターの自動インクリメント（下記の前提を参照） | 仮想クロック上のサンプルレートと DLPF のタイミング |
| `WHO_AM_I` = 0x68、読み取り専用のデータレジスター | `INT_STATUS` のデータ準備完了（常に 0、下記参照）、割り込み |
| `PWR_MGMT_1`：電源投入時の SLEEP (0x40)、スリープ中のデータ保持、`DEVICE_RESET` | FIFO、DMP、セルフテスト |
| `ACCEL_CONFIG` の ±2/4/8/16 g、`GYRO_CONFIG` の ±250/500/1000/2000 °/s のスケール | ノイズ、バイアス、`PWR_MGMT_2` の軸ごとのスタンバイ |
| 温度 `(T − 36.53) × 340`、丸めと `i16` への飽和 | 補助 I²C マスター |
| トランザクションごとに整合した 1 サンプル（START 時に更新） | |

**モデルの前提。** MPU-6050 Product Specification (rev. 3.1, §9.3) には、1 トランザクション内のバースト読み書きが記載されています。以下の挙動は規定されていないため、モデルでは次のように扱います。

- STOP をまたいでレジスターポインターを保持します。レジスターアドレスを書き込んでから別の読み取りトランザクションを開始すると、そのアドレスから読み取ります。
- 128 バイトのレジスターファイルの末尾を過ぎると、ポインターは 0x7F から 0x00 に戻ります。0x00～0x7F の範囲でデータシートに定義されていないレジスターは、リセット時に 0 に戻る単純な読み書き可能領域です。
- データレジスターは、REPEATED START を含む各 START で入力値から更新され、バーストの途中では更新されません。実チップと同様に、1 バイトずつ別々のトランザクションで読むと異なるサンプルが混ざることがあるため、複数バイトの値はバーストで読み取ります。REPEATED START 時の更新はテスト対象外です。M1 では、データシートの記述どおり、各トランザクションの最初の START でのみ値をラッチするように変更します。

**M0 ではデータ準備完了をモデル化していません。** `INT_STATUS` (0x3A) は常に 0 を返すため、`DATA_RDY_INT` はセットされません。読み取り前に `DATA_RDY` をポーリングするドライバーは、このモデルでは待機し続けます。仮想クロック上のデータ準備完了タイミングは M1 で実装予定です。

## 最低対応 Rust バージョン

4 つのクレート（ライブラリーの `vsensors-core`、`vsensors-stimulus`、`vsensors-devices` と、ファサードの `vsensors`）には Rust **1.81** 以降が必要です（`Cargo.toml` の `rust-version`）。この下限は、唯一 `core::error::Error` を使う `vsensors-core` によるものです。

テストスイート全体を実行するには **1.83** が必要です。ファサード `vsensors` のテストが開発依存として使う [`mpu6050-dmp`](https://crates.io/crates/mpu6050-dmp) 0.6.1 は、`const fn` での浮動小数点演算（1.82 から安定化）と `const fn` での `&mut`（1.83 から安定化）を必要とします。`rust-version` の宣言がないため、実際に試して 1.83 が必要だと確認しました。

そのため、CI の `msrv` ジョブは 1.81 で 4 クレートすべてをビルドし、3 つのライブラリークレートのテストだけを実行します。ファサード `vsensors` のテストは stable で実行します。

## 開発状況

初期段階（0.1 未満、crates.io では未公開）。今後の予定は BME280、障害注入（NACK、破損バイト、誤ったチップ ID）、仮想クロック上のデータ準備完了タイミング、より多くのサードパーティードライバーとの適合性テスト、CSV と ROS 2 bag (MCAP) からの入力です。

## ライセンス

次のいずれかを選択できます。

- Apache License, Version 2.0 ([LICENSE-APACHE](../LICENSE-APACHE) または <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT ライセンス ([LICENSE-MIT](../LICENSE-MIT) または <http://opensource.org/licenses/MIT>)

### コントリビューション

明示的に別の指定をしない限り、Apache-2.0 ライセンスで定義される、本作品に含める目的で意図的に提出されたコントリビューションには、追加の条項や条件なしで上記のデュアルライセンスが適用されます。
