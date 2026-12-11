# Flashduck Raspberry Pi Zero 2W 改造版

純正の「闪猫1号全能AI开发板（ESP32-S3）」の代わりに、**Raspberry Pi Zero 2W + PCA9685** で Flashduck を動かす改造です。外装は元のデータをそのまま使い、作り直すのは頭の底板1枚と新しい基板棚だけです。

![配色例：青・赤](hardware/images/color_blue_red.jpg)

| | 純正 | この改造版 |
|---|---|---|
| 制御 | ESP32-S3 専用ボード | Raspberry Pi Zero 2W |
| サーボ駆動 | ボード直結 | PCA9685（I2C） |
| サーボ | MG90 系クラッチサーボ × 6 | MG90S × 6（同寸法、クラッチなし） |
| 目 | 1.54 インチ ST7789 画面 | なし（その窓にカメラ） |
| 音声 | I2S マイク + スピーカー | INMP441 + MAX98357A |
| 電源 | 18650 内蔵 | USB-C（モバイルバッテリー等）1本給電 |
| ソフト | `firmware/voice`（C++/ESP-IDF） | `pizero/software`（Python、動作は公式から移植） |

## フォルダ

```
pizero/
  README.md                 このファイル
  docs/BOM.md               部品表（型番つき）
  hardware/
    tools/make_pizero_3mf.py        元データ → 改造版 3MF の変換スクリプト
    stl/                            新規パーツ（棚・スペーサー）
    assembly_guide.html             画像つき組み立て説明書（ブラウザで開く）
    images/                         説明書の画像
  software/
    flashduck_pi/           モーション制御 + Web コンソール
    install.sh              Pi 用インストーラー（手動インストール用）
  image/                    SD カード用イメージのビルドスクリプト（CI で使用）
    tests/                  シミュレーターでの動作テスト
```

## 印刷するもの

元の Flashduck モデルは MakerWorld の Exclusive License で公開されていて、MakerWorld 以外での再配布ができません。そのため、このリポジトリには元データを含めず、**ダウンロードした元データを改造版に変換するスクリプト**を置いています。

1. MakerWorld のモデル 3485383 から 3MF（`flashduckv2.0装配优化版.3mf`、または それを含む zip）をダウンロード
2. 変換スクリプトを実行

```bash
pip install trimesh manifold3d numpy
python3 hardware/tools/make_pizero_3mf.py ダウンロードした.zip flashduck_pizero.3mf            # 青・赤の配色
python3 hardware/tools/make_pizero_3mf.py ダウンロードした.zip flashduck_pizero.3mf --colors original
```

3. できた 3MF を Bambu Studio で開いてスライス（P1S 0.4 mm、PLA）

スクリプトが変えるのは次の点だけです。

- 頭の底板（くちばし）に、棚を支える柱 4 本、USB-C 基板の取り付け壁、差込口の穴を追加（すべて頭の内側）
- 基板棚と Pi 用スペーサー 4 個をプレート 4 に追加
- 白い部品の材質を ABS → PLA に統一
- `blue-red` 配色：外装・胴体は青、くちばし・口は赤、首・脚は黒、足・目のリングは黄

棚とスペーサーは新規に設計した部品なので、STL を `hardware/stl/` にも置いています。どのパーツもサポート不要です。

## 頭の中の配置

![頭の中の配置](hardware/images/layout_inside.png)

- 棚の上：PCA9685（左）、スピーカー（右、両面テープ）
- 棚の下：Pi Zero 2W（部品面を上にして吊るす。首の上の約 7 mm の隙間を使う）
- 底板の前：アンプ（右）、マイク（左）
- 底板の後ろ：USB-C 基板（差込口は頭の底から下向き）
- 顔の裏：カメラ（30 mm 角のくぼみは本来 1.54 インチの目の画面用。レンズが目の位置に来る）

外装・首とぶつからないこと、外装を上からかぶせられることは 3D データで確認済みです。サーボ穴は 25.7 × 13.5 mm（取り付け穴間隔 28.2 mm）で、MG90S（22.8 × 12.2 mm）がそのまま入ります。

## 配線

Pi はピンヘッダーを付けず、線を直接はんだ付けします（棚の下にヘッダーの高さが入らないため）。

| つなぐ先 | 信号 | Pi のピン番号 |
|---|---|---|
| USB-C 基板 | VBUS (5V) / GND | 2 番 / 6 番（同じ線を PCA9685 の V+ / GND 端子台にも分岐） |
| PCA9685 | VCC / SDA / SCL / GND | 1 番 (3.3V) / 3 番 / 5 番 / 9 番 |
| MAX98357A | VIN / GND / BCLK / LRC / DIN | 4 番 (5V) / 14 番 / 12 番 / 35 番 / 40 番 |
| INMP441 | VDD / GND / SCK / WS / SD / L/R | 17 番 (3.3V) / 20 番 / 12 番 / 35 番 / 38 番 / GND |

USB-C 基板の CC1・CC2 と GND の間に 5.1 kΩ を 1 本ずつ付けると、C-to-C ケーブルでも 5 V が出ます。5 V は Pi の保護回路を通らずに入るので、PD トリガーなど 5 V を超える電源はつながないでください。

### サーボのチャンネル

| PCA9685 | 関節 | 中立（ホーン取付位置） | 可動範囲 |
|---|---|---|---|
| 4 | 左脚（前後に振る） | 90° | 0–180° |
| 5 | 右脚 | 90° | 0–180° |
| 6 | 左足（持ち上げる） | 90° | 0–180° |
| 7 | 右足 | 90° | 0–180° |
| 8 | 首（左右を向く） | 135°（正面） | 45°（左）–180°（右） |
| 9 | 口（下あご） | 45°（閉） | 45–60°（60° を超えると機構が壊れる） |

チャンネルは `~/.config/flashduck-pi/config.json` の `channels` で変えられます。

## ソフトウェア

`software/flashduck_pi` は公式ファームの `flashduck_movements.cc`（Otto 系の発振器歩行）と `flashduck_controller.cc`（動作キュー、鴨の動作）を Python に移植したものです。角度・位相・制限値は公式と同じなので、公式の歩き方の調整値がそのまま使えます。

### 書き込むだけで起動するイメージ（おすすめ）

GitHub Actions（`.github/workflows/pizero-image.yml`）が、Raspberry Pi OS Lite (64-bit) にこのソフトと設定を入れた SD カード用イメージを作ります。`pizero/software` か `pizero/image` を変更して push すると自動でビルドされ、`pizero-v*` のタグを付けると Releases にも置かれます。

1. GitHub の **Actions → Pi Zero image** の最新の実行から `flashduck-pizero-image` をダウンロード（タグ版は **Releases**）
2. Raspberry Pi Imager で「カスタムイメージを使う」→ `flashduck-*.img.xz` を選ぶ
3. 「OS のカスタマイズ」で Wi-Fi、ユーザー名、SSH を設定して書き込む（ホスト名は `flashduck` のままにすると下のアドレスで開ける）
4. Pi に挿して電源を入れ、1〜2 分待ってスマホで `http://flashduck.local:8080` を開く

イメージに入っているもの：I2C と I2S 音声（googlevoicehat オーバーレイ）の有効化、`/opt/flashduck` のソフト、自動起動のサービス（専用ユーザー `flashduck`、設定は `/var/lib/flashduck/config.json`）。どの OS とコミットから作ったかは、SD カードの boot 領域の `flashduck-build.txt` に書かれています。

### 手動インストール（既存の Raspberry Pi OS に入れる場合）

```bash
git clone <このリポジトリ>
cd Flashduck/pizero/software
sudo ./install.sh     # I2C・I2S音声を有効化、/opt/flashduck に配置、自動起動を登録
sudo reboot
```

再起動後、同じ Wi-Fi のスマホで `http://<Piのホスト名>.local:8080` を開くと Web コンソールが出ます。

- 移動ボタン：押している間だけ前後・左右回りに歩く
- 動作ボタン：歩く、ジャンプ、首ふり、口パク、クワッ、ダンスなど 30 種
- トリム：関節ごとに ±1° ずつ補正。「設定を保存」で config.json に書き込み
- 歩き方：内股・腰の振り幅・歩幅・位相・1 歩の時間・頭の振りを調整

### コマンド

```bash
cd /opt/flashduck
python3 -m flashduck_pi neutral          # ホーン取付用の中立位置で保持（組み立て時に使う）
python3 -m flashduck_pi test             # 関節を1つずつ ±8° 動かして向きを確認
python3 -m flashduck_pi action walk 4    # 動作を1回実行
python3 -m flashduck_pi release          # 全サーボの力を抜く
python3 -m flashduck_pi --sim serve      # ハードなしで Web コンソールを試す
```

### 音声とカメラの確認

```bash
arecord -l && aplay -l                                   # googlevoicehat が見えるか
arecord -D plughw:0 -c2 -r 48000 -f S32_LE -d 5 t.wav    # マイク 5 秒録音
aplay -D plughw:0 t.wav                                  # スピーカー再生
rpicam-hello -t 5000                                     # カメラ
```

### テスト

```bash
cd pizero/software
python3 -m unittest discover -s tests -v
```

全動作をシミュレーターで実行し、口が 45–60°、首が 45–180° から出ないことを確認します。ソフトのテストが通っても実機の確認にはなりません。最初はサーボのホーンを付けずに `test` コマンドで向きを確かめてください。

## まだ移植していないもの

- 音声対話（公式の `firmware/voice` は xiaozhi バックエンドと ESP32 の音声処理に依存）。マイク・スピーカーは使える状態なので、Pi 側で別途組み合わせる
- 目の画面（付ける場合は 1.54 インチ ST7789 を SPI でつなぐ。顔のくぼみは 30 mm 角で、市販モジュールは基板が大きいことが多い）
- DuckClaw（CC BY-NC-SA、ESP32 専用）

## 確認が必要な点

- PCA9685 の取り付け穴は 56 × 19 mm 間隔で設計（クローン基板で違う場合あり）
- MG90S にはクラッチがないので、電源が入った状態で関節を手で回さない・転倒させない

## ライセンス

- 元の 3D モデル：ShanmaoTech（MakerWorld Exclusive License）。このリポジトリには含めない。変換スクリプトで作った底板は派生物なので、公開する場合は MakerWorld 上で元作品を明記すること。商用利用は不可
- 棚・スペーサー（`hardware/stl/`）と変換スクリプト：この改造で新規に作成
- `software/flashduck_pi/oscillator.py`：元ファイルと同じ GPL（Juan Gonzalez-Gomez / txp666）
- そのほかのソフト：公式語音ファームの MIT に従う
