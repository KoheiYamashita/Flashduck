# Flashduck Raspberry Pi Zero 2W 改造版

純正の「闪猫1号全能AI开发板（ESP32-S3）」の代わりに、**Raspberry Pi Zero 2W + PCA9685** で Flashduck を動かす改造です。外装は元のデータをそのまま使い、作り直すのは頭の底板1枚と新しい基板棚だけです。

![配色例：青・赤](hardware/images/color_blue_red.jpg)

| | 純正 | この改造版 |
|---|---|---|
| 制御 | ESP32-S3 専用ボード | Raspberry Pi Zero 2W |
| サーボ駆動 | ボード直結 | PCA9685（I2C） |
| サーボ | MG90 系クラッチサーボ × 6 | MG90S × 5（同寸法、クラッチなし。丸い一つ目の頭には下あごがないので口のサーボは使わない） |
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
    tools/make_servo_horn.py        溝に合うサーボホーンの生成スクリプト
    stl/                            新規パーツ（棚・スペーサー・サーボホーン）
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

### サーボホーン（MG90S 付属のホーンが合わない場合）

市販の MG90S に付属するホーンはハブ（軸受けの筒）が低く、脚の上や胴体の上（首）にあるホーン用の溝にはめると、厚さ 3.5 mm の壁を通り抜けられず、サーボ軸が届きません。溝の形に合わせ、ハブを高くしたホーンを用意しました。

- `hardware/stl/Flashduck_servo_horn_taper_x6.stl`：6 個並べたプレート（1 個だけなら `Flashduck_servo_horn_taper.stl`）
- 十字形。腕の厚み 1.4 mm、ハブ Φ7.2 × 高さ 3.2 mm、中央に M2 ネジ用の穴
- 軸穴は歯のないテーパー穴（入口 5.0 mm → 奥 4.65 mm）。中央のネジを締めると、金属の軸の歯が穴に食い込んで固定されます。0.4 mm ノズルで印刷可、PETG 推奨
- 腕を下・ハブを上にして、サポートなしで印刷
- はまり具合を変えるとき：`python3 hardware/tools/make_servo_horn.py --top 5.1`（ゆるく）／`--top 4.9`（きつく）

溝に収まることを 3D データで確認したのは、脚の上（2 か所）と胴体の上（首）です。足は取り付け方が違う可能性があるので、実物に合わせて確認してください。

## 頭の中の配置

![頭の中の配置](hardware/images/layout_inside.png)

- 棚の上：PCA9685（左）、スピーカー（右、両面テープ）
- 棚の下：Pi Zero 2W（部品面を上にして吊るす。首の上の約 7 mm の隙間を使う）
- 底板の前：アンプ（右）、マイク（左）
- 底板の後ろ：USB-C 基板（差込口は頭の底から下向き）
- 顔の裏：カメラ（30 mm 角のくぼみは本来 1.54 インチの目の画面用。レンズが目の位置に来る）

外装・首とぶつからないこと、外装を上からかぶせられることは 3D データで確認済みです。サーボ穴は 25.7 × 13.5 mm（取り付け穴間隔 28.2 mm）で、MG90S（22.8 × 12.2 mm）がそのまま入ります。

## 丸い頭に AtomS3R-CAM を付ける場合

丸い一つ目の頭では、Pi 用カメラの代わりに M5Stack AtomS3R-CAM を USB カメラとして載せられます。**CAD 上で干渉を確認しただけで、実機ではまだ試していません。**

![AtomS3R-CAM の配置](hardware/images/round_head_atomcam_internals.png)

印刷するのは次の 2 つで、標準の `round_head_deck` と `round_head_cam_mic_frame` の代わりに使います。ほかの部品は標準の丸い頭と同じです（STL は `hardware/stl/round_head_atomcam/`）。

- `round_head_deck.stl`：棚。サポート不要
- `round_head_atom_mic_frame.stl`：カメラ・マイク枠。STL の向きのまま印刷し、足・アンプ板・固定アームの下だけサポートを付ける

組み立て：枠を棚の下から M2×6 ネジ 2 本で留め、AtomS3R-CAM を USB-C を下にして前から押し込みます（左右のアームで固定）。アンプは枠の右側の板に、端子台を下にして厚さ約 1 mm の両面テープで貼ります。リセットボタンは取り付けると押せないので、ファームの書き換えは先に済ませてください。

配線：AtomS3R-CAM の USB-C を Pi の USB データ端子（micro-USB OTG。PWR IN ではない方）につなぎます。データ用の端子はこの 1 つだけです。プラグは次の大きさで設計しています。

- USB-C 側：ケーブルが後ろへ出る L 字型。幅 12 × 厚さ 7 mm、本体の下に出る長さ 8 mm 以内
- Pi 側：厚さ 5 mm 以内の L 字型（棚との隙間が狭く、普通のプラグは入らない可能性が高い）

Pi 側のプラグが入らないときは、Pi の裏の D+／D− パッドに直接はんだ付けする方法もあります（5V と GND も必要）。パッドの位置は [Raspberry Pi の公式資料](https://www.raspberrypi.com/documentation/computers/zero.html)で確認してください。

確認：AtomS3R-CAM の工場出荷ファームは USB カメラ（UVC）に対応しています。USB でつながっていれば、Web コンソールの操作画面の上にカメラ映像（MJPEG ストリーム）が表示され、一時停止・90° 回転・左右反転・静止画保存ができます（設定画面で表示のオン／オフ・解像度・fps も変更可）。

```bash
lsusb                        # AtomS3R-CAM が USB 機器として見えるか
v4l2-ctl --list-devices      # /dev/video* が出るか（なければ sudo apt install v4l-utils）
```

STL の作り直しと干渉チェック：

```bash
python3 hardware/tools/make_round_head.py --camera atoms3r-cam --check --stl-dir hardware/stl/round_head_atomcam
```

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

チャンネルは `~/.config/flashduck-pi/config.json` の `channels` で変えられます。

## ソフトウェア

`software/flashduck_pi` は公式ファームの `flashduck_movements.cc`（Otto 系の発振器歩行）と `flashduck_controller.cc`（動作キュー、鴨の動作）を Python に移植したものです。角度・位相・制限値は公式と同じなので、公式の歩き方の調整値がそのまま使えます。

### 書き込むだけで起動するイメージ（おすすめ）

GitHub Actions（`.github/workflows/pizero-image.yml`）が、Raspberry Pi OS Lite (64-bit) にこのソフトと設定を入れた SD カード用イメージを作ります。`pizero/software` か `pizero/image` を変更して push すると自動でビルドされ、`pizero-v*` のタグを付けると Releases に置かれます。

**Raspberry Pi Imager は 2.x 系を使ってください**（公式サイトの AppImage など）。Ubuntu の `apt` で入る 1.8.5 は、今の Raspberry Pi OS（Trixie）に Wi-Fi やユーザーの設定を書き込めません。

#### Releases から（いちばん簡単）

1. Releases の最新版から `flashduck.rpi-imager-manifest` をダウンロード
2. ダブルクリックで Imager 2 が開く（開かなければ Imager の「アプリの設定」→「コンテンツリポジトリ」→「カスタムファイルを使う」で選ぶ）
3. デバイス「Raspberry Pi Zero 2 W」→ OS「Flashduck (Pi Zero 2W)」→ SD カードを選ぶ
4. カスタマイズ画面でホスト名（`flashduck` 推奨）、ユーザー、Wi-Fi（2.4 GHz）、SSH を設定して書き込む

イメージ本体は Imager が自動でダウンロードします。

#### Actions のビルド結果（タグなし）から

1. Actions → Pi Zero image の実行から `flashduck-pizero-image` をダウンロードして展開
2. 同じフォルダで `python3 make_manifest.py --image flashduck-pizero.img.xz` を実行（`flashduck-pizero.rpi-imager-manifest` ができる）
3. できたファイルを Imager 2 で開き、上と同じ手順で書き込む

Imager で `.img.xz` を「カスタムイメージを使う」で直接選ぶと、カスタマイズ画面が出ません（Imager 2 は形式が分からないイメージを設定しない仕様）。必ずマニフェスト経由で開いてください。

#### Imager のカスタマイズを使わずに設定する

書き込み後の SD カードの `bootfs` にある `network-config`（Wi-Fi）、`user-data`（ユーザー、SSH、ホスト名）を直接編集しても設定できます。一度起動したカードを設定し直すときは、`meta-data` の `instance-id` を別の値に変えてください。

その後、Pi に挿して電源を入れ、3〜5 分待ってスマホで `http://flashduck.local:8080` を開きます（Android で開けない場合はルーターの管理画面で IP アドレスを調べる）。

イメージに入っているもの：I2C と I2S 音声（googlevoicehat オーバーレイ）の有効化、`/opt/flashduck` のソフト、自動起動のサービス（専用ユーザー `flashduck`、設定は `/var/lib/flashduck/config.json`）。どの OS とコミットから作ったかは、`bootfs` の `flashduck-build.txt` に書かれています。

#### 電源をいきなり抜いても Wi-Fi 設定が消えないように

動作中に USB を抜くと、書き換え中だったファイルが空になることがあります。特に Wi-Fi の設定（`/etc/netplan/*.yaml`）は NetworkManager が起動時に書き直すので、起動直後に抜くと Wi-Fi につながらなくなることがありました。イメージには次の対策が入っています。

- **Wi-Fi 設定の見張り役（`flashduck-netguard`）**：`/etc/netplan` が変わるたびに、壊れていない設定だけを `/var/lib/flashduck-netguard/` にバックアップします。Wi-Fi を追加・変更したときもバックアップが更新されます。起動時には NetworkManager より先に動き、空や読めない設定ファイルがあればバックアップから戻します。自分で消したファイルは戻しません。
- **Flashduck の設定（`config.json`）**：一時ファイルに書いて SD カードへの書き込み完了を待ってから入れ替えます。1 つ前の設定を `config.json.bak` に残し、本体が読めなければそちらを使います。

それでも、電源を切るときは `sudo poweroff` で落としてから抜くのが安全です。

### 手動インストール（既存の Raspberry Pi OS に入れる場合）

```bash
git clone <このリポジトリ>
cd Flashduck/pizero/software
sudo ./install.sh     # I2C・I2S音声を有効化、/opt/flashduck に配置、自動起動を登録
sudo reboot
```

再起動後、同じ Wi-Fi のスマホで `http://<Piのホスト名>.local:8080` を開くと Web コンソールが出ます。

- カメラ映像：AtomS3R-CAM などの USB カメラ（UVC）がつながっていると自動で表示（一時停止・回転・左右反転・写真保存。画面を開いている間だけ起動）
- 移動ボタン：押している間だけ前後・左右回りに歩く
- 動作ボタン：歩く、ジャンプ、首ふり、クワッ、ダンスなど 28 種（口の動作は首の小さな振りで表現）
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

### ロボットの声（電子音）

動作に合わせて、小さなロボットのような「ピポパ」「ピュイー」という電子音で鳴きます。音声ファイルは使わず、音の高さが滑る口笛のような音、震える音、短い「ピッ」を組み合わせて、その場で合成します（`software/flashduck_pi/sound.py`）。毎回少しずつ違うフレーズになります。

| 動作 | 声 |
|---|---|
| しゃべる・ぺちゃくちゃ・毛づくろい | おしゃべり（短い音をいくつも並べる） |
| よろこぶ・よちよち | うれしい（だんだん上がって、最後に震える） |
| 笑う | 笑う（高い震え音を下げながら繰り返す） |
| うたう | うた（ペンタトニックの短いメロディ） |
| ダンス | ダンス（リズムに乗った音） |
| 考える | 考え中（低めの「うーん」と、問いかけるような上がり音） |
| 首をかしげる・見まわす | はてな？（語尾が上がる） |
| 首ふり | いやいや（下がる音を2回） |
| ジャンプ | びっくり（一気に上がる） |
| ねむい | ねむい（ゆっくり下がる口笛） |
| あくび・のび | あくび |
| クワッ | クワッ（短く下がる音） |
| ついばむ | ピッ |

歩く・回るなどの移動では鳴きません。待機中のしぐさで、たまに独り言のように鳴きます。

設定画面の「サウンド」で、オン・オフ、音量、声ごとの試し鳴らしができます。再生は `aplay -D plughw:CARD=sndrpigooglevoi`（`config.json` の `sound_device` で変更可）です。

### 設定画面とターミナル

Web コンソールの上にあるリンクから開きます。

- **設定**（`/settings`）：今の接続（SSID・電波・IP）、保存している Wi-Fi の一覧・削除・切り替え、近くの Wi-Fi の検索と追加、Wi-Fi 設定のバックアップ状態と手動バックアップ、再起動とシャットダウン（シャットダウン時はサーボの力も抜きます）
- **ターミナル**（`/terminal`）：ブラウザで Pi のシェルを操作できます。ssh と同じユーザー名を入れて接続すると `su -l` でパスワードを聞かれ、正しく入れたときだけシェルが開きます。スマホ用に Esc・Tab・Ctrl+C・矢印などのキーを画面下に並べています

Web コンソールのサービス（ユーザー `flashduck`）が実行できる管理コマンドは、`/etc/sudoers.d/flashduck` で `nmcli`・`flashduck-netguard`・`systemctl poweroff / reboot` だけに絞っています。

注意：通信は暗号化されていない HTTP です。家の Wi-Fi のように信頼できるネットワークだけで使ってください。設定画面にはパスワードがないので、同じネットワークにいる人は Wi-Fi の変更や電源操作ができます。ターミナルは Pi のパスワードがないと使えません。

ターミナルの表示には [xterm.js](https://xtermjs.org/)（MIT ライセンス、`software/flashduck_pi/static/LICENSE.xterm`）を同梱しています。インターネットにつながっていなくても動きます。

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

全動作をシミュレーターで実行し、5 つのサーボ（チャンネル 4–8）だけを動かし、首が 45–180° から出ないことを確認します。6 関節で保存された古い config.json が読めることも確認します。ソフトのテストが通っても実機の確認にはなりません。最初はサーボのホーンを付けずに `test` コマンドで向きを確かめてください。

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
