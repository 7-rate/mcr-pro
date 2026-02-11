# SdFat iostream / DigitalIO モジュール

## iostream モジュール

C++ ストリームI/O。`INCLUDE_SDIOS=1`で有効化。

### クラス階層

```
ios_base (フォーマットフラグ・状態管理)
  └── ios (エラー・状態情報)
        ├── istream (入力ストリーム)
        │     ├── ibufstream (文字列パース)
        │     │     └── ArduinoInStream (Arduino Stream入力)
        │     └── ifstream (ファイル入力)
        └── ostream (出力ストリーム)
              ├── obufstream (文字列フォーマット)
              │     └── ArduinoOutStream (Arduino Print出力)
              └── ofstream (ファイル出力)

iostream = istream + ostream
  └── fstream (ファイル入出力)
```

### ストリーム状態フラグ

| フラグ | 値 | 意味 |
|--------|-----|------|
| `goodbit` | 0x00 | エラーなし |
| `badbit` | 0x01 | 回復不可エラー |
| `eofbit` | 0x02 | EOF到達 |
| `failbit` | 0x04 | 操作失敗 |

### 使用例

#### ファイル入出力
```cpp
// 書き込み
ofstream out("log.txt");
out << "Value: " << 42 << " Rate: " << 3.14 << endl;
out.close();

// 読み取り
ifstream in("data.txt");
int val; float rate;
in >> val >> rate;
in.close();

// 読み書き
fstream f("data.txt", ios::in | ios::out);
```

#### Arduino Serial連携
```cpp
ArduinoOutStream out(Serial);
out << "Sensor: " << hex << showbase << 0xFF << endl;
out << "Speed: " << dec << setprecision(2) << 12.345 << endl;

char buf[80];
ArduinoInStream in(Serial, buf, sizeof(buf));
in.readline();
int cmd;
in >> cmd;
```

#### 文字列パース/フォーマット
```cpp
// パース
ibufstream input("10 20 30");
int a, b, c;
input >> a >> b >> c;

// フォーマット
char buf[50];
obufstream output(buf, sizeof(buf));
output << "Count: " << 123 << ends;
Serial.println(output.buf());
```

### フォーマット制御

```cpp
// 基数
out << dec << 255;      // "255"
out << hex << 255;      // "ff"
out << oct << 255;      // "377"

// 修飾
out << showbase << hex << 16;     // "0x10"
out << uppercase << hex << 255;   // "FF"
out << boolalpha << true;         // "true"
out << showpos << 42;             // "+42"

// 幅・精度
out << setw(8) << 42;             // "      42"
out << setfill('0') << setw(4) << 7; // "0007"
out << setprecision(3) << 3.14159;   // "3.142"

// 配置
out << left << setw(10) << "test";    // "test      "
out << right << setw(10) << "test";   // "      test"
```

### ファイルオープンモード

| モード | 説明 |
|--------|------|
| `ios::in` | 読み取り |
| `ios::out` | 書き込み (切り詰め) |
| `ios::app` | 追記 |
| `ios::in \| ios::out` | 読み書き |
| `ios::ate` | オープン後末尾へ移動 |
| `ios::binary` | バイナリモード |

### StdioStream (C stdio互換)

64バイトバッファ付きの簡易stdio:

```cpp
StdioStream file;
file.fopen("data.txt", "r");
char line[80];
while (file.fgets(line, sizeof(line))) {
  // ...
}
file.fclose();

file.fopen("log.txt", "w");
file.fprintf("val=%d\n", 42); // 注: fprintfは未実装の場合あり
file.fwrite(buf, 1, len);
file.fclose();
```

## DigitalIO モジュール

AVR向け高速GPIO操作。コンパイル時ピン番号指定で最適化。

### DigitalPin テンプレートクラス

```cpp
DigitalPin<13> led;           // ピン13
led.mode(OUTPUT);             // 出力モード
led.high();                   // HIGH出力
led.low();                    // LOW出力
led.toggle();                 // トグル (1命令)
led.write(true);              // 値指定
bool val = led.read();        // 読み取り
led = false;                  // 演算子
if (led) { ... }              // bool変換
led.config(OUTPUT, LOW);      // モード+初期値
```

### 高速関数 (AVR)

```cpp
fastDigitalRead(pin)          // 高速読み取り
fastDigitalWrite(pin, level)  // 高速書き込み
fastDigitalToggle(pin)        // 高速トグル
fastPinMode(pin, mode)        // 高速モード設定
fastPinConfig(pin, mode, lvl) // モード+レベル
```

### SoftSPI テンプレートクラス

```cpp
SoftSPI<MISO, MOSI, SCK, MODE> spi;
spi.begin();
uint8_t rx = spi.transfer(txByte);  // 全二重
spi.send(data);                      // 送信のみ
uint8_t data = spi.receive();        // 受信のみ
```

| Mode | CPOL | CPHA | 説明 |
|------|------|------|------|
| 0 | 0 | 0 | SCKアイドルLOW, 立ち上がりサンプル |
| 1 | 0 | 1 | SCKアイドルLOW, 立ち下がりサンプル |
| 2 | 1 | 0 | SCKアイドルHIGH, 立ち下がりサンプル |
| 3 | 1 | 1 | SCKアイドルHIGH, 立ち上がりサンプル |

### 対応ボード

AVRのみ: Uno (ATmega328), Mega (ATmega2560), Leonardo (ATmega32U4), 1284P, Teensy等。
各ボードのGPIOレジスタマッピングを`GpioPinMap[]`配列で定義。

### 注意

- RA4M1 (ARM) ではDigitalIOモジュールは使用不可 (AVR専用)
- iostreamは`INCLUDE_SDIOS=1`設定が必要 (デフォルト無効)
- iostream使用はFlash/RAMを消費するため、組込みでは慎重に
