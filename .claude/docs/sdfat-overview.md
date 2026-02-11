# SdFat ライブラリ概要 (Adafruit Fork v2.2.0)

SD カードファイルシステムライブラリ。FAT16/FAT32/exFAT をサポート。

## ライブラリ構成

```
SdFat.h (トップレベルAPI)
├── common/        ... 共通ユーティリティ・構造体・定数
├── FatLib/        ... FAT16/FAT32 ファイルシステム実装
├── ExFatLib/      ... exFAT ファイルシステム実装
├── FsLib/         ... FAT/exFAT 統一ラッパー
├── SdCard/        ... SD カード通信レイヤー
├── SpiDriver/     ... SPI ドライバー抽象化
├── iostream/      ... C++ ストリームI/O (オプション)
└── DigitalIO/     ... 高速GPIOピン操作 (AVR向け)
```

## トップレベルクラス (SdFat.h)

| クラス | 対象FS | 説明 |
|--------|--------|------|
| `SdFat32` | FAT16/FAT32 | FAT専用SD FSクラス |
| `SdExFat` | exFAT | exFAT専用SD FSクラス |
| `SdFs` | FAT16/FAT32/exFAT | 統一SD FSクラス (推奨) |
| `SdFat` | 設定依存 | `SDFAT_FILE_TYPE`で決まるデフォルト |

## 初期化方法

```cpp
#include <SdFat.h>

SdFs sd;

// SPI接続: CSピン指定
sd.begin(csPin);

// SPI接続: CSピン + 最大クロック
sd.begin(csPin, SD_SCK_MHZ(25));

// SPI接続: 設定構造体
sd.begin(SdSpiConfig(csPin, DEDICATED_SPI, SD_SCK_MHZ(25)));

// SDIO接続 (対応ボードのみ)
sd.begin(SdioConfig(DMA_SDIO));
```

## ファイル型エイリアス

| 型名 | 基底クラス | ファイルサイズ |
|------|-----------|---------------|
| `File32` | `StreamFile<FatFile, uint32_t>` | 最大4GB |
| `ExFile` | `StreamFile<ExFatFile, uint64_t>` | 4GB超対応 |
| `FsFile` | `StreamFile<FsBaseFile, uint64_t>` | 統一型 (推奨) |
| `File` | 設定依存 | `SDFAT_FILE_TYPE`で決まる |

## SDFAT_FILE_TYPE 設定値

| 値 | SdFat型 | File型 | 対応FS |
|----|---------|--------|--------|
| 1 (デフォルト) | `SdFat32` | `File32` | FAT16/FAT32 |
| 2 | `SdExFat` | `ExFile` | exFAT |
| 3 | `SdFs` | `FsFile` | FAT/exFAT両対応 |

## 基本的な使用パターン

```cpp
SdFs sd;
FsFile file;

// SD初期化
if (!sd.begin(SS)) {
  // エラー処理
}

// ファイル読み取り
file = sd.open("data.txt", O_RDONLY);
if (file) {
  char buf[64];
  int n = file.read(buf, sizeof(buf));
  file.close();
}

// ファイル書き込み
file = sd.open("log.txt", O_WRONLY | O_CREAT | O_APPEND);
if (file) {
  file.println("Hello World");
  file.close();
}

// ディレクトリ一覧
sd.ls(&Serial, LS_DATE | LS_SIZE);
```

## エラー処理

```cpp
if (!sd.begin(SS)) {
  sd.initErrorHalt(&Serial);       // エラー表示して停止
  sd.initErrorPrint(&Serial);      // エラー表示のみ
  uint8_t code = sd.sdErrorCode(); // SDエラーコード取得
  uint8_t data = sd.sdErrorData(); // SDエラーデータ取得
}
```

## 関連ドキュメント

- [設定オプション](sdfat-config.md)
- [ファイル操作API](sdfat-file-api.md)
- [SdCard/SPIレイヤー](sdfat-sdcard-spi.md)
- [FsLib統一API](sdfat-fslib.md)
- [共通ユーティリティ](sdfat-common.md)
- [iostream/DigitalIO](sdfat-iostream-digitalio.md)
