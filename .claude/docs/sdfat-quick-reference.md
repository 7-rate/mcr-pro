# SdFat クイックリファレンス

## 最小構成 (RA4M1プロジェクト向け)

```cpp
#include <SdFat.h>

// 推奨: SDFAT_FILE_TYPE=1 (FAT32のみ、コード最小)
// SDHCカードならFAT32で十分

SdFat32 sd;
// または SdFs sd; (FAT/exFAT自動判定)

#define SD_CS_PIN  10  // CSピン番号

void setup() {
  if (!sd.begin(SdSpiConfig(SD_CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(24)))) {
    // エラー: sd.sdErrorCode() で詳細取得
    return;
  }
}
```

## よく使うパターン

### CSVデータ書き込み
```cpp
File32 file = sd.open("data.csv", O_WRONLY | O_CREAT | O_APPEND);
if (file) {
  file.print(millis()); file.write(',');
  file.print(sensorValue); file.write(',');
  file.println(motorPWM);
  file.close();
}
```

### 設定ファイル読み取り
```cpp
File32 file = sd.open("config.txt", O_RDONLY);
if (file) {
  char line[64];
  while (file.fgets(line, sizeof(line))) {
    // lineをパース
  }
  file.close();
}
```

### バイナリデータ書き込み
```cpp
File32 file = sd.open("log.bin", O_WRONLY | O_CREAT | O_TRUNC);
if (file) {
  struct LogEntry { uint32_t time; int16_t data[4]; };
  LogEntry entry = { millis(), {s1, s2, s3, s4} };
  file.write(&entry, sizeof(entry));
  file.close();
}
```

### 高速ロギング (BufferedPrint)
```cpp
File32 file = sd.open("fast.csv", O_WRONLY | O_CREAT | O_TRUNC);
BufferedPrint<File32, 64> bp;
bp.begin(&file);

// ループ内
bp.printField(millis(), ',');
bp.printField(value, '\n');

// 終了時
bp.sync();
file.close();
```

### ファイル存在確認
```cpp
if (sd.exists("config.txt")) {
  // ファイルあり
}
```

### ディレクトリ操作
```cpp
sd.mkdir("logs");
sd.ls(&Serial);  // ルート一覧

File32 dir = sd.open("logs");
File32 entry;
while (entry.openNext(&dir, O_RDONLY)) {
  char name[64];
  entry.getName(name, sizeof(name));
  Serial.println(name);
  entry.close();
}
dir.close();
```

## オープンフラグ早見表

| 用途 | フラグ |
|------|--------|
| 読み取り | `O_RDONLY` |
| 新規作成+書き込み | `O_WRONLY \| O_CREAT \| O_TRUNC` |
| 追記 | `O_WRONLY \| O_CREAT \| O_APPEND` |
| 読み書き | `O_RDWR \| O_CREAT` |

## エラーハンドリング

```cpp
// SD初期化エラー
if (!sd.begin(...)) {
  Serial.print("SD Error: ");
  Serial.println(sd.sdErrorCode());
  sd.initErrorPrint(&Serial);
}

// ファイルエラー
if (!file) {
  Serial.println("File open failed");
}
if (file.getWriteError()) {
  Serial.println("Write error");
  file.clearWriteError();
}
```

## メモリ使用量の目安

| 構成 | Flash | SRAM |
|------|-------|------|
| FAT32のみ (最小) | ~15KB | ~1KB (キャッシュ512B含む) |
| FAT32+別FATキャッシュ | ~15KB | ~1.5KB |
| 統一API (FAT+exFAT) | ~25KB | ~2KB |
| +iostream | +5KB | +数百B |

※RA4M1 (Flash 256KB, SRAM 32KB) では十分収まる。

## RTC非搭載時のタイムスタンプ

```cpp
// コンパイル時刻を使用
#include "common/CompileDateTime.h"

void dateTimeCallback(uint16_t* date, uint16_t* time, uint8_t* ms10) {
  *date = FS_DATE(compileYear(), compileMonth(), compileDay());
  *time = FS_TIME(compileHour(), compileMinute(), compileSecond());
  *ms10 = 0;
}

void setup() {
  FsDateTime::setCallback(dateTimeCallback);
  // ...
}
```

## ドキュメント索引

| ファイル | 内容 |
|---------|------|
| [sdfat-overview.md](sdfat-overview.md) | ライブラリ全体構成・初期化 |
| [sdfat-config.md](sdfat-config.md) | コンパイル時設定マクロ |
| [sdfat-file-api.md](sdfat-file-api.md) | ファイル操作API詳細 |
| [sdfat-sdcard-spi.md](sdfat-sdcard-spi.md) | SDカード通信・SPI設定 |
| [sdfat-fslib.md](sdfat-fslib.md) | FsLib統一API・設計 |
| [sdfat-common.md](sdfat-common.md) | 共通ユーティリティ |
| [sdfat-iostream-digitalio.md](sdfat-iostream-digitalio.md) | iostream・DigitalIO |
