# SdFat common/ ユーティリティ

共通の型定義、構造体、ヘルパー関数群。

## ファイル一覧と役割

| ファイル | 役割 |
|---------|------|
| `SysCall.h` | Arduino/非Arduino環境の抽象化 (`print_t`, `stream_t`) |
| `FsApiConstants.h` | オープンフラグ、lsフラグ、タイムスタンプフラグ |
| `FsStructs.h` | FAT/exFAT低レベル構造体 (MBR, BPB, ディレクトリエントリ等) |
| `FsDateTime.h` | 日付/時刻処理、コールバック、フォーマット |
| `FsCache.h` | セクタキャッシュ (512バイト) |
| `FsBlockDeviceInterface.h` | ブロックデバイス抽象インターフェース |
| `FsBlockDevice.h` | ブロックデバイスtypedef |
| `FsName.h` | ファイル名処理 (UTF-8対応) |
| `FsUtf.h` | UTF-8/UTF-16変換 |
| `FmtNumber.h` | 数値フォーマット関数 |
| `PrintBasic.h` | 非Arduino環境のPrint基底クラス |
| `ArduinoFiles.h` | Arduino SD.h互換レイヤー (`PrintFile`, `StreamFile`) |
| `CompileDateTime.h` | コンパイル時日時取得 (constexpr) |
| `DebugMacros.h` | デバッグマクロ (`DBG_FAIL_MACRO`等) |

## FsApiConstants.h - 定数定義

### オープンフラグ (oflag_t)
→ [ファイル操作API](sdfat-file-api.md) 参照

### ls()フラグ
```cpp
LS_A    // 隠しファイル含む
LS_DATE // 日付表示
LS_SIZE // サイズ表示
LS_R    // 再帰表示
```

### タイムスタンプフラグ
```cpp
T_ACCESS // アクセス日時
T_CREATE // 作成日時
T_WRITE  // 更新日時
```

## FsStructs.h - 低レベル構造体

### MBR関連
```cpp
MbrPart_t   // MBRパーティションエントリ (16バイト)
MbrSector_t // マスターブートレコード (512バイト)
pbs_t       // パーティションブートセクタ
```

### FAT構造体
```cpp
BpbFat16_t  // FAT16 BIOS パラメータブロック
BpbFat32_t  // FAT32 BIOS パラメータブロック
PbsFat_t    // FATブートセクタ (FAT16/32共用union)
FsInfo_t    // FAT32 FSInfoセクタ
DirFat_t    // FATディレクトリエントリ (32バイト)
DirLfn_t    // FAT LFNエントリ
```

### exFAT構造体
```cpp
BpbExFat_t  // exFAT BIOSパラメータブロック
ExFatPbs_t  // exFATブートセクタ
DirFile_t   // exFATファイルエントリ
DirStream_t // exFATストリームエントリ
DirName_t   // exFAT名前エントリ
DirBitmap_t // exFATビットマップエントリ
DirUpcase_t // exFAT大文字テーブルエントリ
DirLabel_t  // exFATボリュームラベル
```

### エンディアン変換
```cpp
getLe16(buf) / setLe16(buf, val)  // 16ビット リトルエンディアン
getLe32(buf) / setLe32(buf, val)  // 32ビット
getLe64(buf) / setLe64(buf, val)  // 64ビット
```

### ファイル属性定数
```cpp
FS_ATTRIB_READ_ONLY  = 0x01
FS_ATTRIB_HIDDEN     = 0x02
FS_ATTRIB_SYSTEM     = 0x04
FS_ATTRIB_DIRECTORY  = 0x10
FS_ATTRIB_ARCHIVE    = 0x20
```

## FsCache.h - セクタキャッシュ

512バイトのセクタバッファ。FATテーブルやディレクトリエントリのキャッシュに使用。

### キャッシュオプション
```cpp
CACHE_FOR_READ            // 読み取り用キャッシュ
CACHE_FOR_WRITE           // 書き込み用キャッシュ (dirtyマーク)
CACHE_RESERVE_FOR_WRITE   // 読まずに確保
CACHE_OPTION_NO_READ      // セクタを読み込まない
CACHE_STATUS_DIRTY        // 変更あり
CACHE_STATUS_MIRROR_FAT   // FATミラーリング必要
```

### 主要メソッド
```cpp
uint8_t* prepare(uint32_t sector, uint8_t option); // キャッシュ準備
bool sync();                                        // dirty書き出し
void dirty();                                       // dirtyマーク
void invalidate();                                  // キャッシュ無効化
bool isCached(uint32_t sector);                     // キャッシュ済み確認
```

## FsDateTime.h - タイムスタンプ

### コールバック設定
```cpp
// 2引数版
FsDateTime::setCallback(void (*dateTime)(uint16_t* date, uint16_t* time));

// 3引数版 (ミリ秒対応)
FsDateTime::setCallback(void (*dateTime)(uint16_t* date, uint16_t* time, uint8_t* ms10));

FsDateTime::clearCallback();
```

### 日時マクロ
```cpp
FS_DATE(year, month, day)     // year: 1980-2107
FS_TIME(hour, minute, second) // second: 2秒精度
FS_YEAR(d) / FS_MONTH(d) / FS_DAY(d)
FS_HOUR(t) / FS_MINUTE(t) / FS_SECOND(t)
```

### フォーマット関数
```cpp
char* fsFmtDate(char* str, uint16_t date);           // "YYYY-MM-DD"
char* fsFmtTime(char* str, uint16_t time);           // "HH:MM:SS"
size_t fsPrintDate(print_t* pr, uint16_t date);      // 日付出力
size_t fsPrintDateTime(print_t* pr, uint16_t d, uint16_t t); // 日時出力
```

## CompileDateTime.h

コンパイル時の日時を`constexpr`で取得:

```cpp
constexpr uint16_t compileYear();   // __DATE__から年
constexpr uint8_t compileMonth();   // __DATE__から月
constexpr uint8_t compileDay();     // __DATE__から日
constexpr uint8_t compileHour();    // __TIME__から時
constexpr uint8_t compileMinute();  // __TIME__から分
constexpr uint8_t compileSecond();  // __TIME__から秒
```

## ArduinoFiles.h - Arduino互換

### PrintFile<BaseFile>
Arduino Print + BaseFileの多重継承テンプレート。

### StreamFile<BaseFile, PosType>
Arduino Stream + BaseFileの多重継承テンプレート。
`available()`, `peek()`, `position()`, `seek()`, `size()`等を追加。

```cpp
// File32 = StreamFile<FatFile, uint32_t>
// ExFile = StreamFile<ExFatFile, uint64_t>
// FsFile = StreamFile<FsBaseFile, uint64_t>
```

## FmtNumber.h - 数値フォーマット

```cpp
char* fmtBase10(char* str, uint16_t n);
char* fmtBase10(char* str, uint32_t n);
char* fmtDouble(char* str, double d, uint8_t prec, bool altFmt);
char* fmtHex(char* str, uint32_t n);
char* fmtSigned(char* str, int32_t n, uint8_t base, bool caps);
char* fmtUnsigned(char* str, uint32_t n, uint8_t base, bool caps);
```

## DebugMacros.h

`USE_DBG_MACROS`で制御:

| マクロ | 条件 | 動作 |
|--------|------|------|
| `DBG_FAIL_MACRO` | ≥1 | エラー報告 |
| `DBG_HALT_MACRO` | ≥1 | エラー報告+停止 |
| `DBG_HALT_IF(b)` | ≥1 | 条件付き停止 |
| `DBG_WARN_MACRO` | ≥2 | 警告出力 |
| `DBG_WARN_IF(b)` | ≥2 | 条件付き警告 |
