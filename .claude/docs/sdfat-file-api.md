# SdFat ファイル操作API

FAT(FatFile/File32)とexFAT(ExFatFile/ExFile)のAPIは共通。
統一型(FsBaseFile/FsFile)は両方をラップし同じAPIを提供。

## クラス階層

### FAT16/FAT32
```
FatPartition → FatVolume (ボリューム管理)
FatFile (ファイル操作) → File32 (Arduino Stream対応)
```

### exFAT
```
ExFatPartition → ExFatVolume (ボリューム管理)
ExFatFile (ファイル操作) → ExFile (Arduino Stream対応)
```

### 統一API (推奨)
```
FsVolume (FAT/exFAT自動判定)
FsBaseFile → FsFile (Arduino Stream対応)
```

## オープンフラグ (oflag_t)

| フラグ | 値 | 説明 |
|--------|-----|------|
| `O_RDONLY` / `O_READ` | 0x00 | 読み取り専用 |
| `O_WRONLY` / `O_WRITE` | 0x01 | 書き込み専用 |
| `O_RDWR` | 0x02 | 読み書き |
| `O_AT_END` | 0x04 | 末尾から開始 |
| `O_APPEND` | 0x08 | 追記モード |
| `O_CREAT` | 0x10 | 存在しなければ作成 |
| `O_TRUNC` | 0x20 | 長さ0に切り詰め |
| `O_EXCL` | 0x40 | 既存ファイルなら失敗 (O_CREATと併用) |
| `O_SYNC` | 0x80 | 同期I/O |

### よく使うフラグ組み合わせ

```cpp
// 読み取り
O_RDONLY

// 書き込み (新規作成 or 上書き)
O_WRONLY | O_CREAT | O_TRUNC

// 追記
O_WRONLY | O_CREAT | O_APPEND

// 読み書き
O_RDWR | O_CREAT

// 新規作成のみ (既存ならエラー)
O_WRONLY | O_CREAT | O_EXCL
```

## ファイルオープン

```cpp
// ボリュームから直接 (推奨)
FsFile file = sd.open("data.txt", O_RDONLY);
FsFile file = sd.open("log.txt", O_WRONLY | O_CREAT | O_APPEND);

// ディレクトリから
FsFile dir, file;
dir.open("/logs");
file.open(&dir, "data.txt", O_RDONLY);

// インデックスから
file.open(&dir, index, O_RDONLY);

// 次のファイル (ディレクトリ走査)
file.openNext(&dir, O_RDONLY);

// ルートディレクトリ
file.openRoot(&vol);

// CWD (カレントワーキングディレクトリ)
file.open("data.txt", O_RDONLY);  // CWVから相対パス
```

## 読み取り

```cpp
int byte = file.read();                      // 1バイト (-1でEOF/エラー)
int n = file.read(buf, count);               // 複数バイト (実際の読取数を返す)
int peeked = file.peek();                    // 消費せず次のバイトを確認
int len = file.fgets(str, num, delim);       // 行読み取り
```

## 書き込み

```cpp
size_t n = file.write(byte);                 // 1バイト
size_t n = file.write("Hello");              // 文字列
size_t n = file.write(buf, count);           // バッファ
file.print("value=");                        // Arduino Print互換
file.println(42);                            // 改行付き
file.printField(3.14, ',', 2);               // 区切り文字付き書式出力
```

## シーク・位置操作

```cpp
file.seekSet(pos);                           // 絶対位置
file.seekCur(offset);                        // 相対位置 (正/負)
file.seekEnd(offset);                        // 末尾からオフセット
file.rewind();                               // 先頭に戻る

uint64_t pos = file.curPosition();           // 現在位置取得
uint64_t size = file.fileSize();             // ファイルサイズ
int avail = file.available();                // EOF までの残りバイト
```

## ファイル管理

```cpp
file.close();                                // クローズ
file.sync();                                 // デバイスに同期
file.flush();                                // sync()のエイリアス
file.truncate();                             // 現在位置で切り詰め
file.truncate(length);                       // 指定長に切り詰め
file.preAllocate(length);                    // 連続クラスタ事前確保
file.remove();                               // ファイル削除
file.rename("newname.txt");                  // リネーム
```

## ディレクトリ操作

```cpp
// ボリュームレベル
sd.mkdir("logs");                            // ディレクトリ作成
sd.rmdir("logs");                            // ディレクトリ削除 (空のみ)
sd.exists("data.txt");                       // 存在確認
sd.chdir("logs");                            // CWD変更
sd.ls(&Serial, LS_DATE | LS_SIZE);           // 一覧表示
sd.ls(&Serial, "/logs", LS_R);              // パス指定・再帰表示
sd.remove("old.txt");                        // ファイル削除
sd.rename("old.txt", "new.txt");             // リネーム

// ファイルレベル
dir.ls(&Serial, LS_SIZE);                    // ディレクトリ内容一覧
dir.rmRfStar();                              // 再帰削除 (FatFileのみ)
```

### ls() フラグ

| フラグ | 説明 |
|--------|------|
| `LS_DATE` | 更新日時を表示 |
| `LS_SIZE` | ファイルサイズを表示 |
| `LS_R` | サブディレクトリも再帰表示 |
| `LS_A` | 隠しファイルも表示 |

## ファイル情報

```cpp
// 状態チェック
file.isOpen();                               // オープン中か
file.isFile();                               // 通常ファイルか
file.isDir();                                // ディレクトリか
file.isReadOnly();                           // 読取専用か
file.isHidden();                             // 隠しファイルか
file.isContiguous();                         // 連続ファイルか

// 名前取得
char name[256];
file.getName(name, sizeof(name));            // ファイル名取得

// タイムスタンプ
uint16_t date, time;
file.getModifyDateTime(&date, &time);        // 更新日時
file.getCreateDateTime(&date, &time);        // 作成日時
file.getAccessDateTime(&date, &time);        // アクセス日時

// タイムスタンプ設定
file.timestamp(T_WRITE, 2024, 3, 15, 10, 30, 0);

// 属性
int attr = file.attrib();                    // 属性取得
file.attrib(FS_ATTRIB_READ_ONLY);           // 属性設定
```

## ファイル属性

| 定数 | 説明 |
|------|------|
| `FS_ATTRIB_READ_ONLY` | 読取専用 |
| `FS_ATTRIB_HIDDEN` | 隠し |
| `FS_ATTRIB_SYSTEM` | システム |
| `FS_ATTRIB_DIRECTORY` | ディレクトリ |
| `FS_ATTRIB_ARCHIVE` | アーカイブ |

## エラー処理

```cpp
uint8_t err = file.getError();               // エラービット取得
bool writeErr = file.getWriteError();        // 書込エラー確認
file.clearError();                           // エラークリア
file.clearWriteError();                      // 書込エラーのみクリア
bool busy = file.isBusy();                   // デバイスビジー確認
```

## タイムスタンプコールバック

RTC対応のためのコールバック設定:

```cpp
void dateTimeCallback(uint16_t* date, uint16_t* time, uint8_t* ms10) {
  *date = FS_DATE(2024, 3, 15);
  *time = FS_TIME(10, 30, 0);
  *ms10 = 0;
}

FsDateTime::setCallback(dateTimeCallback);
// ... ファイル操作 ...
FsDateTime::clearCallback();
```

### 日付/時刻マクロ

```cpp
FS_DATE(year, month, day)    // year: 1980-2107, month: 1-12, day: 1-31
FS_TIME(hour, minute, second) // hour: 0-23, minute: 0-59, second: 0-59

FS_YEAR(fatDate)             // 年を抽出
FS_MONTH(fatDate)            // 月を抽出
FS_DAY(fatDate)              // 日を抽出
FS_HOUR(fatTime)             // 時を抽出
FS_MINUTE(fatTime)           // 分を抽出
FS_SECOND(fatTime)           // 秒を抽出 (2秒精度)
```

## 高速データロギング向け

```cpp
// 連続ファイルの事前確保 (断片化防止)
FsFile file = sd.open("data.bin", O_WRONLY | O_CREAT | O_TRUNC);
file.preAllocate(1024 * 1024);  // 1MB事前確保

// BufferedPrint で高速書き込み
BufferedPrint<FsFile, 64> bp;
bp.begin(&file);
bp.printField(value, ',');
bp.sync();

// RingBuf でISR安全なロギング
RingBuf<FsFile, 512> rb;
rb.begin(&file);
rb.memcpyIn(data, len);  // ISRから呼べる
rb.writeOut(rb.bytesUsed());  // メインループで書き出し
```
