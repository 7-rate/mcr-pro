# SdFat FsLib 統一ファイルシステムAPI

FsLibはFAT16/FAT32とexFATを透過的に扱う統一レイヤー。
`SDFAT_FILE_TYPE=3`で使用。推奨の使い方。

## クラス構成

```
FsVolume
├── 内部: newalign_t m_volMem[] (FatVolume or ExFatVolume を格納)
├── FatVolume* m_fVol (FAT使用時に有効)
├── ExFatVolume* m_xVol (exFAT使用時に有効)
└── static FsVolume* m_cwv (グローバルCWV)

FsBaseFile
├── 内部: newalign_t m_fileMem[] (FatFile or ExFatFile を格納)
├── FatFile* m_fFile (FAT使用時)
└── ExFatFile* m_xFile (exFAT使用時)

FsFile = StreamFile<FsBaseFile, uint64_t>
    └── Arduino Stream互換
```

## メモリオーバーレイ設計 (FsNew.h)

ヒープ使用を避けるため、placement newで共用バッファに構築:

```cpp
// FsVolumeの初期化
bool FsVolume::begin(FsBlockDevice* dev, ...) {
  // まずexFATを試行
  m_xVol = new (m_volMem) ExFatVolume;
  if (m_xVol->begin(...)) return true;
  m_xVol = nullptr;

  // 次にFATを試行
  m_fVol = new (m_volMem) FatVolume;
  if (m_fVol->begin(...)) return true;
  m_fVol = nullptr;
  return false;
}
```

**設計のポイント**:
- exFATを先に試行 (大容量カード対応)
- 自動判定で適切なFS型を選択
- ヒープフラグメンテーション回避

## メソッドルーティングパターン

全メソッドが三項演算子で適切な実装にルーティング:

```cpp
uint8_t FsVolume::fatType() const {
  return m_fVol ? m_fVol->fatType() :
         m_xVol ? m_xVol->fatType() : 0;
}

bool FsBaseFile::isOpen() const {
  return m_fFile ? m_fFile->isOpen() :
         m_xFile ? m_xFile->isOpen() : false;
}
```

## FsVolume 主要メソッド

### 初期化
```cpp
bool begin(FsBlockDevice* dev, bool setCwv = true,
           uint8_t part = 0, uint32_t volStart = 0);
```

### ボリューム情報
```cpp
uint8_t fatType() const;             // FAT_TYPE_FAT16/32/EXFAT
uint32_t clusterCount() const;
int32_t freeClusterCount() const;
uint32_t bytesPerCluster() const;
uint32_t sectorsPerCluster() const;
```

### ファイル操作
```cpp
FsFile open(const char* path, oflag_t oflag = O_RDONLY);
bool exists(const char* path);
bool remove(const char* path);
bool rename(const char* oldPath, const char* newPath);
bool truncate(const char* path, uint64_t length);
int attrib(const char* path);
bool attrib(const char* path, uint8_t bits);
```

### ディレクトリ操作
```cpp
bool chdir(const char* path);
void chvol();
bool mkdir(const char* path, bool pFlag = true);
bool rmdir(const char* path);
bool ls(print_t* pr, uint8_t flags = 0);
bool ls(print_t* pr, const char* path, uint8_t flags);
```

## FsBaseFile 主要メソッド

### オープン
```cpp
bool open(const char* path, oflag_t oflag = O_RDONLY);
bool open(FsVolume* vol, const char* path, oflag_t oflag);
bool open(FsBaseFile* dir, const char* path, oflag_t oflag);
bool open(FsBaseFile* dir, uint32_t index, oflag_t oflag);
bool openRoot(FsVolume* vol);
bool openCwd();
bool openNext(FsBaseFile* dir, oflag_t oflag);
bool close();
```

### 読み書き
```cpp
int read();
int read(void* buf, size_t count);
size_t write(uint8_t b);
size_t write(const void* buf, size_t count);
int peek();
int fgets(char* str, int num, char* delim = nullptr);
```

### 位置操作
```cpp
bool seekSet(uint64_t pos);
bool seekCur(int64_t offset);
bool seekEnd(int64_t offset = 0);
void rewind();
uint64_t curPosition() const;
uint64_t fileSize() const;
int available();
```

### ファイル管理
```cpp
bool sync();
void flush();
bool truncate(uint64_t length);
bool truncate();
bool preAllocate(uint64_t length);
bool remove();
bool rename(const char* newPath);
bool rmdir();
```

### メタデータ
```cpp
bool isOpen() const;
bool isFile() const;
bool isDir() const;
bool isReadOnly() const;
bool isContiguous() const;
size_t getName(char* name, size_t len);
bool getModifyDateTime(uint16_t* pdate, uint16_t* ptime);
bool getCreateDateTime(uint16_t* pdate, uint16_t* ptime);
bool timestamp(uint8_t flags, uint16_t year, uint8_t month, ...);
int attrib();
bool attrib(uint8_t bits);
```

## FsFormatter

ボリュームサイズに応じて自動的にFAT/exFATを選択してフォーマット:

```cpp
class FsFormatter {
  bool format(FsBlockDevice* dev, uint8_t* secBuffer, print_t* pr);
  // sectorCount <= 67108864 → FAT
  // sectorCount >  67108864 → exFAT
};
```

## 使用例 (本プロジェクト向け)

```cpp
#include <SdFat.h>

SdFs sd;
FsFile file;

void setup() {
  // SPI接続でSD初期化
  if (!sd.begin(SdSpiConfig(CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(24)))) {
    // エラー処理
    return;
  }

  // ログファイル追記
  file = sd.open("race_log.csv", O_WRONLY | O_CREAT | O_APPEND);
  if (!file) {
    // エラー処理
    return;
  }
  file.println("time,sensor,speed,steering");
}

void logData(uint32_t t, int sensor, float speed, int steer) {
  file.print(t); file.write(',');
  file.print(sensor); file.write(',');
  file.print(speed, 2); file.write(',');
  file.println(steer);
}

void stopLogging() {
  file.close();
}
```
