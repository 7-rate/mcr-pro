# SdFat SDカード通信・SPIドライバー

## SDカードクラス階層

```
FsBlockDeviceInterface (抽象ブロックデバイス)
    ↓
SdCardInterface (SDカード抽象インターフェース)
    ├── SharedSpiCard (SPI共有バス用)
    │     └── DedicatedSpiCard (SPI専用バス用、高速)
    └── SdioCard (SDIO接続用、対応ボードのみ)

SdCardFactory (カードインスタンス生成)
SdCard (typedef: SdioCard or DedicatedSpiCard)
```

## SPI設定

### SdSpiConfig 構造体

```cpp
SdSpiConfig(SdCsPin_t csPin,
            uint8_t options = SHARED_SPI,
            uint32_t maxSck = SD_SCK_MHZ(50),
            SpiPort_t* spiPort = nullptr);
```

| パラメータ | 説明 |
|-----------|------|
| `csPin` | チップセレクトピン番号 |
| `options` | `SHARED_SPI` (0) or `DEDICATED_SPI` (1) |
| `maxSck` | 最大SCKクロック周波数 |
| `spiPort` | SPIポート (nullptr=デフォルト) |

### SCKクロック指定マクロ

```cpp
SD_SCK_MHZ(maxMhz)      // MHz単位
SD_SCK_HZ(maxSpeed)     // Hz単位

// レガシー定数
SPI_FULL_SPEED           // 50 MHz
SPI_HALF_SPEED           // 4 MHz (AVR) / 25 MHz
SPI_QUARTER_SPEED        // 2 MHz (AVR)
SPI_EIGHTH_SPEED         // 1 MHz (AVR)
SPI_SIXTEENTH_SPEED      // 500 kHz (AVR)
```

### SPI共有 vs 専用

```cpp
// 共有バス (他デバイスと共用、beginTransaction/endTransaction使用)
SdSpiConfig config(csPin, SHARED_SPI, SD_SCK_MHZ(25));

// 専用バス (SD専用、CSを常時LOW保持で高速)
SdSpiConfig config(csPin, DEDICATED_SPI, SD_SCK_MHZ(50));
```

## SPIドライバー選択 (SPI_DRIVER_SELECT)

| 値 | ドライバー | 説明 |
|----|-----------|------|
| 0 | 自動 | カスタムSPIがあればそれを使用、なければ標準 |
| 1 | 標準Arduino SPI | `SPIClass`使用 |
| 2 | ソフトウェアSPI | GPIO bit-bang |
| 3 | 外部 | ユーザー実装の`SdSpiBaseClass`派生 |

### ソフトウェアSPI使用例

```cpp
// SPI_DRIVER_SELECT = 2 の場合
SoftSpiDriver<MISO_PIN, MOSI_PIN, SCK_PIN> softSpi;
SdSpiConfig config(CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(0), &softSpi);
sd.begin(config);
```

### 外部SPIドライバーインターフェース

```cpp
class SdSpiBaseClass {
  virtual void activate();
  virtual void begin(SdSpiConfig config);
  virtual void deactivate();
  virtual void end();
  virtual uint8_t receive();
  virtual uint8_t receive(uint8_t* buf, size_t count);
  virtual void send(uint8_t data);
  virtual void send(const uint8_t* buf, size_t count);
  virtual void setSckSpeed(uint32_t maxSck);
};
```

## ブロックデバイスインターフェース

```cpp
class FsBlockDeviceInterface {
  virtual void end();
  virtual bool isBusy();
  virtual bool readSector(uint32_t sector, uint8_t* dst);
  virtual bool readSectors(uint32_t sector, uint8_t* dst, size_t ns);
  virtual uint32_t sectorCount();
  virtual bool syncDevice();
  virtual bool writeSector(uint32_t sector, const uint8_t* src);
  virtual bool writeSectors(uint32_t sector, const uint8_t* src, size_t ns);
};
```

## SDカード情報取得

### CID (カード識別情報)
```cpp
cid_t cid;
sd.card()->readCID(&cid);
// cid.mid  - メーカーID
// cid.oid  - OEM/アプリケーションID
// cid.pnm  - 製品名 (5文字)
// cid.prv  - 製品リビジョン
// cid.psn  - シリアル番号
// cid.mdt  - 製造日
```

### CSD (カード固有データ)
```cpp
csd_t csd;
sd.card()->readCSD(&csd);
// csd.capacity()         - 容量 (セクタ数)
// csd.eraseSingleBlock() - 単一ブロック消去対応
// csd.eraseSize()        - 消去サイズ
```

### カードタイプ
```cpp
uint8_t type = sd.card()->type();
// SD_CARD_TYPE_SD1  = 1  // SD V1
// SD_CARD_TYPE_SD2  = 2  // SD V2 (標準容量)
// SD_CARD_TYPE_SDHC = 3  // SDHC/SDXC (大容量)
```

## SD通信プロトコル概要

### 初期化シーケンス
1. CS=HIGH, 74+クロック送出 (SPI初期化)
2. CMD0 (GO_IDLE_STATE) → R1_IDLE_STATE
3. CMD8 (SEND_IF_COND) → V2カード検出
4. CMD55+ACMD41 (SD_SEND_OP_COMD) → 初期化完了まで繰り返し
5. CMD58 (READ_OCR) → SDHC/SDXC判定
6. 高速クロックに切替え

### 主要コマンド
| コマンド | 用途 |
|---------|------|
| CMD0 | カードリセット |
| CMD8 | インターフェース条件確認 |
| CMD17 | 単一セクタ読み取り |
| CMD18 | 複数セクタ読み取り |
| CMD24 | 単一セクタ書き込み |
| CMD25 | 複数セクタ書き込み |
| CMD32/33/38 | 消去 (開始/終了/実行) |

### タイムアウト値
| 操作 | タイムアウト (ms) |
|------|-----------------|
| CMD0リトライ | 10回 |
| 初期化 | 2000 |
| コマンド | 300 |
| 読み取り | 300 |
| 書き込み | 600 |
| 消去 | 10000 |

## エラーコード (一部)

| コード | 説明 |
|--------|------|
| `SD_CARD_ERROR_NONE` | エラーなし |
| `SD_CARD_ERROR_CMD0` | CMD0失敗 (カード未挿入?) |
| `SD_CARD_ERROR_CMD8` | CMD8失敗 (V1カード or 未対応) |
| `SD_CARD_ERROR_ACMD41` | 初期化タイムアウト |
| `SD_CARD_ERROR_READ_TIMEOUT` | 読み取りタイムアウト |
| `SD_CARD_ERROR_WRITE_TIMEOUT` | 書き込みタイムアウト |

## RA4M1プロジェクト向けメモ

- SDIO非対応: SPI接続のみ使用
- 48MHz動作: `SD_SCK_MHZ(24)` 程度が安全な最大値
- SRAM 32KB: マルチキャッシュ使用時はメモリ消費に注意
- `DEDICATED_SPI`推奨: 他SPIデバイスがなければ高速化に有効
