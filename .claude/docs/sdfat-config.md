# SdFat 設定オプション (SdFatConfig.h)

コンパイル時に設定するマクロ一覧。

## ライブラリ基本設定

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `SDFAT_FILE_TYPE` | 1 | ファイルシステム型: 1=FAT, 2=exFAT, 3=統一 |
| `ENABLE_ARDUINO_FEATURES` | 1 | Arduino統合を有効化 |
| `ENABLE_ARDUINO_SERIAL` | 1 | Arduino Serial対応 |
| `ENABLE_ARDUINO_STRING` | 1 | Arduino String対応 |

## ファイルシステムオプション

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `USE_LONG_FILE_NAMES` | 1 | ロングファイルネーム対応 (最大255文字) |
| `USE_UTF8_LONG_NAMES` | 1 (非AVR) | UTF-8ファイル名対応 |
| `FAT12_SUPPORT` | 1 | FAT12ボリューム対応 |
| `USE_FAT_FILE_FLAG_CONTIGUOUS` | 1 | 連続ファイル最適化 |
| `MAINTAIN_FREE_CLUSTER_COUNT` | 0 | 空きクラスタ数の更新維持 |
| `DESTRUCTOR_CLOSES_FILE` | 0 | デストラクタでファイルclose (ヒープ使用) |

## パフォーマンスオプション

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `ENABLE_DEDICATED_SPI` | 1 | 専用SPI対応 (高速化) |
| `USE_SEPARATE_FAT_CACHE` | 1 (ARM) | FAT用の別512Bキャッシュ |
| `USE_EXFAT_BITMAP_CACHE` | 1 (ARM) | exFATビットマップ用別キャッシュ |
| `USE_MULTI_SECTOR_IO` | 1 (大型MCU) | マルチセクタI/O |
| `USE_SD_CRC` | 0 | SDカードCRC: 0=無効, 1=SW, 2=HW |
| `USE_SPI_ARRAY_TRANSFER` | 1 | 配列転送で標準SPI使用 |
| `ENDL_CALLS_FLUSH` | 0 | endlでflush (コスト大) |

## SPI設定

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `SPI_DRIVER_SELECT` | 0 | 0=自動, 1=標準, 2=ソフトSPI, 3=外部 |
| `SD_MAX_INIT_RATE_KHZ` | 400 | SD初期化時の最大クロック (kHz) |
| `SD_CHIP_SELECT_MODE` | 0 | CS制御: 0=内部, 1=weak, 2=ユーザ定義 |

## タイムスタンプ

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `FS_DEFAULT_DATE` | 2000/1/1 | RTC未使用時のデフォルト日付 |
| `FS_DEFAULT_TIME` | 0:00:00 | RTC未使用時のデフォルト時刻 |

## デバッグ

| マクロ | デフォルト | 説明 |
|--------|-----------|------|
| `CHECK_FLASH_PROGRAMMING` | 1 | フラッシュプログラミング安全チェック |
| `INCLUDE_SDIOS` | 0 | C++ iostream有効化 |
| `USE_DBG_MACROS` | 0 | デバッグマクロ: 0=無効, 1=fail/halt, 2=+warn |

## RA4M1 (本プロジェクト) 向け注意

- `HAS_SDIO_CLASS`: 非対応 (SPI接続のみ)
- `SD_HAS_CUSTOM_SPI`: プラットフォーム依存で確認必要
- `USE_SIMPLE_LITTLE_ENDIAN`: ARM系なので1 (最適化有効)
- SRAM 32KB のため `USE_SEPARATE_FAT_CACHE` は追加512Bの消費に注意
