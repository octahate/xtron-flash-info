# Xtron Pro 16 MB Flash Storage Manager

A lightweight (~37 KB) standalone UF2 utility for the **Ovobot Xtron Pro** (STM32F412RE) that inspects and manages the 16 MB external W25Q128 SPI flash across all Xtron Pro emulators without touching Ovobot's FTL or MakeCode/Arcade apps.

## Features
- **Page 1 — `FLASH 16MB` Overview:** Visual stacked storage bar + exact KB/MB and 64 KB block counts for **Xtron OS**, **Arduboy FX** (`ABFXCART` + `ABFXGAME` / `0xAB`), **Arduboy Saves** (`ABFXSAVE`), **Game Boy ROMs** (`GBROMS01` / `0x6B`), **PICO-8 Carts** (`P8CART01` / `0x6D`), **GB/P8 Saves** (`GBSAVE01` / `P8SAVE01`), and **Free Space**.
- **Page 2 — `ARDUBOY GAMES`:** Scrollable list of standalone `ABFXGAME` titles with **`A: DELETE`** + confirmation screen that immediately reclaims all 64 KB blocks of the deleted game.
- **Page 3 — `GAME BOY ROMS`:** Scrollable per-ROM size list with **`A: DELETE`** + confirmation screen and safe in-place compaction that reclaims freed 64 KB blocks immediately.
- **Page 4 — `PICO-8 CARTS`:** Scrollable per-cart size list with **`A: DELETE`** + confirmation screen and safe in-place compaction.
- **Page 5 — `BLOCK MAP 256`:** Interactive 16×16 color-coded map of all 256 physical 64 KB blocks showing block type, live page count, and erase count.

## Controls
| Button | Action |
|---|---|
| **`Left` / `Right`** (or `<` / `\|\|\|`) | Switch between the 4 pages |
| **`Up` / `Down`** | Select game (Pages 2–3) or inspect physical block (Page 4) |
| **`A`** | Delete selected game with confirmation (Pages 2–3) / Rescan flash (Pages 1 & 4) |
| **`B`** | Cycle screen brightness / Cancel delete |

## Quick Start
Copy [`release/flash_info_xtron.uf2`](release/flash_info_xtron.uf2) onto your Xtron Pro USB drive (`XTRON`).

## Building from Source
```bash
./build_xtron.sh
```
