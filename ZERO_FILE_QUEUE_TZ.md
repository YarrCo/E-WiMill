# TZ: File Queue for ESP32-S3-Zero

Date: 2026-04-19
Branch: `debug/esp32-s3-zero-usb-trace`
Base: stable USB trace build

## Goal

Add a safe file queue for `ESP32-S3-Zero` so new CNC files can be received while the machine continues working from USB storage.

The first implementation must not affect boot logic, STA/AP startup, MSC startup, or the current stable USB trace behavior.

## Main Idea

- Area `A` is the working USB storage visible to the machine.
- Area `B` is a hidden Zero-only queue/inbox.
- While the machine works, Zero does not modify `A`.
- New files are accepted only into `B`.
- On explicit operator action, Zero performs:
  1. `detach`
  2. copy queued files from `B` to `A`
  3. `attach`

## Operator Flow

1. The machine processes a part from USB storage.
2. The operator uploads one or more new files.
3. Files go to queue area `B`.
4. LED shows that pending files exist.
5. After machining completes, the operator starts sync:
   - triple button click, or
   - `DETACH` from web UI
6. Zero performs `detach -> sync queue -> attach`.
7. LED returns to normal state.

## Important Rule for Reimplementation

To avoid repeating the previous regression, development must be incremental:

### Step 1

- separate TZ only
- no runtime changes
- no boot changes
- no Wi-Fi changes
- no MSC changes

### Step 2

- queue backend skeleton
- no calls from `app_main`
- no calls from `setup_mode_autostart`
- no calls from `msc_init`

### Step 3

- read-only queue status in UI/API
- no background queue processing

### Step 4

- upload into queue backend
- still no sync yet

### Step 5

- manual sync `detach -> copy -> attach`

### Step 6

- LED signaling
- button triple-click
- queue deletion and error handling

## Requirements

### Queue Semantics

- multiple files may be queued
- if a queued file with the same name already exists, it is replaced
- during sync, overwrite target file in `A` with the same safe replace logic already used by web upload

### UI

In `STORAGE` later add:

- queue state
- file count
- total bytes
- list of queued files
- delete action for queued items

### LED

Later define:

- normal ready state
- pending queue state
- sync in progress state
- sync error state

## Open Implementation Choice

Queue area `B` may be implemented as:

1. a hidden second partition on SD
2. a Zero-only container on SD
3. another controlled local storage format

For the first working version, reliability is more important than elegance.

## Non-Goals for Early Steps

- automatic safe sync
- automatic SD repartitioning in first boot
- touching boot mode logic
- touching STA autostart logic
- touching stable USB trace behavior
