# WCH-Link USB protocol — the `minichlink -C linke` subset

Authoritative framing for the WCH-Link personality (product 2). Every fact here is
taken from the stock host driver, not guessed from old WCH utilities:

- `minichlink/pgm-wch-linke.c` (cnlohr/ch32fun, `master`) — line numbers below.
- Cross-ref: `minichlink/minichlink.c` for the DMI register algorithm layer.

The machine-usable request/reply byte arrays live in
[`tests/wch_link_fixtures.hpp`](../tests/wch_link_fixtures.hpp).

## Transport (verified)

- Device `1a86:8010`, **interface 0** claimed directly (`pgm-wch-linke.c:158,260`).
- Bulk **OUT `0x01`** / **IN `0x81`** for commands and replies (`WCHTIMEOUT = 5000` ms,
  `wch_link_command`, `pgm-wch-linke.c:59,71,81`).
- Bulk **OUT `0x02`** / **IN `0x82`** for `wlink` bulk transfers (`flash_op`
  upload, write chunks, `41 01 01 04`/`05` chunk ACKs, big-endian memory dumps).
- **Every command triggers an IN read.** `wch_link_command` always issues the
  `0x81` bulk-IN after the OUT, even when the caller passes `reply = NULL`
  (`pgm-wch-linke.c:74–81`). **Design consequence:** the probe must answer *every*
  command with at least one byte on EP1 IN, or the host blocks for the full 5 s
  timeout per command. There is no "silent" command.
- `FORCE_EXTERNAL_CHIP_DETECTION=1` in current builds: chip detection and flash
  run host-side on raw DMI reads/writes, so the `81 0d 01 02` reply's chip-id
  fields are not parsed by the host (`#if !FORCE_EXTERNAL_CHIP_DETECTION`,
  `pgm-wch-linke.c:471`). The DMI command (`81 08 06 …`) is the load-bearing path.

## Reply-byte contract legend

- **[V]** host-verified: the host reads/branches on this byte — must be correct.
- **[I]** host-ignored under `FORCE_EXTERNAL_CHIP_DETECTION`: content free, but a
  reply of the right shape/length must still be sent. The firmware sends a
  correctly-shaped placeholder; the exact bytes a genuine WCH-LinkE would return are
  not reproduced (the host does not read them).

## Command table

### `81 0d 01 01` — reset probe state + report version/type
`LESetupInterface`, `pgm-wch-linke.c:384,386–408`. Reply (7 bytes):

```
82 0d 04 <major> <minor> <type> 00
         [I]      [I]     [V]   [I]
```
- `type` = `rbuff[5]` selects the printed name; **`18` (0x12) = WCH-LinkE** (`:402`).
- `major`=`rbuff[3]`, `minor`=`rbuff[4]` are printed only.
- Canonical fixture: `82 0d 04 02 08 12 00`.

### `81 0d 01 ff` — stop / exit programming, release session
`LEResetInterface`/`LESetupInterface`, `pgm-wch-linke.c:355,382,450`. Called with
`reply=NULL` → content **[I]**, but a non-empty reply is mandatory (see transport).

### `81 0d 01 09` / `81 0d 01 0a` — target 3.3 V on / off
`LEControl3v3`, `pgm-wch-linke.c`. These are the stock LinkE commands used by
minichlink `-3` and `-t`. The probe releases any active DMI session before
changing the power-switch state and always sends the mandatory non-empty reply.

### `81 0d 01 02` — connect / detect target
`pgm-wch-linke.c:370,374,429,435`. Reply carries the family and four-byte chip ID:
- retry if `transferred == 4` **[V-length]**, or if reply starts `81 55 01` **[V]**
  (`:371,436`) → probe must **not** produce those on success.
- under FORCE_EXTERNAL detection, minichlink ignores the family and chip ID.
- Documented genuine shape (comment `:370`): `82 0d 05 09 00 30 05 00`. The length
  byte covers the five payload bytes. The firmware reads the target's WCH-specific
  DMI register `0x7f`, maps it to the WCH family code, and returns the actual ID;
  probe-rs uses both fields for target detection.
- CH5xx BLE parts (CH57x/CH58x/CH59x) leave DMI `0x7f` unimplemented: it reads
  `0`. In that case the firmware follows minichlink (`minichlink.c`, the
  `sevenf_id == 0` path) and reads the one-byte `R8_CHIP_ID` at `0x40001041`
  through the program buffer: clear `abstractcs.cmderr` and `abstractauto`, save
  `x8` (`command = 0x00221008`, read `data0`), load `progbuf0 = lbu x8, 0(x8)`
  (`0x00044403`) and `progbuf1 = ebreak`, write the address to `data0`, run
  `0x00271008` (transfer to `x8` + postexec), read `x8` back, then **always**
  restore the saved `x8` (`0x00231008`), even after a `cmderr`, because the hart
  may be halted inside live firmware. The reported ID is `byte << 24`
  (`0x93000000` on CH585). CH581–583 report family `0x07`; CH584/585/591/592
  report `0x0b`, the code a genuine WCH-LinkE returns for CH585 and one probe-rs
  0.32 knows.
- if the target is absent, unreadable, or unsupported, the firmware returns the
  WCH error frame `81 55 01 01` and releases the wire session.

### `81 0c 02 <family> <speed>` — set target family + interface speed
`pgm-wch-linke.c:376,411`, `wlink` `SetSpeed`. Reply: `82 0c 01 01` (`0x01`
required by `wlink`). Also hints `family` before connect.

### `81 08 06 <reg> <d3 d2 d1 d0> <op>` — one DMI operation
`LEWriteReg32`/`LEReadReg32`, `pgm-wch-linke.c:294–345`. 9-byte request.
- `reg` = 7-bit DMI address; `op` = `1` read, `2` write (`:298,321`).
- Data is **big-endian** in request bytes 4..7 (`:301–304`).
- Reply (9 bytes): host reads data big-endian from `rbuff[4..7]` and status `rbuff[8]`
  (`:329–330`).

```
82 08 06 <reg> <d3 d2 d1 d0> <status>
[I][I][I] [I]  [V big-endian] [V]
```
- **status [V]:** `0x02` or `0x03` = error; anything else = OK (`:310,330`).
  `rbuff[3]==reg` check exists but is commented out — echo `reg` anyway.
- `resplen`/`transferred` **must be 9** or the host errors (`:310,330`) → **[V-length]**.

### `81 0d 01 03` — hold / recovery
`pgm-wch-linke.c:455,582`. Reply **[I]**; the firmware returns a framed generic
acknowledgement.

### `81 0d 01 13` — force reset line low (host fallback)
`wch_link_multicommands`, `pgm-wch-linke.c:449`. Reply **[I]**, non-empty mandatory.

### `81 0b 01 <mode>` — target reset
`wlink` `Reset` / `minichlink` (`:462`). `0x01`/`0x03`: reset and run; `0x02`:
reset and halt. Reply `82 0b 01 00` (no-op when disconnected) or `81 55 01 01`.

### `81 0d 01 04` / `81 11 01 <family>` / `81 06 01 <subcmd>` — chip info & protection (`wlink`)
- `81 0d 01 04` (`GetChipRomRamSplit`): reply `82 0d 01 <OBR[9:8]>`.
- `81 11 01 <family>` (`GetChipInfo`): 20 raw big-endian bytes (`FLACAP | UID1..3 | ChipID`), or `81 55 01 01`.
- `81 06 01 <subcmd>` (`ConfigChip`, FPEC only): `0x01` read-protect (`82 06 01 01`/`02`), `0x04` write-protect (`82 06 01 00`/`01`); others `81 55 01 01`.

### `81 01` / `81 02` / `81 03` — `wlink` EP2 fast-flash & bulk read
- `81 01 08 <addr:be> <len:be>` / `81 03 08 <addr:be> <len:be>`: set write / read region.
- `81 02 01 <op>` (`Program`, reply `82 02 01 <op>` or `81 55 01 01`):
  - `0x06` Prepare · `0x08` End (clears bulk state & loaded `flash_op`).
  - `0x05` WriteFlashOP: streams host `flash_op` blob from EP2 OUT to target SRAM `codeAddr`.
  - `0x07`/`0x0b` CommitFlashOP: validates upload and runs `flash_op` unlock (`a0 = 1`).
  - `0x02`/`0x04` WriteFlash[AndVerify]: streams EP2 OUT chunks (1 KiB on V003/V00x/CH641, 4 KiB elsewhere) to `dataAddr`, runs `flash_op`, emits 4-byte EP2 IN status (`41 01 01 04` OK / `05` error).
  - `0x01` EraseFlash: `flash_op` mass erase if loaded, else FPEC mass erase.
  - `0x0c` ReadMemory: streams big-endian 32-bit words over EP2 IN.

## Tapioca-private transport diagnostics

The probe reserves family `0x7f` for passive post-mortem diagnostics. Stock
WCH-Link hosts do not send this family, so it does not alter their protocol flow or
start a new target session.

- `81 7f 01 00` returns a versioned 43-byte snapshot: selected transport
  (RVSWD/RVSWIO), first latched wire error and raw reply, plus frame, busy, target
  fault, parity-error and timeout counters. RVSWIO reports a PIOC mailbox timeout
  with raw status `0xff`, and a wire-release timeout with raw status `0x02`.
- `81 7f 01 01` clears both transport snapshots.
- A successful target attach clears prior evidence. The first subsequent error is
  latched while counters continue, including through normal session cleanup.

Build and query the reader with:

```sh
make diagnose-wchlink SERIAL=<probe-serial>
make diagnose-wchlink SERIAL=<probe-serial> DIAG_ARGS=--clear
```

## Error / negative fixtures
- DMI error: reply `… <status=0x02>` → host takes the error branch (`:310,330`).
- Absent target: host expects the connect retry loop to terminate via bounded
  behavior, never a hang — the probe answers each command; it does not stall EP1.

## Note on the [I] placeholder bytes
Every **[I]** byte above (the exact `81 0d 01 ff`, `81 0c 02`, `81 0d 01 02` and
`81 0d 01 13` replies) is host-ignored under `FORCE_EXTERNAL_CHIP_DETECTION`, so the
firmware only needs to return a reply of the right shape and length — which it does,
and which `minichlink` drives correctly. Reproducing a genuine WCH-LinkE's exact
values (from a usbmon / Wireshark capture) would only matter for a host tool that
parses the chip-detection replies; `minichlink` on the direct-DMI path does not.
