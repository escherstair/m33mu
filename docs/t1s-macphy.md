# 10BASE-T1S MAC-PHY: onsemi T30HM1TS2500 on SPI

An off-chip device model of the onsemi T30HM1TS2500 (onsemi's driver calls it
"S2500"), a 10BASE-T1S MAC-PHY with an OPEN Alliance TC6 SPI interface. The
firmware talks TC6 to it over any SPI bus; frames go to a TAP, VDE or
in-process hub backend. Several m33mu processes on one `vde_switch` form one
multidrop segment. The model reproduces what the firmware sees, not the
physics: no bit timing, no PLCA cycle, no collisions.

Used on `stm32h5f4`, `stm32h563` and `stm32h533`. The device code uses only
the generic SPI bus (`include/m33mu/spi_bus.h`) and GPIO hooks
(`include/m33mu/gpio.h`). CS edges are seen at once only where GPIO changes
call `mm_spi_bus_poll_all` (stm32h5, stm32l552, stm32u585:
`cpu/stm32h5_mmio.c:994`, `cpu/stm32l552/stm32l552_mmio.c:1091`,
`cpu/stm32u585/stm32u585_mmio.c:1059`). Other SoCs build, but sample CS only
at the next byte (`spi_bus.c:50-72`) and may merge back-to-back transactions.

Supported hosts: the Linux oa_tc6 framework with the S2500 v14 driver, and
Zephyr/libtc6-style generic TC6 code adapted to the S2500 register map. The
Microchip LAN865x MAC driver is out of scope: it uses MCONTROL0 bits 3:2
(reserved here, DS p46-47) for TX/RX enable and writes its MAC to MMS1
0x22/0x23 (MADDRMASK1L/H here, DS p18) (`lan865x.c:16-18, :31-33`).

Sources:
- `DS pN`: T30HM1TS2500/D Rev. 0, September 2026, page N.
- `OA §x`: OPEN Alliance 10BASE-T1x MAC-PHY Serial Interface V1.1 (Dec 2021).
  The datasheet defers every header, footer and control-transaction layout to
  this spec (DS p10, p11, p26). IDVER = 0x11 means V1.1 (DS p21).
- `LX`: Linux `drivers/net/ethernet/oa_tc6.c` (torvalds master, 2026-12-21).
- `S2500 v14`: onsemi's Linux S2500 driver, netdev series 1243569 v14
  (2026-12-14), not merged.
- `Z`: Zephyr `drivers/ethernet/oa_tc6.c`. `M`: Microchip libtc6 3.1.8,
  used only as a behaviour reference: its licence forbids copying.

Facts that no source confirms are marked UNCONFIRMED. Each one is a model
choice, listed under Open questions.

## Terms

| Term | Meaning |
|---|---|
| MMS | Memory map selector, 4 bits in the control header. Groups 0, 1 and 12 are 32-bit; 2, 3 and 4 are 16-bit (DS p17 Table 8). |
| Transaction | Everything between a CS_N falling edge and the next rising edge. |
| Unit | A data chunk or a control command inside a transaction. |
| Chunk | One data unit: `CPS` + 4 bytes in each direction. TX: header, then payload. RX: payload, then footer (OA §7.3.2-7.3.4). |
| CPS | Chunk payload size, from `CONFIG0.CPS`: 3 = 8, 4 = 16, 5 = 32, 6 = 64 bytes (default 6) (DS p26). |
| Credit | One free TX buffer chunk. `BUFSTS.TXC`, reset value 60 (DS p30). |
| RCA | RX chunks the host can read (DS p30; footer RCA, OA §7.3.7). |
| Word | 32 bits, sent MSB byte first (OA §7.1, §7.4.4). |
| Commit | The point where a chunk's RX payload counts as delivered: the last footer byte, with NORX = 0 (OA Fig. 21 `NEXT_CHUNK`). |
| Backend | One `struct mm_eth_backend` handle: TAP, VDE or hub. Frames carry no FCS. |
| Hub | New in-process backend: handles opened with the same name form one broadcast segment. |
| Boot | The time from a reset to `STATUS0.RESETC` = 1: td(boot) typ 5.3 ms (DS p9 Table 6). |

## Decisions

| Decision | Reason | Source |
|---|---|---|
| One new device `src/m33mu/t1s_macphy.c` + `include/m33mu/t1s_macphy.h`, shaped like `tpm_tis.c`: instance array (max 4), `parse_spec`, `register_cfg`, `reset_all`, `poll_all`, `shutdown_all` | Same plumbing as every SPI device | `src/m33mu/tpm_tis.c:698-824` |
| Bit layouts from OA V1.1 | The datasheet defers them to OA | DS p10, p11, p21 |
| Scope: TC6 protocol, full register map as storage, MAC filter, IRQ_N, backend frames, multi-node over VDE. PLCA registers stored, not timed | Lead's step 1 + 2 | — |
| Timestamping, PTP clock, compare/capture, topology discovery, SQI, HDD, sleep: registers readable, no behaviour beyond the fixed values below. Exceptions: `TD_CTRL.TD_EN` = 1 blocks TX; `HDD.HDD_CTRL` = 1 blocks TX and RX | Not needed for the firmware logic under test; the two gates are one condition each | DS p16, p117 |
| Footer TXC/RCA saturate at 31; `BUFSTS` fields saturate at 255 | OA defines saturation. DS p30 says "lower five bits", which would show 60 credits as 28 and 32 as 0 and stall every host. UNCONFIRMED | OA §8.5.7 (RCA), Figs. 17-18 (TXC); DS p30 |
| Unlisted registers and MMS read 0, writes ignored; multi-register access crosses holes | OA rule; S2500 v14 reads 14 registers from STATUS0 and 9 from CONFIG0, across holes | OA §7.4.2-7.4.3; S2500 v14 |
| RX frames reach the host with a 4-byte FCS appended | The datasheet is silent. LX assumes FCS attached and trims it, in a commit written by onsemi. UNCONFIRMED | LX oa_tc6.c:880-892 |
| TX with `FCSA` = 1: short frames padded to 60 bytes before the FCS | `MSTOCTETSTX` counts "padding added by the MAC". UNCONFIRMED | DS p64, p46 |
| Backend frames shorter than 60 bytes are zero-padded to 60 before RX filtering | A TAP host sends unpadded frames (ARP: 42 bytes); a real sender's MAC pads them on the wire. Without it, the runt rule (< 64 with FCS) drops them | DS p92 |
| Broadcast bypasses `ADRF` unless `BCSF` = 1; multicast with `ADRF` = 1 needs a matching filter. UNCONFIRMED | DS p11 treats both alike; the asymmetry comes from S2500 v14, which programs filter 1 with mask H = 0x0100 to accept all multicast, and from the p11 example accepting broadcast with only filter 0 | DS p11; S2500 v14 `s2500_set_multicast_mode` |
| `BCSF`/`MCSF` = 1 discard | DS p11 ("forwarding ... by clearing the BCSF and MCSF bits") and p46 agree | DS p11, p46 |
| RX packing: with `ZARFE` = `CSARFE` = 0 a frame starts at the word after the previous frame's end in the same chunk, if it does not also end there; otherwise at `SWO` = 0 of a new chunk | OA allows it; the S2500 has no ZARFE erratum and S2500 v14 does not set ZARFE, so hosts must handle mid-chunk starts | OA §7.3.6, §7.3.8.1; DS p25 |
| RX frames start only at chunk boundaries decided at chunk start, never mid-chunk on arrival | Model simplification: OA Fig. 21 `DATA` calls `update_rx` at word boundaries mid-chunk. Arrival time is not observable; always a legal footer; deterministic | OA §7.3.7 (any word boundary allowed) |
| A completed TX frame leaves for the backend inside the SPI byte that ends it; its credits return at the next poll | Store and forward (OA §8.5.16). Returning credits later makes `TXC` = 0 and the TX-credit IRQ reachable in long bursts | OA §8.5.16 |
| Boot after any reset takes 5.3 ms of virtual time; SPI control commands work during boot, `STATUS0` reads 0 until it ends; IRQ_N released | td(boot) typ (DS p9). Protects edge-triggered hosts only when they reset the chip themselves (RST_N or soft reset); the power-on edge may fire before the host arms its interrupt. Boot after soft reset or RST_N and register access during boot are UNCONFIRMED | DS p9 |
| Soft reset (`RESET.RESET` = 1) runs at the CS_N rising edge of the transaction that wrote it; the write echo stays correct | DS p24 | DS p24 |
| Without `rst=`, every emulator reset is a chip power-on; with `rst=`, only the first start and RST_N low reset the chip | Same convention as `spiflash`/`tpm_tis`. With RST_N wired, an MCU reset leaves the pin to its internal pull-up | DS p5 (54 kΩ pull-up) |
| Optional `rst=` pin; hosts that pulse RST_N and then wait for the IRQ edge need it | Linux and bare-metal hosts pulse RST_N (LX oa_tc6.c:1518-1524, M tc6-stub.c:120-125). RST_N low = reset (DS p15). Z arms an edge IRQ, pulses RST_N and blocks on RESETC forever, also in SYNC-loss recovery; without `rst=` that pulse is ignored and Z deadlocks | DS p5, p15; Z eth_lan865x.c:333, :362-365, :427-446 |
| No `plca_id=`/`plca_count=` options | The part has no PLCA strap: `PLCACTL1` resets to 0x08FF and the firmware programs it. Options would invent reset values. Node identity comes from the firmware | DS p112 |
| `mac=` sets octets 3-5 in `MACID0`/`MACID1`; default: random octets 3-5 per process, never 0 | The part has a factory MAC (DS p11); DS p152-153 list MACID reset 0, which is assumed to be the value before NVM load (UNCONFIRMED). S2500 v14 rejects MACID0 = MACID1 = 0. The chip never uses MACID itself, so `mac=` only changes what the firmware reads | DS p11, p152-154; S2500 v14 v14.mbox:5918-5919 |
| MACID layout (S2500 v14): octets 0-2 = OUI from PHYID (60:C0:BF, bit-reversed PHYID[31:10] as the driver computes it); `MACID1[7:0]` = octet 3, `MACID0[15:8]` = octet 4, `MACID0[7:0]` = octet 5; other bits 0. `mac=` with other octets 0-2: warns, octets 0-2 ignored (the attach banner shows 60:c0:bf). UNCONFIRMED | DS p152-153 give only `MACID[31:0]`; the vendor driver is the only layout source | S2500 v14 v14.mbox:5813-5817, :5921-5939 |
| New `hub=` backend option | Deterministic multi-node in CI without a switch, root or second process (host tests; a firmware with two MAC-PHYs) | — |
| eth backend becomes instance-based; `--vde`/`--tap` keep driving the on-chip ETH unchanged | A board can have both; one shared fd would split frames between them | `src/m33mu/eth_backend.c:33` |
| IRQ_N driven through `mm_gpio_set_external_input`: 0 asserted, 1 released, on change, and always at the first poll after a reset | Open drain, active low, external pull-up (DS p3, p5). The generic hook keeps the device SoC-independent. The GPIO reset after `reset_all` wipes external levels | `include/m33mu/gpio.h:67-71`; `cpu/stm32_gpio.c:263-264` |
| Polled from `mm_execution_state_poll_target_devices` | Covers every run-loop path except core lockup, and the web bridge | `mm_execution_state_poll_target_devices` in `src/execution_state.c`; its callers in `main()` |
| No snapshot or `--record` support | No off-chip device has any; there is no registration point for non-MMIO state, and `mmio_bus_save` has no production caller. Network I/O cannot be rewound | `include/m33mu/mmio.h:43-65`; notes below |
| Firmware fixture loops frames back with `CONTROL.LOOP` | Chip feature; one process, no backend, no root | DS p41 |

## SPI and TC6 behaviour

### Physical layer and framing

| Rule | Source |
|---|---|
| SPI mode 0, MSB first, words big-endian. The model sees bytes; fields are assembled MSB first | OA §7.1, §7.4.4 |
| CS_N: sampled from the `cs=` GPIO (high unless MODER = output; level from `mm_gpio_bank_read`), as `tpm_sample_cs` does. Edges are acted on in the `cs_level` callback, which the H5 GPIO model calls on every pin change | `tpm_tis.c:137-166`; `cpu/stm32h5_mmio.c:991-995` |
| Without `cs=`: the `end` callback is a CS rise and the first byte after it a CS fall. With `cs=`, `end` is ignored (it reaches every device on the bus). Hardware NSS (`CFG2.SSOE` = 1) must omit `cs=`: the NSS pin is in AF mode and would sample high forever, while the H5 SPI calls `end` | `spi_bus.c:99-114`; `cpu/stm32_spi.c:215-218`; `tpm_tis.c:148-153` |
| CS high: `xfer` returns 0xFF and ignores MOSI | `tpm_tis.c:597-600` |
| CS fall: byte counter 0, data state, chunk 0's RX payload staged (not committed) | OA §7.3.7, Fig. 17 |
| Each unit starts with a header word; bit 31 (DNC) selects data (1) or control (0) | OA §7.3.6, §7.4.1 |
| Several units of one kind per transaction, no limit | OA §7.2 |
| A header of the other kind after a unit is handled by its DNC; trace warns once | OA §7.2 calls it undefined |
| CS rise inside a unit (header included, byte count > 0): LOFE (below). CS rise between units is legal | DS p28; OA §7.5.2 |
| No resync timer, no JAMMING state: the next transaction is served normally | Model simplification; OA §8.4 |

### Parity

Odd parity over the whole word: bit 0 = 1 when bits 31:1 hold an even number
of ones (OA §8.5.2; LX oa_tc6.c:142-153). Checked on every header, generated
on every footer. Examples: `0x00000800` read STATUS0, `0x20000401` write
CONFIG0, `0x80000000` empty data chunk, `0xC0000001` header-error filler.

### Control command header (MOSI word 0)

| Bits | Field | Model |
|---|---|---|
| 31 | DNC | 0 |
| 30 | HDRB | ignored on MOSI |
| 29 | WNR | 1 write, 0 read |
| 28 | AID | 1: address does not increment (STDCAP.AIDC = 1, DS p23) |
| 27:24 | MMS | |
| 23:8 | ADDR | first register |
| 7:1 | LEN | registers − 1 (1-128) |
| 0 | P | odd parity |

Source: OA §7.4.1. `k` = 1 word per register, 2 with `CONFIG0.PROTE` = 1
(value then ones' complement), latched when the header completes. A command
is `2 + (LEN+1)*k` words.

| Word | Write: MOSI | Write: MISO | Read: MOSI | Read: MISO |
|---|---|---|---|---|
| 0 | header | staged RX payload (don't care) | header | staged RX payload |
| 1 .. (LEN+1)k | data (V, ~V) | MOSI word n−1 (header echo, then data echo) | ignored | word 1: header echo; then V (, ~V) per register |
| last | ignored | echo of the last data word | ignored | last data word |

Source: OA §7.4.2-7.4.4, Figs. 19-20. Rules:
- The echo is the received word unchanged, complement words included (LX
  oa_tc6.c:213-256 and Z compare it byte for byte).
- Write: each register is written when its word (with PROTE, both words) is
  complete. PROTE = 1 and `V ^ C` != 0xFFFFFFFF: write discarded, `STATUS0.CDPE`
  set (DS p26-27).
- Read: a register is sampled when the header completes, the next one at
  the end of the previous one (OA Fig. 19). Read side effects (clear on read,
  48-bit latch) happen at sampling.
- 16-bit MMS (2, 3, 4): reads return bits 31:16 = 0, writes ignore them
  (DS p17).
- A control write clears `pexst` (IRQ_N, below) (OA Fig. 20).
- Staged RX data shifted out in word 0 is not committed (OA §7.3.7).

### TX data header (MOSI)

| Bits | Field | Model |
|---|---|---|
| 31 | DNC | 1 |
| 30 | SEQ | ignored (STDCAP.SEQ = 0, DS p23); libtc6 toggles it |
| 29 | NORX | 1: this chunk's footer has DV = 0 and nothing commits |
| 28:24, 15, 5:1 | reserved | ignored |
| 23:22 | VS | ignored (DS defines none) |
| 21 | DV | payload holds TX frame data |
| 20 | SV | a frame starts at word SWO |
| 19:16 | SWO | start word offset |
| 14 | EV | a frame ends at byte EBO |
| 13:8 | EBO | last byte offset |
| 7:6 | TSC | ignored (timestamping not implemented) |
| 0 | P | odd parity |

Source: OA §7.3.6 Table 2.

### RX data footer (MISO, last word of each chunk)

| Bits | Field | Model value |
|---|---|---|
| 31 | EXST | `(STATUS0 & ~IMSK0 & 0x1FBF) != 0` or `RESETC` or `(STATUS1 & ~IMSK1 & 0x3) != 0` (DS p27-33) |
| 30 | HDRB | 0 (only the error filler carries it) |
| 29 | SYNC | `CONFIG0.SYNC` |
| 28:24 | RCA | min(31, RX chunks left after this one) |
| 23:22 | VS | 0 |
| 21 | DV | payload carries RX data and was committed |
| 20 | SV | a frame starts at word SWO |
| 19:16 | SWO | |
| 15 | FD | 1 only on the terminate footer (below) |
| 14 | EV | a frame ends at byte EBO |
| 13:8 | EBO | |
| 7 | RTSA | 0 |
| 6 | RTSP | 0 |
| 5:1 | TXC | min(31, free credits) after this chunk |
| 0 | P | odd parity |

Source: OA §7.3.7 Table 3. The footer is built when its first byte is due
(byte `CPS` of the chunk), after the header has been parsed: NORX and the
TX chunk's credit use are known then. It commits at its last byte.

### Chunk handling

**TX** (checked at the header, applied at the last payload byte; only with
`SYNC` = 1, DV = 1, no header error). Checks, in order (DS p28; OA §7.3.8.1):
1. SV = 1 and `4*SWO >= CPS`, or EV = 1 and `EBO >= CPS`: TXPE. SWO without
   SV and EBO without EV are ignored.
2. No frame open: SV = 0 → TXPE; SV = 1 and EV = 1 with `EBO < 4*SWO` →
   TXPE (EV for a frame not open, DS p28). Frame open: SV = 1 without EV = 1
   → TXPE; SV = 1 and EV = 1 with `EBO >= 4*SWO` → TXPE.
3. Free credits = 0: TXBOE (OA §7.3.8.2).

TXPE or TXBOE is set at the header, so the chunk's own footer carries EXST
(OA Fig. 18 `VALIDATE_HDR`); the chunk is ignored and the open frame dropped
at its last byte. Otherwise one credit is
used and bytes go to the open frame (OA Fig. 21 `NEXT_CHUNK`):

| Case | Bytes |
|---|---|
| EV = 0 | as EBO = CPS − 1 |
| frame open, SV = 1, EV = 1 | `[0..EBO]` end the open frame; `[4*SWO..CPS−1]` start the next |
| otherwise | `[4*SWO..EBO]`, with SWO taken as 0 when SV = 0 |

A credit belongs to the frame that owns the chunk's first byte used; it
returns at the first poll after that frame is sent, or at once when the frame
is dropped. DS p30 gives a 4 kB TX buffer and TXC reset 60. Model: capacity
60 × 64 = 3840 bytes, `3840 / CPS` credits (UNCONFIRMED).

**RX** (chunk staged at its start, committed at the last footer byte):

| Situation | Payload and footer |
|---|---|
| `SYNC` = 0 or nothing buffered | zeros, DV = 0 |
| terminate pending (below) | DV = 1, EV = 1, FD = 1, EBO = 0, no SV; payload ignored |
| frame in progress | next bytes; EV/EBO when it ends here |
| frame starts | SV = 1, SWO; at word 0 of the chunk, or after the previous frame's end per the packing rule (Decisions) |
| `CSARFE` = 1 | a frame starts only at word 0 of the first chunk of a transaction (DS p25) |
| `ZARFE` = 1 | a frame starts only at word 0 of a chunk (DS p25) |
| NORX = 1 | footer DV = 0, SV = EV = 0; nothing commits; the same data is staged in the next chunk |

At most one start and one end per chunk (OA §7.3.6). RCA = chunks that
contain data when the RX queue is walked from the current position with the
packing rule of the current `CONFIG0`, plus 1 for a pending terminate. The
walk ignores the `CSARFE` first-chunk rule, so with `CSARFE` = 1 and several
short frames queued RCA can exceed the DV = 1 chunks of one transaction
(model choice).

**Terminate**: an RX frame of which at least one chunk was committed, cut by
LOFE or a header error, is dropped; the first chunk with NORX = 0 of the next
transaction carries the terminate footer. OA §7.5.1 requires it for header
errors; for LOFE it is a model choice that §7.5.2 permits ("dropped, or may
be automatically retried"). A frame with no committed chunk is simply staged
again; a CS rise inside a footer leaves that chunk uncommitted (OA Fig. 21).

### Errors

| Error | Trigger | Model | STATUS0 bit (DS p27-28) |
|---|---|---|---|
| Header parity | any header with bad parity | MISO = `0xC0000001` from word 1 until CS rise; MOSI ignored; open TX frame dropped; RX frame terminated; earlier units of the transaction stand; CS rise afterwards is not a LOFE | HDRE 5 |
| Loss of framing | CS rise inside a unit | partial chunk ignored; open TX frame dropped; RX frame terminated (model choice, above); a register written before the trailing word stays written (OA Fig. 20) | LOFE 4 |
| TX protocol | checks above | chunk ignored, frame dropped | TXPE 0 |
| TX overflow | DV = 1 with no credit | chunk ignored, frame dropped | TXBOE 1 |
| RX overflow | frame does not fit in the 8192-byte RX buffer (DS p10, p30) | frame dropped, `MSTRXOVERFLOW` + 1 (DS p97) | RXBOE 3 |
| Control protection | PROTE = 1, bad complement | write discarded | CDPE 12 |
| TX FCS | `TXFCSVE` = 1, `FCSA` = 0, bad CRC-32 in the last 4 bytes | frame dropped | TXFCSE 11 |
| TX underflow | never (no cut-through timing) | | TXBUE 2 |

The header-error filler is the constant from OA §7.5.1 even when HDRE is
masked (OA Fig. 18 would give EXST = 0 then). UNCONFIRMED.

### SYNC = 0

TX chunks ignored, no RX data (OA §7.6). A data header with good parity:
MISO repeats the full footer from word 1 until CS rise, and a CS rise there is
not a LOFE (OA §7.6, Fig. 21). Control commands work normally.

## Registers

Access types (DS p17 Table 9): RW; RW-1 (host sets, only reset clears); RO;
RO-SCR (cleared on read); RO-SCW1 (write 1 clears); RW-SC (self-clears when
done: the model clears it at once unless stated); RO-LH (latched, cleared on
read). Reserved bits read 0 and ignore writes. Every register listed in DS
Table 10 (p17-20) exists with its reset value; registers not listed below are
plain storage with that table's access types.

### MMS 0 (32-bit)

| Addr | Name | Reset | Model | Page |
|---|---|---|---|---|
| 0x0000 | IDVER | 0x00000011 | RO | p21 |
| 0x0001 | PHYID | 0x180FF411 | RO | p22 |
| 0x0002 | STDCAP | 0x000005E3 | RO | p23 |
| 0x0003 | RESET | 0 | bit 0 RW: 1 = soft reset at the CS rise; reads 0 after the reset | p24 |
| 0x0004 | CONFIG0 | 0x00000006 | SYNC 15 RW-1; TXFCSVE 14, CSARFE 13, ZARFE 12, TXCTHRESH 11:10, TXCTE 9, RXCTE 8, FTSE 7, FTSS 6, PROTE 5, CPS 2:0 RW. CPS other than 3-6: field unchanged, trace warns (UNCONFIRMED). CPS change with SYNC = 1 warns once | p25-26 |
| 0x0008 | STATUS0 | 0x00000040 | bits 12:8, 6:0 RO-SCW1; PHYINT 7 RO = `PHYIRQS` != 0 | p27-28 |
| 0x0009 | STATUS1 | 0 | CMPD 1, CAPD 0 RO-SCW1; never set | p29 |
| 0x000B | BUFSTS | 0x00003C00 | TXC 15:8 = min(255, free credits), RCA 7:0 = min(255, RCA) | p30 |
| 0x000C | IMSK0 | 0x00001FBF | RW; RESETCM 6 RO 0 | p31-32 |
| 0x000D | IMSK1 | 0x00000003 | RW | p33 |
| 0x0010-0x0015 | TTSCAH..TTSCCL | 0 | RO, stay 0 | p34-39 |
| 0xFF00 | CONTROL | 0 | RESET 15 RW-SC: PHY reset of the p40 list; LOOP 14, LCTL 12, CTEST 7 RW; LRST 9 RW-SC: link drops for one poll | p40-41 |
| 0xFF01 | STATUS | 0x00000809 | LNOK 5 = LKST 2 = link up (below); RJAB, LJAB 0 | p42 |
| 0xFF02 | PHYIDH | 0x0000180F | RO | p43 |
| 0xFF03 | PHYIDL | 0x0000F411 | RO | p44 |

No CONFIG1/CONFIG2: they are not in DS Table 10, so they read 0 (p17).

### MMS 1 (32-bit)

| Addr | Name | Reset | Model | Page |
|---|---|---|---|---|
| 0x0000 | MCONTROL0 | 0x00010100 | IPGNF 21, BKOD 20 stored; NFCSF 19 stored (no bad-FCS frames arrive); MCSF 18, BCSF 17, ADRF 16, FCSA 8, TXEN 1, RXEN 0 RW. TXEN 1 → 0 clears 0x0030-0x0040 (range UNCONFIRMED); RXEN 1 → 0 clears 0x0041-0x0052 | p45-47 |
| 0x0010 + 2x | MADDRFILTxL | 0 | RW | p48-54 |
| 0x0011 + 2x | MADDRFILTxH | 0 | EN 31, ADDR 15:0 RW | p49-55 |
| 0x0020 + 2x | MADDRMASKxL | 0xFFFFFFFF | RW | p56-62 |
| 0x0021 + 2x | MADDRMASKxH | 0x0000FFFF | RW | p57-63 |
| 0x0030-0x0052 | statistics | 0 | RO-SCR; saturate at field width; 48-bit octet counters wrap | p64-98 |

Counters: TX `MSTOCTETSTX`, `FRAMESTXOK`, `BCASTTXOK`, `MCASTTXOK`, size
bins; RX the same plus `RUNTSERR`, `RXTOOLONG`, `RXOVERFLOW`, `RXDROPPED`.
Sizes include the FCS (UNCONFIRMED for the bins; stated for octets, p64,
p81). Collision, deferral, underflow, symbol, alignment and FCS error counters
stay 0. 48-bit pair: reading L returns bits 31:0 and copies bits 47:32 to the
H latch; reading H after an L read returns the latch and clears the counter
(p64, p81; partial reads UNCONFIRMED). `MSTFRAMESRXOK` is 31:0 (p83 shows two
ranges).

### MMS 2, 3, 4 (16-bit)

| Registers | Model | Page |
|---|---|---|
| DEVINPKG1/2, PMAPMDEXTAB, BASET1EXT, PMASTATUS, PLCAIDVER, ADFCAP, ONIPVER | RO constants at their reset values | p99-102, p108, p110, p130, p138 |
| PCSCTL | PCSRST 15 RW-SC: PCSCTL..PCSDIAG2 to reset (set UNCONFIRMED); LOOP 14 RW | p103 |
| PCSSTATUS, PCSDIAG1, PCSDIAG2 | 0 | p104-106 |
| PMACTL (0x0400) | PMARST 15 RW-SC; TXDIS 14 RW (TX frames discarded); LOOP 0 is an alias of CONTROL.LOOP | p107 |
| PMATEST | RW storage | p109 |
| PLCACTL0 | EN 15 RW; RST 14 RW-SC | p111 |
| PLCACTL1 (0x08FF) | NCNT 15:8, ID 7:0 RW | p112 |
| PLCASTATUS | PST 15 = PLCA active (below) | p113 |
| PLCATOTMR (0x20), PLCABURST (0x0080) | RW storage | p114-115 |
| PLCADIAG | 0 | p116 |
| TD_CTRL | RW; start bits 13, 8, 7 self-clear at once; TD_EN 15 = 1 blocks TX (receive-only) | p117, p16 |
| TD_STAT, TD_*_RES_*, TD_MNDLY_DUR | 0 | p118-125 |
| WS_STATUS_0 (0x8000) | LP_FAIL 14 = 1 after a sleep request | p126 |
| WS_CTRL_0 | LPREQ 15, LPEXIT 14 RW-SC, clear at once | p127 |
| WS_STATUS_1 | 0xC000 (POR_VCC, POR_VIO) after power-on, 0x1000 (RST_IN) after RST_N, 0 after soft reset; LP_FAIL 0 = 1 after a sleep request (UNCONFIRMED) | p128 |
| WS_CTRL_1 | RW; LPRQ 1, GW 0 clear at once | p129 |
| HDD | HDD_CTRL 15 RW; 1 blocks TX and RX (DS p16). START_CTRL 13 written 1 with HDD_CTRL = 1: completes at once with HDD_READY 14 = 1, VALID 2 = 1, SHORT_OPEN_ST 1:0 = 00, 1W_ST 3 = 0 | p131, p12-13 |
| DCQ_TOID (0x00FF), HDD_Tune1-3 | RW storage | p132, p135-137 |
| DCQ_SQI | SQI 2:0 = 7 ("best") while the link is up, else 0; SQI_UPD 15 = 0 | p133 |
| DCQ_SQI+ | 0x00F8 (31 << 3) while the link is up, else 0x0007. UNCONFIRMED: left-aligned 5-bit value as Linux `genphy_c45_oatc14_get_sqi` reads it with ADFCAP = 0x0C0B | p12, p130, p134 |
| TWEAKS1 (0x00C1), PLCAEXT (0x0800), PMATUNE0/1, WUPTUNE | RW storage; PLCAEXT.CRPS 4 = 0 | p139-143 |

### MMS 12 (32-bit)

| Addr | Name | Reset | Model | Page |
|---|---|---|---|---|
| 0x0010 | PHYIRQM | 0x7F | RW | p144-145 |
| 0x0011 | PHYIRQS | 0 | RO-LH: LSI 0 latches on a link change, PSI 1 on a PST change, only when unmasked (UNCONFIRMED); cleared on read | p146 |
| 0x0012 | DIOCFG0 | 0xC0C0 | RW storage, no pins | p147-148 |
| 0x1000 | ONICVER | 0xA7A813D3 | RO | p149 |
| 0x1001 | TWEAKS2 | 0x2CC1 | RW storage | p150-151 |
| 0x1002/0x1003 | MACID0/1 | octets 3-5 of `mac=` (layout in Decisions) | RO | p152-153 |
| 0x1005 | NVM_HEALTH | 0 | RO | p154 |
| 0x1010-0x1014 | PTPSEC..PTPADJ | 0 | storage; SETNSEC.SETT 31 copies SETSEC/SETNSEC to PTPSEC/PTPNSEC and clears; time does not run | p155-159 |
| 0x1015-0x101B | compare, capture | 0 | storage; GO bits stay as written | p160-166 |
| 0x101C | BCNCNT | 0 | RO-SCR, stays 0 | p167 |

### Link and PLCA

- Link up = `CONTROL.LCTL` = 1 and no `LRST` pulse in progress. It does not
  depend on the backend (10BASE-T1S has no link pulses). UNCONFIRMED (DS p42
  gives no rule).
- `PLCASTATUS.PST` = link up and `PLCACTL0.EN` = 1 and `PLCACTL1.ID` != 255.
  Modelling choice (DS p113 calls PST a valid link-up indicator).
- The PHY reset (`CONTROL.RESET`) restores the registers listed on DS p40; it
  does not touch `CONFIG0.SYNC` or set `RESETC` (UNCONFIRMED).

## IRQ_N

State (OA Figs. 17-21): `asserted`, `pexst` (EXST of the last footer sent),
`recv` (last footer RCA > 0; cleared by LOFE and header errors, OA Fig. 21
`TERMINATE`), `tx_stop` (a footer went out with TXC = 0), `xmitting` (a TX
frame is open).

Evaluated only while CS is high: at the CS rise and at each poll.

| Source | Asserts when | Then |
|---|---|---|
| EXST | EXST && !`pexst` | |
| RX | RCA > 0 && !`recv` && (!`xmitting` \|\| `tx_stop`) | |
| TX credits | !`recv` && `tx_stop` && free credits ≥ TXCTHRESH (00: 1, 01: 4, 10: 8, 11: 16) | `tx_stop` = 0 |

Released:
- at the first data header with good parity after a CS fall (OA Fig. 18);
- at a CS-high evaluation when EXST was the only source of the assertion and
  EXST is now 0 (DS p11 "once all status bits of unmasked interrupt events
  are cleared"; not in the OA diagram, UNCONFIRMED).

Other rules:
- A control write clears `pexst`, so a still-pending status asserts again
  at the CS rise (OA Fig. 20).
- `RESETC` is non-maskable (DS p28, p31).
- The pin is driven on change, at boot start (released) and at boot end
  (RESETC asserts it). `reset_all` does not drive it: it sets a redrive flag,
  and the first poll after the reset writes the current level whatever the
  cache says. `register_target_mmio` runs after `reset_all` and its
  `stm32_gpio_reset` wipes external levels (the reset block of `main()`;
  `cpu/stm32h5_mmio.c:2851-2853`; `cpu/stm32_gpio.c:263-264`), as handled by
  signal injection's `g_rewrite_levels` (`src/signal.c:192-195`).
- Driving the pin re-enters `cs_level` through `mm_spi_bus_poll_all`
  (`cpu/stm32h5_mmio.c:991-995`). A guard flag ignores that re-entry, and
  `cs_level` acts only on real edges.
- After a reset `pexst` = 0, so the RESETC interrupt fires (OA Fig. 17 leaves
  it implementation-defined).
- `tx_stop` arms on a footer with TXC = 0 (OA Fig. 21). The OA §7.7 text arms
  it on TXC < TXCTHRESH, which would also give an edge after a footer with,
  say, TXC = 3 and TXCTHRESH = 8. The model follows the figure. UNCONFIRMED.

Edge-triggered hosts get a falling edge for every new source. A host that
leaves RCA > 0 at the end of a transaction gets no new edge (`recv` = 1). It
must keep reading, as LX and Z do.

## Reset and startup

| Event | Effect |
|---|---|
| Power-on (emulator reset without `rst=`, first start with `rst=`) | Registers to reset values; RX and TX buffers empty; open frames dropped; `SYNC` = 0; `pexst` = `recv` = `tx_stop` = `xmitting` = 0; IRQ_N released; boot starts |
| RST_N low (`rst=` pin, high unless MODER = output) | Held in reset: MISO 0xFF, MOSI ignored, IRQ_N released. Rising edge: power-on effects, boot starts |
| Soft reset (`RESET.RESET` at CS rise) | Power-on effects, boot starts |
| Boot end (5.3 ms virtual, at a poll) | `STATUS0` = 0x40 (`RESETC`), IRQ_N asserted |
| During boot | Control commands work; `STATUS0` reads 0; data chunks answered as `SYNC` = 0 |

Expected Linux host sequence (LX oa_tc6.c:1517-1587, :646-665; S2500 v14
v14.mbox:3916-3925, :6352-6369, :6064-6081, :6262-6272):
1. `oa_tc6_init`: RD CONFIG0 → WR RESET = 1 → poll STATUS0 every 1 ms (no
   IRQ wait) → W1C STATUS0 → [v14] RD STDCAP, RMW CONFIG0.RXCTE → RMW IMSK0 →
   RD STDCAP (DPRAC) → phylib C22 probe at 0xFF02/0xFF03, including a BMCR
   soft reset poll on CONTROL.RESET → RMW CONFIG0.SYNC → RD BUFSTS
   (TXC = 60) → level IRQ requested → one empty chunk.
2. S2500 probe: RD MACID1, MACID0, PHYID → RMW CONFIG0 TXCTHRESH (SYNC
   already 1) → filter 0: RD H, RD L, WR H = 0, WR L, WR H|EN → RMW MCONTROL0
   `ADRF|FCSA`.
3. `ndo_open`: phy_start → RMW MCONTROL0 `TXEN|RXEN`; phylib sets
   CONTROL.LCTL (BMCR bit 12) later, so frames may wait for LCTL with TXEN
   already set.

TXCTHRESH, filter, MCONTROL0 and LCTL all come after SYNC and the first data
chunk.

## TX path

1. Frame complete (EV accepted) with `SYNC` = 1.
2. Held in the TX buffer while `TXEN` = 0 or `LCTL` = 0 (DS p47; holding on
   `LCTL` = 0 is UNCONFIRMED; trace warns once when a frame is held only by
   `LCTL` = 0, since a host that never sets LCTL then waits forever on
   TXC = 0). Held frames leave when both are set (checked at each poll and on
   the register write).
3. `FCSA` = 1: pad to 60 bytes. `FCSA` = 0: the last 4 bytes are the FCS;
   with `TXFCSVE` = 1 a bad CRC-32 drops the frame and sets `TXFCSE`; the FCS
   is stripped. `PMACTL.TXDIS` = 1, `TD_CTRL.TD_EN` = 1 or `HDD.HDD_CTRL` = 1:
   discard (DS p16, p117).
4. Loopback (`CONTROL.LOOP`, `PMACTL.LOOP` or `PCSCTL.LOOP`): the frame enters
   this device's RX path and does not reach the backend (DS p41: "looped back
   rather than being sent over the line"). Otherwise: `mm_eth_backend_send_on`,
   or discarded with no backend.
5. TX counters count it, with 4 FCS bytes. Credits return at the next poll.

No TX length limit is enforced (UNCONFIRMED); the backend may drop oversized
frames.

## RX path

Per frame from the backend (or loopback):
1. `SYNC` = 0, `RXEN` = 0, `LCTL` = 0 or `HDD.HDD_CTRL` = 1: discarded, not
   counted (DS p47, p25, p41, p16). Loopback frames follow the same rule, so loopback needs `LCTL` = 1
   (UNCONFIRMED).
2. Shorter than 60 bytes: zero-padded to 60. Append the CRC-32 FCS.
3. Longer than 1522 with FCS: dropped, `MSTRXTOOLONG` (DS p93).
4. Broadcast (`FF:FF:FF:FF:FF:FF`): only `BCSF` applies; `BCSF` = 1 →
   dropped. Other group addresses (DA bit 0 of octet 0): `MCSF` = 1 →
   dropped. Broadcast exempt from `MCSF` is UNCONFIRMED; S2500 v14 sets MCSF
   with an empty multicast list (v14.mbox:6166-6173), so applying it to
   broadcast would break ARP. Then, if `ADRF` = 1 and not broadcast: needs an
   enabled filter x with `(DA & MASKx) == FILTx` (DS p11). DA octet 0 is `FILTxH[15:8]`, octet 5 `FILTxL[7:0]`
   (DS p11). Drops count in `MSTRXDROPPED` (DS p98).
5. Does not fit in the free RX buffer (8192 bytes): RXBOE, `MSTRXOVERFLOW`.
6. Queued; RX counters count it; IRQ_N evaluated at this poll.

The backend is read at the poll (below), up to 4 frames per read, also while
the path is disabled, so stale frames are discarded rather than delivered
later.

## Multi-node over VDE

- Each process: `--t1s:SPI1:cs=PB0:irq=PB1:vde=/tmp/t1s.ctl:mac=60:c0:bf:00:00:0N`.
- The switch carries raw frames without FCS. A learning switch is enough
  (broadcast and multicast reach every port; each node filters); hub mode is
  closer to a multidrop bus. A port does not receive its own frames.
- No PLCA arbitration: frames are delivered as sent. `PLCADIAG` stays 0, so
  duplicate IDs or two coordinators are not detected.
- Processes keep separate virtual clocks, kept near wall time only by
  realtime sync. Multi-node runs must not use `--no-realtime`.
- In one process, two MAC-PHYs on two SPI buses can share `hub=<name>`.

## eth backend refactor

`include/m33mu/eth_backend.h` gains handles; `src/m33mu/eth_backend.c`
keeps one default instance behind the existing functions, so
`cpu/stm32h5_eth.c`, `tui/tui.c` and `main.c` do not change.

```c
enum mm_eth_backend_type {
    MM_ETH_BACKEND_NONE = 0,
    MM_ETH_BACKEND_TAP,
    MM_ETH_BACKEND_VDE,
    MM_ETH_BACKEND_HUB
};

struct mm_eth_backend;

struct mm_eth_backend *mm_eth_backend_open(enum mm_eth_backend_type type, const char *spec);
void mm_eth_backend_close(struct mm_eth_backend *b);
mm_bool mm_eth_backend_send_on(struct mm_eth_backend *b, const mm_u8 *data, mm_u32 len);
int mm_eth_backend_recv_on(struct mm_eth_backend *b, mm_u8 *data, mm_u32 len); /* 0: none */
mm_bool mm_eth_backend_link_up_on(const struct mm_eth_backend *b);
enum mm_eth_backend_type mm_eth_backend_type_of(const struct mm_eth_backend *b);
const char *mm_eth_backend_spec_of(const struct mm_eth_backend *b);
```

- `mm_eth_backend_config/start/stop/send/recv/is_up/link_up/type_get/spec`
  become wrappers over the default handle (`start` = open, `stop` = close).
- TAP: one fd per handle; two handles need two interface names. VDE: one
  `vde_open` per handle, each a switch port (UNCONFIRMED in one process).
  VDE handles exist only with `M33MU_HAS_VDE`.
- Hub: no sockets. Handles with the same spec share a segment; `send_on`
  copies the frame into every other member's queue (64 frames, a frame
  arriving at a full queue is dropped); `recv_on` pops. Always link up. Also
  available for the default instance, but no `--hub` option is added.
- WASM: `eth_backend.c` stays excluded; `cmake/wasm/wasm_host_stubs.c`
  gets stubs (`open` returns NULL). `t1s_macphy.c` builds in WASM and works
  without a backend.

## Interface

```c
struct mm_t1s_macphy_cfg {
    int bus;                       /* 1-based, SPI1 == 1 */
    mm_bool cs_valid;  int cs_bank;  int cs_pin;
    mm_bool irq_valid; int irq_bank; int irq_pin;
    mm_bool rst_valid; int rst_bank; int rst_pin;
    enum mm_eth_backend_type net;  /* NONE: frames sent are discarded */
    char net_spec[128];
    mm_bool has_mac;
    mm_u8 mac[6];
};

mm_bool mm_t1s_macphy_parse_spec(const char *spec, struct mm_t1s_macphy_cfg *out);
mm_bool mm_t1s_macphy_register_cfg(const struct mm_t1s_macphy_cfg *cfg);
mm_bool mm_t1s_macphy_validate_pins(void);
void mm_t1s_macphy_reset_all(mm_bool power_on);
void mm_t1s_macphy_poll_all(mm_u64 now_cycles, mm_u64 cpu_hz);
mm_u64 mm_t1s_macphy_cycles_until_event(mm_u64 cpu_hz);
void mm_t1s_macphy_shutdown_all(void);
size_t mm_t1s_macphy_count(void);
```

- `register_cfg` opens the backend and registers a `struct mm_spi_device`
  (`xfer`, `end`, `cs_level`).
- `validate_pins` runs after `mm_execution_state_register_target_mmio`, as
  the `--signal-bind` check does, on the first start. It needs
  `mm_gpio_external_input_writer_present()` when any `irq=` is given and a
  valid pin for every `cs=`/`irq=`/`rst=`. It rejects an `irq=` pin also bound
  by `--signal-bind`. With `M33MU_T1S_TRACE=1` it warns when `irq=` is given
  without `rst=` (hosts that pulse RST_N and wait for the IRQ edge deadlock,
  Decisions).
- `reset_all(power_on)` runs next to `mm_tpm_tis_reset_all` in the reset
  block of `main()`. It does not drive IRQ_N; it sets the redrive flag (IRQ_N).
- `cycles_until_event` returns the cycles to boot end or the next backend
  read; `mm_execution_state_cycles_until_wake` takes the minimum with it, as
  for signal and ADC, so a core in WFI gets IRQ_N on time.
- `shutdown_all` runs before `mm_eth_backend_stop` at the `cleanup:` label of
  `main()`.
- `irq=` is optional (polling firmware); without it IRQ_N is computed, not
  driven.
- Trace: `M33MU_T1S_TRACE=1` prints headers, footers, control commands,
  frames and warnings.

## CLI and docs

```
--t1s:SPIx[:cs=PIN][:irq=PIN][:rst=PIN][:vde=<ctl path>|:tap=<ifname>|:hub=<name>][:mac=xx:xx:xx:xx:xx:xx]
```

- Parsed like `mm_tpm_tis_parse_spec` (`tpm_tis.c:698-723`), except that a
  `mac=` token takes the next five `:`-separated tokens too; `-` separators are
  also accepted. Unknown keys fail. `vde=` without `M33MU_HAS_VDE` fails. At
  most one network key. `cs=` is optional: without it `end` and the first
  byte frame transactions, which hardware-NSS (`SSOE` = 1) setups need.
- Independent of `--vde`/`--tap`; `main()` rejects a `tap=` name equal to
  `--tap`'s before registering the device.
- `mac=` octets 0-2 other than 60:c0:bf print a warning and are replaced by
  the OUI.
- Updates: the usage string in `main()`; `docs/cli-usage.md` backend options
  and environment variables; `m33mu.1` OPTIONS and ENVIRONMENT, rewording
  "Only one Ethernet backend may be active at a time" to refer to
  `--tap`/`--vde`.

## Polling

`mm_t1s_macphy_poll_all(state->clock.cycle_total, mm_target_cpu_hz(&state->target))`
is called from `mm_execution_state_poll_target_devices`
every 64 cycles in the run loops, after idle naps in WFI, and from the web
bridge; not during core lockup. Each instance keeps its own virtual time in
ns: each poll adds `(now_cycles - last_cycles) / cpu_hz`, and resyncs
`last_cycles` when `now_cycles < last_cycles` (MCU reset: `cycle_total`
restarts at 0). `cpu_hz` can change at run time. Boot and backend deadlines
use this time. Each poll,
per instance:
1. Redrive IRQ_N if flagged; RST_N level; boot end when due.
2. Return the credits of frames sent since the last poll; send held frames
   if `TXEN` and `LCTL` allow.
3. Read the backend at most every 10 µs of virtual time (a minimum frame
   takes 67.2 µs at 10 Mb/s), up to 4 frames.
4. Link/PST changes → PHYIRQS.
5. IRQ_N evaluation if CS is high.

TX needs no poll: frames leave inside `xfer`. An IRQ_N edge pends the EXTI
interrupt, which wakes a core in WFI.

## Snapshots

Not supported. `mmio_region` hooks (`save`/`load`/`begin_step`/`end_step`,
`include/m33mu/mmio.h:43-65`) exist only for MMIO regions; this device has
none. No off-chip device (`spiflash`, `tpm_tis`, …) saves state, and
`mmio_bus_save` has no production caller. Reverse stepping over an SPI
transaction leaves the chip state, and frames already sent, unchanged, as
for `spiflash` and `tpm_tis`.

## Tests

Host (`tests/`):
- `t1s_macphy_test.c`: includes `../src/m33mu/t1s_macphy.c`
  (`tests/tpm_nv_path_test.c:7-19` pattern), a fake CS reader
  (`mm_gpio_bank_set_reader`/`set_moder_reader`), a fake IRQ writer
  (`tests/signal_test.c:177`), bytes through `mm_spi_bus_xfer` and CS edges
  through `mm_spi_bus_poll_all`, hub backend. Cases:
  - Parity: header examples above; footer parity on every chunk.
  - Control: read IDVER/PHYID/STDCAP; write echo byte for byte; LEN > 0
    across holes (STATUS0..TTSCCL, CONFIG0..IMSK0); AID = 1; 16-bit MMS;
    MMS 5/6 read 0; protected read and write, bad complement → CDPE and no
    write; two commands in one transaction.
  - Reset: boot delay, STATUS0 0 then 0x40, IRQ_N edge at boot end; soft
    reset only at CS rise; RESETC W1C; `rst=` low/high; MCU reset without
    `rst=` resets the chip, with `rst=` keeps it; IRQ_N redrive after a
    GPIO reset (writer forgets the level, poll writes it again), also with
    `rst=` across an MCU reset while IRQ_N is asserted; timebase: poll with
    `cycle_total` back at 0, and a `cpu_hz` change during boot.
  - SYNC = 0: footer repeated from word 1 and past one chunk, no LOFE at a
    mid-word CS rise; TX chunks and backend frames ignored.
  - Reset state: soft reset drops open/held TX frames and queued RX frames
    and releases IRQ_N; `rst=` restores CONFIG0 and IMSK0.
  - TX: single-chunk frame, multi-chunk frame, concatenation in one chunk,
    frame across CS assertions (Z), NORX = 1, SEQ ignored; TXPE cases,
    including SV = EV = 1 with `EBO < 4*SWO` and no frame open, SWO out of
    bounds alone, EXST in the offending chunk's footer, stale SWO/EBO ignored;
    TXBOE at 0 credits, also dropping an open frame; credits back at the next
    poll; TXEN = 0 hold; FCSA padding; TXFCSVE good/bad; TD_EN, HDD_CTRL and
    TXDIS block TX; PCSCTL.LOOP loopback.
  - RX: frame start at word 0, packing after an EV, ZARFE and CSARFE; RCA
    exact; extra empty chunks; NORX keeps data; FCS appended; runt padding;
    filters (unicast match, broadcast bypass, BCSF, MCSF = 1 keeps
    broadcast, multicast needs a filter, ADRF = 0); RXBOE at 8192 bytes;
    too long; RXEN = 0, LCTL = 0 and HDD_CTRL = 1 drop.
  - Errors: header parity filler `0xC0000001`, mid-chunk CS rise no LOFE,
    earlier units stand, open TX frame dropped, RX frame terminated; LOFE
    mid-chunk and mid-control, open TX frame dropped; terminate footer after
    LOFE with a committed chunk; CS rise inside a footer leaves the chunk
    staged.
  - IRQ_N: each source; RX held off while a TX frame is open unless
    `tx_stop`; release on the data header; EXST-only release when status
    clears; `pexst` after a control write; TXCTHRESH; no re-assert while
    `recv`; credits back while `recv` = 1 give no edge; LOFE clears `recv`.
  - Host sequence: the Linux order (Reset and startup), with CONFIG0 RMW at
    SYNC = 1, MCONTROL0 after SYNC, and LCTL set after TXEN.
  - CLI: `parse_spec` (`mac=` across `:` tokens and with `-`, wrong OUI
    warns, unknown key, two network keys, `vde=` without `M33MU_HAS_VDE`,
    no `cs=`); `validate_pins` (no writer, bad `cs=`/`irq=`/`rst=` pin,
    `irq=` also in `--signal-bind`, `irq=` without `rst=` warns under trace);
    MACID layout and OUI replacement through `register_cfg`.
  - Registers: W1C, RO-SCR counters, 48-bit latch, TXEN/RXEN counter clear,
    PHYIRQS latch/clear and PHYINT, CONTROL.RESET, LCTL link and PST.
- `t1s_macphy_two_node_test.c`: two instances on buses 1 and 2, one hub.
  Unicast A→B accepted, A→C dropped and counted, broadcast to B, no echo to
  A; loopback on A keeps the frame off the hub.
- `eth_backend_hub_test.c`: segment membership by name, no self-delivery,
  queue full drop, close leaves the segment.
- `t1s_macphy_h5_test.c`, modelled on `tests/stm32h5_spi_dma_test.c:193-206`:
  a TC6 control read and a data chunk through the real H5 SPI and GPIO with
  CS on a GPIO and `end`-based framing without `cs=`; driving IRQ_N from
  inside `cs_level` does not recurse (`cpu/stm32h5_mmio.c:991-995`).

Firmware (register-level, BKPT 0x7f, added to `firmware-build` and
`.github/workflows/test-firmware.yml`): `test-stm32h5f4-t1s`, also built for
`stm32h563` and `stm32h533` (same `main.c` via `MAIN_SRC` in `test-stm32h563-t1s` and
`test-stm32h533-t1s`, `_signal_common/common.mk`); all three go in
`firmware-build` (`CMakeLists.txt:749-751`).
SPI1 full-duplex GPDMA (channel 0 RX, channel 1 TX, as in the SPI DMA
fixtures), CS on PB0, IRQ_N on PB1 (EXTI1, already in `ivt.c:23`). A minimal
bare-metal TC6 driver: soft reset (the boot delay covers EXTI arming); wait
for the EXTI1 falling edge; check
RESETC; clear it; check IDVER, PHYID, STDCAP, BUFSTS; unmask TXPE, RXBOE,
LOFE, HDRE; build the MAC from the PHYID OUI and MACID and program filter 0; CONTROL = `LCTL|LOOP`; SYNC;
empty chunk; MCONTROL0 `TXEN|RXEN`; send a 100-byte frame to its own MAC in
two chunks; wait for IRQ_N; read the chunks, check SV/EV/EBO, payload and
FCS; send a frame to another unicast address and check `MSTRXDROPPED` = 1;
check `MSTFRAMESTXOK` = 2 and `MSTFRAMESRXOK` = 1 and that a second read
returns 0.

```sh
for t in stm32h5f4 stm32h563 stm32h533; do
  build/m33mu --cpu $t tests/firmware/test-$t-t1s/app.bin \
    --t1s:SPI1:cs=PB0:irq=PB1:mac=60:c0:bf:00:00:01 \
    --uart-stdout --expect-bkpt 0x7f --timeout 60 --quit-on-faults
done
```

The frame comes back through `CONTROL.LOOP` (DS p41): a chip feature, one
process, no backend, no root. The backend path not covered by it (sockets
aside) is covered by the hub host tests.

### Multi-node over VDE

Two m33mu processes on one `vde_switch`, no root, as in wolfSSL/wolfip
PR #15. One `main.c` in `test-stm32h5f4-t1s-sender` builds both nodes;
`test-stm32h563-t1s-echo` reuses it through `MAIN_SRC` and adds
`-DT1S_ROLE_ECHO` to `CFLAGS`. The SoCs differ on purpose.

- Both: the TC6 driver of `test-stm32h5f4-t1s` with `CONTROL` = `LCTL` (no
  `LOOP`), `CONFIG0.ZARFE` so each RX chunk starts at most one frame, and
  the MAC from the PHYID OUI and MACID set by `mac=`.
- Echo (`stm32h563`, `mac=…:02`): waits for an IRQ_N edge or 1 ms, reads
  chunks until RCA = 0, and returns each unicast frame to its MAC with DA
  and SA swapped. It runs until the script kills it.
- Sender (`stm32h5f4`, `mac=…:01`): sends five frames of 60 to 208 bytes
  with distinct payloads, resending one every 20 ms of virtual time (DWT
  `CYCCNT`) for up to 5 s, since the processes start at different times.
  Each reply must have DA and SA swapped and the payload and FCS intact;
  late replies to a resent frame are ignored. `MSTFRAMESTXOK` must equal
  the frames sent and `MSTFRAMESRXOK` the replies (between the replies read
  and the frames sent if a resend happened), with `MSTRXDROPPED` = 0 and
  no STATUS0 error. Then `BKPT 0x7f`.

```sh
vde_switch -s /tmp/vde_switch.ctl -p /tmp/vde_switch.pid -d; sleep 2
build/m33mu --cpu stm32h563 tests/firmware/test-stm32h563-t1s-echo/app.bin \
  --t1s:SPI1:cs=PB0:irq=PB1:vde=/tmp/vde_switch.ctl:mac=60:c0:bf:00:00:02 \
  --timeout 120 --quit-on-faults > /tmp/t1s-echo.log 2>&1 &
sleep 2
build/m33mu --cpu stm32h5f4 tests/firmware/test-stm32h5f4-t1s-sender/app.bin \
  --t1s:SPI1:cs=PB0:irq=PB1:vde=/tmp/vde_switch.ctl:mac=60:c0:bf:00:00:01 \
  --expect-bkpt 0x7f --timeout 60 --quit-on-faults
```

The sender's exit code is the result; the CI step then kills the echo and
the switch, removes `/tmp/vde_switch.ctl` and prints the echo log on
failure. It needs a build with libvdeplug and must not use `--no-realtime`.

## Not implemented

Timestamping (`FTSE`/`FTSS`, TSC, `TTSCx`, RTSA/RTSP). STDCAP still
advertises FTSC (DS p23) and S2500 v14 always registers a PTP clock
(v14.mbox:2120-2130, :6371-6374), so Linux offers hardware timestamping and
gets none; `FTSE` = 1 warns once saying so; the PTP clock, `PTPADJ`, compare and capture, `STATUS1`; topology
discovery results; real SQI and HDD measurement; sleep, wake-up and the
WAKE/INH pins (requests fail with `LP_FAIL`); DIO pins and CLK_O; cut-through
timing and TXBUE; PLCA timing, BEACONs, `BCNCNT`, `PLCADIAG`, coordinator
redundancy; collisions, jabber and their counters; FCS, symbol and alignment
errors from the line; resync timer and JAMMING; SPI clock and CS timing
limits (DS p11 Table 7); indirect PHY access and SEQ (absent on the part,
DS p23); snapshots and `--record` undo; a backend under WASM.

## Open questions

All marked UNCONFIRMED above; each needs the eval kit or onsemi.
1. Footer TXC/RCA: saturate at 31 or low 5 bits (DS p30 vs OA §8.5.7, Figs. 17-18).
2. FCS included in RX frames over SPI.
3. TX padding by the MAC; TX maximum length.
4. MACID byte layout (S2500 v14 only source); MACID reset 0 vs factory MAC.
5. TX buffer: 4 kB (DS p30) vs 60 × 64 = 3840; credits for CPS < 64; CPS
   values outside 3-6.
6. Header-error filler when HDRE is masked.
7. Boot time after soft reset or RST_N; SPI access during boot.
8. IRQ_N release when status clears (DS p11) beyond the OA diagram.
9. Link (LKST/LNOK) condition; PST policy.
10. TX counters cleared by `TXEN` = 0; size bins with FCS; 48-bit partial reads.
11. Masked PHYIRQM sources latching in PHYIRQS.
12. `CONTROL.RESET` effect on SYNC/RESETC; `PCSRST`/`PMARST` register sets.
13. TX held (current choice, trace warns) or dropped while `LCTL` = 0;
    loopback with `LCTL` = 0.
14. WS_STATUS_1 reset-reason values.
15. Two VDE handles in one process; `vde_switch` flags for a CI step.
16. Multicast needs a filter under `ADRF` = 1 while broadcast bypasses it;
    `MCSF` does not apply to broadcast.
17. DCQ_SQI+ value while the link is up.
