// updi_webserial.js - Plain dependency-free JavaScript driver for programming
// jerboa-1616-four boards directly from Chrome via the Web Serial API:
//   - CH340K /DTR + /RTS -> 74HC595 + 74HC4051 5-MCU target selector (X, Y, Z, T, D, IDLE)
//   - 230,400-baud 8E2 single-wire SerialUPDI physical, data-link, and ATtiny1616 NVM layers
//   - Page-level IEEE CRC-32 Flash fingerprinting + Third-Gen SRAM 0x3800 live mode switching
//   - Intel HEX (.hex) parser for firmware fetched from the public web server
(function () {
  "use strict";

  const DEFAULT_BAUD = 230400;
  const CH340_VENDOR_ID = 0x1a86;

  // ATtiny1616 memory map & constants
  const FLASH_ADDR = 0x8000;
  const FLASH_SIZE = 16384;
  const FLASH_PAGE_SIZE = 64;
  const FLASH_SAMPLE_HEAD_PAGES = 42;
  const FLASH_SAMPLE_HEAD_BYTES = FLASH_SAMPLE_HEAD_PAGES * FLASH_PAGE_SIZE; // 2688

  const ADDR_PORTB = 0x0420;
  const ADDR_PORTC = 0x0440;
  const PORT_OFF_DIR = 0x00;
  const PORT_OFF_OUT = 0x04;

  const ADDR_RSTCTRL_RSTFR = 0x0040;
  const RSTFR_PORF = 0x01;
  const RSTFR_BORF = 0x02;

  const ADDR_SYSCFG_REVID = 0x0f01;
  const ADDR_NVMCTRL_CTRLA = 0x1000;
  const ADDR_NVMCTRL_STATUS = 0x1002;
  const NVM_CMD_ERWP = 0x03;
  const NVM_CMD_PBC = 0x04;
  const NVM_STATUS_FBUSY = 1 << 0;
  const NVM_STATUS_EEBUSY = 1 << 1;
  const NVM_STATUS_WRERROR = 1 << 2;

  const ADDR_SIGROW = 0x1100;
  const ADDR_FUSES = 0x1280;

  const ADDR_UPDI_MAILBOX = 0x3800;
  const ADDR_UPDI_REQ_MODE = 0x3800;
  const UPDIMAGIC_BASE = 0xa5;

  const ATTINY1616_SIG = [0x1e, 0x94, 0x21];

  // UPDI wire & opcode constants
  const SYNCH = 0x55;
  const ACK = 0x40;

  const OP_LDS = 0x00;
  const OP_LD = 0x20;
  const OP_STS = 0x40;
  const OP_ST = 0x60;
  const OP_LDCS = 0x80;
  const OP_REPEAT = 0xa0;
  const OP_STCS = 0xc0;
  const OP_KEY = 0xe0;

  const ADDR16 = 0x04;
  const DATA8 = 0x00;
  const DATA16 = 0x01;
  const PTR_INC = 0x04;
  const PTR_REGISTER = 0x08;
  const KEY_64BIT = 0x00;

  const CS_STATUSA = 0x00;
  const CS_CTRLA = 0x02;
  const CS_CTRLB = 0x03;
  const ASI_KEY_STATUS = 0x07;
  const ASI_RESET_REQ = 0x08;
  const ASI_SYS_STATUS = 0x0b;

  const CTRLA_RSD_BIT = 3;
  const CTRLA_IBDLY_BIT = 7;
  const CTRLB_UPDIDIS_BIT = 2;
  const CTRLB_CCDETDIS_BIT = 3;

  const KEY_STATUS_NVMPROG = 1 << 4;
  const RESET_REQ_VALUE = 0x59;
  const RESET_REQ_CLEAR = 0x00;
  const SYS_STATUS_LOCKSTATUS = 1 << 0;
  const SYS_STATUS_NVMPROG = 1 << 3;
  const SYS_STATUS_RSTSYS = 1 << 5;

  const KEY_NVMPROG = "NVMProg ";

  const ALL_TARGETS = ["X", "Y", "Z", "T", "D"];
  const TARGET_CODES = {
    X: 0x0,
    Y: 0x2,
    Z: 0x4,
    T: 0x6,
    D: 0x8,
    IDLE: 0xf
  };

  function sleep(ms) {
    return new Promise(function (resolve) {
      setTimeout(resolve, ms);
    });
  }

  function bytesToHexUpper(bytes) {
    let out = "";
    for (let i = 0; i < bytes.length; i++) {
      out += bytes[i].toString(16).padStart(2, "0");
    }
    return out.toUpperCase();
  }

  function bytesEqual(a, b) {
    if (a.length !== b.length) return false;
    for (let i = 0; i < a.length; i++) {
      if (a[i] !== b[i]) return false;
    }
    return true;
  }

  // ---------------------------------------------------------------------------
  // IEEE CRC-32 (exact match to Go hash/crc32.ChecksumIEEE)
  // ---------------------------------------------------------------------------

  const CRC32_TABLE = (function () {
    const tbl = new Uint32Array(256);
    for (let i = 0; i < 256; i++) {
      let c = i;
      for (let k = 0; k < 8; k++) {
        c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
      }
      tbl[i] = c >>> 0;
    }
    return tbl;
  })();

  function crc32IEEE(bytes, offset, length) {
    const start = offset || 0;
    const len = length !== undefined ? length : (bytes.length - start);
    let crc = 0xffffffff;
    for (let i = 0; i < len; i++) {
      crc = (crc >>> 8) ^ CRC32_TABLE[(crc ^ bytes[start + i]) & 0xff];
    }
    return (crc ^ 0xffffffff) >>> 0;
  }

  // ---------------------------------------------------------------------------
  // Intel HEX (.hex) Parser & Page-CRC32 Flash Fingerprinter
  // ---------------------------------------------------------------------------

  function parseIntelHex(hexText) {
    const mem = new Uint8Array(FLASH_SIZE);
    mem.fill(0xff);
    let minAddr = FLASH_SIZE;
    let maxAddr = -1;
    let upperBase = 0;

    const lines = String(hexText || "").split(/\r?\n/);
    for (let li = 0; li < lines.length; li++) {
      const line = lines[li].trim();
      if (!line) continue;
      if (line[0] !== ":") {
        throw new Error("ihex line " + (li + 1) + ": missing ':' prefix");
      }
      const hexPart = line.slice(1);
      if (hexPart.length < 10 || (hexPart.length % 2) !== 0) {
        throw new Error("ihex line " + (li + 1) + ": invalid hex record length");
      }
      const recLen = hexPart.length / 2;
      const rec = new Uint8Array(recLen);
      let sum = 0;
      for (let i = 0; i < recLen; i++) {
        const v = parseInt(hexPart.slice(i * 2, i * 2 + 2), 16);
        if (Number.isNaN(v)) {
          throw new Error("ihex line " + (li + 1) + ": invalid hex byte");
        }
        rec[i] = v;
        sum = (sum + v) & 0xff;
      }
      const count = rec[0];
      if (recLen !== 5 + count) {
        throw new Error("ihex line " + (li + 1) + ": byte count mismatch");
      }
      if (sum !== 0) {
        throw new Error("ihex line " + (li + 1) + ": checksum mismatch");
      }

      const addr = (rec[1] << 8) | rec[2];
      const recType = rec[3];

      if (recType === 0x00) {
        let fullAddr = (upperBase + addr) >>> 0;
        if (fullAddr >= FLASH_ADDR && fullAddr < FLASH_ADDR + FLASH_SIZE) {
          fullAddr -= FLASH_ADDR;
        }
        if (fullAddr + count > FLASH_SIZE) {
          throw new Error("ihex line " + (li + 1) + ": address exceeds 16 KiB flash");
        }
        for (let i = 0; i < count; i++) {
          mem[fullAddr + i] = rec[4 + i];
        }
        if (count > 0) {
          if (fullAddr < minAddr) minAddr = fullAddr;
          if (fullAddr + count - 1 > maxAddr) maxAddr = fullAddr + count - 1;
        }
      } else if (recType === 0x01) {
        break;
      } else if (recType === 0x02) {
        if (count !== 2) throw new Error("ihex line " + (li + 1) + ": invalid type 02");
        upperBase = (((rec[4] << 8) | rec[5]) << 4) >>> 0;
      } else if (recType === 0x04) {
        if (count !== 2) throw new Error("ihex line " + (li + 1) + ": invalid type 04");
        upperBase = (((rec[4] << 8) | rec[5]) << 16) >>> 0;
      } else if (recType !== 0x03 && recType !== 0x05) {
        throw new Error("ihex line " + (li + 1) + ": unsupported record type " + recType);
      }
    }

    if (maxAddr < 0) {
      throw new Error("ihex contains no data records");
    }
    const alignedBase = Math.floor(minAddr / FLASH_PAGE_SIZE) * FLASH_PAGE_SIZE;
    return {
      baseOffset: alignedBase,
      image: mem.slice(alignedBase, maxAddr + 1)
    };
  }

  function padToFlashPage(img) {
    const n = Math.max(FLASH_PAGE_SIZE, Math.ceil(img.length / FLASH_PAGE_SIZE) * FLASH_PAGE_SIZE);
    const out = new Uint8Array(n);
    out.fill(0xff);
    out.set(img, 0);
    return out;
  }

  async function matchFlashPages(headBytes, readTailPageFn, entries) {
    if (!headBytes || headBytes.length === 0) {
      return { firmwareId: "", blank: true };
    }
    let allFF = true;
    for (let i = 0; i < headBytes.length; i++) {
      if (headBytes[i] !== 0xff) {
        allFF = false;
        break;
      }
    }
    if (allFF) {
      return { firmwareId: "", blank: true };
    }

    const headPages = Math.floor(headBytes.length / FLASH_PAGE_SIZE);
    const headCRCs = new Uint32Array(headPages);
    for (let p = 0; p < headPages; p++) {
      headCRCs[p] = crc32IEEE(headBytes, p * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE);
    }

    const candidates = [];
    for (let i = 0; i < entries.length; i++) {
      const e = entries[i];
      if (!Array.isArray(e.pageCrc32) || !e.paddedPages) continue;
      const checkPages = Math.min(e.paddedPages, headPages);
      let ok = true;
      for (let p = 0; p < checkPages; p++) {
        if ((e.pageCrc32[p] >>> 0) !== headCRCs[p]) {
          ok = false;
          break;
        }
      }
      if (ok) candidates.push(e);
    }

    if (candidates.length === 0) {
      return { firmwareId: "", blank: false };
    }

    const tailCache = new Map();
    let best = null;
    for (let i = 0; i < candidates.length; i++) {
      const e = candidates[i];
      if (e.paddedPages > headPages && typeof readTailPageFn === "function") {
        const lastPage = e.paddedPages - 1;
        let tailCRC = tailCache.get(lastPage);
        if (tailCRC === undefined) {
          const tailBytes = await readTailPageFn(lastPage);
          if (!tailBytes || tailBytes.length !== FLASH_PAGE_SIZE) {
            continue;
          }
          tailCRC = crc32IEEE(tailBytes, 0, FLASH_PAGE_SIZE);
          tailCache.set(lastPage, tailCRC);
        }
        if (tailCRC !== (e.pageCrc32[lastPage] >>> 0)) {
          continue;
        }
      }
      if (!best || e.flashBytes > best.flashBytes) {
        best = e;
      }
    }

    return {
      firmwareId: best ? best.id : "",
      blank: false
    };
  }

  // ---------------------------------------------------------------------------
  // Non-Destructive Web Serial Transport (Background Reader Pump)
  // ---------------------------------------------------------------------------

  class SerialChannel {
    constructor(port, baudRate) {
      this.port = port;
      this.baudRate = baudRate || DEFAULT_BAUD;
      this.isOpen = false;
      this.reader = null;
      this.pumpPromise = null;
      this.rxBuf = [];
      this.waiters = [];
      this.dtrAsserted = false; // false => /DTR HIGH (+5V)
      this.rtsAsserted = false; // false => /RTS HIGH (+5V)
    }

    async open(baudOverride) {
      const baud = baudOverride || this.baudRate;
      if (this.isOpen) return;
      await this.port.open({
        baudRate: baud,
        dataBits: 8,
        stopBits: 2,
        parity: "even",
        flowControl: "none",
        bufferSize: 4096
      });
      this.isOpen = true;
      this.rxBuf = [];
      this._startPump();
    }

    _startPump() {
      const self = this;
      this.reader = this.port.readable.getReader();
      this.pumpPromise = (async function () {
        try {
          while (self.isOpen && self.reader) {
            const res = await self.reader.read();
            if (res.done) break;
            const chunk = res.value;
            if (chunk && chunk.length > 0) {
              for (let i = 0; i < chunk.length; i++) {
                self.rxBuf.push(chunk[i]);
              }
              self._notifyWaiters();
            }
          }
        } catch (_err) {
          // Reader closed/disconnected; wake any pending readExact calls.
        } finally {
          self._notifyWaiters(true);
        }
      })();
    }

    _notifyWaiters(closed) {
      while (this.waiters.length > 0) {
        const w = this.waiters[0];
        if (this.rxBuf.length >= w.needed) {
          this.waiters.shift();
          clearTimeout(w.timer);
          const out = new Uint8Array(this.rxBuf.splice(0, w.needed));
          w.resolve(out);
        } else if (closed) {
          this.waiters.shift();
          clearTimeout(w.timer);
          w.reject(new Error("Serial port closed while waiting for UPDI response"));
        } else {
          break;
        }
      }
    }

    async close() {
      if (!this.isOpen) return;
      this.isOpen = false;
      if (this.reader) {
        try {
          await this.reader.cancel();
        } catch (_e) {}
        try {
          this.reader.releaseLock();
        } catch (_e) {}
        this.reader = null;
      }
      if (this.pumpPromise) {
        try {
          await this.pumpPromise;
        } catch (_e) {}
        this.pumpPromise = null;
      }
      try {
        await this.port.close();
      } catch (_e) {}
    }

    async reopenAtBaud(newBaud) {
      await this.close();
      await this.open(newBaud);
    }

    async drain(quietMs) {
      this.rxBuf.length = 0;
      await sleep(quietMs !== undefined ? quietMs : 15);
      this.rxBuf.length = 0;
    }

    async write(bytes) {
      if (!this.isOpen || !this.port.writable) {
        throw new Error("Serial port is not open");
      }
      const payload = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
      const writer = this.port.writable.getWriter();
      try {
        await writer.write(payload);
      } finally {
        writer.releaseLock();
      }
    }

    readExact(length, timeoutMs) {
      if (length <= 0) {
        return Promise.resolve(new Uint8Array(0));
      }
      if (this.rxBuf.length >= length) {
        return Promise.resolve(new Uint8Array(this.rxBuf.splice(0, length)));
      }
      if (!this.isOpen) {
        return Promise.reject(new Error("Serial port is not open"));
      }
      const self = this;
      const ms = timeoutMs > 0 ? timeoutMs : 250;
      return new Promise(function (resolve, reject) {
        const waiter = {
          needed: length,
          resolve: resolve,
          reject: reject,
          timer: null
        };
        waiter.timer = setTimeout(function () {
          const idx = self.waiters.indexOf(waiter);
          if (idx >= 0) self.waiters.splice(idx, 1);
          reject(new Error("UPDI read timeout (" + self.rxBuf.length + "/" + length + " bytes)"));
        }, ms);
        self.waiters.push(waiter);
      });
    }

    async setDTR(asserted) {
      this.dtrAsserted = Boolean(asserted);
      await this.port.setSignals({
        dataTerminalReady: this.dtrAsserted,
        requestToSend: this.rtsAsserted
      });
    }

    async setRTS(asserted) {
      this.rtsAsserted = Boolean(asserted);
      await this.port.setSignals({
        dataTerminalReady: this.dtrAsserted,
        requestToSend: this.rtsAsserted
      });
    }

    async setBreak(on) {
      await this.port.setSignals({
        dataTerminalReady: this.dtrAsserted,
        requestToSend: this.rtsAsserted,
        break: Boolean(on)
      });
    }
  }

  // ---------------------------------------------------------------------------
  // CH340K /DTR + /RTS -> 74HC595D -> 74HC4051PW Target Selector
  // ---------------------------------------------------------------------------

  async function shiftMuxByte(ch, val) {
    const edgeMs = 1;
    const settleMs = 3;

    // SR_DATA (SER) via active-low /DTR: bit 1 -> DTR false (+5V), bit 0 -> DTR true (0V)
    async function setSRData(bit) {
      await ch.setDTR(bit === 0);
    }
    // SR_CLK (SRCLK+RCLK) via active-low /RTS: high -> RTS false (+5V), low -> RTS true (0V)
    async function setSRClock(high) {
      await ch.setRTS(!high);
    }
    async function pulseClock() {
      await setSRClock(false);
      await sleep(edgeMs);
      await setSRClock(true);
      await sleep(edgeMs);
    }

    await setSRClock(false);
    await sleep(edgeMs);

    for (let i = 7; i >= 0; i--) {
      const bit = (val >> i) & 1;
      await setSRData(bit);
      await sleep(edgeMs);
      await pulseClock();
    }

    // Mandatory 9th rising edge to transfer internal shift register to QA..QH
    // storage latch while feeding SER=1 (idle guard in pipeline).
    await setSRData(1);
    await sleep(edgeMs);
    await pulseClock();

    await setSRData(1);
    await sleep(settleMs);
  }

  async function selectMuxTarget(ch, targetName) {
    const key = String(targetName || "").toUpperCase();
    const code = TARGET_CODES[key];
    if (code === undefined) {
      throw new Error("Invalid mux target: " + targetName);
    }
    await shiftMuxByte(ch, code & 0x0f);
  }

  // ---------------------------------------------------------------------------
  // SerialUPDI + ATtiny1616 NVM Client
  // ---------------------------------------------------------------------------

  class UpdiClient {
    constructor(channel) {
      this.ch = channel;
      this.currentTarget = "IDLE";
    }

    async select(targetName) {
      this.currentTarget = String(targetName || "IDLE").toUpperCase();
      await selectMuxTarget(this.ch, this.currentTarget);
    }

    async deselect() {
      this.currentTarget = "IDLE";
      await selectMuxTarget(this.ch, "IDLE");
    }

    async txRx(txArr, rxLen, timeoutMs) {
      const tx = txArr instanceof Uint8Array ? txArr : new Uint8Array(txArr);
      const tmo = timeoutMs || 250;
      if (tx.length > 0) {
        await this.ch.write(tx);
        const echo = await this.ch.readExact(tx.length, tmo);
        if (!bytesEqual(echo, tx)) {
          throw new Error(
            "UPDI 1-wire echo mismatch: sent " +
              bytesToHexUpper(tx) +
              ", echoed " +
              bytesToHexUpper(echo)
          );
        }
      }
      if (!rxLen || rxLen <= 0) {
        return new Uint8Array(0);
      }
      return this.ch.readExact(rxLen, tmo);
    }

    async checkLoopback() {
      await this.ch.drain(15);
      await this.txRx([SYNCH], 0, 180);
    }

    async sendDoubleBreakSignal() {
      for (let i = 0; i < 2; i++) {
        await this.ch.setBreak(true);
        await sleep(30);
        await this.ch.setBreak(false);
        await sleep(6);
      }
      await this.ch.drain(20);
    }

    async sendDoubleBreak300Baud() {
      const target = this.currentTarget;
      await this.ch.reopenAtBaud(300);
      if (target && target !== "IDLE") {
        await selectMuxTarget(this.ch, target);
      }
      await this.ch.drain(10);
      for (let i = 0; i < 2; i++) {
        await this.ch.write([0x00]);
        try {
          await this.ch.readExact(1, 250);
        } catch (_e) {
          await sleep(40);
        }
        await sleep(5);
      }
      await this.ch.reopenAtBaud(this.ch.baudRate);
      if (target && target !== "IDLE") {
        await selectMuxTarget(this.ch, target);
      }
      await sleep(3);
      await this.ch.drain(15);
    }

    async ldcs(reg) {
      const rx = await this.txRx([SYNCH, OP_LDCS | (reg & 0x0f)], 1, 220);
      return rx[0];
    }

    async stcs(reg, val) {
      await this.txRx([SYNCH, OP_STCS | (reg & 0x0f), val & 0xff], 0, 220);
    }

    async initSession() {
      let lastErr = null;
      for (let attempt = 0; attempt < 2; attempt++) {
        try {
          if (attempt === 0) {
            await this.sendDoubleBreakSignal();
          } else {
            await this.sendDoubleBreak300Baud();
          }
          await this.stcs(CS_CTRLB, 1 << CTRLB_CCDETDIS_BIT);
          await this.stcs(CS_CTRLA, 1 << CTRLA_IBDLY_BIT);
          const statusA = await this.ldcs(CS_STATUSA);
          const rev = statusA >>> 4;
          if (rev === 0) {
            throw new Error("UPDIREV=0 (no target response)");
          }
          return rev;
        } catch (err) {
          lastErr = err;
        }
      }
      throw new Error("UPDI init failed: " + (lastErr ? lastErr.message : "no response"));
    }

    async sendKey(keyAscii8) {
      const frame = new Uint8Array(10);
      frame[0] = SYNCH;
      frame[1] = OP_KEY | KEY_64BIT;
      for (let i = 0; i < 8; i++) {
        frame[2 + i] = keyAscii8.charCodeAt(7 - i) & 0xff;
      }
      await this.txRx(frame, 0, 250);
    }

    async systemReset() {
      await this.stcs(ASI_RESET_REQ, RESET_REQ_VALUE);
      let deadline = Date.now() + 300;
      for (;;) {
        const st = await this.ldcs(ASI_SYS_STATUS);
        if ((st & SYS_STATUS_RSTSYS) !== 0) break;
        if (Date.now() > deadline) {
          throw new Error("Timeout waiting for UPDI RSTSYS assert");
        }
        await sleep(3);
      }

      await this.stcs(ASI_RESET_REQ, RESET_REQ_CLEAR);
      deadline = Date.now() + 300;
      for (;;) {
        const st = await this.ldcs(ASI_SYS_STATUS);
        if ((st & SYS_STATUS_RSTSYS) === 0) return;
        if (Date.now() > deadline) {
          throw new Error("Timeout waiting for UPDI RSTSYS release");
        }
        await sleep(3);
      }
    }

    async enterNVMProg() {
      let st = await this.ldcs(ASI_SYS_STATUS);
      if ((st & SYS_STATUS_NVMPROG) !== 0) return;

      await this.sendKey(KEY_NVMPROG);
      const ks = await this.ldcs(ASI_KEY_STATUS);
      if ((ks & KEY_STATUS_NVMPROG) === 0) {
        throw new Error("NVMProg key rejected (KEY_STATUS=0x" + ks.toString(16) + ")");
      }

      await this.systemReset();
      const deadline = Date.now() + 350;
      for (;;) {
        st = await this.ldcs(ASI_SYS_STATUS);
        if ((st & SYS_STATUS_NVMPROG) !== 0) return;
        if (Date.now() > deadline) {
          if ((st & SYS_STATUS_LOCKSTATUS) !== 0) {
            throw new Error("ATtiny1616 is locked");
          }
          throw new Error("Timeout waiting for NVMPROG");
        }
        await sleep(4);
      }
    }

    async leaveNVMProg() {
      await this.systemReset();
      await this.stcs(CS_CTRLB, (1 << CTRLB_UPDIDIS_BIT) | (1 << CTRLB_CCDETDIS_BIT));
    }

    async lds8(addr) {
      const rx = await this.txRx(
        [SYNCH, OP_LDS | ADDR16 | DATA8, addr & 0xff, (addr >>> 8) & 0xff],
        1,
        220
      );
      return rx[0];
    }

    async sts8(addr, val) {
      let rx = await this.txRx(
        [SYNCH, OP_STS | ADDR16 | DATA8, addr & 0xff, (addr >>> 8) & 0xff],
        1,
        220
      );
      if (rx[0] !== ACK) {
        throw new Error("STS8 addr ACK mismatch: 0x" + rx[0].toString(16));
      }
      rx = await this.txRx([val & 0xff], 1, 220);
      if (rx[0] !== ACK) {
        throw new Error("STS8 data ACK mismatch: 0x" + rx[0].toString(16));
      }
    }

    async setPtr(addr) {
      const rx = await this.txRx(
        [SYNCH, OP_ST | PTR_REGISTER | DATA16, addr & 0xff, (addr >>> 8) & 0xff],
        1,
        220
      );
      if (rx[0] !== ACK) {
        throw new Error("SetPtr ACK mismatch: 0x" + rx[0].toString(16));
      }
    }

    async readBytes(addr, totalLen) {
      if (totalLen <= 0) return new Uint8Array(0);
      const out = new Uint8Array(totalLen);
      const maxChunk = 256;
      let curAddr = addr;
      let pos = 0;

      while (pos < totalLen) {
        const chunk = Math.min(maxChunk, totalLen - pos);
        await this.setPtr(curAddr);
        const tx =
          chunk > 1
            ? [SYNCH, OP_REPEAT, (chunk - 1) & 0xff, SYNCH, OP_LD | PTR_INC | DATA8]
            : [SYNCH, OP_LD | PTR_INC | DATA8];
        const rx = await this.txRx(tx, chunk, 800);
        out.set(rx, pos);
        curAddr = (curAddr + chunk) & 0xffff;
        pos += chunk;
      }
      return out;
    }

    async writeBytes(addr, data) {
      if (!data || data.length === 0) return;
      const maxChunk = 64;
      let curAddr = addr;
      let offset = 0;

      while (offset < data.length) {
        const chunk = Math.min(maxChunk, data.length - offset);
        await this.setPtr(curAddr);
        if (chunk > 1) {
          await this.txRx([SYNCH, OP_REPEAT, (chunk - 1) & 0xff], 0, 220);
        }
        let rx = await this.txRx([SYNCH, OP_ST | PTR_INC | DATA8, data[offset]], 1, 220);
        if (rx[0] !== ACK) {
          throw new Error("WriteBytes[0] ACK mismatch");
        }
        for (let i = 1; i < chunk; i++) {
          rx = await this.txRx([data[offset + i]], 1, 220);
          if (rx[0] !== ACK) {
            throw new Error("WriteBytes[" + i + "] ACK mismatch");
          }
        }
        curAddr = (curAddr + chunk) & 0xffff;
        offset += chunk;
      }
    }

    async writeWordsRSD(addr, data) {
      if (!data || data.length === 0) return;
      if ((data.length % 2) !== 0) {
        throw new Error("writeWordsRSD requires even byte length");
      }
      const maxChunkBytes = 128;
      let curAddr = addr;
      let offset = 0;

      while (offset < data.length) {
        const chunkBytes = Math.min(maxChunkBytes, data.length - offset);
        const words = chunkBytes / 2;
        await this.setPtr(curAddr);

        const burst = new Uint8Array((words > 1 ? 11 : 8) + chunkBytes);
        let p = 0;
        burst[p++] = SYNCH;
        burst[p++] = OP_STCS | CS_CTRLA;
        burst[p++] = (1 << CTRLA_IBDLY_BIT) | (1 << CTRLA_RSD_BIT);
        if (words > 1) {
          burst[p++] = SYNCH;
          burst[p++] = OP_REPEAT;
          burst[p++] = (words - 1) & 0xff;
        }
        burst[p++] = SYNCH;
        burst[p++] = OP_ST | PTR_INC | DATA16;
        burst.set(data.subarray(offset, offset + chunkBytes), p);
        p += chunkBytes;
        burst[p++] = SYNCH;
        burst[p++] = OP_STCS | CS_CTRLA;
        burst[p++] = 1 << CTRLA_IBDLY_BIT;

        try {
          await this.txRx(burst, 0, 550);
        } catch (err) {
          try {
            await this.stcs(CS_CTRLA, 1 << CTRLA_IBDLY_BIT);
          } catch (_e) {}
          throw err;
        }

        curAddr = (curAddr + chunkBytes) & 0xffff;
        offset += chunkBytes;
      }
    }

    async waitNVMReady(timeoutMs) {
      const deadline = Date.now() + (timeoutMs || 500);
      for (;;) {
        const st = await this.lds8(ADDR_NVMCTRL_STATUS);
        if ((st & NVM_STATUS_WRERROR) !== 0) {
          throw new Error("NVMCTRL write error (STATUS=0x" + st.toString(16) + ")");
        }
        if ((st & (NVM_STATUS_FBUSY | NVM_STATUS_EEBUSY)) === 0) {
          return;
        }
        if (Date.now() > deadline) {
          throw new Error("Timeout waiting for NVMCTRL ready");
        }
        await sleep(2);
      }
    }

    async writeFlashAndVerify(offset, imageBytes) {
      if (offset + imageBytes.length > FLASH_SIZE) {
        throw new Error("Firmware image exceeds 16 KiB flash");
      }
      if ((offset % FLASH_PAGE_SIZE) !== 0) {
        throw new Error("Flash write offset must be 64-byte aligned");
      }
      const padded = padToFlashPage(imageBytes);

      await this.waitNVMReady(250);
      await this.sts8(ADDR_NVMCTRL_CTRLA, NVM_CMD_PBC);
      await this.waitNVMReady(250);

      for (let pageOff = 0; pageOff < padded.length; pageOff += FLASH_PAGE_SIZE) {
        const page = padded.subarray(pageOff, pageOff + FLASH_PAGE_SIZE);
        const pageAddr = FLASH_ADDR + offset + pageOff;
        await this.writeWordsRSD(pageAddr, page);
        await this.sts8(ADDR_NVMCTRL_CTRLA, NVM_CMD_ERWP);
        await this.waitNVMReady(500);
      }

      if (imageBytes.length > 0) {
        const got = await this.readBytes(FLASH_ADDR + offset, imageBytes.length);
        for (let i = 0; i < imageBytes.length; i++) {
          if (got[i] !== imageBytes[i]) {
            throw new Error(
              "Flash verify mismatch at +0x" +
                (offset + i).toString(16) +
                ": wrote 0x" +
                imageBytes[i].toString(16) +
                ", read 0x" +
                got[i].toString(16)
            );
          }
        }
      }
    }

    async readMailbox() {
      const raw = await this.readBytes(ADDR_UPDI_MAILBOX, 4);
      return {
        reqMode: raw[0],
        curMode: raw[1],
        magic: raw[2],
        modTag: raw[3],
        validForTag: function (tag) {
          return tag !== 0 && raw[3] === tag && raw[2] === ((UPDIMAGIC_BASE ^ tag) & 0xff);
        }
      };
    }

    async seedMailboxInNVMProg(mode, modTag) {
      try {
        await this.sts8(ADDR_RSTCTRL_RSTFR, RSTFR_PORF | RSTFR_BORF);
      } catch (_e) {}
      const payload = new Uint8Array([
        mode & 0xff,
        mode & 0xff,
        (UPDIMAGIC_BASE ^ modTag) & 0xff,
        modTag & 0xff
      ]);
      await this.writeBytes(ADDR_UPDI_MAILBOX, payload);
    }

    async setChannelLEDs(red, yellow, green, whiteL, whiteM) {
      const pcMask = (1 << 1) | (1 << 2) | (1 << 3);
      let pcOut = pcMask;
      if (red) pcOut &= ~(1 << 1);
      if (yellow) pcOut &= ~(1 << 2);
      if (green) pcOut &= ~(1 << 3);
      await this.sts8(ADDR_PORTC + PORT_OFF_OUT, pcOut);
      await this.sts8(ADDR_PORTC + PORT_OFF_DIR, pcMask);

      const pbMask = (1 << 4) | (1 << 2);
      let pbOut = 0;
      if (whiteL) pbOut |= 1 << 4;
      if (whiteM) pbOut |= 1 << 2;
      await this.sts8(ADDR_PORTB + PORT_OFF_OUT, pbOut);
      await this.sts8(ADDR_PORTB + PORT_OFF_DIR, pbMask);
    }
  }

  // ---------------------------------------------------------------------------
  // Metadata Helpers & Multi-Board Session Manager
  // ---------------------------------------------------------------------------

  function decodeDeviceName(sig) {
    if (sig[0] === 0x1e && sig[1] === 0x94 && sig[2] === 0x21) return "ATtiny1616";
    if (sig[0] === 0x1e && sig[1] === 0x94 && sig[2] === 0x20) return "ATtiny1617";
    if (sig[0] === 0x1e && sig[1] === 0x94 && sig[2] === 0x22) return "ATtiny1614";
    if (sig[0] === 0x1e && sig[1] === 0x93 && sig[2] === 0x21) return "ATtiny816";
    return "Unknown(0x" + bytesToHexUpper(sig) + ")";
  }

  function targetSlotMeta(t) {
    switch (t) {
      case "X":
        return { role: "voice", label: "Module X", position: "Top-Left Voice (U101)" };
      case "Y":
        return { role: "voice", label: "Module Y", position: "Top-Right Voice (U201)" };
      case "Z":
        return { role: "voice", label: "Module Z", position: "Bottom-Left Voice (U301)" };
      case "T":
        return { role: "voice", label: "Module T", position: "Bottom-Right Voice (U401)" };
      case "D":
        return { role: "display", label: "Display / Scope MCU D", position: "Common Region OLED & SCOPE IN (U5)" };
      default:
        return { role: "voice", label: t, position: "" };
    }
  }

  function findModeSpec(entry, octal) {
    if (!entry || !Array.isArray(entry.modes)) return null;
    for (let i = 0; i < entry.modes.length; i++) {
      if (entry.modes[i].octal === octal) return entry.modes[i];
    }
    return null;
  }

  async function computeBoardId(serialConcat) {
    const enc = new TextEncoder().encode(serialConcat);
    if (typeof crypto !== "undefined" && crypto.subtle && crypto.subtle.digest) {
      const digest = await crypto.subtle.digest("SHA-256", enc);
      const bytes = new Uint8Array(digest).subarray(0, 3);
      return "J1616-" + bytesToHexUpper(bytes);
    }
    const c = crc32IEEE(enc, 0, enc.length);
    return "J1616-" + (c & 0xffffff).toString(16).toUpperCase().padStart(6, "0");
  }

  function sortBoardsByDSerial(boards) {
    return boards.slice().sort(function (a, b) {
      const da = String(a.dSerialHex || "").toUpperCase();
      const db = String(b.dSerialHex || "").toUpperCase();
      if ((da !== "") !== (db !== "")) return da !== "" ? -1 : 1;
      if (da !== db) return da < db ? -1 : 1;
      const ba = a.boardId || "";
      const bb = b.boardId || "";
      if (ba !== bb) return ba < bb ? -1 : 1;
      return (a.port || "") < (b.port || "") ? -1 : 1;
    });
  }

  function createManager(opts) {
    const options = opts || {};
    const baud = options.baud || DEFAULT_BAUD;
    const hexBaseUrl = options.hexBaseUrl || "hex/";

    let catalogEntries = [];
    let catalogById = {};
    let nextPortSeq = 1;

    // Map<SerialPort, { key, port, lockPromise, boardStatus }>
    const portRecords = new Map();
    const keyToRecord = new Map();
    const hexCache = new Map(); // firmwareId -> { baseOffset, image, padded }

    function setCatalog(entries) {
      catalogEntries = Array.isArray(entries) ? entries : [];
      catalogById = {};
      for (let i = 0; i < catalogEntries.length; i++) {
        catalogById[catalogEntries[i].id] = catalogEntries[i];
      }
    }

    function isSupported() {
      return typeof navigator !== "undefined" && "serial" in navigator;
    }

    function isSecure() {
      return typeof window !== "undefined" ? Boolean(window.isSecureContext) : true;
    }

    function ensureRecordForPort(port) {
      let rec = portRecords.get(port);
      if (!rec) {
        const key = "usb-" + nextPortSeq++;
        rec = {
          key: key,
          port: port,
          lockPromise: Promise.resolve(),
          boardStatus: null
        };
        portRecords.set(port, rec);
        keyToRecord.set(key, rec);
      }
      return rec;
    }

    function removeRecord(rec) {
      if (!rec) return;
      portRecords.delete(rec.port);
      keyToRecord.delete(rec.key);
    }

    function withPortLock(rec, fn) {
      const next = rec.lockPromise.then(fn, fn);
      rec.lockPromise = next.catch(function () {});
      return next;
    }

    async function withOpenUpdi(rec, fn) {
      const ch = new SerialChannel(rec.port, baud);
      await ch.open();
      const client = new UpdiClient(ch);
      try {
        return await fn(client);
      } finally {
        try {
          await client.deselect();
        } catch (_e) {}
        await ch.close();
      }
    }

    async function fetchFirmwareBinary(firmwareId) {
      let cached = hexCache.get(firmwareId);
      if (cached) return cached;

      const res = await fetch(hexBaseUrl + firmwareId, { cache: "no-cache" });
      if (!res.ok) {
        throw new Error("Failed to fetch " + firmwareId + " (HTTP " + res.status + ")");
      }
      const hexText = await res.text();
      const parsed = parseIntelHex(hexText);
      cached = {
        baseOffset: parsed.baseOffset,
        image: parsed.image,
        padded: padToFlashPage(parsed.image)
      };
      hexCache.set(firmwareId, cached);
      return cached;
    }

    async function inspectSingleTarget(client, targetName) {
      const meta = targetSlotMeta(targetName);
      const ts = {
        target: targetName,
        role: meta.role,
        label: meta.label,
        position: meta.position,
        deviceName: "",
        siliconRev: "",
        serialHex: "",
        oscFreq: "",
        unlocked: false,
        flashBlank: false,
        detectedFirmwareId: "",
        detectedShortTitle: "",
        detectedTitle: "",
        detectedMode: 0,
        detectedModeLabel: "",
        detectedLedSpec: "",
        error: ""
      };

      await client.select(targetName);
      await client.initSession();
      await client.enterNVMProg();
      try {
        const sigrow = await client.readBytes(ADDR_SIGROW, 13);
        const sig = [sigrow[0], sigrow[1], sigrow[2]];
        ts.deviceName = decodeDeviceName(sig);
        if (
          sig[0] !== ATTINY1616_SIG[0] ||
          sig[1] !== ATTINY1616_SIG[1] ||
          sig[2] !== ATTINY1616_SIG[2]
        ) {
          throw new Error("Unexpected MCU signature " + bytesToHexUpper(sigrow.subarray(0, 3)));
        }
        ts.serialHex = bytesToHexUpper(sigrow.subarray(3, 13));

        try {
          const revId = await client.lds8(ADDR_SYSCFG_REVID);
          ts.siliconRev = revId < 26 ? String.fromCharCode(65 + revId) : "0x" + revId.toString(16);
        } catch (_e) {}

        try {
          const fuses = await client.readBytes(ADDR_FUSES, 11);
          const freqSel = fuses[2] & 0x03;
          ts.oscFreq = freqSel === 1 ? "16MHz" : (freqSel === 2 ? "20MHz" : "0x" + freqSel.toString(16));
          ts.unlocked = fuses[10] === 0xc5;
        } catch (_e) {}

        const head = await client.readBytes(FLASH_ADDR, FLASH_SAMPLE_HEAD_BYTES);
        const matched = await matchFlashPages(
          head,
          function (pageIdx) {
            return client.readBytes(FLASH_ADDR + pageIdx * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE);
          },
          catalogEntries
        );

        ts.flashBlank = matched.blank;
        ts.detectedFirmwareId = matched.firmwareId;

        if (matched.blank) {
          ts.detectedShortTitle = "Blank";
          ts.detectedTitle = "Blank (Unprogrammed)";
        } else if (matched.firmwareId && catalogById[matched.firmwareId]) {
          const entry = catalogById[matched.firmwareId];
          ts.detectedShortTitle = entry.shortTitle || entry.id;
          ts.detectedTitle = entry.title || entry.id;
          if (entry.generation === 3) {
            let activeMode = entry.defaultMode || 1;
            try {
              const mb = await client.readMailbox();
              if (mb.validForTag(entry.moduleTag)) {
                if (findModeSpec(entry, mb.reqMode)) {
                  activeMode = mb.reqMode;
                } else if (findModeSpec(entry, mb.curMode)) {
                  activeMode = mb.curMode;
                }
              }
            } catch (_e) {}
            ts.detectedMode = activeMode;
            const ms = findModeSpec(entry, activeMode);
            if (ms) {
              ts.detectedModeLabel = ms.label;
              ts.detectedLedSpec = ms.ledSpec;
            }
          }
        } else {
          ts.detectedShortTitle = "Custom";
          ts.detectedTitle = "Custom / Unknown Firmware";
        }
      } finally {
        try {
          await client.leaveNVMProg();
        } catch (_e) {}
      }
      return ts;
    }

    async function scanPortRecord(rec) {
      return withPortLock(rec, async function () {
        const start = performance.now();
        return withOpenUpdi(rec, async function (client) {
          await client.deselect();
          await client.checkLoopback();

          const targets = [];
          let validMCUs = 0;
          let dSerialHex = "";
          let serialConcat = "";

          for (let i = 0; i < ALL_TARGETS.length; i++) {
            const tName = ALL_TARGETS[i];
            try {
              const ts = await inspectSingleTarget(client, tName);
              validMCUs++;
              if (tName === "D" && ts.serialHex) {
                dSerialHex = ts.serialHex;
              }
              serialConcat += tName + ":" + ts.serialHex + ";";
              targets.push(ts);
            } catch (err) {
              const meta = targetSlotMeta(tName);
              targets.push({
                target: tName,
                role: meta.role,
                label: meta.label,
                position: meta.position,
                unlocked: false,
                flashBlank: false,
                detectedFirmwareId: "",
                detectedShortTitle: "UPDI Error",
                detectedTitle: "UPDI Error",
                error: err.message || String(err)
              });
            }
          }

          if (validMCUs === 0) {
            throw new Error("1-wire loopback OK, but 0/5 ATtiny1616 targets responded");
          }

          const boardId = await computeBoardId(serialConcat);
          const bs = {
            port: rec.key,
            aliasPort: "",
            boardId: boardId,
            dSerialHex: dSerialHex,
            baud: baud,
            scanMs: Math.round(performance.now() - start),
            scannedAt: new Date().toISOString(),
            targets: targets
          };
          rec.boardStatus = bs;
          return bs;
        });
      });
    }

    function getSortedBoards() {
      const list = [];
      portRecords.forEach(function (rec) {
        if (rec.boardStatus) list.push(rec.boardStatus);
      });
      return sortBoardsByDSerial(list);
    }

    async function addBoard(addOpts) {
      if (!isSupported()) {
        throw new Error(
          isSecure()
            ? "Web Serial API is not available in this browser (use Chrome or Edge)."
            : "Chrome requires HTTPS (or http://localhost) to access USB serial ports."
        );
      }
      const filterCH340 = !addOpts || addOpts.filterCH340 !== false;
      const reqOpts = filterCH340
        ? { filters: [{ usbVendorId: CH340_VENDOR_ID }] }
        : {};
      const port = await navigator.serial.requestPort(reqOpts);
      const rec = ensureRecordForPort(port);
      const board = await scanPortRecord(rec);
      return {
        addedBoard: board,
        boards: getSortedBoards()
      };
    }

    async function scanBoards() {
      if (!isSupported()) {
        return { boards: [], skippedPorts: [] };
      }
      let granted = [];
      try {
        granted = await Promise.race([
          navigator.serial.getPorts(),
          new Promise(function (resolve) {
            setTimeout(function () { resolve([]); }, 800);
          })
        ]);
      } catch (_e) {
        granted = [];
      }
      for (let i = 0; i < granted.length; i++) {
        ensureRecordForPort(granted[i]);
      }

      const skipped = [];
      const recs = Array.from(portRecords.values());
      for (let i = 0; i < recs.length; i++) {
        const rec = recs[i];
        try {
          await scanPortRecord(rec);
        } catch (err) {
          skipped.push({
            port: rec.key,
            reason: err.message || String(err)
          });
          removeRecord(rec);
        }
      }
      return {
        boards: getSortedBoards(),
        skippedPorts: skipped
      };
    }

    async function programTargets(portKey, assignments) {
      const rec = keyToRecord.get(portKey);
      if (!rec) {
        throw new Error("USB board " + portKey + " is not connected");
      }
      if (!Array.isArray(assignments) || assignments.length === 0) {
        throw new Error("No target assignments provided");
      }

      // Pre-validate & fetch required .hex images from server before opening port
      const prepared = [];
      for (let i = 0; i < assignments.length; i++) {
        const a = assignments[i];
        const tName = String(a.target || "").toUpperCase();
        if (ALL_TARGETS.indexOf(tName) < 0) {
          throw new Error("Invalid target " + a.target);
        }
        const entry = catalogById[a.firmwareId];
        if (!entry) {
          throw new Error("Unknown firmware " + a.firmwareId);
        }
        let mode = 0;
        if (entry.generation === 3) {
          mode = a.mode || entry.defaultMode || 1;
          if (!findModeSpec(entry, mode)) {
            throw new Error(entry.id + " does not support octal mode " + mode);
          }
        }
        const fwBin = await fetchFirmwareBinary(entry.id);
        prepared.push({
          target: tName,
          entry: entry,
          mode: mode,
          fwBin: fwBin
        });
      }

      return withPortLock(rec, async function () {
        const totalStart = performance.now();
        const results = [];

        await withOpenUpdi(rec, async function (client) {
          for (let i = 0; i < prepared.length; i++) {
            const item = prepared[i];
            const tStart = performance.now();
            const ms = item.mode ? findModeSpec(item.entry, item.mode) : null;
            const res = {
              target: item.target,
              firmwareId: item.entry.id,
              firmwareShortTitle: item.entry.shortTitle,
              firmwareTitle: item.entry.title,
              mode: item.mode || 0,
              modeLabel: ms ? ms.label : "",
              ledSpec: ms ? ms.ledSpec : "",
              modeOnly: false,
              bytes: item.fwBin.image.length,
              durationMs: 0,
              verified: false,
              serialHex: ""
            };

            await client.select(item.target);

            // Fast path 1: Zero-reset live UPDI poke @ 0x3800 when already running this Third-Gen binary
            let doneFast = false;
            if (item.entry.generation === 3 && item.mode !== 0) {
              try {
                await client.initSession();
                const st = await client.ldcs(ASI_SYS_STATUS);
                if ((st & SYS_STATUS_LOCKSTATUS) === 0) {
                  const mb = await client.readMailbox();
                  if (mb.validForTag(item.entry.moduleTag) && item.fwBin.padded.length >= 96) {
                    const spot = await client.readBytes(FLASH_ADDR + 64, 32);
                    if (bytesEqual(spot, item.fwBin.padded.subarray(64, 96))) {
                      await client.sts8(ADDR_UPDI_REQ_MODE, item.mode);
                      await sleep(3);
                      const mb2 = await client.readMailbox();
                      if (mb2.reqMode === 0 && mb2.curMode === item.mode) {
                        await client.stcs(
                          CS_CTRLB,
                          (1 << CTRLB_UPDIDIS_BIT) | (1 << CTRLB_CCDETDIS_BIT)
                        );
                        res.modeOnly = true;
                        res.bytes = 0;
                        res.verified = true;
                        doneFast = true;
                      }
                    }
                  }
                }
              } catch (_e) {}
            }

            if (!doneFast) {
              await client.initSession();
              await client.enterNVMProg();
              try {
                const sigrow = await client.readBytes(ADDR_SIGROW, 13);
                if (
                  sigrow[0] !== ATTINY1616_SIG[0] ||
                  sigrow[1] !== ATTINY1616_SIG[1] ||
                  sigrow[2] !== ATTINY1616_SIG[2]
                ) {
                  throw new Error(
                    "Unexpected MCU signature " + bytesToHexUpper(sigrow.subarray(0, 3))
                  );
                }
                res.serialHex = bytesToHexUpper(sigrow.subarray(3, 13));

                // Fast path 2: Already inside NVMProg with matching Flash -> seed mailbox only
                let alreadyFlashed = false;
                if (item.entry.generation === 3 && item.mode !== 0) {
                  try {
                    const head = await client.readBytes(FLASH_ADDR, FLASH_SAMPLE_HEAD_BYTES);
                    const m = await matchFlashPages(
                      head,
                      function (pageIdx) {
                        return client.readBytes(
                          FLASH_ADDR + pageIdx * FLASH_PAGE_SIZE,
                          FLASH_PAGE_SIZE
                        );
                      },
                      catalogEntries
                    );
                    if (!m.blank && m.firmwareId === item.entry.id) {
                      await client.seedMailboxInNVMProg(item.mode, item.entry.moduleTag);
                      res.modeOnly = true;
                      res.bytes = 0;
                      res.verified = true;
                      alreadyFlashed = true;
                    }
                  } catch (_e) {}
                }

                if (!alreadyFlashed) {
                  await client.writeFlashAndVerify(item.fwBin.baseOffset, item.fwBin.image);
                  if (item.entry.generation === 3 && item.mode !== 0) {
                    await client.seedMailboxInNVMProg(item.mode, item.entry.moduleTag);
                  }
                  res.verified = true;
                }
              } finally {
                await client.leaveNVMProg();
              }
            }

            res.durationMs = Math.round(performance.now() - tStart);
            results.push(res);

            if (rec.boardStatus && Array.isArray(rec.boardStatus.targets)) {
              const slot = rec.boardStatus.targets.find(function (s) {
                return s.target === item.target;
              });
              if (slot) {
                slot.flashBlank = false;
                slot.error = "";
                slot.detectedFirmwareId = item.entry.id;
                slot.detectedShortTitle = item.entry.shortTitle;
                slot.detectedTitle = item.entry.title;
                slot.detectedMode = res.mode;
                slot.detectedModeLabel = res.modeLabel;
                slot.detectedLedSpec = res.ledSpec;
              }
            }
          }
        });

        return {
          port: portKey,
          totalMs: Math.round(performance.now() - totalStart),
          results: results
        };
      });
    }

    async function identifyLEDs(portKey, targetSpec) {
      const rec = keyToRecord.get(portKey);
      if (!rec) {
        throw new Error("USB board " + portKey + " is not connected");
      }
      const rawSpec = String(targetSpec || "ALL").toUpperCase();
      const targets =
        rawSpec === "ALL" || rawSpec === ""
          ? ["X", "Y", "Z", "T"]
          : rawSpec
              .split(",")
              .map(function (s) {
                return s.trim();
              })
              .filter(function (t) {
                return t === "X" || t === "Y" || t === "Z" || t === "T";
              });

      const steps = [
        [true, true, false, false, false, false],
        [true, false, true, false, false, false],
        [true, false, false, true, false, false],
        [true, false, false, false, true, false],
        [true, false, false, false, false, true],
        [false, false, false, false, false, false]
      ];

      return withPortLock(rec, async function () {
        const start = performance.now();
        await withOpenUpdi(rec, async function (client) {
          for (let ti = 0; ti < targets.length; ti++) {
            await client.select(targets[ti]);
            await client.initSession();
            await client.enterNVMProg();
            try {
              for (let si = 0; si < steps.length; si++) {
                const st = steps[si];
                await client.setChannelLEDs(st[1], st[2], st[3], st[4], st[5]);
                if (st[0]) await sleep(85);
              }
            } finally {
              await client.leaveNVMProg();
            }
          }
        });
        return {
          ok: true,
          port: portKey,
          targets: targets.join(","),
          durationMs: Math.round(performance.now() - start)
        };
      });
    }

    if (isSupported() && typeof navigator.serial.addEventListener === "function") {
      navigator.serial.addEventListener("disconnect", function (ev) {
        const port = ev && ev.target;
        const rec = port ? portRecords.get(port) : null;
        if (rec) {
          removeRecord(rec);
          if (typeof options.onDisconnect === "function") {
            options.onDisconnect(getSortedBoards());
          }
        }
      });
    }

    return {
      isSupported: isSupported,
      isSecure: isSecure,
      setCatalog: setCatalog,
      addBoard: addBoard,
      scanBoards: scanBoards,
      getBoards: getSortedBoards,
      programTargets: programTargets,
      identifyLEDs: identifyLEDs
    };
  }

  window.JerboaWebSerial = {
    crc32IEEE: crc32IEEE,
    parseIntelHex: parseIntelHex,
    padToFlashPage: padToFlashPage,
    matchFlashPages: matchFlashPages,
    createManager: createManager
  };
})();
