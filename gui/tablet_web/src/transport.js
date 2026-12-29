// Both transports expose complete lines to the same protocol engine.
// No socket, network discovery, or direct Arduino command mode.
export class Lines {
  constructor() {
    this.text = '';
    this.cr = false;
    this.bad = false;
  }
  push(bytes, callback) {
    for (const ch of bytes) {
      if (ch === 10) {
        if (!this.bad && this.text) callback(this.text);
        this.text = '';
        this.cr = this.bad = false;
        continue;
      }
      if (this.cr) this.bad = true;
      if (ch === 13) this.cr = true;
      else if (ch < 32 || ch > 126 || this.text.length >= 1024) this.bad = true;
      else if (!this.bad) this.text += String.fromCharCode(ch);
    }
  }
}
export class SerialPortLink {
  constructor(event) {
    this.event = event;
    this.native = !!window.Tablet;
    this.available = this.native || !!navigator.serial;
    this.epoch = 0;
    this.active = false;
    this.wanted = false;
    this.retryDelay = 500;
    this.retryTimer = null;
    window.usbEvent = (kind, value) => {
      if (this.native && this.active) {
        if (kind === 'closed') this.active = false;
        if (kind === 'closed') this.retry();
        event(kind, value);
      }
    };
  }
  retry() {
    if (!this.native || !this.wanted || this.retryTimer !== null) return;
    this.retryTimer = setTimeout(() => {
      this.retryTimer = null;
      if (this.wanted) this.connect();
    }, this.retryDelay);
    this.retryDelay = Math.min(this.retryDelay * 2, 15000);
  }
  async connect() {
    if (this.active) return;
    if (!this.available) {
      this.event('closed', 'Use desktop Chrome / Edge or the Android app');
      return;
    }
    this.wanted = this.native;
    this.active = true;
    const epoch = ++this.epoch;
    this.event('waiting', this.native ? 'Connecting via ADB Reverse' : 'Choose the laptop link');
    try {
      if (this.native) {
        window.Tablet.connect();
        return;
      }
      const port = await navigator.serial.requestPort();
      if (epoch !== this.epoch) return;
      const vendor = port.getInfo?.().usbVendorId;
      if ([0x2341, 0x2a03].includes(vendor)) {
        this.close('Choose the laptop adapter, not the Arduino');
        return;
      }
      await port.open({
        baudRate: 115200,
        dataBits: 8,
        stopBits: 1,
        parity: 'none',
        flowControl: 'none',
        bufferSize: 8192,
      });
      if (epoch !== this.epoch) {
        await port.close();
        return;
      }
      this.port = port;
      this.writer = port.writable.getWriter();
      const reader = (this.reader = port.readable.getReader()),
        lines = new Lines();
      this.event('open', 'Web Serial');
      while (this.active && epoch === this.epoch) {
        const { done, value } = await reader.read();
        if (done || epoch !== this.epoch) break;
        if (value)
          lines.push(value, (line) => {
            if (epoch === this.epoch) this.event('line', line);
          });
      }
      if (epoch === this.epoch) this.close('Adapter unplugged');
    } catch (e) {
      if (epoch === this.epoch)
        this.close(
          e.name === 'NotFoundError'
            ? 'Selection cancelled'
            : 'Cannot open or read serial port. Check access and other apps.',
        );
    }
  }
  send(line) {
    if (!this.active || line.length > 1024 || !/^[-\x20-\x7e]+$/.test(line)) return false;
    try {
      if (this.native) return window.Tablet.send(line) === true;
      if (!this.writer || this.writer.desiredSize < -5) return false;
      const epoch = this.epoch;
      this.writer.write(new TextEncoder().encode(line + '\n')).catch(() => {
        if (epoch === this.epoch) this.close('USB write failed');
      });
      return true;
    } catch (_) {
      return false;
    }
  }
  async close(reason = 'Disconnected') {
    if (reason === 'Disconnected') {
      this.wanted = false;
      clearTimeout(this.retryTimer);
      this.retryTimer = null;
      this.retryDelay = 500;
    } else this.retry();
    const was = this.active;
    this.active = false;
    this.epoch++;
    if (this.native && was) {
      try {
        window.Tablet.disconnect();
      } catch (_) {}
    }
    const { port, reader, writer } = this;
    this.port = this.reader = this.writer = null;
    this.event('closed', reason);
    if (reader) {
      try {
        await reader.cancel();
      } catch (_) {}
      try {
        reader.releaseLock();
      } catch (_) {}
    }
    if (writer) {
      try {
        await writer.abort();
      } catch (_) {}
      try {
        writer.releaseLock();
      } catch (_) {}
    }
    if (port) {
      try {
        await port.close();
      } catch (_) {}
    }
  }
}
