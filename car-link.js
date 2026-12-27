const NUS_SERVICE = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const NUS_RX = '6e400002-b5a3-f393-e0a9-e50e24dcca9e';
const NUS_TX = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
const WHEEL_PORT = {frontLeft:'M4', frontRight:'M3', rearLeft:'M2', rearRight:'M1'};
const FORWARD_DIR = {M4:'F', M3:'R', M2:'F', M1:'R'};
const DRIVE_VECTORS = {
  f:[1,0,0], b:[-1,0,0], l:[0,1,0], r:[0,-1,0],
  fl:[1,1,0], fr:[1,-1,0], bl:[-1,1,0], br:[-1,-1,0],
  ccw:[0,0,1], cw:[0,0,-1]
};

function driveCommand(vector, level) {
  const [forward, sideways, rotation] = vector;
  const largestWheel = Math.abs(forward) + Math.abs(sideways) + Math.abs(rotation);
  if (!Number.isFinite(largestWheel) || !largestWheel || !Number.isFinite(level) || level <= 0) return 'S';
  level = Math.min(100, level);
  const firmwareAxes = [-sideways, -forward, rotation];
  return 'V ' + firmwareAxes.map(axis => Math.trunc(axis * level / largestWheel)).join(' ');
}

function wheelJogCommand(wheel, direction) {
  const port = WHEEL_PORT[wheel];
  const forward = FORWARD_DIR[port];
  const wireDirection = direction === 'front' ? forward : (forward === 'F' ? 'R' : 'F');
  return 'J ' + port + ' ' + wireDirection + ' 600';
}

function redactLine(text) {
  return String(text).replace(/^WIFI_PASS\s+\S+/gm, 'WIFI_PASS ***');
}

class CarLink {
  constructor(onStatus, onLog) {
    this.onStatus = onStatus || (() => {});
    this.onLog = onLog || (() => {});
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.bleDevice = null;
    this.bleRx = null;
    this.bleTx = null;
    this.ending = false;
    this.ready = false;
    this.pwmReady = false;
    this.stm32Held = true;
    this.swdDriveSeen = false;
    this.pinReady = {M1:false, M2:false, M3:false, M4:false};
    this.pending = '';
    this.decoder = new TextDecoder();
    this.encoder = new TextEncoder();
    this.holdTimer = null;
    this.holdVector = null;
    this.epoch = 0;
    this.writeChain = Promise.resolve();
  }

  connected() {
    return Boolean(this.writer || this.bleRx);
  }

  motionReady() {
    return !this.ending && this.connected() && this.pwmReady && !this.stm32Held;
  }

  setStatus(text) {
    this.onStatus(text);
  }

  appendLog(text) {
    this.onLog(redactLine(text));
  }

  noteReplies(text) {
    if (text.includes('ROBONEXUS_SWD_DRIVE_V1')) this.swdDriveSeen = true;
    for (const match of text.matchAll(/PIN (M[1-4]) \S+ IN1=(-?\d+) IN2=(-?\d+) READY=(\d)/g)) {
      this.pinReady[match[1]] = match[4] === '1';
    }
    for (const match of text.matchAll(/PIN (M[1-4]) PAIR=\d+ READY=(\d)/g)) {
      this.pinReady[match[1]] = match[2] === '1';
    }
    const pwmStatus = Array.from(text.matchAll(/^PWM_READY ([01])\r*$/gm)).at(-1);
    const stm32Hold = Array.from(text.matchAll(/^STM32_HOLD ([01])\r*$/gm)).at(-1);
    if (pwmStatus) this.pwmReady = pwmStatus[1] === '1';
    if (stm32Hold) this.stm32Held = stm32Hold[1] === '1';
    if (text.includes('ERR HOLD')) this.pwmReady = false;
    this.ready = this.motionReady();
  }

  handleText(text) {

    const lines = (this.pending + text).split('\n');
    this.pending = lines.pop();
    const replies = lines.join('\n');
    if (!replies) return;
    this.appendLog(replies + '\n');
    this.noteReplies(replies);
    if (this.holdVector && (!this.motionReady() || /OK WATCHDOG|^ERR/m.test(replies))) this.stop().catch(() => {});
    if (replies.includes('ERR HOLD')) {
      this.setStatus('车板拒绝发令。驱动尚未就绪，或 STM32 仍在停机。');
    } else if (replies.includes('OK WATCHDOG')) {
      this.setStatus('车板通信超时，已自动停车。');
    } else if (/OK STOP(?! PAIR=)/.test(replies)) {
      this.setStatus('车板已确认停车。');
    } else if (replies.includes('OK V ') || replies.includes('OK JOG')) {
      this.setStatus('车板已回执。请看轮子是否按指令转动。');
    } else if (this.motionReady()) {
      this.setStatus('车板已就绪，可以发运动指令。');
    } else if (this.connected()) {
      this.setStatus('已连上车板，正在等驱动就绪。');
    }
  }

  async writePayload(payload) {
    if (this.bleRx) {
      if (this.bleRx.properties.writeWithoutResponse) {
        await this.bleRx.writeValueWithoutResponse(payload);
      } else {
        await this.bleRx.writeValue(payload);
      }
      return;
    }
    if (this.writer) {
      await this.writer.write(payload);
      return;
    }
    throw new Error('车板还没连接');
  }

  send(line) {
    if (line === 'S' || line === 'HOLD 1') this.clearHold();
    const epoch = this.epoch;
    const transport = this.bleRx || this.writer;
    const payload = this.encoder.encode(line + '\n');
    this.writeChain = this.writeChain.catch(() => {}).then(async () => {
      if (!transport || transport !== (this.bleRx || this.writer)) throw Error('连接已改变');
      if (line !== 'S' && line !== 'HOLD 1' && epoch !== this.epoch) return;
      if (/^(V |J )/.test(line) && !this.motionReady()) return;
      await this.writePayload(payload);
      this.appendLog('> ' + line + '\n');
    });
    return this.writeChain;
  }

  async connectUsb() {
    if (!('serial' in navigator)) {
      throw new Error('当前浏览器不能用 Web Serial。请用电脑上的 Chrome 或 Edge。');
    }
    this.ending = false;
    this.port = await navigator.serial.requestPort({filters:[{usbVendorId:0x1a86, usbProductId:0x7523}]});
    await this.port.open({baudRate:115200});
    this.reader = this.port.readable.getReader();
    this.writer = this.port.writable.getWriter();
    this.setStatus('串口已打开，正在识别电机程序。');
    await this.send('H');
    this.readUsbLoop();
  }

  async readUsbLoop() {
    try {
      while (!this.ending && this.reader) {
        const {done, value} = await this.reader.read();
        if (done) break;
        const text = this.decoder.decode(value, {stream:true})
          .replace(/[\u0000-\u0008\u000b\u000c\u000e-\u001f\u007f]/g, '·');
        this.handleText(text);
      }
      if (!this.ending) this.setStatus('串口已断开，可重新连接。');
    } catch (error) {
      if (!this.ending) this.setStatus('串口读取失败：' + error.message);
    }
  }

  async connectBle() {
    if (!navigator.bluetooth) {
      throw new Error('当前浏览器不能用 Web Bluetooth。安卓请用 Chrome，电脑请用 Chrome 或 Edge。iPhone 的 Safari 不支持网页蓝牙。');
    }
    this.ending = false;
    this.pwmReady = false;
    this.stm32Held = true;
    this.pending = '';
    this.bleDevice = await navigator.bluetooth.requestDevice({
      filters:[{namePrefix:'RoboNexus'}],
      optionalServices:[NUS_SERVICE]
    });
    const device = this.bleDevice;
    const server = await this.bleDevice.gatt.connect();
    const service = await server.getPrimaryService(NUS_SERVICE);
    this.bleRx = await service.getCharacteristic(NUS_RX);
    this.bleTx = await service.getCharacteristic(NUS_TX);
    this.setStatus('蓝牙已连接，正在识别电机程序。');
    this.bleTx.addEventListener('characteristicvaluechanged', event => {
      const text = this.decoder.decode(event.target.value, {stream:true})
        .replace(/[\u0000-\u0008\u000b\u000c\u000e-\u001f\u007f]/g, '·');
      this.handleText(text);
    });
    await this.bleTx.startNotifications();
    this.bleDevice.addEventListener('gattserverdisconnected', () => {
      if (device !== this.bleDevice) return;
      this.ending = true;
      this.clearHold();
      this.bleRx = undefined;
      this.bleTx = undefined;
      this.ready = false;
      this.setStatus('蓝牙已断开，可重新连接。');
    });
    await this.send('H');
  }

  async prepareDrive() {
    const epoch = this.epoch;
    const check = () => { if (this.epoch !== epoch || !this.connected()) throw Error('已取消启用'); };
    await this.send('H');
    await waitMs(250);
    check();
    if (this.stm32Held || !this.pwmReady) {
      this.setStatus('正在放开 STM32，等待四路驱动就绪。');
      await this.send('HOLD 0');
      const started = Date.now();
      while (Date.now() - started < 8000) {
        if (this.motionReady()) break;
        await waitMs(200);
        check();
        await this.send('H');
        await waitMs(200);
      }
    }
    check();
    if (!this.motionReady()) {
      throw new Error('驱动还没就绪。请确认电池接在 BAT，Switch 已打开。');
    }
    this.setStatus('驱动已就绪。按住方向键开车，松手停车。');
  }

  startHold(vector, level) {
    if (!this.motionReady()) return;
    this.clearHold();
    this.holdVector = vector;
    const epoch = this.epoch, start = performance.now();
    const pulse = async () => {
      if (epoch !== this.epoch || !this.motionReady()) return;
      const elapsed = performance.now() - start;
      if (elapsed >= 3000) return this.stop().catch(() => {});
      try {
        await this.send(driveCommand(vector, Math.min(level, 44 + elapsed * 0.1)));
      } catch {
        if (epoch === this.epoch) {
          this.stop().catch(() => {});
          this.setStatus('发送中断，请检查车板。');
        }
        return;
      }
      if (epoch === this.epoch) this.holdTimer = setTimeout(pulse, 175);
    };
    pulse();
  }

  clearHold() {
    this.epoch++;
    clearTimeout(this.holdTimer);
    this.holdTimer = null;
    this.holdVector = null;
  }

  async stop() {
    this.clearHold();
    if (!this.connected()) return;
    await this.send('S');
  }

  async holdStm32() {
    this.clearHold();
    if (!this.connected()) return;
    await this.send('S');
    await this.send('HOLD 1');
  }

  async disconnect() {
    this.ending = true;
    this.clearHold();
    try { if (this.connected()) await this.send('S'); } catch {}
    try { if (this.connected()) await this.send('HOLD 1'); } catch {}
    try { await this.reader?.cancel(); } catch {}
    try { this.writer?.releaseLock(); } catch {}
    try { this.reader?.releaseLock(); } catch {}
    this.writer = undefined;
    this.reader = undefined;
    if (this.port) {
      try { await this.port.close(); } catch {}
    }
    this.port = undefined;
    if (this.bleDevice?.gatt?.connected) this.bleDevice.gatt.disconnect();
    this.bleDevice = undefined;
    this.bleRx = undefined;
    this.bleTx = undefined;
    this.ready = false;
    this.pwmReady = false;
    this.setStatus('已断开。');
  }
}

function waitMs(ms) {
  return new Promise(resolve => setTimeout(resolve, ms));
}

window.CarControl = {
  CarLink,
  DRIVE_VECTORS,
  driveCommand,
  wheelJogCommand,
  waitMs
};
