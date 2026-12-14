(() => {
  'use strict';

  const STATES = ['CAL_ADC', 'READY', 'BOOT', 'ENC_CAL', 'RUN', 'FAULT', 'COG_CAL', 'FRIC_CAL', 'DT_CAL', 'STEP_CAP'];
  const FAULTS = ['NONE', 'CLOCK', 'ADC_OFF', 'ADC_TO', 'TIMING', 'BUS_RNG', 'BKIN', 'OCP', 'OVT', 'ENC_LOSS', 'ENC_CAL', 'OVERSPD', 'SMO_LCK'];
  const MODES  = ['OFF', 'OPEN', 'TORQUE', 'SPEED', 'POS', 'MIT'];
  const SENSORS = ['AS5600', 'SPI', 'ABZ', 'SMO'];

  const DRIVE_CFG = {
    SPEED:  { title: '目标转速 (RPM)',   unit: 'RPM', low: 150, high: 450, step: 5,    jog: 40,  chipsLow: [-90, -45, 0, 45, 90],     chipsHigh: [-300, -150, 0, 150, 300] },
    TORQUE: { title: '目标力矩 Iq (A)', unit: 'A',   low: 0.25, high: 0.60, step: 0.01, jog: 0.12, chipsLow: [-0.20, -0.10, 0, 0.10, 0.20], chipsHigh: [-0.45, -0.25, 0, 0.25, 0.45] },
    POS:    { title: '目标角度 (°)',     unit: '°',   low: 180, high: 720, step: 5,    jog: 45,  chipsLow: [-180, -90, 0, 90, 180],   chipsHigh: [-360, -180, 0, 180, 360] },
    OPEN:   { title: '开环转速 (RPM)',   unit: 'RPM', low: 60,  high: 180, step: 5,    jog: 30,  chipsLow: [-60, -30, 0, 30, 60],     chipsHigh: [-120, -60, 0, 60, 120] },
  };

  const $ = (id) => document.getElementById(id);

  const state = {
    ws: null,
    wsReady: false,
    reconnectTimer: null,
    failsafeOn: true,
    driveAxis: '1',
    driveMode: 'SPEED',
    highRange: false,
    tuneAxis: '1',
    params: { M1: {}, M2: {} },
    comp: { M1: { fric_en: 0, dt_en: 0 }, M2: { fric_en: 0, dt_en: 0 } },
    telem: null,
    scopeCh: 'rpm',
    scopePaused: false,
    scopeBuf: [],
    maxScopePts: 150,
    jogActive: false,
    jogAxis: null,
  };

  let toastTimer = null;
  function showToast(msg) {
    const el = $('toast');
    el.textContent = msg;
    el.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove('show'), 2200);
  }

  function appendLog(text, cls) {
    const box = $('cliLog');
    const div = document.createElement('div');
    div.className = 'log-line ' + (cls || '');
    div.textContent = text;
    box.appendChild(div);
    while (box.childNodes.length > 160) {
      box.removeChild(box.firstChild);
    }
    box.scrollTop = box.scrollHeight;
  }

  function parseKv(line) {
    const out = {};
    const re = /([A-Za-z0-9_]+)=([^\s]+)/g;
    let m;
    while ((m = re.exec(line)) !== null) {
      out[m[1]] = m[2];
    }
    return out;
  }

  function sendWs(obj) {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }

  let httpQueue = Promise.resolve();
  function sendCmd(cmd) {
    const clean = String(cmd || '').trim();
    if (!clean) return;
    appendLog('TX> ' + clean, 'log-tx');
    /* Always use serialized HTTP POST for control commands (guaranteed ACK & order
       across all mobile browsers and captive portal WebViews); /ws streams 15 Hz telemetry. */
    httpQueue = httpQueue.then(() => fetch('/api/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ cmd: clean }),
      cache: 'no-store',
    }).then((r) => {
      if (!r.ok) showToast('指令发送失败: HTTP ' + r.status);
    }).catch(() => {
      showToast('指令发送超时，请检查 Wi-Fi 连接');
    }));
  }

  function loadInitialStatus() {
    fetch('/api/status', { cache: 'no-store' })
      .then((r) => r.json())
      .then((d) => {
        if (d && d.hello) onHello(d.hello);
        if (d && d.telem) onTelem(d.telem);
      })
      .catch(() => {});
  }

  function emergencyStop() {
    appendLog('TX> STOP ALL [E-STOP]', 'log-err');
    fetch('/api/stop', { method: 'POST', cache: 'no-store' }).catch(() => {});
    showToast('已触发全局急停 STOP ALL');
  }

  /* ---------------- WebSocket Connection & Auto-Reconnect ---------------- */

  function connectWs() {
    if (state.ws && (state.ws.readyState === WebSocket.OPEN || state.ws.readyState === WebSocket.CONNECTING)) {
      return;
    }
    const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
    const ws = new WebSocket(proto + location.host + '/ws');
    state.ws = ws;

    ws.onopen = () => {
      state.wsReady = true;
      setPill('pillWs', 'WS 在线', 'ok');
      clearTimeout(state.reconnectTimer);
      loadInitialStatus();
    };

    ws.onclose = () => {
      state.wsReady = false;
      setPill('pillWs', 'WS 重连中', 'err');
      $('dotLink').classList.remove('ok');
      clearTimeout(state.reconnectTimer);
      state.reconnectTimer = setTimeout(connectWs, 1500);
    };

    ws.onerror = () => {
      try { ws.close(); } catch (_) {}
    };

    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.type === 'telem') {
          onTelem(msg);
        } else if (msg.type === 'hello') {
          onHello(msg);
        } else if (msg.type === 'line') {
          onAsciiLine(msg.text || '');
        }
      } catch (_) {}
    };
  }

  function setPill(id, text, cls) {
    const el = $(id);
    el.textContent = text;
    el.className = 'pill' + (cls ? ' ' + cls : '');
  }

  function updateFailsafeBtn(en) {
    state.failsafeOn = !!en;
    const btn = $('btnFailsafe');
    btn.textContent = state.failsafeOn ? '断连自停 ON' : '断连自停 OFF';
    btn.classList.toggle('off', !state.failsafeOn);
  }

  function onHello(h) {
    $('sysSsid').textContent = h.ssid || '--';
    $('sysIp').textContent = h.ip || '192.168.4.1';
    $('sysUart').textContent = h.uart || '--';
    if ($('sysRf')) {
      const dbm = Number.isFinite(h.tx_dbm) ? h.tx_dbm.toFixed(1) + ' dBm' : '--';
      $('sysRf').textContent = (h.esp_fw ? h.esp_fw + ' · ' : '') + dbm;
    }
    if (h.uart) {
      $('bannerOffline').textContent = '未检测到 CMFOC 3 串口响应（' + h.uart + '）。请检查 CMFOC 供电、共地及 TX/RX 接线。';
    }
    $('sysVer').textContent = h.version || '等待读取';
    $('sysBoard').textContent = h.board || '等待读取';
    updateFailsafeBtn(h.fs !== 0);

    if (h.board) handleBoardLine(h.board);
    if (h.params_m1) handleParamsLine(h.params_m1);
    if (h.params_m2) handleParamsLine(h.params_m2);
    if (h.comp_m1) handleCompLine(h.comp_m1);
    if (h.comp_m2) handleCompLine(h.comp_m2);
    if (h.status_m1) handleStatusEncLine(h.status_m1);
    if (h.status_m2) handleStatusEncLine(h.status_m2);

    if (Array.isArray(h.logs) && $('cliLog').childNodes.length === 0) {
      h.logs.forEach((ln) => appendLog(ln, classifyLine(ln)));
    }
  }

  function classifyLine(line) {
    if (line.startsWith('OK ')) return 'log-ok';
    if (line.startsWith('ERR')) return 'log-err';
    if (line.startsWith('EVENT') || line.startsWith('FAULT')) return 'log-evt';
    return '';
  }

  function onAsciiLine(line) {
    if (!line) return;
    appendLog(line, classifyLine(line));

    if (line.startsWith('VERSION ')) {
      $('sysVer').textContent = line;
    } else if (line.startsWith('BOARD ')) {
      $('sysBoard').textContent = line;
      handleBoardLine(line);
    } else if (line.startsWith('PARAMS ')) {
      handleParamsLine(line);
    } else if (line.startsWith('COMP ')) {
      handleCompLine(line);
    } else if (line.startsWith('M1 ') || line.startsWith('M2 ')) {
      handleStatusEncLine(line);
    } else if (line.startsWith('OK SAVE')) {
      showToast('参数已保存到 Flash');
    } else if (line.startsWith('ERR')) {
      showToast(line);
    }
  }

  function handleBoardLine(line) {
    const kv = parseKv(line);
    if (kv.hw) {
      $('lblBoardTag').textContent = kv.hw;
    }
    if (kv.hard_iq) {
      $('lblHardLim').textContent = `硬件安全上限: Iq ≤ ${kv.hard_iq} · Vdq ≤ ${kv.hard_v || '12.0V'} · OCP ≤ ${kv.hard_ocp || '3500mA'}`;
    }
  }

  function handleStatusEncLine(line) {
    const m = line.match(/^(M[12])\s+.*enc=(\d+)\(ok=(\d),cal=(\d),dir=(-?\d),z0=(-?\d+),err=([0-9.]+)\)/);
    if (!m) return;
    const [, ax, raw, , cal, dir, z0, err] = m;
    const txt = `${ax}: ${cal === '1' ? '已校准' : '未校准'} | dir=${dir} | zero=${(Number(z0) / 1000).toFixed(4)} rad | err=${err}° | raw=${raw}`;
    $(ax === 'M1' ? 'calM1Enc' : 'calM2Enc').textContent = txt;
  }

  function handleParamsLine(line) {
    const parts = line.split(/\s+/);
    if (parts.length < 3) return;
    const ax = parts[1];
    if (ax !== 'M1' && ax !== 'M2') return;
    state.params[ax] = parseKv(line);
    const curTarget = state.tuneAxis === '2' ? 'M2' : 'M1';
    if (ax === curTarget) {
      fillTuneForm(state.params[ax]);
    }
  }

  function fillTuneForm(kv) {
    if (!kv) return;
    const setVal = (id, key) => {
      if (kv[key] !== undefined && $(id)) $(id).value = kv[key];
    };
    setVal('tSensor', 'sensor');
    setVal('tPp', 'pp');
    setVal('tRs', 'rs');
    setVal('tLs', 'ls_mh');
    setVal('tFlux', 'flux_mwb');
    if (kv.curmode) $('tCurMode').value = kv.curmode === 'PI' ? 'PI' : 'IMC';
    setVal('tCurBw', 'curbw');
    setVal('tCurKp', 'curkp');
    setVal('tCurKi', 'curki');
    if (kv.ff !== undefined) $('tFf').value = kv.ff === '0' ? '0' : '1';
    setVal('tSpdKp', 'spdkp');
    setVal('tSpdKi', 'spdki');
    setVal('tAccel', 'accel');
    setVal('tPosKp', 'poskp');
    setVal('tPosKd', 'poskd');
    setVal('tPosMax', 'posmax');
    setVal('tPllBw', 'pllbw');
    setVal('tLpf', 'lpf');
    setVal('tLag', 'lag');
    setVal('tIlim', 'ilim');
    setVal('tVlim', 'vlim');
    setVal('tOcp', 'ocp');
    setVal('tCalA', 'calA');
    setVal('tSmoG', 'smo_g');
    setVal('tSmoI', 'smo_i');
    setVal('tSmoRpm', 'smo_rpm');
    setVal('tSmoPll', 'smo_pll');
    setVal('tAbzCpr', 'abz_cpr');
  }

  function handleCompLine(line) {
    const ax = line.startsWith('COMP M1') ? 'M1' : (line.startsWith('COMP M2') ? 'M2' : null);
    if (!ax) return;
    const kv = parseKv(line);
    const cogV = Number(kv.cog_valid || 0);
    const cogP = Number(kv.cog_pass || 0);
    const cogG = Number(kv.cog_gain || 1.0);
    const cogRms = Number(kv.cog_rms || 0);
    const cogPk = Number(kv.cog_pk || 0);

    $(ax === 'M1' ? 'cCogG1' : 'cCogG2').value = cogG.toFixed(2);
    $(ax === 'M1' ? 'calM1Cog' : 'calM2Cog').textContent = cogV
      ? `${ax} LUT: 有效 (ILC×${cogP}) | gain=${cogG.toFixed(2)} | RMS=${cogRms.toFixed(2)}mA | Pk=${cogPk.toFixed(2)}mA`
      : `${ax} LUT: 未标定 (gain=${cogG.toFixed(2)})`;

    const fEn = Number(kv.fric_en || 0) !== 0;
    const dEn = Number(kv.dt_en || 0) !== 0;
    state.comp[ax] = { fric_en: fEn ? 1 : 0, dt_en: dEn ? 1 : 0 };

    $(ax === 'M1' ? 'calM1Fd' : 'calM2Fd').textContent =
      `${ax}: 摩擦=${fEn ? 'ON' : 'OFF'}(Ic=${kv.ic_ma || 0}mA, Bv=${kv.bv_ua || 0}µA/rpm) | ` +
      `死区=${dEn ? 'ON' : 'OFF'}(${kv.dt_ns || 0}ns, Rs=${kv.dt_rs || 0}Ω)`;

    $(ax === 'M1' ? 'btnFricM1' : 'btnFricM2').textContent = `${ax} 摩擦: ${fEn ? 'ON' : 'OFF'}`;
    $(ax === 'M1' ? 'btnDtM1' : 'btnDtM2').textContent = `${ax} 死区: ${dEn ? 'ON' : 'OFF'}`;
  }

  /* ---------------- Telemetry Update & Scope Rendering ---------------- */

  function fmtSigned(v, dec) {
    const s = v >= 0 ? '+' : '';
    return s + v.toFixed(dec);
  }

  function renderAxis(idx, a) {
    const p = idx === 0 ? 'm1' : 'm2';
    const stName = STATES[a.st] || '?';
    const fltName = FAULTS[a.flt] || '?';
    const modeName = MODES[a.m] || 'OFF';
    const snsName = SENSORS[(a.f >> 4) & 3] || '?';
    const calOk = (a.f & 4) !== 0;

    const elSt = $(p + 'State');
    elSt.textContent = a.st === 4 ? `${stName}·${modeName}` : stName;
    elSt.className = 'badge' + (a.st === 4 ? ' run' : (a.st === 5 ? ' fault' : (a.st >= 3 ? ' cal' : '')));

    $(p + 'Sns').textContent = snsName;
    const elCal = $(p + 'Cal');
    elCal.textContent = calOk ? '已校准' : '未校准';
    elCal.className = 'badge' + (calOk ? ' run' : ' cal');

    const rpm = a.rpm * 0.1;
    const rpmr = a.rpmr * 0.1;
    const iq = a.iq * 0.001;
    const iqr = a.iqr * 0.001;
    const pos = a.pos * 0.01;
    const vq = a.vq * 0.001;
    const duty = Math.round(a.du * 0.1);
    const isr = a.isr * 0.1;

    $(p + 'Rpm').textContent = fmtSigned(rpm, 1);
    $(p + 'RpmR').textContent = rpmr.toFixed(1);
    $(p + 'Iq').textContent = `${fmtSigned(iq, 3)} / ${iqr.toFixed(2)} A`;
    $(p + 'Pos').textContent = `${pos.toFixed(1)}°`;
    $(p + 'Vq').textContent = `${vq.toFixed(2)}V · ${duty}%`;

    const elFlt = $(p + 'Flt');
    elFlt.textContent = a.flt === 0 ? `${isr.toFixed(1)}µs · OK` : `⚠ ${fltName}`;
    elFlt.className = a.flt === 0 ? '' : 'err';
  }

  function onTelem(t) {
    state.telem = t;
    const linkOk = t.link === 1;
    $('dotLink').classList.toggle('ok', linkOk && state.wsReady);
    setPill('pillLink', linkOk ? 'UART 已连' : 'UART 等待', linkOk ? 'ok' : 'warn');
    $('bannerOffline').classList.toggle('hidden', linkOk);
    updateFailsafeBtn(t.fs !== 0);

    if (!t.valid) return;

    $('valVbus').textContent = (t.vbus * 0.001).toFixed(2) + ' V';
    $('valTemp').textContent = `${(t.t1 * 0.1).toFixed(1)} / ${(t.t2 * 0.1).toFixed(1)} °C`;
    $('valRx').textContent = `${t.rx} / ${t.err}`;

    if (t.ax && t.ax.length === 2) {
      renderAxis(0, t.ax[0]);
      renderAxis(1, t.ax[1]);

      if (!state.scopePaused) {
        const a0 = t.ax[0], a1 = t.ax[1];
        state.scopeBuf.push({
          rpm: [a0.rpm * 0.1, a0.rpmr * 0.1, a1.rpm * 0.1, a1.rpmr * 0.1],
          iq:  [a0.iq * 0.001, a0.iqr * 0.001, a1.iq * 0.001, a1.iqr * 0.001],
          pos: [a0.pos * 0.01, a0.posr * 0.01, a1.pos * 0.01, a1.posr * 0.01],
          vq:  [a0.vq * 0.001, a0.vd * 0.001, a1.vq * 0.001, a1.vd * 0.001],
        });
        if (state.scopeBuf.length > state.maxScopePts) {
          state.scopeBuf.shift();
        }
        drawScope();
      }
    }
  }

  function drawScope() {
    const cvs = $('scopeCanvas');
    if (!cvs || cvs.offsetParent === null) return;
    const dpr = window.devicePixelRatio || 1;
    const w = cvs.clientWidth;
    const h = cvs.clientHeight;
    if (w < 20 || h < 20) return;
    if (cvs.width !== Math.round(w * dpr) || cvs.height !== Math.round(h * dpr)) {
      cvs.width = Math.round(w * dpr);
      cvs.height = Math.round(h * dpr);
    }
    const ctx = cvs.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#080C14';
    ctx.fillRect(0, 0, w, h);

    const ch = state.scopeCh;
    const buf = state.scopeBuf;
    let ymin = -10, ymax = 10;
    if (ch === 'iq') { ymin = -0.15; ymax = 0.15; }
    else if (ch === 'vq') { ymin = -1.5; ymax = 1.5; }
    else if (ch === 'pos') { ymin = -30; ymax = 30; }

    for (let i = 0; i < buf.length; ++i) {
      const v = buf[i][ch];
      for (let k = 0; k < 4; ++k) {
        if (v[k] < ymin) ymin = v[k];
        if (v[k] > ymax) ymax = v[k];
      }
    }
    const pad = (ymax - ymin) * 0.12 || 1;
    ymin -= pad;
    ymax += pad;

    const toY = (val) => h - 14 - ((val - ymin) / (ymax - ymin)) * (h - 28);

    // Subtle grid
    ctx.strokeStyle = 'rgba(148,163,184,0.13)';
    ctx.lineWidth = 1;
    for (let g = 0; g <= 4; ++g) {
      const y = 14 + (g / 4) * (h - 28);
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }
    // Zero line
    if (ymin < 0 && ymax > 0) {
      const y0 = toY(0);
      ctx.strokeStyle = 'rgba(148,163,184,0.32)';
      ctx.beginPath();
      ctx.moveTo(0, y0);
      ctx.lineTo(w, y0);
      ctx.stroke();
    }

    if (buf.length >= 2) {
      const traces = [
        { k: 1, col: 'rgba(34,211,238,0.45)', dash: [4, 3], lw: 1.2 },
        { k: 3, col: 'rgba(245,158,11,0.45)', dash: [4, 3], lw: 1.2 },
        { k: 0, col: '#22D3EE', dash: [], lw: 1.9 },
        { k: 2, col: '#F59E0B', dash: [], lw: 1.9 },
      ];
      const dx = w / (state.maxScopePts - 1);
      const xOff = w - (buf.length - 1) * dx;

      traces.forEach((tr) => {
        ctx.strokeStyle = tr.col;
        ctx.lineWidth = tr.lw;
        ctx.setLineDash(tr.dash);
        ctx.beginPath();
        for (let i = 0; i < buf.length; ++i) {
          const x = xOff + i * dx;
          const y = toY(buf[i][ch][tr.k]);
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.stroke();
      });
      ctx.setLineDash([]);
    }

    // Min/Max labels
    ctx.fillStyle = '#94A3B8';
    ctx.font = '10px ui-monospace, Consolas, monospace';
    ctx.fillText(ymax.toFixed(ch === 'iq' ? 2 : 1), 5, 11);
    ctx.fillText(ymin.toFixed(ch === 'iq' ? 2 : 1), 5, h - 3);
  }

  /* ---------------- Low-Speed Test Drive Controls ---------------- */

  function refreshDriveUi() {
    const c = DRIVE_CFG[state.driveMode];
    const lim = state.highRange ? c.high : c.low;
    $('lblTargetTitle').textContent = c.title;
    $('lblTargetUnit').textContent = c.unit;
    $('sldTarget').min = String(-lim);
    $('sldTarget').max = String(lim);
    $('sldTarget').step = String(c.step);
    $('inpTarget').step = String(c.step);

    let v = Number($('inpTarget').value);
    if (!Number.isFinite(v)) v = 0;
    v = Math.max(-lim, Math.min(lim, v));
    $('inpTarget').value = String(v);
    $('sldTarget').value = String(v);

    $('rowOpenVq').classList.toggle('hidden', state.driveMode !== 'OPEN');
    $('lblJogSpeed').textContent = `点动量: ±${c.jog} ${c.unit}`;

    const chips = state.highRange ? c.chipsHigh : c.chipsLow;
    const box = $('driveChips');
    box.innerHTML = '';
    chips.forEach((val) => {
      const b = document.createElement('button');
      b.className = 'chip';
      b.textContent = (val > 0 ? '+' : '') + val;
      b.onclick = () => {
        $('inpTarget').value = String(val);
        $('sldTarget').value = String(val);
        applyDriveCommand(false);
      };
      box.appendChild(b);
    });
  }

  function buildDriveBatch(ax, mode, val, forceStart) {
    const cmds = [`MODE ${ax} ${mode}`];
    if (mode === 'SPEED') {
      cmds.push(`RPM ${ax} ${val.toFixed(1)}`);
    } else if (mode === 'TORQUE') {
      cmds.push(`IQ ${ax} ${val.toFixed(3)}`);
    } else if (mode === 'POS') {
      cmds.push(`POS ${ax} ${val.toFixed(1)}`);
    } else if (mode === 'OPEN') {
      const vq = Math.max(0.4, Math.min(5.0, Number($('inpOpenVq').value) || 1.5));
      cmds.push(`OPEN ${ax} ${vq.toFixed(2)} ${val.toFixed(1)}`);
    }
    if (forceStart) {
      cmds.push(`START ${ax}`);
    }
    return cmds.join(';');
  }

  function applyDriveCommand(forceStart, axisOverride) {
    const ax = axisOverride || state.driveAxis;
    const mode = state.driveMode;
    const c = DRIVE_CFG[mode];
    const lim = state.highRange ? c.high : c.low;
    let val = Number($('inpTarget').value);
    if (!Number.isFinite(val)) val = 0;
    val = Math.max(-lim, Math.min(lim, val));
    $('inpTarget').value = String(val);
    $('sldTarget').value = String(val);

    sendCmd(buildDriveBatch(ax, mode, val, forceStart));
    if (forceStart) {
      showToast(`已启动 ${ax === 'ALL' ? '双路' : 'M' + ax}: ${mode} ${val} ${c.unit}`);
    }
  }

  function smartStartAxis(ax) {
    // If the axis currently has a zero speed/torque ref (e.g. right after boot),
    // automatically apply the safe low-speed test-drive target so the motor spins immediately.
    const mode = state.driveMode;
    const c = DRIVE_CFG[mode];
    const lim = state.highRange ? c.high : c.low;
    let val = Number($('inpTarget').value);
    if (!Number.isFinite(val)) val = 0;
    val = Math.max(-lim, Math.min(lim, val));

    let refIsZero = true;
    if (state.telem && state.telem.ax) {
      if (ax === '1') refIsZero = (state.telem.ax[0].rpmr === 0 && state.telem.ax[0].iqr === 0);
      else if (ax === '2') refIsZero = (state.telem.ax[1].rpmr === 0 && state.telem.ax[1].iqr === 0);
      else refIsZero = (state.telem.ax[0].rpmr === 0 && state.telem.ax[1].rpmr === 0);
    }

    if (refIsZero && Math.abs(val) > 0) {
      sendCmd(buildDriveBatch(ax, mode, val, true));
      showToast(`已启动 ${ax === 'ALL' ? '双路' : 'M' + ax}: ${mode} ${val} ${c.unit}`);
    } else if (refIsZero) {
      const defRpm = 30;
      $('inpTarget').value = String(defRpm);
      $('sldTarget').value = String(defRpm);
      sendCmd(buildDriveBatch(ax, 'SPEED', defRpm, true));
      showToast(`已启动 ${ax === 'ALL' ? '双路' : 'M' + ax}: SPEED +${defRpm} RPM`);
    } else {
      sendCmd(`START ${ax}`);
      showToast(`已启动 ${ax === 'ALL' ? '双路' : 'M' + ax}`);
    }
  }

  function startJog(sign, btn) {
    if (state.jogActive) return;
    const ax = state.driveAxis;
    const mode = state.driveMode;
    const c = DRIVE_CFG[mode];
    const val = sign * c.jog;

    state.jogActive = true;
    state.jogAxis = ax;
    btn.classList.add('holding');

    if (mode === 'POS') {
      sendCmd(`MODE ${ax} SPEED;RPM ${ax} ${(sign * 35).toFixed(1)};START ${ax}`);
    } else if (mode === 'OPEN') {
      const vq = Math.max(0.4, Math.min(4.0, Number($('inpOpenVq').value) || 1.5));
      sendCmd(`MODE ${ax} OPEN;OPEN ${ax} ${vq.toFixed(2)} ${val.toFixed(1)};START ${ax}`);
    } else if (mode === 'TORQUE') {
      sendCmd(`MODE ${ax} TORQUE;IQ ${ax} ${val.toFixed(3)};START ${ax}`);
    } else {
      sendCmd(`MODE ${ax} SPEED;RPM ${ax} ${val.toFixed(1)};START ${ax}`);
    }
  }

  function stopJog() {
    if (!state.jogActive) return;
    const ax = state.jogAxis || state.driveAxis;
    state.jogActive = false;
    state.jogAxis = null;
    $('btnJogNeg').classList.remove('holding');
    $('btnJogPos').classList.remove('holding');
    sendCmd(`STOP ${ax}`);
  }

  /* ---------------- Wire All Event Listeners ---------------- */

  function bindSeg(containerId, onPick) {
    const el = $(containerId);
    el.addEventListener('click', (e) => {
      const btn = e.target.closest('.seg');
      if (!btn) return;
      el.querySelectorAll('.seg').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      onPick(btn.dataset.val || btn.dataset.ch);
    });
  }

  function initEvents() {
    // Bottom tab navigation
    document.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        const tab = btn.dataset.tab;
        document.querySelectorAll('.tab-btn').forEach((b) => b.classList.toggle('active', b === btn));
        document.querySelectorAll('.tab-page').forEach((p) => p.classList.toggle('active', p.id === 'page-' + tab));
        if (tab === 'drive') drawScope();
        if (tab === 'tune') sendCmd('PARAMS ALL');
        if (tab === 'cal') { sendCmd('STATUS'); sendCmd('COMP ALL'); }
      });
    });

    // Global buttons with data-cmd
    document.addEventListener('click', (e) => {
      const btn = e.target.closest('[data-cmd]');
      if (!btn) return;
      sendCmd(btn.dataset.cmd);
    });

    $('btnSync').onclick = () => {
      sendCmd('VERSION;BOARD;STATUS;PARAMS ALL;COMP ALL');
      setTimeout(loadInitialStatus, 300);
      showToast('正在同步板卡状态与参数...');
    };
    $('btnEstop').onclick = emergencyStop;
    $('btnFailsafe').onclick = () => {
      const next = !state.failsafeOn;
      updateFailsafeBtn(next);
      fetch('/api/failsafe', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ en: next ? 1 : 0 }),
        cache: 'no-store',
      }).catch(() => {});
      showToast(next ? '断连 2s 自动急停已开启' : '断连自动急停已关闭');
    };

    // Drive tab selectors
    bindSeg('segDriveAxis', (v) => { state.driveAxis = v; });
    bindSeg('segDriveMode', (v) => { state.driveMode = v; refreshDriveUi(); });
    bindSeg('segScopeCh', (ch) => { state.scopeCh = ch; drawScope(); });

    $('chkHighRange').onchange = (e) => {
      state.highRange = e.target.checked;
      refreshDriveUi();
    };
    $('sldTarget').oninput = () => {
      $('inpTarget').value = $('sldTarget').value;
    };
    $('inpTarget').onchange = () => {
      $('sldTarget').value = $('inpTarget').value;
    };
    $('btnStart1').onclick = () => smartStartAxis('1');
    $('btnStart2').onclick = () => smartStartAxis('2');
    $('btnStartAll').onclick = () => smartStartAxis('ALL');
    $('btnDriveApply').onclick = () => applyDriveCommand(true);
    $('btnDriveZero').onclick = () => {
      $('inpTarget').value = '0';
      $('sldTarget').value = '0';
      applyDriveCommand(false);
    };

    // Hold-to-jog touch + mouse handlers (immune to mobile long-press/scroll pointercancel)
    const bindJog = (btn, sign) => {
      btn.addEventListener('contextmenu', (e) => e.preventDefault());
      btn.addEventListener('touchstart', (e) => {
        e.preventDefault();
        startJog(sign, btn);
      }, { passive: false });
      btn.addEventListener('touchend', (e) => {
        e.preventDefault();
        stopJog();
      }, { passive: false });
      btn.addEventListener('touchcancel', () => stopJog());
      btn.addEventListener('mousedown', (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        startJog(sign, btn);
      });
      btn.addEventListener('mouseup', () => stopJog());
      btn.addEventListener('mouseleave', () => stopJog());
    };
    bindJog($('btnJogNeg'), -1);
    bindJog($('btnJogPos'), +1);
    window.addEventListener('mouseup', stopJog);
    window.addEventListener('blur', stopJog);
    document.addEventListener('visibilitychange', () => { if (document.hidden) stopJog(); });

    // Scope tools
    $('btnScopePause').onclick = () => {
      state.scopePaused = !state.scopePaused;
      $('btnScopePause').textContent = state.scopePaused ? '继续' : '暂停';
    };
    $('btnScopeClear').onclick = () => {
      state.scopeBuf = [];
      drawScope();
    };

    // Tuning tab
    bindSeg('segTuneAxis', (v) => {
      state.tuneAxis = v;
      const ax = v === '2' ? 'M2' : 'M1';
      fillTuneForm(state.params[ax]);
    });
    $('btnReadParams').onclick = () => { sendCmd('PARAMS ALL'); showToast('已请求读取参数'); };
    $('btnApplySensor').onclick = () => {
      sendCmd(`SENSOR ${state.tuneAxis} ${$('tSensor').value}`);
      setTimeout(() => sendCmd('PARAMS ALL'), 120);
    };
    $('btnApplyMotor').onclick = () => {
      sendCmd(`MOTOR ${state.tuneAxis} ${$('tPp').value} ${$('tRs').value} ${$('tLs').value} ${$('tFlux').value}`);
    };
    $('btnApplyCur').onclick = () => {
      if ($('tCurMode').value === 'PI') {
        sendCmd(`TUNE ${state.tuneAxis} CURPI ${$('tCurKp').value} ${$('tCurKi').value}`);
      } else {
        sendCmd(`TUNE ${state.tuneAxis} CUR ${$('tCurBw').value}`);
      }
      sendCmd(`TUNE ${state.tuneAxis} FF ${$('tFf').value}`);
    };
    $('btnApplySpd').onclick = () => {
      sendCmd(`TUNE ${state.tuneAxis} SPD ${$('tSpdKp').value} ${$('tSpdKi').value} ${$('tAccel').value}`);
    };
    $('btnApplyPos').onclick = () => {
      sendCmd(`TUNE ${state.tuneAxis} POS ${$('tPosKp').value} ${$('tPosKd').value} ${$('tPosMax').value}`);
    };
    $('btnApplyObs').onclick = () => {
      sendCmd(`TUNE ${state.tuneAxis} OBS ${$('tPllBw').value} ${$('tLpf').value} ${$('tLag').value}`);
    };
    $('btnApplyLim').onclick = () => {
      sendCmd(`LIMIT ${state.tuneAxis} ${$('tIlim').value} ${$('tVlim').value} ${$('tOcp').value} ${$('tCalA').value}`);
    };
    $('btnApplySmo').onclick = () => {
      sendCmd(`SMO ${state.tuneAxis} ${$('tSmoG').value} ${$('tSmoI').value} ${$('tSmoRpm').value} ${$('tSmoPll').value}`);
    };
    $('btnApplyAbz').onclick = () => {
      sendCmd(`ABZ ${state.tuneAxis} ${$('tAbzCpr').value}`);
    };
    $('btnDefaults').onclick = () => {
      if (!confirm(`确认将 ${state.tuneAxis === 'ALL' ? '双路' : 'M' + state.tuneAxis} 参数恢复为固件默认？`)) return;
      sendCmd(`DEFAULTS ${state.tuneAxis}`);
      setTimeout(() => sendCmd('PARAMS ALL'), 150);
    };

    // Calibration & Compensation tab
    $('btnRefreshComp').onclick = () => { sendCmd('STATUS'); sendCmd('COMP ALL'); };
    $('btnApplyCogGain').onclick = () => {
      sendCmd(`COGGAIN 1 ${$('cCogG1').value}`);
      sendCmd(`COGGAIN 2 ${$('cCogG2').value}`);
      setTimeout(() => sendCmd('COMP ALL'), 120);
    };
    $('btnFricM1').onclick = () => {
      sendCmd(`FRIC 1 ${state.comp.M1.fric_en ? 'OFF' : 'ON'}`);
      setTimeout(() => sendCmd('COMP ALL'), 100);
    };
    $('btnFricM2').onclick = () => {
      sendCmd(`FRIC 2 ${state.comp.M2.fric_en ? 'OFF' : 'ON'}`);
      setTimeout(() => sendCmd('COMP ALL'), 100);
    };
    $('btnDtM1').onclick = () => {
      sendCmd(`DT 1 ${state.comp.M1.dt_en ? 'OFF' : 'ON'}`);
      setTimeout(() => sendCmd('COMP ALL'), 100);
    };
    $('btnDtM2').onclick = () => {
      sendCmd(`DT 2 ${state.comp.M2.dt_en ? 'OFF' : 'ON'}`);
      setTimeout(() => sendCmd('COMP ALL'), 100);
    };
    $('btnLoadFlash').onclick = () => {
      sendCmd('LOAD');
      setTimeout(() => { sendCmd('STATUS'); sendCmd('PARAMS ALL'); sendCmd('COMP ALL'); }, 180);
    };
    $('btnEraseFlash').onclick = () => {
      if (!confirm('确认擦除片上 Flash 参数与校准记录？')) return;
      sendCmd('ERASE');
    };

    // CLI Console
    $('btnClearLog').onclick = () => { $('cliLog').innerHTML = ''; };
    $('cliForm').addEventListener('submit', (e) => {
      e.preventDefault();
      const inp = $('cliInput');
      if (inp.value.trim()) {
        sendCmd(inp.value);
        inp.value = '';
      }
    });
  }

  refreshDriveUi();
  initEvents();
  loadInitialStatus();
  connectWs();
})();
