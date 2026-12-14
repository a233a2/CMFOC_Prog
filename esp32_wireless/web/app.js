(() => {
  'use strict';

  const STATES = ['CAL_ADC', 'READY', 'BOOT', 'ENC_CAL', 'RUN', 'FAULT', 'COG_CAL', 'FRIC_CAL', 'DT_CAL', 'STEP_CAP', 'MOTOR_ID'];
  const FAULTS = ['NONE', 'CLOCK', 'ADC_OFF', 'ADC_TO', 'TIMING', 'BUS_RNG', 'BKIN', 'OCP', 'OVT', 'ENC_LOSS', 'ENC_CAL', 'OVERSPD', 'SMO_LCK'];
  const MODES  = ['OFF', 'OPEN', 'TORQUE', 'SPEED', 'POS', 'MIT'];
  const SENSORS = ['AS5600', 'SPI', 'ABZ', 'SMO'];
  const MID_WARN_LABELS = [
    [0x01, '受母线/电压限幅，实际辨识电流低于设定值'],
    [0x02, '电阻线性拟合残差偏大（请确认电机线接触良好）'],
    [0x04, '电感交流信噪比偏低（可适当提高测试电流重测）'],
    [0x08, '极对数小数偏差偏大（请确认空载无卡滞且编码器牢固）'],
    [0x10, '磁链测量反电动势偏低（< 0.6 V）'],
    [0x20, '磁链旋转期编码器转速与电角速度偏差偏大（可能失步）'],
  ];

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
    hardIqLim: 2.0,
    mid: {
      axis: '1',
      staticOnly: false,
      stage: 1,
      running: false,
      sawMotorIdState: false,
      noEncFallback: false,
      sawStep3: false,
      timeoutId: null,
      showPending: false,
      result: null,
      userEditedItest: false,
    },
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
    } else if (line.startsWith('OK MOTORID APPLIED')) {
      showToast('辨识参数已成功应用');
    } else if (line.startsWith('ERR')) {
      showToast(line);
    }
    handleMotorIdAscii(line);
  }

  function handleBoardLine(line) {
    const kv = parseKv(line);
    if (kv.hw) {
      $('lblBoardTag').textContent = kv.hw;
    }
    if (kv.hard_iq) {
      const hiq = parseFloat(kv.hard_iq);
      if (Number.isFinite(hiq) && hiq > 0.3) state.hardIqLim = hiq;
      $('lblHardLim').textContent = `硬件安全上限: Iq ≤ ${kv.hard_iq} · Vdq ≤ ${kv.hard_v || '12.0V'} · OCP ≤ ${kv.hard_ocp || '3500mA'}`;
      refreshMidSetupUi();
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
    if (ax === 'M' + state.mid.axis) {
      refreshMidSetupUi();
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
      updateMidFromTelem(t.ax);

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

  function switchTab(tab) {
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
    document.querySelectorAll('.tab-page').forEach((p) => p.classList.toggle('active', p.id === 'page-' + tab));
    if (tab === 'drive') drawScope();
    if (tab === 'tune') sendCmd('PARAMS ALL');
    if (tab === 'cal') sendCmd('STATUS;PARAMS ALL;COMP ALL');
  }

  /* ---------------- Motor Parameter Auto-ID Wizard (MOTORID) ---------------- */

  function getMidSensorName(axis) {
    const kv = state.params['M' + axis] || {};
    if (kv.sensor) return kv.sensor;
    if (state.telem && state.telem.valid && state.telem.ax) {
      const a = state.telem.ax[axis === '2' ? 1 : 0];
      if (a) {
        const s = SENSORS[(a.f >> 4) & 3] || 'AS5600';
        return s === 'SMO' ? 'SENSORLESS' : s;
      }
    }
    return 'AS5600';
  }

  function getMidMaxItest(axis) {
    const kv = state.params['M' + axis] || {};
    const ocpMa = parseFloat(kv.ocp);
    const ocpLim = Number.isFinite(ocpMa) && ocpMa > 200 ? (ocpMa * 0.001 * 0.75) : 1.12;
    return Math.max(0.30, Math.min(1.80, state.hardIqLim, ocpLim));
  }

  function setMidStage(stage) {
    state.mid.stage = stage;
    $('midPageSetup').classList.toggle('hidden', stage !== 1);
    $('midPageProg').classList.toggle('hidden', stage !== 2);
    $('midPageReview').classList.toggle('hidden', stage !== 3);
    const labels = { 1: '1/3 准备', 2: '2/3 辨识中', 3: '3/3 审查确认' };
    setPill('midStagePill', labels[stage] || '1/3 准备', stage === 2 ? 'warn' : (stage === 3 ? 'ok' : ''));
  }

  function setMidStep(step, st, detail) {
    const row = $('midStep' + step);
    const ic = $('midSt' + step + 'Ic');
    const val = $('midSt' + step + 'Val');
    if (!row || !ic || !val) return;
    row.className = 'mid-step' + (st === 'wait' || st === 'skip' ? '' : ' ' + st);
    const icons = { wait: '○', active: '◉', done: '✓', skip: '—', fail: '✕' };
    const defs = { wait: '等待', active: '测量中...', done: '完成', skip: '已跳过', fail: '失败' };
    ic.textContent = icons[st] || '○';
    val.textContent = detail || defs[st] || '';
  }

  function setMidProgress(pct) {
    const p = Math.max(0, Math.min(100, Math.round(pct)));
    $('midPbarFill').style.width = p + '%';
    $('midPbarPct').textContent = p + '%';
  }

  function syncMidStartBtn() {
    $('btnMidStart').disabled = !(state.mid.staticOnly || $('chkMidSafe').checked);
  }

  function refreshMidSetupUi() {
    const ax = state.mid.axis;
    const sns = getMidSensorName(ax);
    const kv = state.params['M' + ax] || {};
    const curPp = kv.pp || '7';
    const maxI = getMidMaxItest(ax);

    $('midSensorPill').textContent = sns;
    $('midItest').max = maxI.toFixed(2);
    $('midLimHint').textContent = `当前 M${ax} 安全上限 ≤ ${maxI.toFixed(2)} A（受 OCP 与硬件限流约束，全程闭环限流）`;

    if (!state.mid.userEditedItest) {
      const defI = Math.min(sns === 'SENSORLESS' ? 0.80 : 0.40, maxI);
      $('midItest').value = defI.toFixed(2);
    } else {
      const curV = parseFloat($('midItest').value);
      if (Number.isFinite(curV) && curV > maxI) $('midItest').value = maxI.toFixed(2);
    }

    if (sns === 'SENSORLESS') {
      $('midModeNote').textContent =
        `当前 M${ax} 为无感 SMO 模式，将沿用 PP=${curPp}（仅影响 RPM 显示，不影响 FOC/SMO 闭环），` +
        `其余 Rs / Ls / 死区 / 磁链 Flux / SMO 增益与切入转速均全自动辨识。`;
    } else {
      $('midModeNote').textContent =
        `当前 M${ax} 为有感模式（${sns}），全自动路径将自动识别极对数 PP、编码器方向与电零点，无需手动查铭牌。`;
    }
    $('btnMidFull').classList.toggle('active', !state.mid.staticOnly);
    $('btnMidStatic').classList.toggle('active', state.mid.staticOnly);
    syncMidStartBtn();
  }

  function resetMidToSetup() {
    clearTimeout(state.mid.timeoutId);
    state.mid.timeoutId = null;
    state.mid.running = false;
    state.mid.sawMotorIdState = false;
    state.mid.showPending = false;
    $('midFailBox').classList.add('hidden');
    $('btnMidRetry').classList.add('hidden');
    setMidStage(1);
    refreshMidSetupUi();
  }

  function startMotorId() {
    const ax = state.mid.axis;
    const sns = getMidSensorName(ax);
    const maxI = getMidMaxItest(ax);
    let itest = parseFloat($('midItest').value);
    if (!Number.isFinite(itest)) itest = 0.40;
    itest = Math.max(0.20, Math.min(maxI, itest));
    $('midItest').value = itest.toFixed(2);

    state.mid.running = true;
    state.mid.sawMotorIdState = false;
    state.mid.noEncFallback = false;
    state.mid.sawStep3 = false;
    state.mid.showPending = false;
    state.mid.result = null;

    $('midFailBox').classList.add('hidden');
    $('btnMidRetry').classList.add('hidden');
    $('midProgHdr').textContent = state.mid.staticOnly
      ? `正在执行 M${ax} 静止辨识（锁转子测 Rs / Ls）...`
      : `正在执行 M${ax} 全自动辨识，请勿触碰转子...`;
    setMidStage(2);
    setMidProgress(8);

    for (let i = 1; i <= 5; ++i) setMidStep(i, 'wait');
    if (state.mid.staticOnly) {
      setMidStep(3, 'skip', '静止模式跳过');
      setMidStep(4, 'skip', '静止模式跳过');
    } else if (sns === 'SENSORLESS') {
      setMidStep(3, 'skip', '无感模式跳过');
    }
    setMidStep(1, 'active', '斜坡升压锁转子...');

    const modeStr = state.mid.staticOnly ? 'STATIC' : 'FULL';
    sendCmd(`MOTORID ${ax} ${itest.toFixed(2)} ${modeStr}`);

    clearTimeout(state.mid.timeoutId);
    state.mid.timeoutId = setTimeout(() => {
      if (!state.mid.running) return;
      state.mid.running = false;
      sendCmd(`STOP ${ax}`);
      showMidFail('辨识超时（超过 22 秒未收到完成事件），已自动发送 STOP。请检查接线与板卡状态。');
    }, 22000);
  }

  function showMidFail(msg) {
    clearTimeout(state.mid.timeoutId);
    state.mid.timeoutId = null;
    state.mid.running = false;
    $('midFailBox').textContent = msg;
    $('midFailBox').classList.remove('hidden');
    $('btnMidRetry').classList.remove('hidden');
  }

  function abortMotorId() {
    clearTimeout(state.mid.timeoutId);
    state.mid.timeoutId = null;
    state.mid.running = false;
    sendCmd(`STOP ${state.mid.axis}`);
    showMidFail('已发送急停命令，辨识已中止。');
  }

  function updateMidFromTelem(axes) {
    const idx = state.mid.axis === '2' ? 1 : 0;
    const a = axes[idx];
    if (!a) return;
    const stName = STATES[a.st] || '?';
    const elSt = $('midAxState');
    elSt.textContent = stName;
    elSt.className = 'badge' + (a.st === 4 ? ' run' : (a.st === 5 ? ' fault' : (a.st >= 3 ? ' cal' : '')));

    if (state.mid.running) {
      $('midLiveTelem').textContent =
        `Id=${fmtSigned(a.id * 0.001, 3)}A · Iq=${fmtSigned(a.iq * 0.001, 3)}A · ` +
        `Vd=${fmtSigned(a.vd * 0.001, 2)}V · RPM=${fmtSigned(a.rpm * 0.1, 1)}`;
      if (a.st === 10) {
        state.mid.sawMotorIdState = true;
      } else if (state.mid.sawMotorIdState && a.st === 5) {
        showMidFail(`辨识中断：驱动器触发故障 ${FAULTS[a.flt] || a.flt}，请清错并检查限流设置。`);
      } else if (state.mid.sawMotorIdState && a.st === 1 && !state.mid.showPending) {
        state.mid.showPending = true;
        setTimeout(() => {
          if (state.mid.running && state.mid.showPending) {
            sendCmd(`MOTORID SHOW ${state.mid.axis}`);
          }
        }, 350);
      }
    }
  }

  function populateMidReview(r) {
    const ax = state.mid.axis;
    const cur = state.params['M' + ax] || {};
    const sns = getMidSensorName(ax);
    const isStatic = (r.mode || 'FULL') === 'STATIC';
    const ppAuto = r.pp_auto === '1';
    const pp = parseInt(r.pp || '7', 10);
    const ppErr = parseFloat(r.pp_err || '0');
    const rs = parseFloat(r.rs || '0');
    const lsMh = parseFloat(r.ls_mh || '0');
    const fluxMwb = parseFloat(r.flux_mwb || '0');
    const dtNs = parseFloat(r.dt_ns || '0');
    const kv = parseFloat(r.kv || '0');
    const ktMnm = parseFloat(r.kt || '0');
    const encDir = parseInt(r.dir || '1', 10);
    const zeroRad = parseFloat(r.zero || '0');
    const calErr = parseFloat(r.cal_err || '0');
    const recBw = parseFloat(r.rec_bw || '250');
    const recSmoG = parseFloat(r.rec_smo_g || '6.0');
    const recSmoI = parseFloat(r.rec_smo_i || '0.28');
    const recSmoRpm = parseFloat(r.rec_smo_rpm || '280');
    const recSmoPll = parseFloat(r.rec_smo_pll || '22');
    const qual = parseInt(r.qual || '100', 10);
    const warnMask = parseInt(r.warn || '0', 16);

    const qLabel = qual >= 85 ? '优秀' : (qual >= 65 ? '良好 · 建议核对' : '偏低 · 建议重测');
    setPill('midPillQual', `置信度 ${qual}/100 · ${qLabel}`, qual >= 85 ? 'ok' : (qual >= 65 ? 'warn' : 'err'));
    $('midPillKv').textContent = isStatic ? 'KV: (静止未测)' : `KV ≈ ${kv.toFixed(0)} RPM/V`;
    $('midPillKt').textContent = isStatic ? 'Kt: (静止未测)' : `Kt = ${ktMnm.toFixed(2)} mN·m/A`;

    const warns = MID_WARN_LABELS.filter(([bit]) => (warnMask & bit) !== 0).map(([, txt]) => txt);
    const wb = $('midWarnBox');
    if (warns.length > 0) {
      wb.className = 'mid-warn-warn';
      wb.textContent = '⚠ 诊断提示：' + warns.join('；');
    } else {
      wb.className = 'mid-warn-ok';
      wb.textContent = '✓ 全部自检项通过。结果暂存于固件缓存，请核对后点击下方按钮应用或保存。';
    }

    const fmtCur = (k, unit, dec) => (cur[k] !== undefined ? Number(cur[k]).toFixed(dec) + unit : '--');
    const rows = [
      ['极对数 PP', ppAuto ? `自动识别 (偏差 ${ppErr.toFixed(3)})` : '沿用当前设定 (静止/无感)', cur.pp || '--', String(pp)],
      ['相电阻 Rs', '3点锁转子 OLS（已剔除死区压降）', fmtCur('rs', ' Ω', 4), `${rs.toFixed(4)} Ω`],
      ['相电感 Ls', '直流偏置高频方波正交解调', fmtCur('ls_mh', ' mH', 4), `${lsMh.toFixed(4)} mH`],
      ['永磁磁链 Flux', isStatic ? '静止模式沿用原值' : `反电动势矢量法 (KV≈${kv.toFixed(0)})`, fmtCur('flux_mwb', ' mWb', 4), isStatic ? '(静止未测)' : `${fluxMwb.toFixed(4)} mWb`],
      ['有效死区 dt', rs < 0.8 ? '低阻电机仅记录数值（防过零抖动）' : '自动开启逆变器死区前馈补偿', '--', `${dtNs.toFixed(1)} ns`],
    ];
    if (ppAuto) {
      rows.push(['编码器对齐', `正反抵消摩擦标准差 ${calErr.toFixed(2)}°`, '--', `dir=${encDir >= 0 ? '+' : ''}${encDir}, ${zeroRad.toFixed(3)}rad`]);
    }
    rows.push(['推荐电流环 IMC', '自动同步 Kp=ωc·Ls, Ki=ωc·Rs', fmtCur('curbw', ' Hz', 0), `${recBw.toFixed(0)} Hz`]);
    if (!isStatic) {
      const oldSmo = cur.smo_g ? `${Number(cur.smo_g).toFixed(1)}V/${Number(cur.smo_rpm || 0).toFixed(0)}rpm` : '--';
      rows.push(['推荐无感 SMO', `PLL 带宽 ${recSmoPll.toFixed(0)} Hz（按磁链适配）`, oldSmo, `${recSmoG.toFixed(1)}V / ${recSmoI.toFixed(2)}A / ${recSmoRpm.toFixed(0)}rpm`]);
    }

    const tb = $('midTblBody');
    tb.innerHTML = '';
    rows.forEach(([name, note, oldV, newV]) => {
      const tr = document.createElement('tr');
      const td1 = document.createElement('td');
      const b = document.createElement('b');
      b.textContent = name;
      const sub = document.createElement('span');
      sub.className = 'td-sub';
      sub.textContent = note;
      td1.appendChild(b);
      td1.appendChild(sub);
      const td2 = document.createElement('td');
      td2.className = 'td-old';
      td2.textContent = oldV;
      const td3 = document.createElement('td');
      td3.className = 'td-new';
      td3.textContent = newV;
      tr.appendChild(td1);
      tr.appendChild(td2);
      tr.appendChild(td3);
      tb.appendChild(tr);
    });

    $('chkMidModel').checked = true;
    $('chkMidDt').checked = true;
    $('chkMidTune').checked = true;
    $('chkMidAlign').disabled = !ppAuto;
    $('chkMidAlign').checked = ppAuto;
    $('rowMidAlign').classList.toggle('disabled', !ppAuto);

    const offerSmo = !isStatic && !ppAuto && sns !== 'SENSORLESS';
    $('rowMidSwSmo').classList.toggle('hidden', !offerSmo);
    $('chkMidSwSmo').checked = offerSmo && state.mid.noEncFallback;
  }

  function handleMotorIdAscii(line) {
    const axTag = 'M' + state.mid.axis;
    if (line.startsWith('ERR ')) {
      if (state.mid.running) {
        showMidFail('固件拒绝或中断辨识：' + line);
      } else if (state.mid.showPending && line.includes('NO_MOTORID_RESULT')) {
        state.mid.showPending = false;
        showToast(`M${state.mid.axis} 暂无暂存的辨识结果`);
      }
      return;
    }

    if (state.mid.running && line.startsWith(`OK MOTORID STARTED ${axTag} `)) {
      if (line.includes('sens=NO_ENC')) {
        state.mid.noEncFallback = true;
        setMidStep(3, 'skip', '未检测到编码器，已跳过');
      }
      return;
    }

    if (!line.startsWith('EVENT ID_')) return;
    const parts = line.trim().split(/\s+/);
    if (parts.length < 3) return;
    const kind = parts[1];
    const evAx = parts[2];
    if (evAx !== axTag) {
      if (kind === 'ID_DONE' && state.mid.showPending) {
        // User requested SHOW on another axis? ignore mismatched axis
      }
      return;
    }
    const kv = parseKv(line);

    if (kind === 'ID_STEP' && state.mid.running) {
      const step = parseInt(kv.step || '0', 10);
      const rs = parseFloat(kv.rs || '0');
      const lsMh = parseFloat(kv.ls_mh || '0');
      const pp = parseInt(kv.pp || '0', 10);
      if (step === 1) {
        setMidStep(1, 'active', '3点 OLS 测 Rs + 死区...');
        setMidProgress(15);
      } else if (step === 2) {
        setMidStep(1, 'done', `Rs = ${rs.toFixed(4)} Ω`);
        setMidStep(2, 'active', '高频方波注入测 Ls...');
        setMidProgress(35);
      } else if (step === 3) {
        state.mid.sawStep3 = true;
        setMidStep(2, 'done', `Ls = ${lsMh.toFixed(4)} mH`);
        setMidStep(3, 'active', '双向电角扫频测 PP/零点...');
        setMidProgress(55);
      } else if (step === 4) {
        setMidStep(2, 'done', `Ls = ${lsMh.toFixed(4)} mH`);
        if (state.mid.sawStep3) {
          setMidStep(3, 'done', `PP = ${pp}`);
        } else if (!state.mid.staticOnly) {
          setMidStep(3, 'skip', getMidSensorName(state.mid.axis) === 'SENSORLESS' ? '无感模式跳过' : '未检测到编码器');
        }
        setMidStep(4, 'active', '自适应 I/f 旋转测磁链...');
        setMidProgress(78);
      } else if (step === 5) {
        setMidStep(5, 'active', '整理推荐整定参数...');
        setMidProgress(95);
      }
    } else if (kind === 'ID_FAIL' && state.mid.running) {
      const step = parseInt(kv.step || '1', 10);
      const msg = kv.msg || 'FAIL';
      const code = kv.code || '?';
      setMidStep(step, 'fail', `${msg} (#${code})`);
      showMidFail(`第 ${step} 步辨识失败：${msg}（错误码 ${code}）。请确认电机接线、空载状态或调整测试电流后重试。`);
    } else if (kind === 'ID_DONE' && (state.mid.running || state.mid.showPending)) {
      clearTimeout(state.mid.timeoutId);
      state.mid.timeoutId = null;
      state.mid.running = false;
      state.mid.showPending = false;
      state.mid.result = kv;
      setMidProgress(100);
      populateMidReview(kv);
      setMidStage(3);
      showToast(`M${state.mid.axis} 辨识完成，请审查并确认应用`);
    }
  }

  function applyMidResult(saveFlash) {
    const ax = state.mid.axis;
    let mask = 0;
    if ($('chkMidModel').checked) mask |= 0x01;
    if ($('chkMidDt').checked) mask |= 0x02;
    if (!$('chkMidAlign').disabled && $('chkMidAlign').checked) mask |= 0x04;
    if ($('chkMidTune').checked) mask |= 0x08;

    const cmds = [];
    if (!$('rowMidSwSmo').classList.contains('hidden') && $('chkMidSwSmo').checked) {
      cmds.push(`SENSOR ${ax} SENSORLESS`);
    }
    if (mask !== 0) {
      const hex = '0x' + mask.toString(16).toUpperCase().padStart(2, '0');
      cmds.push(`MOTORID APPLY ${ax} ${hex}`);
    }
    if (cmds.length === 0) {
      showToast('未勾选任何应用项');
      return;
    }
    sendCmd(cmds.join(';'));
    if (saveFlash) {
      setTimeout(() => sendCmd('SAVE'), 80);
      setTimeout(() => sendCmd('PARAMS ALL;COMP ALL;STATUS'), 320);
      showToast(`已应用 M${ax} 辨识参数并保存至 Flash`);
    } else {
      setTimeout(() => sendCmd('PARAMS ALL;COMP ALL;STATUS'), 120);
      showToast(`已应用 M${ax} 辨识参数到 RAM（未写入 Flash）`);
    }
    resetMidToSetup();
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
      btn.addEventListener('click', () => switchTab(btn.dataset.tab));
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
    $('btnOpenMidFromTune').onclick = () => {
      const targetAx = state.tuneAxis === '2' ? '2' : '1';
      if (!state.mid.running) {
        state.mid.axis = targetAx;
        state.mid.userEditedItest = false;
        $('segMidAxis').querySelectorAll('.seg').forEach((b) => b.classList.toggle('active', b.dataset.val === targetAx));
        if (state.mid.stage === 3) setMidStage(1);
        refreshMidSetupUi();
      }
      switchTab('cal');
      window.scrollTo({ top: 0, behavior: 'smooth' });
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

    // Motor Auto-ID Wizard
    $('segMidAxis').addEventListener('click', (e) => {
      const btn = e.target.closest('.seg');
      if (!btn) return;
      if (state.mid.running) {
        showToast('辨识进行中，请先中止再切换轴');
        return;
      }
      $('segMidAxis').querySelectorAll('.seg').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.mid.axis = btn.dataset.val;
      state.mid.userEditedItest = false;
      if (state.mid.stage === 3) setMidStage(1);
      refreshMidSetupUi();
    });
    $('btnMidFull').onclick = () => { state.mid.staticOnly = false; refreshMidSetupUi(); };
    $('btnMidStatic').onclick = () => { state.mid.staticOnly = true; refreshMidSetupUi(); };
    const setMidPreset = (val) => {
      const maxI = getMidMaxItest(state.mid.axis);
      state.mid.userEditedItest = true;
      $('midItest').value = Math.min(val, maxI).toFixed(2);
    };
    $('midPre04').onclick = () => setMidPreset(0.40);
    $('midPre08').onclick = () => setMidPreset(0.80);
    $('midPre12').onclick = () => setMidPreset(1.20);
    $('midItest').oninput = () => { state.mid.userEditedItest = true; };
    $('chkMidSafe').onchange = syncMidStartBtn;
    $('btnMidStart').onclick = startMotorId;
    $('btnMidShow').onclick = () => {
      state.mid.showPending = true;
      sendCmd(`MOTORID SHOW ${state.mid.axis}`);
    };
    $('btnMidRetry').onclick = resetMidToSetup;
    $('btnMidAbort').onclick = abortMotorId;
    $('btnMidRedo').onclick = resetMidToSetup;
    $('btnMidApplyRam').onclick = () => applyMidResult(false);
    $('btnMidApplySave').onclick = () => applyMidResult(true);

    // Calibration & Compensation tab
    $('btnRefreshComp').onclick = () => { sendCmd('STATUS;PARAMS ALL;COMP ALL'); };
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
  refreshMidSetupUi();
  initEvents();
  loadInitialStatus();
  connectWs();
})();
