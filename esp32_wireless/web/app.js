(() => {
  'use strict';

  const STATES = ['CAL_ADC', 'READY', 'BOOT', 'ENC_CAL', 'RUN', 'FAULT', 'COG_CAL', 'FRIC_CAL', 'DT_CAL', 'STEP_CAP', 'MOTOR_ID'];
  const FAULTS = ['NONE', 'CLOCK', 'ADC_OFF', 'ADC_TO', 'TIMING', 'BUS_RNG', 'BKIN', 'OCP', 'OVT', 'ENC_LOSS', 'ENC_CAL', 'OVERSPD', 'SMO_LCK', 'OVERPOWER'];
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
    SPEED:  { title: '目标转速 (RPM)',   unit: 'RPM', low: 300,  high: 3000, hpHigh: 6000, absMax: 60000,  step: 10,   jogStep: 20,   jogMin: 5,    jogDef: 40,   chipsLow: [-150, -60, 0, 60, 150],       chipsHigh: [-1500, -600, 0, 600, 1500],  jogChipsLow: [30, 60, 150, 300],        jogChipsHigh: [150, 500, 1000, 2000] },
    TORQUE: { title: '目标力矩 Iq (A)', unit: 'A',   low: 0.30, high: 1.50, hpHigh: 7.00, absMax: 7.00,   step: 0.01, jogStep: 0.05, jogMin: 0.02, jogDef: 0.12, chipsLow: [-0.20, -0.10, 0, 0.10, 0.20], chipsHigh: [-1.00, -0.50, 0, 0.50, 1.00], jogChipsLow: [0.08, 0.15, 0.25, 0.40], jogChipsHigh: [0.30, 0.80, 1.50, 3.00] },
    POS:    { title: '目标角度 (°)',     unit: '°',   low: 360,  high: 3600, hpHigh: 7200, absMax: 360000, step: 5,    jogStep: 15,   jogMin: 5,    jogDef: 45,   chipsLow: [-180, -90, 0, 90, 180],     chipsHigh: [-720, -360, 0, 360, 720],    jogChipsLow: [15, 45, 90, 180],         jogChipsHigh: [90, 180, 360, 720] },
    OPEN:   { title: '开环转速 (RPM)',   unit: 'RPM', low: 120,  high: 300,  hpHigh: 300,  absMax: 300,    step: 5,    jogStep: 10,   jogMin: 5,    jogDef: 30,   chipsLow: [-60, -30, 0, 30, 60],       chipsHigh: [-200, -100, 0, 100, 200],    jogChipsLow: [15, 30, 60, 120],         jogChipsHigh: [60, 120, 200, 300] },
  };

  function loadSavedJogVals() {
    const def = { SPEED: 40, TORQUE: 0.12, POS: 45, OPEN: 30 };
    try {
      const raw = localStorage.getItem('cmfoc_jog_v1');
      if (raw) {
        const obj = JSON.parse(raw);
        Object.keys(def).forEach((k) => {
          const v = Number(obj[k]);
          if (Number.isFinite(v) && v > 0) def[k] = v;
        });
      }
    } catch (_) {}
    return def;
  }

  function saveJogVals(vals) {
    try { localStorage.setItem('cmfoc_jog_v1', JSON.stringify(vals)); } catch (_) {}
  }

  const $ = (id) => document.getElementById(id);

  const state = {
    ws: null,
    wsReady: false,
    reconnectTimer: null,
    failsafeOn: true,
    hwRev: 'CMFOC3.1',
    hpMode: false,
    thermalDerate: false,
    hardIqLim: 2.0,
    hardVLim: 12.0,
    hardOcpMa: 3500,
    hardCalA: 0.80,
    vbusMaxV: 28.0,
    tDerateC: 85.0,
    tTripC: 85.0,
    pAxisW: 45.0,
    pTotalW: 75.0,
    driveAxis: '1',
    driveMode: 'SPEED',
    highRange: false,
    jogVals: loadSavedJogVals(),
    tuneAxis: '1',
    params: { M1: {}, M2: {} },
    comp: {
      M1: { cog_valid: 0, cog_gain: 1.0, cog_saved: 1.0, fric_en: 0, dt_en: 0 },
      M2: { cog_valid: 0, cog_gain: 1.0, cog_saved: 1.0, fric_en: 0, dt_en: 0 },
    },
    sensorMode: { M1: 'UNKNOWN', M2: 'UNKNOWN' },
    telem: null,
    scopeCh: 'rpm',
    scopePaused: false,
    scopeBuf: [],
    maxScopePts: 150,
    jogActive: false,
    jogAxis: null,
    savePending: false,
    saveTimer: null,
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
    if (h.pwmcfg) handlePwmCfgLine(h.pwmcfg);
    if (h.hpmode) handleHpModeLine(h.hpmode);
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
    } else if (line.startsWith('PWMCFG ') || line.startsWith('OK PWMCFG ')) {
      handlePwmCfgLine(line);
    } else if (line.startsWith('HPMODE ') || line.startsWith('OK HPMODE ')) {
      handleHpModeLine(line);
    } else if (line.startsWith('PARAMS ')) {
      handleParamsLine(line);
    } else if (line.startsWith('COMP ')) {
      handleCompLine(line);
    } else if (line.startsWith('M1 ') || line.startsWith('M2 ')) {
      handleStatusEncLine(line);
    } else if (line.startsWith('OK SAVE')) {
      clearTimeout(state.saveTimer);
      state.savePending = false;
      showToast('✓ 参数与配置已成功写入 Flash');
    } else if (line.startsWith('OK MOTORID APPLIED')) {
      showToast('辨识参数已成功应用');
    } else if (line.startsWith('OK MAXRPM')) {
      showToast('最大转速限幅已更新');
    } else if (line.startsWith('ERR')) {
      if (state.savePending) {
        clearTimeout(state.saveTimer);
        state.savePending = false;
      }
      showToast(line);
    }
    handleMotorIdAscii(line);
  }

  function refreshHpVisual() {
    const on = state.hpMode;
    const hudBtn = $('btnHpHud');
    hudBtn.textContent = on ? '🔥 高功率' : '⚡ 标准';
    hudBtn.classList.toggle('on', on);

    const tuneBtn = $('btnHpTune');
    tuneBtn.textContent = on ? '🔥 关闭高功率(回标准)' : '⚡ 解锁高功率模式';
    tuneBtn.className = 'btn btn-sm ' + (on ? 'btn-hp-confirm' : '');

    const tag = on ? '🔥 高功率' : '标准安全';
    const derateTxt = on ? `${state.tDerateC.toFixed(0)}°C软降额 / ` : '';
    const bar = $('lblHardLim');
    bar.classList.toggle('hp', on);
    bar.textContent =
      `当前包络 [${tag}]: Iq≤${state.hardIqLim.toFixed(2)}A · Vdq≤${state.hardVLim.toFixed(1)}V · ` +
      `OCP≤${state.hardOcpMa}mA · 功率≤${state.pAxisW.toFixed(0)}W/轴(净${state.pTotalW.toFixed(0)}W) · ` +
      `Vbus≤${state.vbusMaxV.toFixed(1)}V · ${derateTxt}${state.tTripC.toFixed(0)}°C停机`;

    $('tIlim').max = state.hardIqLim.toFixed(2);
    $('tVlim').max = state.hardVLim.toFixed(1);
    $('tOcp').max = String(state.hardOcpMa);
    $('tCalA').max = state.hardCalA.toFixed(2);
    refreshDriveUi();
    refreshMidSetupUi();
  }

  function applyEnvelopeKv(kv) {
    let changed = false;
    const num = (s) => parseFloat(String(s || '').replace(/[A-Za-z°]+$/g, ''));
    if (kv.en !== undefined) { state.hpMode = kv.en === '1'; changed = true; }
    else if (kv.hp !== undefined) { state.hpMode = kv.hp === '1'; changed = true; }
    if (kv.hard_iq) { const v = num(kv.hard_iq); if (Number.isFinite(v) && v > 0.3) { state.hardIqLim = v; changed = true; } }
    if (kv.hard_v)  { const v = num(kv.hard_v);  if (Number.isFinite(v) && v > 2)   { state.hardVLim = v; changed = true; } }
    if (kv.hard_ocp){ const v = parseInt(kv.hard_ocp, 10); if (Number.isFinite(v) && v >= 300) { state.hardOcpMa = v; changed = true; } }
    if (kv.hard_cal){ const v = num(kv.hard_cal); if (Number.isFinite(v) && v > 0.2) { state.hardCalA = v; changed = true; } }
    if (kv.vbus_max){ const v = num(kv.vbus_max); if (Number.isFinite(v) && v > 10)  { state.vbusMaxV = v; changed = true; } }
    if (kv.t_derate){ const v = num(kv.t_derate); if (Number.isFinite(v)) { state.tDerateC = v; changed = true; } }
    if (kv.t_trip)  { const v = num(kv.t_trip);   if (Number.isFinite(v)) { state.tTripC = v; changed = true; } }
    if (kv.p_axis)  { const v = num(kv.p_axis);   if (Number.isFinite(v)) { state.pAxisW = v; changed = true; } }
    if (kv.p_total) { const v = num(kv.p_total);  if (Number.isFinite(v)) { state.pTotalW = v; changed = true; } }
    if (changed) refreshHpVisual();
  }

  function handleBoardLine(line) {
    const kv = parseKv(line);
    if (kv.hw) {
      state.hwRev = kv.hw;
      $('lblBoardTag').textContent = kv.hw;
    }
    if (kv.pwm_hz && kv.dt_ns && $('lblPwmInfo').textContent.indexOf('TOP=') < 0) {
      $('tPwmHz').value = kv.pwm_hz;
      $('tHwDt').value = kv.dt_ns;
      $('lblPwmInfo').textContent = `当前硬件: ${kv.pwm_hz} Hz · 硬件死区 ${kv.dt_ns} ns`;
    }
    applyEnvelopeKv(kv);
  }

  function handleHpModeLine(line) {
    const kv = parseKv(line);
    applyEnvelopeKv(kv);
    if (line.startsWith('OK HPMODE ')) {
      showToast(state.hpMode ? '🔥 高功率模式已解锁（冷启动自动恢复标准）' : '已切换回标准安全模式');
    }
  }

  function handlePwmCfgLine(line) {
    const kv = parseKv(line);
    if (kv.min_hz && kv.max_hz) {
      $('tPwmHz').min = kv.min_hz;
      $('tPwmHz').max = kv.max_hz;
    }
    if (kv.min_dt && kv.max_dt) {
      $('tHwDt').min = kv.min_dt;
      $('tHwDt').max = kv.max_dt;
    }
    const hz = kv.pwm_hz || $('tPwmHz').value;
    const dt = kv.dt_ns || $('tHwDt').value;
    const dtAct = kv.dt_act_ns || dt;
    const top = kv.top || '--';
    const adc = kv.adc_mhz || '--';
    $('tPwmHz').value = hz;
    $('tHwDt').value = dt;
    const dtTxt = dtAct === dt ? `${dtAct} ns` : `${dt}→${dtAct} ns`;
    $('lblPwmInfo').textContent = `当前硬件: ${hz} Hz (TOP=${top}) · 死区 ${dtTxt} · ADC ${adc} MHz`;
    if (line.startsWith('OK PWMCFG ')) {
      showToast(`PWM 已更新: ${hz} Hz / ${dtTxt}（点保存写入 Flash）`);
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
    if (state.params[ax].sensor) {
      state.sensorMode[ax] = state.params[ax].sensor;
      refreshCompSwitchboard();
    }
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
    setVal('tMaxRpm', 'maxrpm');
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
    const prevSaved = state.comp[ax] ? state.comp[ax].cog_saved : 1.0;
    state.comp[ax] = {
      cog_valid: cogV ? 1 : 0,
      cog_gain: cogG,
      cog_saved: cogG > 0.05 ? cogG : prevSaved,
      fric_en: fEn ? 1 : 0,
      dt_en: dEn ? 1 : 0,
    };

    $(ax === 'M1' ? 'calM1Fd' : 'calM2Fd').textContent =
      `${ax}: 摩擦=${fEn ? 'ON' : 'OFF'}(Ic=${kv.ic_ma || 0}mA, Bv=${kv.bv_ua || 0}µA/rpm) | ` +
      `死区=${dEn ? 'ON' : 'OFF'}(${kv.dt_ns || 0}ns, Rs=${kv.dt_rs || 0}Ω)`;

    $(ax === 'M1' ? 'btnFricM1' : 'btnFricM2').textContent = `${ax} 摩擦: ${fEn ? 'ON' : 'OFF'}`;
    $(ax === 'M1' ? 'btnDtM1' : 'btnDtM2').textContent = `${ax} 死区: ${dEn ? 'ON' : 'OFF'}`;
    refreshCompSwitchboard();
  }

  function refreshCompSwitchboard() {
    const modeLabels = {
      AS5600: 'AS5600 有感',
      SPI: 'SPI 有感',
      ABZ: 'ABZ 有感',
      SENSORLESS: '无感 SMO',
      UNKNOWN: '待识别',
    };
    ['M1', 'M2'].forEach((ax) => {
      const m = state.sensorMode[ax] || 'UNKNOWN';
      const isSmo = m === 'SENSORLESS';
      const c = state.comp[ax] || { cog_valid: 0, cog_gain: 1.0, fric_en: 0, dt_en: 0 };
      $(`sw${ax}Lbl`).textContent = `${ax} · ${modeLabels[m] || m}`;

      const bCog = $(`sw${ax}Cog`);
      const cogOn = c.cog_valid && c.cog_gain > 0.001 && !isSmo;
      if (isSmo) {
        bCog.disabled = true;
        bCog.textContent = '抗齿槽: 无感不适用';
        bCog.className = 'btn-sw na';
      } else if (!c.cog_valid) {
        bCog.disabled = true;
        bCog.textContent = '抗齿槽: 未标定';
        bCog.className = 'btn-sw na';
      } else {
        bCog.disabled = false;
        bCog.textContent = cogOn ? `抗齿槽: 开 (${c.cog_gain.toFixed(2)})` : '抗齿槽: 关';
        bCog.className = 'btn-sw' + (cogOn ? ' on' : '');
      }

      const bFric = $(`sw${ax}Fric`);
      if (isSmo) {
        bFric.disabled = true;
        bFric.textContent = '摩擦: 无感不适用';
        bFric.className = 'btn-sw na';
      } else {
        bFric.disabled = false;
        bFric.textContent = c.fric_en ? '摩擦: 开' : '摩擦: 关';
        bFric.className = 'btn-sw' + (c.fric_en ? ' on' : '');
      }

      const bDt = $(`sw${ax}Dt`);
      bDt.disabled = false;
      bDt.textContent = c.dt_en ? '死区: 开' : '死区: 关';
      bDt.className = 'btn-sw' + (c.dt_en ? ' on' : '');
    });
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
    const vd = a.vd * 0.001;
    const id = a.id * 0.001;
    const pW = 1.5 * (vd * id + vq * iq);
    const duty = Math.round(a.du * 0.1);
    const isr = a.isr * 0.1;

    $(p + 'Rpm').textContent = fmtSigned(rpm, 1);
    $(p + 'RpmR').textContent = rpmr.toFixed(1);
    $(p + 'Iq').textContent = `${fmtSigned(iq, 3)} / ${iqr.toFixed(2)} A`;
    $(p + 'Pos').textContent = `${pos.toFixed(1)}°`;
    $(p + 'Vq').textContent = `${vq.toFixed(2)}V · ${duty}% · ${pW.toFixed(1)}W`;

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

    const bf = t.bf || 0;
    const hpLive = (bf & 0x20) !== 0;
    const derateLive = (bf & 0x40) !== 0;
    if (hpLive !== state.hpMode) {
      state.hpMode = hpLive;
      refreshHpVisual();
      sendCmd('HPMODE');
    }
    if (derateLive !== state.thermalDerate) {
      state.thermalDerate = derateLive;
      $('bannerDerate').classList.toggle('hidden', !derateLive);
    }

    if (t.ax && t.ax.length === 2) {
      const a0 = t.ax[0], a1 = t.ax[1];
      const p1 = 1.5e-6 * (a0.vd * a0.id + a0.vq * a0.iq);
      const p2 = 1.5e-6 * (a1.vd * a1.id + a1.vq * a1.iq);
      const pNet = p1 + p2;
      const elPwr = $('valPwr');
      elPwr.textContent = `${pNet.toFixed(1)} W`;
      elPwr.classList.toggle('hp-hot', Math.abs(pNet) > 40);

      const s1 = SENSORS[(a0.f >> 4) & 3];
      const s2 = SENSORS[(a1.f >> 4) & 3];
      const m1 = s1 === 'SMO' ? 'SENSORLESS' : (s1 || 'UNKNOWN');
      const m2 = s2 === 'SMO' ? 'SENSORLESS' : (s2 || 'UNKNOWN');
      if (m1 !== state.sensorMode.M1 || m2 !== state.sensorMode.M2) {
        state.sensorMode.M1 = m1;
        state.sensorMode.M2 = m2;
        refreshCompSwitchboard();
      }

      renderAxis(0, a0);
      renderAxis(1, a1);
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

  /* ---------------- Low-Speed Test Drive & Adjustable Jog ---------------- */

  function getDriveLimit(mode) {
    const c = DRIVE_CFG[mode];
    if (!state.highRange) return c.low;
    if (state.hpMode) {
      if (mode === 'TORQUE') return Math.min(c.hpHigh, state.hardIqLim);
      return c.hpHigh;
    }
    if (mode === 'TORQUE') return Math.min(c.high, state.hardIqLim);
    return c.high;
  }

  function getDriveAbsMax(mode) {
    const c = DRIVE_CFG[mode];
    if (mode === 'TORQUE') return state.hardIqLim;
    return c.absMax;
  }

  function fmtJogNum(mode, val) {
    return mode === 'TORQUE' ? val.toFixed(2) : String(Math.round(val));
  }

  function setJogVal(val, persist) {
    const mode = state.driveMode;
    const c = DRIVE_CFG[mode];
    const maxLim = getDriveAbsMax(mode);
    let v = Number(val);
    if (!Number.isFinite(v) || v <= 0) v = c.jogDef;
    v = Math.max(c.jogMin, Math.min(maxLim, v));
    if (mode === 'TORQUE') v = Math.round(v * 100) / 100;
    else v = Math.round(v);
    state.jogVals[mode] = v;
    if (persist) saveJogVals(state.jogVals);

    const s = fmtJogNum(mode, v);
    $('inpJogVal').value = s;
    $('inpJogVal').min = String(c.jogMin);
    $('inpJogVal').max = String(maxLim);
    $('inpJogVal').step = String(c.jogStep);
    $('lblJogUnit').textContent = c.unit;
    $('lblJogSpeed').textContent = `点动量: ±${s} ${c.unit}`;
    $('btnJogNeg').textContent = `◀ 反转 -${s} ${c.unit}`;
    $('btnJogPos').textContent = `正转 +${s} ${c.unit} ▶`;
  }

  function refreshDriveUi() {
    const mode = state.driveMode;
    const c = DRIVE_CFG[mode];
    const lim = getDriveLimit(mode);
    const absLim = getDriveAbsMax(mode);
    $('lblTargetTitle').textContent = c.title;
    $('lblTargetUnit').textContent = c.unit;
    $('sldTarget').min = String(-lim);
    $('sldTarget').max = String(lim);
    $('sldTarget').step = String(c.step);
    $('inpTarget').step = String(c.step);
    $('inpTarget').min = String(-absLim);
    $('inpTarget').max = String(absLim);

    let v = Number($('inpTarget').value);
    if (!Number.isFinite(v)) v = 0;
    v = Math.max(-absLim, Math.min(absLim, v));
    $('inpTarget').value = String(v);
    $('sldTarget').value = String(Math.max(-lim, Math.min(lim, v)));

    $('rowOpenVq').classList.toggle('hidden', mode !== 'OPEN');
    setJogVal(state.jogVals[mode] || c.jogDef, false);

    // Adjustable jog preset chips
    const jChips = state.highRange ? c.jogChipsHigh : c.jogChipsLow;
    const jBox = $('jogPresets');
    jBox.innerHTML = '';
    jChips.forEach((jv) => {
      if (jv > absLim + 1e-6) return;
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'chip';
      b.textContent = fmtJogNum(mode, jv);
      b.onclick = () => setJogVal(jv, true);
      jBox.appendChild(b);
    });

    const chips = state.highRange ? c.chipsHigh : c.chipsLow;
    const box = $('driveChips');
    box.innerHTML = '';
    chips.forEach((val) => {
      if (Math.abs(val) > absLim + 1e-6) return;
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'chip';
      b.textContent = (val > 0 ? '+' : '') + val;
      b.onclick = () => {
        $('inpTarget').value = String(val);
        $('sldTarget').value = String(Math.max(-lim, Math.min(lim, val)));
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
      const vq = Math.max(0.4, Math.min(6.0, Number($('inpOpenVq').value) || 1.5));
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
    const lim = getDriveLimit(mode);
    const absLim = getDriveAbsMax(mode);
    let val = Number($('inpTarget').value);
    if (!Number.isFinite(val)) val = 0;
    val = Math.max(-absLim, Math.min(absLim, val));
    $('inpTarget').value = String(val);
    $('sldTarget').value = String(Math.max(-lim, Math.min(lim, val)));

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
    const absLim = getDriveAbsMax(mode);
    let val = Number($('inpTarget').value);
    if (!Number.isFinite(val)) val = 0;
    val = Math.max(-absLim, Math.min(absLim, val));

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
    const jogMag = state.jogVals[mode] || c.jogDef;
    const val = sign * jogMag;

    state.jogActive = true;
    state.jogAxis = ax;
    btn.classList.add('holding');

    if (mode === 'POS') {
      const tAx = state.telem && state.telem.valid && state.telem.ax ? state.telem.ax : null;
      if (ax === 'ALL') {
        const p1 = (tAx ? tAx[0].pos * 0.01 : 0) + val;
        const p2 = (tAx ? tAx[1].pos * 0.01 : 0) + val;
        sendCmd(`MODE ALL POS;POS 1 ${p1.toFixed(1)};POS 2 ${p2.toFixed(1)};START ALL`);
      } else {
        const idx = ax === '2' ? 1 : 0;
        const p = (tAx ? tAx[idx].pos * 0.01 : 0) + val;
        sendCmd(`MODE ${ax} POS;POS ${ax} ${p.toFixed(1)};START ${ax}`);
      }
    } else if (mode === 'OPEN') {
      const vq = Math.max(0.4, Math.min(6.0, Number($('inpOpenVq').value) || 1.5));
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

  function triggerVerifiedSave() {
    state.savePending = true;
    clearTimeout(state.saveTimer);
    state.saveTimer = setTimeout(() => {
      if (state.savePending) {
        state.savePending = false;
        showToast('⚠ Flash 保存超时，请检查串口状态或停机后重试');
      }
    }, 3000);
    sendCmd('SAVE');
  }

  function onToggleHpMode() {
    if (state.hpMode) {
      if (!confirm('确认关闭高功率模式并恢复标准安全限幅？\n（需双轴处于停机状态）')) return;
      sendCmd('HPMODE 0');
      setTimeout(() => sendCmd('BOARD;HPMODE;PARAMS ALL'), 120);
      return;
    }
    $('hpModalTitle').textContent = `🔥 即将解锁【高功率模式 (HPMODE 1)】 · ${state.hwRev}`;
    $('chkHp1').checked = false;
    $('chkHp2').checked = false;
    $('chkHp3').checked = false;
    $('chkHpPreset').checked = true;
    $('btnHpConfirm').disabled = true;
    $('hpModal').classList.remove('hidden');
  }

  function syncHpConfirmBtn() {
    $('btnHpConfirm').disabled = !($('chkHp1').checked && $('chkHp2').checked && $('chkHp3').checked);
  }

  function confirmHpUnlock() {
    const applyPreset = $('chkHpPreset').checked;
    $('hpModal').classList.add('hidden');
    sendCmd('HPMODE 1');
    if (applyPreset) {
      setTimeout(() => sendCmd('LIMIT ALL 6.00 12.5 7500'), 100);
    }
    setTimeout(() => sendCmd('BOARD;HPMODE;PARAMS ALL'), 240);
  }

  function switchTab(tab) {
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
    document.querySelectorAll('.tab-page').forEach((p) => p.classList.toggle('active', p.id === 'page-' + tab));
    if (tab === 'drive') drawScope();
    if (tab === 'tune') sendCmd('BOARD;HPMODE;PARAMS ALL;PWMCFG');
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
      if (btn.dataset.cmd === 'SAVE') {
        triggerVerifiedSave();
      } else {
        sendCmd(btn.dataset.cmd);
      }
    });

    $('btnSync').onclick = () => {
      sendCmd('VERSION;BOARD;PWMCFG;HPMODE;STATUS;PARAMS ALL;COMP ALL');
      setTimeout(loadInitialStatus, 350);
      showToast('正在同步板卡状态与参数...');
    };
    $('btnHpHud').onclick = onToggleHpMode;
    $('btnHpTune').onclick = onToggleHpMode;
    $('chkHp1').onchange = syncHpConfirmBtn;
    $('chkHp2').onchange = syncHpConfirmBtn;
    $('chkHp3').onchange = syncHpConfirmBtn;
    $('btnHpCancel').onclick = () => $('hpModal').classList.add('hidden');
    $('btnHpConfirm').onclick = confirmHpUnlock;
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

    // Adjustable Hold-to-Jog stepper & input
    $('inpJogVal').onchange = () => setJogVal($('inpJogVal').value, true);
    $('btnJogDec').onclick = () => {
      const c = DRIVE_CFG[state.driveMode];
      setJogVal((state.jogVals[state.driveMode] || c.jogDef) - c.jogStep, true);
    };
    $('btnJogInc').onclick = () => {
      const c = DRIVE_CFG[state.driveMode];
      setJogVal((state.jogVals[state.driveMode] || c.jogDef) + c.jogStep, true);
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
    const setMaxRpmChip = (v) => { $('tMaxRpm').value = String(v); };
    $('chipMaxRpm0').onclick = () => setMaxRpmChip(0);
    $('chipMaxRpm500').onclick = () => setMaxRpmChip(500);
    $('chipMaxRpm1500').onclick = () => setMaxRpmChip(1500);
    $('chipMaxRpm3000').onclick = () => setMaxRpmChip(3000);
    $('btnApplyLim').onclick = () => {
      let mr = parseInt($('tMaxRpm').value || '0', 10);
      if (!Number.isFinite(mr) || mr < 0) mr = 0;
      if (mr > 0 && mr < 60) { mr = 60; $('tMaxRpm').value = '60'; }
      sendCmd(`LIMIT ${state.tuneAxis} ${$('tIlim').value} ${$('tVlim').value} ${$('tOcp').value} ${$('tCalA').value} ${mr}`);
      setTimeout(() => sendCmd('PARAMS ALL'), 120);
    };
    $('btnApplyMaxRpm').onclick = () => {
      let mr = parseInt($('tMaxRpm').value || '0', 10);
      if (!Number.isFinite(mr) || mr < 0) mr = 0;
      if (mr > 0 && mr < 60) { mr = 60; $('tMaxRpm').value = '60'; }
      sendCmd(`MAXRPM ${state.tuneAxis} ${mr}`);
      setTimeout(() => sendCmd('PARAMS ALL'), 120);
    };
    // PWM Frequency & Hardware Deadtime (PWMCFG)
    $('chipPwm16').onclick = () => { $('tPwmHz').value = '16000'; };
    $('chipPwm20').onclick = () => { $('tPwmHz').value = '20000'; };
    $('chipPwm25').onclick = () => { $('tPwmHz').value = '25000'; };
    $('chipPwm30').onclick = () => { $('tPwmHz').value = '30000'; };
    $('chipDt300').onclick = () => { $('tHwDt').value = '300'; };
    $('chipDt500').onclick = () => { $('tHwDt').value = '500'; };
    $('chipDt800').onclick = () => { $('tHwDt').value = '800'; };
    $('btnApplyPwm').onclick = () => {
      sendCmd(`PWMCFG ${$('tPwmHz').value} ${$('tHwDt').value};VERSION;BOARD`);
    };
    $('btnResetPwm').onclick = () => {
      $('tPwmHz').value = '20000';
      $('tHwDt').value = '500';
      sendCmd('PWMCFG 20000 500;VERSION;BOARD');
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
      setTimeout(() => sendCmd('PARAMS ALL;PWMCFG'), 150);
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

    // 3-Compensation Master Switchboard
    const bindCompAxis = (axNum) => {
      const key = 'M' + axNum;
      $(`sw${key}Cog`).onclick = () => {
        const c = state.comp[key];
        const isOn = c.cog_valid && c.cog_gain > 0.001;
        if (isOn) {
          c.cog_saved = c.cog_gain > 0.05 ? c.cog_gain : c.cog_saved;
          sendCmd(`COGGAIN ${axNum} 0.00`);
        } else {
          const g = c.cog_saved > 0.05 ? c.cog_saved : 1.0;
          sendCmd(`COGGAIN ${axNum} ${g.toFixed(2)}`);
        }
        setTimeout(() => sendCmd('COMP ALL'), 100);
      };
      $(`sw${key}Fric`).onclick = () => {
        sendCmd(`FRIC ${axNum} ${state.comp[key].fric_en ? 'OFF' : 'ON'}`);
        setTimeout(() => sendCmd('COMP ALL'), 100);
      };
      $(`sw${key}Dt`).onclick = () => {
        sendCmd(`DT ${axNum} ${state.comp[key].dt_en ? 'OFF' : 'ON'}`);
        setTimeout(() => sendCmd('COMP ALL'), 100);
      };
      $(`sw${key}AllOff`).onclick = () => {
        const c = state.comp[key];
        if (c.cog_gain > 0.05) c.cog_saved = c.cog_gain;
        sendCmd(`COGGAIN ${axNum} 0.00;FRIC ${axNum} OFF;DT ${axNum} OFF`);
        setTimeout(() => sendCmd('COMP ALL'), 120);
      };
    };
    bindCompAxis(1);
    bindCompAxis(2);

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
  refreshHpVisual();
  refreshCompSwitchboard();
  refreshMidSetupUi();
  initEvents();
  loadInitialStatus();
  connectWs();
})();
