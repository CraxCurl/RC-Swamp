/**
 * AERO-LINK ESP32 Bridge Flight Control Ground Station — Frontend Controller
 * Synchronizes Real-Time Bluetooth Serial SPP / Wi-Fi UDP, Attitude Horizon Sphere,
 * FPV Video Streaming, Dual Virtual Joysticks, 6-DOF IMU Telemetry, Mission Runner, and Logs Export.
 */

document.addEventListener('DOMContentLoaded', () => {
  // ----------------- FLIGHT STATE ----------------- //
  const state = {
    // Flight channels (1..255, 128 = Neutral Center Hover)
    roll: 128,
    pitch: 128,
    throttle: 128,
    yaw: 128,

    // Status & Diagnostics
    connected: false,
    btConnected: false,
    hasLiveVideo: false,
    isAirborne: false,
    heartbeatCounter: 0,
    connectionMode: localStorage.getItem('drone_link_mode') || 'bluetooth', // 'bluetooth' | 'wifi'

    // Raw input axes (-1.0 .. +1.0)
    axisThrottle: 0,
    axisYaw: 0,
    axisPitch: 0,
    axisRoll: 0,

    // Endpoints
    droneIp: localStorage.getItem('drone_ip') || '192.168.4.1',
    udpPort: localStorage.getItem('drone_udp_port') || '8090',
    rtspUrl: localStorage.getItem('drone_rtsp_url') || 'http://192.168.4.1:8080/?action=stream',

    // Backend Telemetry Flags (updated by WebSocket relay)
    is_fast_fly: false,
    is_fast_drop: false,
    is_emergency_stop: false,
    is_gyro_correction: false,
    is_no_head_mode: false,
    is_fixed_height: true,
    gear: 2,
    packets_sent: 0,
    packets_received: 0,
    device_type: 'GL-21B'
  };

  // ----------------- GLOBAL INSTANCES ----------------- //
  window.droneImu = new DroneIMULogger();
  window.missionRunner = new MissionRunner();

  // ----------------- DOM ELEMENTS ----------------- //
  // Header Badges & Actions
  const btnMasterStatusPill = document.getElementById('btnMasterStatusPill');
  const masterStatusText = document.getElementById('masterStatusText');
  const btnSlaveStatusPill = document.getElementById('btnSlaveStatusPill');
  const slaveStatusText = document.getElementById('slaveStatusText');
  const espNowLinkBadge = document.getElementById('espNowLinkBadge');
  const espNowLinkText = document.getElementById('espNowLinkText');
  const swarmSyncBadge = document.getElementById('swarmSyncBadge');
  const swarmSyncBadgeText = document.getElementById('swarmSyncBadgeText');
  const droneUdpPill = document.getElementById('droneUdpPill');
  const droneUdpText = document.getElementById('droneUdpText');
  const heartbeatText = document.getElementById('heartbeatText');
  const btnEsp32Setup = document.getElementById('btnEsp32Setup');
  const btnConnectMaster = document.getElementById('btnConnectMaster');
  const btnConnectMasterText = document.getElementById('btnConnectMasterText');
  const btnConnectSlave = document.getElementById('btnConnectSlave');
  const btnConnectSlaveText = document.getElementById('btnConnectSlaveText');
  const btnConnectBt = document.getElementById('btnConnectBt');
  const btnBtStatusPill = document.getElementById('btnBtStatusPill');
  const btStatusText = document.getElementById('btStatusText');
  const btnExportExcelHeader = document.getElementById('btnExportExcelHeader');
  const btnZeroCoordsHeader = document.getElementById('btnZeroCoordsHeader');
  const btnImuStudio = document.getElementById('btnImuStudio');
  const btnMissions = document.getElementById('btnMissions');
  const btnGuide = document.getElementById('btnGuide');

  // Master Drone (Node 1) Attitude & Telemetry Elements
  const attitudeCanvasMaster = document.getElementById('attitudeCanvasMaster');
  const attitudeCanvas = document.getElementById('attitudeCanvas'); // legacy fallback
  const armedStatusBadge = document.getElementById('armedStatusBadge');
  const dispThrottlePct = document.getElementById('dispThrottlePct');
  const dispThrottleRaw = document.getElementById('dispThrottleRaw');
  const dispPitchDeg = document.getElementById('dispPitchDeg');
  const dispPitchRaw = document.getElementById('dispPitchRaw');
  const dispRollDeg = document.getElementById('dispRollDeg');
  const dispRollRaw = document.getElementById('dispRollRaw');
  const dispYawDeg = document.getElementById('dispYawDeg');
  const dispYawRaw = document.getElementById('dispYawRaw');
  const masterAx = document.getElementById('masterAx');
  const masterAy = document.getElementById('masterAy');
  const masterAz = document.getElementById('masterAz');
  const masterGx = document.getElementById('masterGx');
  const masterGy = document.getElementById('masterGy');
  const masterGz = document.getElementById('masterGz');
  const masterVx = document.getElementById('masterVx');
  const masterVy = document.getElementById('masterVy');
  const masterTemp = document.getElementById('masterTemp');

  // Swarm Coordination & Relative Kinematics Elements (Center)
  const btnToggleSwarmSync = document.getElementById('btnToggleSwarmSync');
  const swarmSyncBtnLabel = document.getElementById('swarmSyncBtnLabel');
  const swarmPeerPill = document.getElementById('swarmPeerPill');
  const swarmDeltaPitch = document.getElementById('swarmDeltaPitch');
  const swarmMeterPitch = document.getElementById('swarmMeterPitch');
  const swarmDeltaRoll = document.getElementById('swarmDeltaRoll');
  const swarmMeterRoll = document.getElementById('swarmMeterRoll');
  const swarmDeltaYaw = document.getElementById('swarmDeltaYaw');
  const swarmMeterYaw = document.getElementById('swarmMeterYaw');
  const swarmVxMaster = document.getElementById('swarmVxMaster');
  const swarmVyMaster = document.getElementById('swarmVyMaster');
  const swarmVxSlave = document.getElementById('swarmVxSlave');
  const swarmVySlave = document.getElementById('swarmVySlave');
  const swarmDeltaVx = document.getElementById('swarmDeltaVx');
  const swarmDeltaVy = document.getElementById('swarmDeltaVy');
  const btnSwarmTakeoff = document.getElementById('btnSwarmTakeoff');
  const btnSwarmLand = document.getElementById('btnSwarmLand');
  const btnSwarmCalibrate = document.getElementById('btnSwarmCalibrate');
  const btnSwarmEmergency = document.getElementById('btnSwarmEmergency');

  // Slave Drone (Node 2) Attitude & Telemetry Elements (Right)
  const slaveSourceBadge = document.getElementById('slaveSourceBadge');
  const attitudeCanvasSlave = document.getElementById('attitudeCanvasSlave');
  const dispPitchDegSlave = document.getElementById('dispPitchDegSlave');
  const dispDpitchSlave = document.getElementById('dispDpitchSlave');
  const dispRollDegSlave = document.getElementById('dispRollDegSlave');
  const dispDrollSlave = document.getElementById('dispDrollSlave');
  const dispYawDegSlave = document.getElementById('dispYawDegSlave');
  const dispYawRawSlave = document.getElementById('dispYawRawSlave');
  const dispTempSlave = document.getElementById('dispTempSlave');
  const slaveLinkStatusSub = document.getElementById('slaveLinkStatusSub');
  const slaveAx = document.getElementById('slaveAx');
  const slaveAy = document.getElementById('slaveAy');
  const slaveAz = document.getElementById('slaveAz');
  const slaveGx = document.getElementById('slaveGx');
  const slaveGy = document.getElementById('slaveGy');
  const slaveGz = document.getElementById('slaveGz');
  const dispSlaveVx = document.getElementById('dispSlaveVx');
  const dispSlaveVy = document.getElementById('dispSlaveVy');
  const dispSlavePeerOnline = document.getElementById('dispSlavePeerOnline');

  // Flight Commands
  const btnTakeoff = document.getElementById('btnTakeoff');
  const btnLand = document.getElementById('btnLand');
  const btnCalibrate = document.getElementById('btnCalibrate');
  const btnStatusQuery = document.getElementById('btnStatusQuery');
  const btnHandshake = document.getElementById('btnHandshake');
  const btnEmergency = document.getElementById('btnEmergency');

  // Applied Thrust Monitor Elements (ESP32 I2C Card)
  let thrustUnit = localStorage.getItem('rc_thrust_unit') || 'pct'; // 'pct' | 'gf' | 'n' | 'twr'
  const dispAppliedThrust = document.getElementById('dispAppliedThrust');
  const dispAppliedThrustSub = document.getElementById('dispAppliedThrustSub');
  const thrustFlightStateTag = document.getElementById('thrustFlightStateTag');
  const thrustTwrBadge = document.getElementById('thrustTwrBadge');
  const dispThrustTwrVal = document.getElementById('dispThrustTwrVal');
  const thrustMeterBar = document.getElementById('thrustMeterBar');
  const dispThrustRawThr = document.getElementById('dispThrustRawThr');
  const dispThrustVertLift = document.getElementById('dispThrustVertLift');
  const dispThrustMotorLoad = document.getElementById('dispThrustMotorLoad');
  const btnThrustUnitPct = document.getElementById('btnThrustUnitPct');
  const btnThrustUnitGf = document.getElementById('btnThrustUnitGf');
  const btnThrustUnitN = document.getElementById('btnThrustUnitN');
  const btnThrustUnitTwr = document.getElementById('btnThrustUnitTwr');

  // Video & FPV
  const videoCanvas = document.getElementById('videoCanvas');
  const standbyOverlay = document.getElementById('standbyOverlay');
  const standbyStreamUrl = document.getElementById('standbyStreamUrl');
  const btnOpenStream = document.getElementById('btnOpenStream');
  const selectCameraFeed = document.getElementById('selectCameraFeed');
  const btnRotateStream = document.getElementById('btnRotateStream');
  const btnCapturePhoto = document.getElementById('btnCapturePhoto');
  const btnRecordVideo = document.getElementById('btnRecordVideo');
  const videoFlashOverlay = document.getElementById('videoFlashOverlay');
  const rotateAngleLabel = document.getElementById('rotateAngleLabel');
  const hudPitchRollTag = document.getElementById('hudPitchRollTag');
  const hudThrTag = document.getElementById('hudThrTag');

  // Dual Serial & Bluetooth Stream Terminal
  const serialTerminalBox = document.getElementById('serialTerminalBox');
  const termTarget = document.getElementById('termTarget');
  const termInput = document.getElementById('termInput');
  const btnTermSend = document.getElementById('btnTermSend');
  const btnClearTerminal = document.getElementById('btnClearTerminal');
  const btnFilterTermAll = document.getElementById('btnFilterTermAll');
  const btnFilterTermMaster = document.getElementById('btnFilterTermMaster');
  const btnFilterTermSlave = document.getElementById('btnFilterTermSlave');

  // Modals
  const connectionModal = document.getElementById('connectionModal');
  const btnCloseConnectionModal = document.getElementById('btnCloseConnectionModal');
  const cardWifiMode = document.getElementById('cardWifiMode');
  const cardBtMode = document.getElementById('cardBtMode');
  const btnSelectWifiMode = document.getElementById('btnSelectWifiMode');
  const btnSelectBtMode = document.getElementById('btnSelectBtMode');
  const btnConnectBtSerial = document.getElementById('btnConnectBtSerial');
  const esp32BtDot = document.getElementById('esp32BtDot');
  const esp32BtStatusText = document.getElementById('esp32BtStatusText');
  const esp32QuickTest = document.getElementById('esp32QuickTest');
  const btnBtTakeoff = document.getElementById('btnBtTakeoff');
  const btnBtLand = document.getElementById('btnBtLand');
  const btnBtStop = document.getElementById('btnBtStop');
  const btnBtPing = document.getElementById('btnBtPing');
  const btnOpenGuideFromConnModal = document.getElementById('btnOpenGuideFromConnModal');

  const settingsModal = document.getElementById('settingsModal');
  const btnCloseSettings = document.getElementById('btnCloseSettings');
  const btnSaveConfig = document.getElementById('btnSaveConfig');
  const cfgDroneIp = document.getElementById('cfgDroneIp');
  const cfgUdpPort = document.getElementById('cfgUdpPort');
  const cfgRtspUrl = document.getElementById('cfgRtspUrl');

  const imuModal = document.getElementById('imuModal');
  const btnCloseImu = document.getElementById('btnCloseImu');
  const btnOpenImuFromCockpit = document.getElementById('btnOpenImuFromCockpit');
  const btnCockpitExportCsv = document.getElementById('btnCockpitExportCsv');

  const missionModal = document.getElementById('mission-modal');
  const btnCloseMission = document.getElementById('btnCloseMission');
  const guideModal = document.getElementById('guideModal');
  const btnCloseGuide = document.getElementById('btnCloseGuide');

  // ----------------- DUAL DRONE TELEMETRY & SWARM STATE ----------------- //
  const masterDrone = {
    nodeId: 1,
    pitch: 0.0,
    roll: 0.0,
    yaw: 0.0,
    ax: 0.0,
    ay: 0.0,
    az: 1.0,
    gx: 0.0,
    gy: 0.0,
    gz: 0.0,
    temp: null,
    vx: 0.0,
    vy: 0.0,
    lastTime: performance.now(),
    peerOnline: 0,
    lastSeen: 0
  };

  const slaveDrone = {
    nodeId: 2,
    pitch: 0.0,
    roll: 0.0,
    yaw: 0.0,
    ax: 0.0,
    ay: 0.0,
    az: 1.0,
    gx: 0.0,
    gy: 0.0,
    gz: 0.0,
    temp: null,
    vx: 0.0,
    vy: 0.0,
    dPitch: 0.0,
    dRoll: 0.0,
    source: 'none', // 'direct' | 'mesh'
    peerOnline: 0,
    lastTime: performance.now(),
    lastSeen: 0
  };

  let swarmSyncEnabled = false;

  // ----------------- DUAL SERIAL CONNECTION MANAGERS ----------------- //
  const connMaster = {
    role: 'master',
    nodeId: 1,
    port: null,
    writer: null,
    reader: null,
    connected: false,
    isConnecting: false,
    isSending: false,
    lastSendErrorLogged: 0,
    rxBuffer: new Uint8Array(0),
    droneReady: false
  };

  const connSlave = {
    role: 'slave',
    nodeId: 2,
    port: null,
    writer: null,
    reader: null,
    connected: false,
    isConnecting: false,
    isSending: false,
    lastSendErrorLogged: 0,
    rxBuffer: new Uint8Array(0),
    droneReady: false
  };

  // Aliases for backward compatibility
  let esp32Port = null;
  let esp32Writer = null;
  let serialReader = null;
  let isEsp32Connected = false;
  let esp32DroneReady = false;

  let telemetryWs = null;
  let videoWs = null;
  let latestFrameBitmap = null;
  let fallbackImg = new Image();
  let currentBlobUrl = null;
  let lastVideoPacketTime = Date.now();

  function updateBridgeControlAvailability() {
    const controls = [btnTakeoff, btnLand, btnEmergency, btnCalibrate, btnStatusQuery, btnHandshake, btnBtTakeoff, btnBtLand, btnBtStop, btnBtPing];
    const isBluetoothMode = state.connectionMode === 'bluetooth';
    const hasActiveSerial = connMaster.connected || connSlave.connected;
    const enabled = !isBluetoothMode || (hasActiveSerial && (esp32DroneReady || connMaster.droneReady));
    controls.forEach(button => {
      if (!button) return;
      button.disabled = !enabled;
      button.title = enabled ? button.dataset.readyTitle || button.title : 'Waiting for ESP32 connection to the drone Wi-Fi';
    });
  }

  function updateBtUIModal(connected, text) {
    if (esp32BtDot) esp32BtDot.className = 'v-bt-dot ' + (connected ? 'connected' : 'error');
    if (esp32BtStatusText) esp32BtStatusText.textContent = text;
    if (esp32QuickTest) {
      if (connected) esp32QuickTest.classList.remove('hide');
      else esp32QuickTest.classList.add('hide');
    }
  }

  function updateConnectionUi(conn) {
    const isM = conn.role === 'master';
    if (isM) {
      state.btConnected = conn.connected;
      isEsp32Connected = conn.connected;
      esp32Port = conn.port;
      esp32Writer = conn.writer;

      if (btnConnectMasterText) btnConnectMasterText.textContent = conn.connected ? 'Disconnect Master' : 'Connect Master (ESP32_Drone)';
      if (btnConnectMaster) btnConnectMaster.className = conn.connected ? 'btn-red-glow' : 'btn-cyan-glow';
      if (btnMasterStatusPill) btnMasterStatusPill.className = `pill-badge ${conn.connected ? 'pill-green' : 'pill-red'}`;
      if (masterStatusText) masterStatusText.textContent = conn.connected ? 'MASTER: CONNECTED' : 'MASTER: DISCONNECTED';

      // Sync legacy modal / header button
      if (btnBtStatusPill) btnBtStatusPill.className = `pill-badge ${conn.connected ? 'pill-green' : 'pill-red'}`;
      if (btStatusText) btStatusText.textContent = conn.connected ? 'MASTER CONNECTED' : 'BT DISCONNECTED';
      if (btnConnectBt) btnConnectBt.innerHTML = conn.connected ? '<span>DISCONNECT MASTER</span>' : '<span>CONNECT MASTER</span>';
      updateBtUIModal(conn.connected, conn.connected ? 'Master ESP32 connected (115200 Baud)' : 'Disconnected');
    } else {
      if (btnConnectSlaveText) btnConnectSlaveText.textContent = conn.connected ? 'Disconnect Slave' : 'Connect Slave (ESP32_Drone_Slave)';
      if (btnConnectSlave) btnConnectSlave.className = conn.connected ? 'btn-red-glow' : 'btn-purple-glow';
      if (btnSlaveStatusPill) btnSlaveStatusPill.className = `pill-badge ${conn.connected ? 'pill-purple' : 'pill-red'}`;
      if (slaveStatusText) slaveStatusText.textContent = conn.connected ? 'SLAVE: CONNECTED' : 'SLAVE: DISCONNECTED';
    }

    if (!conn.connected && isM) esp32DroneReady = false;
    updateBridgeControlAvailability();
    updateSlaveUI();
  }

  // ----------------- ESP-NOW & SWARM SYNC STATUS ----------------- //
  function setEspNowPeerOnline(status) {
    const isOnline = (status === 1 || status === true || status === '1' || status === 'ONLINE');
    masterDrone.peerOnline = isOnline ? 1 : 0;
    slaveDrone.peerOnline = isOnline ? 1 : 0;

    if (espNowLinkBadge) {
      espNowLinkBadge.className = `pill-badge ${isOnline ? 'pill-neon-green' : 'pill-red'}`;
    }
    if (espNowLinkText) {
      espNowLinkText.textContent = isOnline ? 'ESP-NOW LINK: ONLINE' : 'ESP-NOW LINK: OFFLINE';
    }
    if (swarmPeerPill) {
      swarmPeerPill.className = `card-tag ${isOnline ? 'tag-neon-green' : 'tag-red'}`;
      swarmPeerPill.textContent = isOnline ? 'ESP-NOW LINK: ONLINE' : 'ESP-NOW LINK: OFFLINE';
    }
    if (dispSlavePeerOnline) {
      dispSlavePeerOnline.textContent = isOnline ? 'ONLINE' : 'OFFLINE';
      dispSlavePeerOnline.className = `c-val ${isOnline ? 'text-emerald' : 'text-red'}`;
    }
    if (slaveLinkStatusSub) {
      slaveLinkStatusSub.textContent = isOnline ? 'LINK: ONLINE' : 'LINK: OFFLINE';
    }
  }

  function setSwarmSyncState(enabled) {
    swarmSyncEnabled = !!enabled;
    if (swarmSyncBadge) {
      swarmSyncBadge.className = `pill-badge ${swarmSyncEnabled ? 'pill-green' : 'pill-darkblue'}`;
    }
    if (swarmSyncBadgeText) {
      swarmSyncBadgeText.textContent = swarmSyncEnabled ? 'SWARM SYNC: ACTIVE' : 'SWARM SYNC: OFF';
    }
    if (btnToggleSwarmSync) {
      if (swarmSyncEnabled) btnToggleSwarmSync.classList.add('active');
      else btnToggleSwarmSync.classList.remove('active');
    }
    if (swarmSyncBtnLabel) {
      swarmSyncBtnLabel.textContent = swarmSyncEnabled ? 'SWARM SYNC: ENABLED [M]' : 'SWARM SYNC: DISABLED [M]';
    }
  }

  // ----------------- TERMINAL LOGGING WITH FILTERING ----------------- //
  let termFilter = 'ALL'; // 'ALL', 'MASTER', 'SLAVE'

  function logTerminal(msg, type = 'normal', source = 'all') {
    if (!serialTerminalBox) return;
    const now = new Date();
    const timeStr = `${String(now.getHours()).padStart(2, '0')}:${String(now.getMinutes()).padStart(2, '0')}:${String(now.getSeconds()).padStart(2, '0')}.${String(now.getMilliseconds()).padStart(3, '0')}`;
    const line = document.createElement('div');
    line.className = `term-line ${type ? 'term-' + type : ''}`;
    const src = (source || 'all').toLowerCase();
    line.dataset.source = src;
    if (termFilter !== 'ALL' && src !== 'all' && src !== termFilter.toLowerCase()) {
      line.classList.add('hide');
    }
    line.textContent = `[${timeStr}] ${src !== 'all' ? `[${src.toUpperCase()}] ` : ''}${msg}`;
    serialTerminalBox.appendChild(line);

    while (serialTerminalBox.childNodes.length > 300) {
      serialTerminalBox.removeChild(serialTerminalBox.firstChild);
    }
    serialTerminalBox.scrollTop = serialTerminalBox.scrollHeight;
  }

  function setTermFilter(filter) {
    termFilter = filter;
    [btnFilterTermAll, btnFilterTermMaster, btnFilterTermSlave].forEach(btn => {
      if (btn) btn.classList.remove('active');
    });
    if (filter === 'ALL' && btnFilterTermAll) btnFilterTermAll.classList.add('active');
    if (filter === 'MASTER' && btnFilterTermMaster) btnFilterTermMaster.classList.add('active');
    if (filter === 'SLAVE' && btnFilterTermSlave) btnFilterTermSlave.classList.add('active');

    const lines = serialTerminalBox.querySelectorAll('.term-line');
    lines.forEach(l => {
      const src = l.dataset.source || 'all';
      if (filter === 'ALL' || src === 'all' || src === filter.toLowerCase()) {
        l.classList.remove('hide');
      } else {
        l.classList.add('hide');
      }
    });
    serialTerminalBox.scrollTop = serialTerminalBox.scrollHeight;
  }

  if (btnFilterTermAll) btnFilterTermAll.addEventListener('click', () => setTermFilter('ALL'));
  if (btnFilterTermMaster) btnFilterTermMaster.addEventListener('click', () => setTermFilter('MASTER'));
  if (btnFilterTermSlave) btnFilterTermSlave.addEventListener('click', () => setTermFilter('SLAVE'));

  if (btnClearTerminal) {
    btnClearTerminal.addEventListener('click', () => {
      serialTerminalBox.innerHTML = '<div class="term-line term-dim">Terminal buffer cleared. Ready for stream.</div>';
    });
  }

  // ----------------- LEAKY VELOCITY INTEGRATION (0.04g DEADBAND) ----------------- //
  function updateVelocityIntegration(drone, ax, ay) {
    const now = performance.now();
    let dt = (now - (drone.lastTime || now)) / 1000.0;
    drone.lastTime = now;
    if (dt <= 0 || dt > 0.25) dt = 0.04;

    // Deadband 0.04g: if |a| < 0.04g, acceleration is stationary noise (0.0g)
    const deadband = 0.04;
    const axEff = Math.abs(ax) < deadband ? 0.0 : ax;
    const ayEff = Math.abs(ay) < deadband ? 0.0 : ay;

    // Leaky integration: v = v * 0.95 + a * 9.81 * dt
    drone.vx = (drone.vx * 0.95) + (axEff * 9.81 * dt);
    drone.vy = (drone.vy * 0.95) + (ayEff * 9.81 * dt);

    // Resting at 0.00 m/s when stationary
    if (axEff === 0.0 && Math.abs(drone.vx) < 0.008) drone.vx = 0.0;
    if (ayEff === 0.0 && Math.abs(drone.vy) < 0.008) drone.vy = 0.0;
  }

  // ----------------- SENSORS & RELATIVE KINEMATICS UI UPDATE ----------------- //
  function updateMasterUI() {
    if (masterAx) masterAx.textContent = `${masterDrone.ax.toFixed(2)} g`;
    if (masterAy) masterAy.textContent = `${masterDrone.ay.toFixed(2)} g`;
    if (masterAz) masterAz.textContent = `${masterDrone.az.toFixed(2)} g`;
    if (masterGx) masterGx.textContent = `${masterDrone.gx.toFixed(1)} °/s`;
    if (masterGy) masterGy.textContent = `${masterDrone.gy.toFixed(1)} °/s`;
    if (masterGz) masterGz.textContent = `${masterDrone.gz.toFixed(1)} °/s`;
    if (masterVx) masterVx.textContent = `${masterDrone.vx.toFixed(2)} m/s`;
    if (masterVy) masterVy.textContent = `${masterDrone.vy.toFixed(2)} m/s`;
    if (masterTemp) masterTemp.textContent = masterDrone.temp !== null ? `${masterDrone.temp.toFixed(1)} °C` : '-- °C';

    if (dispPitchDeg) dispPitchDeg.textContent = `${masterDrone.pitch >= 0 ? '+' : ''}${masterDrone.pitch.toFixed(1)}°`;
    if (dispRollDeg) dispRollDeg.textContent = `${masterDrone.roll >= 0 ? '+' : ''}${masterDrone.roll.toFixed(1)}°`;
    if (dispYawDeg) dispYawDeg.textContent = `${masterDrone.yaw.toFixed(1)}°`;
    if (dispYawRaw) dispYawRaw.textContent = `HEAD: ${Math.round(masterDrone.yaw)}°`;

    if (attitudeCanvasMaster) DroneHUD.renderAttitudeSphere(attitudeCanvasMaster, masterDrone.roll, masterDrone.pitch);
    if (attitudeCanvas) DroneHUD.renderAttitudeSphere(attitudeCanvas, masterDrone.roll, masterDrone.pitch);
    updateAppliedThrustUI();
  }

  function updateSlaveUI() {
    if (slaveAx) slaveAx.textContent = `${slaveDrone.ax.toFixed(2)} g`;
    if (slaveAy) slaveAy.textContent = `${slaveDrone.ay.toFixed(2)} g`;
    if (slaveAz) slaveAz.textContent = `${slaveDrone.az.toFixed(2)} g`;
    if (slaveGx) slaveGx.textContent = `${slaveDrone.gx.toFixed(1)} °/s`;
    if (slaveGy) slaveGy.textContent = `${slaveDrone.gy.toFixed(1)} °/s`;
    if (slaveGz) slaveGz.textContent = `${slaveDrone.gz.toFixed(1)} °/s`;
    if (dispSlaveVx) dispSlaveVx.textContent = `${slaveDrone.vx.toFixed(2)} m/s`;
    if (dispSlaveVy) dispSlaveVy.textContent = `${slaveDrone.vy.toFixed(2)} m/s`;
    if (dispPitchDegSlave) dispPitchDegSlave.textContent = `${slaveDrone.pitch >= 0 ? '+' : ''}${slaveDrone.pitch.toFixed(1)}°`;
    if (dispRollDegSlave) dispRollDegSlave.textContent = `${slaveDrone.roll >= 0 ? '+' : ''}${slaveDrone.roll.toFixed(1)}°`;
    if (dispYawDegSlave) dispYawDegSlave.textContent = `${slaveDrone.yaw.toFixed(1)}°`;
    if (dispYawRawSlave) dispYawRawSlave.textContent = `HEAD: ${Math.round(slaveDrone.yaw)}°`;
    if (dispTempSlave) dispTempSlave.textContent = slaveDrone.temp !== null ? `${slaveDrone.temp.toFixed(1)} °C` : '-- °C';

    const dP = (typeof slaveDrone.dPitch === 'number') ? slaveDrone.dPitch : (masterDrone.pitch - slaveDrone.pitch);
    const dR = (typeof slaveDrone.dRoll === 'number') ? slaveDrone.dRoll : (masterDrone.roll - slaveDrone.roll);
    if (dispDpitchSlave) dispDpitchSlave.textContent = `ΔP: ${dP >= 0 ? '+' : ''}${dP.toFixed(2)}°`;
    if (dispDrollSlave) dispDrollSlave.textContent = `ΔR: ${dR >= 0 ? '+' : ''}${dR.toFixed(2)}°`;

    if (attitudeCanvasSlave) DroneHUD.renderAttitudeSphere(attitudeCanvasSlave, slaveDrone.roll, slaveDrone.pitch);

    if (slaveSourceBadge) {
      if (connSlave.connected) {
        slaveSourceBadge.textContent = 'DIRECT PORT 2';
        slaveSourceBadge.className = 'card-tag tag-purple';
      } else if (slaveDrone.source === 'mesh' || (slaveDrone.lastSeen > 0 && Date.now() - slaveDrone.lastSeen < 4000)) {
        slaveSourceBadge.textContent = 'ESP-NOW MESH RELAY';
        slaveSourceBadge.className = 'card-tag tag-neon-green';
      } else {
        slaveSourceBadge.textContent = 'AWAITING SLAVE STREAM';
        slaveSourceBadge.className = 'card-tag';
      }
    }
  }

  function updateRelativeKinematicsUI() {
    // Relative drift (dPitch, dRoll) in the Swarm Coordination block
    const deltaPitch = (typeof slaveDrone.dPitch === 'number')
      ? slaveDrone.dPitch
      : (masterDrone.pitch - slaveDrone.pitch);
    const deltaRoll = (typeof slaveDrone.dRoll === 'number')
      ? slaveDrone.dRoll
      : (masterDrone.roll - slaveDrone.roll);
    const deltaYaw = masterDrone.yaw - slaveDrone.yaw;

    if (swarmDeltaPitch) swarmDeltaPitch.textContent = `${deltaPitch >= 0 ? '+' : ''}${deltaPitch.toFixed(2)}°`;
    if (swarmDeltaRoll) swarmDeltaRoll.textContent = `${deltaRoll >= 0 ? '+' : ''}${deltaRoll.toFixed(2)}°`;
    if (swarmDeltaYaw) swarmDeltaYaw.textContent = `${deltaYaw >= 0 ? '+' : ''}${deltaYaw.toFixed(2)}°`;

    // Map delta to 0..100% meter width, centered at 50%
    const mapMeter = (val, maxRange = 30) => {
      const clamped = Math.max(-maxRange, Math.min(maxRange, val));
      return Math.round(((clamped + maxRange) / (maxRange * 2)) * 100);
    };

    if (swarmMeterPitch) swarmMeterPitch.style.width = `${mapMeter(deltaPitch, 30)}%`;
    if (swarmMeterRoll) swarmMeterRoll.style.width = `${mapMeter(deltaRoll, 30)}%`;
    if (swarmMeterYaw) swarmMeterYaw.style.width = `${mapMeter(deltaYaw, 45)}%`;

    // Linear velocities
    if (swarmVxMaster) swarmVxMaster.textContent = masterDrone.vx.toFixed(2);
    if (swarmVyMaster) swarmVyMaster.textContent = masterDrone.vy.toFixed(2);
    if (swarmVxSlave) swarmVxSlave.textContent = slaveDrone.vx.toFixed(2);
    if (swarmVySlave) swarmVySlave.textContent = slaveDrone.vy.toFixed(2);

    const deltaVx = masterDrone.vx - slaveDrone.vx;
    const deltaVy = masterDrone.vy - slaveDrone.vy;
    if (swarmDeltaVx) swarmDeltaVx.textContent = `${deltaVx >= 0 ? '+' : ''}${deltaVx.toFixed(2)}`;
    if (swarmDeltaVy) swarmDeltaVy.textContent = `${deltaVy >= 0 ? '+' : ''}${deltaVy.toFixed(2)}`;
  }

  // ----------------- APPLIED THRUST REAL-TIME CALCULATION ----------------- //
  const thrustUnitBtns = {
    pct: btnThrustUnitPct,
    gf: btnThrustUnitGf,
    n: btnThrustUnitN,
    twr: btnThrustUnitTwr
  };

  function setThrustUnit(unit) {
    if (!['pct', 'gf', 'n', 'twr'].includes(unit)) return;
    thrustUnit = unit;
    try { localStorage.setItem('rc_thrust_unit', unit); } catch (_) {}
    Object.keys(thrustUnitBtns).forEach(k => {
      if (thrustUnitBtns[k]) {
        thrustUnitBtns[k].classList.toggle('active', k === unit);
      }
    });
    updateAppliedThrustUI();
  }

  function updateAppliedThrustUI() {
    if (!dispAppliedThrust) return;

    const rawThr = state.throttle || 0;
    const isAirborne = !!state.isAirborne;
    const isFastFly = !!state.is_fast_fly;
    const isEstop = !!state.is_emergency_stop || !!state.is_fast_drop;

    // Physical model parameters for E88 micro quadcopter:
    // ~90g dry mass with battery (~0.883 N gravitational weight)
    const massGf = 90.0;
    const hoverThr = 128.0;

    let totalThrustGf = 0.0;
    let vertLiftGf = 0.0;
    let thrustPct = 0.0;
    let thrustN = 0.0;
    let twr = 0.0;
    let flightState = 'IDLE';
    let flightStateClass = 'tag-idle';

    if (isEstop || (!isAirborne && !isFastFly && rawThr < 15)) {
      totalThrustGf = 0.0;
      vertLiftGf = 0.0;
      thrustPct = 0.0;
      thrustN = 0.0;
      twr = 0.0;
      flightState = isEstop ? 'E-STOP' : 'IDLE';
      flightStateClass = 'tag-idle';
    } else {
      // Commanded base thrust with aerodynamic curve:
      // Hover at rawThr = 128 gives 90 gf (1.00x TWR)
      // Max punchout at rawThr = 255 gives ~185 gf (2.05x TWR)
      const baseThrustGf = massGf * Math.pow(Math.max(0.01, rawThr / hoverThr), 1.25);

      // Attitude tilt compensation (Roll and Pitch angles in radians)
      const rollDeg = Math.abs(masterDrone.roll || (window.droneImu ? window.droneImu.curRollDeg : 0));
      const pitchDeg = Math.abs(masterDrone.pitch || (window.droneImu ? window.droneImu.curPitchDeg : 0));
      const rollRad = (rollDeg * Math.PI) / 180.0;
      const pitchRad = (pitchDeg * Math.PI) / 180.0;
      const cosTilt = Math.max(0.35, Math.cos(rollRad) * Math.cos(pitchRad));

      // Aerodynamic thrust vector applied by propellers to maintain altitude and trajectory
      totalThrustGf = isAirborne ? (baseThrustGf / cosTilt) : baseThrustGf;
      vertLiftGf = totalThrustGf * cosTilt;
      thrustN = (totalThrustGf * 9.80665) / 1000.0;
      twr = totalThrustGf / massGf;
      thrustPct = Math.min(100.0, Math.max(0.0, (totalThrustGf / 185.0) * 100.0));

      if (!isAirborne && rawThr < 135) {
        flightState = 'SPOOL';
        flightStateClass = 'tag-idle';
      } else if (twr > 1.6) {
        flightState = 'MAX POWER';
        flightStateClass = 'tag-max';
      } else if (twr > 1.1) {
        flightState = 'ASCENT';
        flightStateClass = 'tag-ascent';
      } else if (twr < 0.9) {
        flightState = 'DESCENT';
        flightStateClass = 'tag-descent';
      } else {
        flightState = 'HOVER';
        flightStateClass = 'tag-hover';
      }
    }

    // Format primary numerical display based on selected unit
    if (thrustUnit === 'pct') {
      dispAppliedThrust.textContent = `${thrustPct.toFixed(1)}%`;
      if (dispAppliedThrustSub) dispAppliedThrustSub.textContent = `(${totalThrustGf.toFixed(1)} gf • ${thrustN.toFixed(2)} N)`;
    } else if (thrustUnit === 'gf') {
      dispAppliedThrust.textContent = `${totalThrustGf.toFixed(1)} gf`;
      if (dispAppliedThrustSub) dispAppliedThrustSub.textContent = `(${thrustPct.toFixed(1)}% • ${thrustN.toFixed(2)} N)`;
    } else if (thrustUnit === 'n') {
      dispAppliedThrust.textContent = `${thrustN.toFixed(2)} N`;
      if (dispAppliedThrustSub) dispAppliedThrustSub.textContent = `(${totalThrustGf.toFixed(1)} gf • ${thrustPct.toFixed(1)}%)`;
    } else if (thrustUnit === 'twr') {
      dispAppliedThrust.textContent = `${twr.toFixed(2)}x TWR`;
      if (dispAppliedThrustSub) dispAppliedThrustSub.textContent = `(${totalThrustGf.toFixed(1)} gf • ${thrustN.toFixed(2)} N)`;
    }

    // Dynamic linear meter bar width
    if (thrustMeterBar) {
      thrustMeterBar.style.width = `${Math.min(100, Math.max(0, thrustPct)).toFixed(1)}%`;
    }

    // Flight state tag
    if (thrustFlightStateTag) {
      thrustFlightStateTag.textContent = flightState;
      thrustFlightStateTag.className = `thrust-state-tag ${flightStateClass}`;
    }

    // TWR Badge
    if (dispThrustTwrVal) {
      dispThrustTwrVal.textContent = `${twr.toFixed(2)}x`;
      if (twr < 0.2) dispThrustTwrVal.style.color = '#94a3b8';
      else if (twr < 0.9) dispThrustTwrVal.style.color = '#38bdf8';
      else if (twr <= 1.15) dispThrustTwrVal.style.color = '#22c55e';
      else if (twr <= 1.55) dispThrustTwrVal.style.color = '#f59e0b';
      else dispThrustTwrVal.style.color = '#ef4444';
    }

    // Micro telemetry footer
    if (dispThrustRawThr) dispThrustRawThr.textContent = `${rawThr}`;
    if (dispThrustVertLift) dispThrustVertLift.textContent = `${vertLiftGf.toFixed(1)} gf`;

    if (dispThrustMotorLoad) {
      const dR = (state.roll || 128) - 128;
      const dP = (state.pitch || 128) - 128;
      if (Math.abs(dR) > 15 || Math.abs(dP) > 15) {
        if (Math.abs(dR) > Math.abs(dP)) {
          dispThrustMotorLoad.textContent = dR > 0 ? 'ROLL R (58/42)' : 'ROLL L (42/58)';
        } else {
          dispThrustMotorLoad.textContent = dP > 0 ? 'PITCH F (58/42)' : 'PITCH B (42/58)';
        }
      } else {
        dispThrustMotorLoad.textContent = (rawThr > 10 && isAirborne) ? 'BALANCED 25%' : 'STANDBY';
      }
    }
  }

  // ----------------- CONNECT / DISCONNECT SERIAL CONTROLLERS ----------------- //
  async function connectSerial(conn) {
    if (!('serial' in navigator)) {
      logTerminal('Web Serial API not supported in this browser. Use Chrome, Edge, or Opera.', 'err');
      alert('Please use Google Chrome, Microsoft Edge, or Opera to connect directly via Web Serial at 115200 baud.');
      return;
    }

    if (conn.connected && conn.port) {
      await disconnectSerial(conn);
      return;
    }

    if (conn.isConnecting) {
      logTerminal(`Connection attempt already in progress for ${conn.role.toUpperCase()}.`, 'warn', conn.role);
      return;
    }

    conn.isConnecting = true;
    const label = conn.role === 'master' ? 'Master (ESP32_Drone Node 1)' : 'Slave (ESP32_Drone_Slave Node 2)';
    try {
      if (conn.port) {
        try { await conn.port.close(); } catch (e) {}
      }

      logTerminal(`Select COM port for ${label}...`, 'dim', conn.role);
      conn.port = await navigator.serial.requestPort();

      logTerminal(`Opening ${label} at 115200 baud...`, 'dim', conn.role);
      await conn.port.open({ baudRate: 115200, bufferSize: 65536 });

      conn.writer = conn.port.writable.getWriter();
      conn.connected = true;

      updateConnectionUi(conn);
      logTerminal(`✅ ${label} connected successfully! (115200 Baud)`, 'ack', conn.role);

      // Start reader loop
      readSerialStream(conn);

      // Initial status checks
      sendSerialCommand('P\n', conn.role, true);
      sendSerialCommand('I\n', conn.role, true);
    } catch (err) {
      console.warn(`Serial connect error for ${conn.role}:`, err);
      if (err.name !== 'NotFoundError') {
        logTerminal(`Connection failed for ${label}: ${err.message}`, 'err', conn.role);
      }
    } finally {
      conn.isConnecting = false;
    }
  }

  async function disconnectSerial(conn) {
    try {
      conn.connected = false;
      conn.droneReady = false;
      if (conn.reader) {
        try { await conn.reader.cancel(); } catch (e) {}
        try { conn.reader.releaseLock(); } catch (e) {}
        conn.reader = null;
      }
      if (conn.writer) {
        try { await conn.writer.close(); } catch (e) {}
        conn.writer = null;
      }
      if (conn.port) {
        try { await conn.port.close(); } catch (e) {}
        conn.port = null;
      }
      updateConnectionUi(conn);
      logTerminal(`${conn.role === 'master' ? 'Master Node 1' : 'Slave Node 2'} Disconnected.`, 'dim', conn.role);
    } catch (e) {
      logTerminal(`Disconnect note: ${e.message}`, 'dim', conn.role);
    }
  }

  async function connectEsp32Bluetooth() {
    await connectSerial(connMaster);
  }

  async function connectEsp32Slave() {
    await connectSerial(connSlave);
  }

  if (btnConnectMaster) btnConnectMaster.addEventListener('click', () => connectSerial(connMaster));
  if (btnConnectSlave) btnConnectSlave.addEventListener('click', () => connectSerial(connSlave));
  if (btnMasterStatusPill) btnMasterStatusPill.addEventListener('click', () => connectSerial(connMaster));
  if (btnSlaveStatusPill) btnSlaveStatusPill.addEventListener('click', () => connectSerial(connSlave));
  if (btnConnectBt) btnConnectBt.addEventListener('click', () => connectSerial(connMaster));
  if (btnBtStatusPill) btnBtStatusPill.addEventListener('click', () => connectSerial(connMaster));
  if (btnConnectBtSerial) btnConnectBtSerial.addEventListener('click', () => connectSerial(connMaster));

  if ('serial' in navigator) {
    navigator.serial.addEventListener('disconnect', (event) => {
      if (connMaster.port && event.target === connMaster.port) {
        logTerminal('Master ESP32_Drone serial device disconnected.', 'warn', 'master');
        disconnectSerial(connMaster);
      }
      if (connSlave.port && event.target === connSlave.port) {
        logTerminal('Slave ESP32_Drone_Slave serial device disconnected.', 'warn', 'slave');
        disconnectSerial(connSlave);
      }
    });
  }

  // ----------------- SERIAL STREAM PROCESSOR ----------------- //
  function processSerialLine(trimmed, role) {
    if (!trimmed) return;

    if (trimmed.startsWith('IMU:')) {
      try {
        const data = JSON.parse(trimmed.slice(4));
        const node = data.node !== undefined ? data.node : (role === 'slave' ? 2 : 1);
        if (node === 1) {
          masterDrone.pitch = typeof data.pitch === 'number' ? data.pitch : masterDrone.pitch;
          masterDrone.roll = typeof data.roll === 'number' ? data.roll : masterDrone.roll;
          masterDrone.yaw = typeof data.yaw === 'number' ? data.yaw : masterDrone.yaw;
          if (typeof data.ax === 'number') masterDrone.ax = data.ax;
          if (typeof data.ay === 'number') masterDrone.ay = data.ay;
          if (typeof data.az === 'number') masterDrone.az = data.az;
          if (typeof data.gx === 'number') masterDrone.gx = data.gx;
          if (typeof data.gy === 'number') masterDrone.gy = data.gy;
          if (typeof data.gz === 'number') masterDrone.gz = data.gz;
          if (typeof data.temp === 'number') masterDrone.temp = data.temp;
          if (data.peerOnline !== undefined) setEspNowPeerOnline(data.peerOnline);
          masterDrone.lastSeen = Date.now();
          updateVelocityIntegration(masterDrone, masterDrone.ax, masterDrone.ay);
          if (window.droneImu) window.droneImu.injectHardwareTelemetry(data);
          updateMasterUI();
          updateRelativeKinematicsUI();
        } else if (node === 2) {
          slaveDrone.pitch = typeof data.pitch === 'number' ? data.pitch : slaveDrone.pitch;
          slaveDrone.roll = typeof data.roll === 'number' ? data.roll : slaveDrone.roll;
          slaveDrone.yaw = typeof data.yaw === 'number' ? data.yaw : slaveDrone.yaw;
          if (typeof data.ax === 'number') slaveDrone.ax = data.ax;
          if (typeof data.ay === 'number') slaveDrone.ay = data.ay;
          if (typeof data.az === 'number') slaveDrone.az = data.az;
          if (typeof data.gx === 'number') slaveDrone.gx = data.gx;
          if (typeof data.gy === 'number') slaveDrone.gy = data.gy;
          if (typeof data.gz === 'number') slaveDrone.gz = data.gz;
          if (typeof data.temp === 'number') slaveDrone.temp = data.temp;
          if (typeof data.dPitch === 'number') slaveDrone.dPitch = data.dPitch;
          if (typeof data.dRoll === 'number') slaveDrone.dRoll = data.dRoll;
          slaveDrone.source = 'direct';
          slaveDrone.lastSeen = Date.now();
          updateVelocityIntegration(slaveDrone, slaveDrone.ax, slaveDrone.ay);
          updateSlaveUI();
          updateRelativeKinematicsUI();
        }
      } catch (e) {
        logTerminal(`Invalid IMU sample ignored: ${e.message}`, 'warn', role);
      }
    } else if (trimmed.startsWith('PEER_IMU:')) {
      try {
        const data = JSON.parse(trimmed.slice(9));
        const peerNode = data.node || 2;
        if (peerNode === 2) {
          slaveDrone.nodeId = 2;
          slaveDrone.pitch = typeof data.pitch === 'number' ? data.pitch : slaveDrone.pitch;
          slaveDrone.roll = typeof data.roll === 'number' ? data.roll : slaveDrone.roll;
          slaveDrone.yaw = typeof data.yaw === 'number' ? data.yaw : slaveDrone.yaw;
          if (typeof data.ax === 'number') slaveDrone.ax = data.ax;
          if (typeof data.ay === 'number') slaveDrone.ay = data.ay;
          if (typeof data.az === 'number') slaveDrone.az = data.az;
          if (typeof data.gx === 'number') slaveDrone.gx = data.gx;
          if (typeof data.gy === 'number') slaveDrone.gy = data.gy;
          if (typeof data.gz === 'number') slaveDrone.gz = data.gz;
          if (typeof data.temp === 'number') slaveDrone.temp = data.temp;
          if (typeof data.dPitch === 'number') slaveDrone.dPitch = data.dPitch;
          if (typeof data.dRoll === 'number') slaveDrone.dRoll = data.dRoll;

          if (!connSlave.connected) {
            slaveDrone.source = 'mesh';
            updateVelocityIntegration(slaveDrone, slaveDrone.ax, slaveDrone.ay);
          }
          slaveDrone.lastSeen = Date.now();
          setEspNowPeerOnline(1);
          updateSlaveUI();
          updateRelativeKinematicsUI();
        } else if (peerNode === 1) {
          masterDrone.nodeId = 1;
          masterDrone.pitch = typeof data.pitch === 'number' ? data.pitch : masterDrone.pitch;
          masterDrone.roll = typeof data.roll === 'number' ? data.roll : masterDrone.roll;
          masterDrone.yaw = typeof data.yaw === 'number' ? data.yaw : masterDrone.yaw;
          if (typeof data.ax === 'number') masterDrone.ax = data.ax;
          if (typeof data.ay === 'number') masterDrone.ay = data.ay;
          if (typeof data.az === 'number') masterDrone.az = data.az;
          if (typeof data.gx === 'number') masterDrone.gx = data.gx;
          if (typeof data.gy === 'number') masterDrone.gy = data.gy;
          if (typeof data.gz === 'number') masterDrone.gz = data.gz;
          if (typeof data.temp === 'number') masterDrone.temp = data.temp;
          masterDrone.lastSeen = Date.now();
          setEspNowPeerOnline(1);
          updateMasterUI();
          updateRelativeKinematicsUI();
        }
      } catch (e) {
        logTerminal(`Invalid PEER_IMU sample ignored: ${e.message}`, 'warn', role);
      }
    } else if (trimmed.startsWith('STATUS:')) {
      const kvStr = trimmed.slice(7);
      const pairs = kvStr.split(',');
      const statusObj = {};
      for (const p of pairs) {
        const [k, v] = p.split('=');
        if (k && v) statusObj[k.trim().toUpperCase()] = v.trim();
      }

      // 1. Master Connection Indicator
      if (statusObj.NODE === 'MASTER' || role === 'master') {
        connMaster.connected = true;
        if (btnMasterStatusPill) btnMasterStatusPill.className = 'pill-badge pill-green';
        if (masterStatusText) masterStatusText.textContent = 'MASTER: CONNECTED';
      }

      // 2. Slave Connection (SLAVE_LINK / MASTER_LINK) & ESP-NOW Mesh status
      if (statusObj.SLAVE_LINK !== undefined) {
        const isOnline = (statusObj.SLAVE_LINK === 'ONLINE' || statusObj.SLAVE_LINK === '1');
        setEspNowPeerOnline(isOnline ? 1 : 0);
        if (btnSlaveStatusPill) {
          btnSlaveStatusPill.className = `pill-badge ${isOnline || connSlave.connected ? 'pill-purple' : 'pill-red'}`;
        }
        if (slaveStatusText) {
          slaveStatusText.textContent = connSlave.connected ? 'SLAVE: CONNECTED' : (isOnline ? 'SLAVE: ONLINE' : 'SLAVE: OFFLINE');
        }
      } else if (statusObj.NODE === 'SLAVE' || role === 'slave') {
        connSlave.connected = true;
        if (btnSlaveStatusPill) btnSlaveStatusPill.className = 'pill-badge pill-purple';
        if (slaveStatusText) slaveStatusText.textContent = 'SLAVE: CONNECTED';
      }

      if (statusObj.MASTER_LINK !== undefined) {
        const isOnline = (statusObj.MASTER_LINK === 'ONLINE' || statusObj.MASTER_LINK === '1');
        setEspNowPeerOnline(isOnline ? 1 : 0);
        if (btnMasterStatusPill && !connMaster.connected) {
          btnMasterStatusPill.className = `pill-badge ${isOnline ? 'pill-green' : 'pill-red'}`;
          masterStatusText.textContent = isOnline ? 'MASTER: ONLINE (MESH)' : 'MASTER: DISCONNECTED';
        }
      }

      // 3. ESP-NOW Mesh Status Explicit Indicators
      if (statusObj.ESP_NOW || statusObj.MESH) {
        const meshVal = statusObj.ESP_NOW || statusObj.MESH;
        setEspNowPeerOnline(meshVal === 'ONLINE' || meshVal === '1');
      }

      // 4. Swarm Sync State
      if (statusObj.SWARM_SYNC) {
        setSwarmSyncState(statusObj.SWARM_SYNC === 'ON' || statusObj.SWARM_SYNC === 'ENABLED');
      }

      // 5. Bluetooth & Drone Wi-Fi State
      if (statusObj.BT !== undefined) {
        state.btConnected = (statusObj.BT === '1');
      }
      if (statusObj.WIFI === 'CONNECTED' && (statusObj.DRONE === 'READY' || statusObj.DRONE_LINK === 'READY')) {
        if (role === 'master' || statusObj.NODE === 'MASTER') {
          connMaster.droneReady = true;
          esp32DroneReady = true;
          updateBridgeControlAvailability();
          updateBtUIModal(true, 'Bridge ready: Master ESP32 → drone Wi-Fi connected');
        }
      }
      logTerminal(trimmed, 'ack', role);
    } else if (trimmed.startsWith('SWARM_SYNC:')) {
      setSwarmSyncState(trimmed.includes('ENABLED'));
      logTerminal(trimmed, 'ack', role);
    } else if (trimmed.startsWith('IMU_STATUS:')) {
      const status = trimmed.slice('IMU_STATUS:'.length);
      logTerminal(`IMU ${status}`, status.includes('READY') ? 'ack' : 'warn', role);
    } else if (trimmed.startsWith('ACK:')) {
      logTerminal(trimmed, 'ack', role);
      if (trimmed.startsWith('ACK:TAKEOFF')) {
        state.isAirborne = true;
        if (window.droneImu) window.droneImu.setAirborne(true);
      } else if (trimmed.startsWith('ACK:LAND') || trimmed.startsWith('ACK:STOP')) {
        state.isAirborne = false;
        if (window.droneImu) window.droneImu.setAirborne(false);
      }
    } else if (trimmed.startsWith('[VIDEO]') || trimmed.startsWith('[WIFI]') || trimmed.startsWith('[BT]')) {
      logTerminal(trimmed, 'ack', role);
    } else if (trimmed.includes('FAIL') || trimmed.includes('Error')) {
      logTerminal(trimmed, 'err', role);
    } else {
      logTerminal(trimmed, 'out', role);
    }
  }

  function appendChunk(buf1, buf2) {
    const merged = new Uint8Array(buf1.length + buf2.length);
    merged.set(buf1, 0);
    merged.set(buf2, buf1.length);
    return merged;
  }

  // ----------------- FPV VIDEO BINARY FRAME RENDERER ----------------- //
  async function renderBtVideoFrame(jpegBytes) {
    if (!jpegBytes || jpegBytes.length < 10) return;
    try {
      const blob = new Blob([jpegBytes], { type: 'image/jpeg' });

      // Automatically engage ESP32 live stream display if on synthetic standby
      if (activeVideoSource === 'synthetic') {
        activeVideoSource = 'drone_bluetooth';
        localStorage.setItem('drone_video_source', 'drone_bluetooth');
        if (selectCameraFeed) selectCameraFeed.value = 'drone_bluetooth';
      }

      if (window.createImageBitmap) {
        try {
          const bmp = await createImageBitmap(blob);
          if (latestFrameBitmap && latestFrameBitmap.close) {
            latestFrameBitmap.close();
          }
          latestFrameBitmap = bmp;
          lastVideoPacketTime = Date.now();
          state.hasLiveVideo = true;
          if (standbyOverlay && !standbyOverlay.classList.contains('hide')) {
            standbyOverlay.classList.add('hide');
          }
          drawVideoFrame();
          return;
        } catch (bitmapErr) {
          // Fall through to Image tag fallback
        }
      }

      const oldUrl = currentBlobUrl;
      currentBlobUrl = URL.createObjectURL(blob);
      fallbackImg.onload = () => {
        lastVideoPacketTime = Date.now();
        state.hasLiveVideo = true;
        if (standbyOverlay && !standbyOverlay.classList.contains('hide')) {
          standbyOverlay.classList.add('hide');
        }
        drawVideoFrame();
        if (oldUrl) URL.revokeObjectURL(oldUrl);
      };
      fallbackImg.onerror = () => {
        if (oldUrl) URL.revokeObjectURL(oldUrl);
      };
      fallbackImg.src = currentBlobUrl;
    } catch (e) {
      console.warn('renderBtVideoFrame error:', e);
    }
  }

  // ----------------- SERIAL STREAM READER & BINARY JPEG PARSER ----------------- //
  async function readSerialStream(conn) {
    if (!conn.port || !conn.port.readable) return;
    try {
      conn.reader = conn.port.readable.getReader();
    } catch (e) {
      logTerminal(`Error acquiring reader for ${conn.role}: ${e.message}`, 'err', conn.role);
      return;
    }

    const textDecoder = new TextDecoder('utf-8');

    function processTextString(str) {
      if (!str) return;
      const lines = str.split('\n');
      for (const l of lines) {
        processSerialLine(l.trim(), conn.role);
      }
    }

    try {
      while (conn.connected && conn.reader) {
        const { value, done } = await conn.reader.read();
        if (done) break;
        if (!value || value.length === 0) continue;

        conn.rxBuffer = appendChunk(conn.rxBuffer, value);

        while (conn.rxBuffer.length > 0) {
          // Check for binary JPEG video magic header pattern: 0xDE, 0xAD, 0xBE, 0xEF
          let magicIdx = -1;
          const searchLen = conn.rxBuffer.length - 4;
          for (let i = 0; i <= searchLen; i++) {
            if (conn.rxBuffer[i] === 0xDE &&
                conn.rxBuffer[i + 1] === 0xAD &&
                conn.rxBuffer[i + 2] === 0xBE &&
                conn.rxBuffer[i + 3] === 0xEF) {
              magicIdx = i;
              break;
            }
          }

          if (magicIdx === -1) {
            // Check for partial header matches at tail (up to 3 bytes)
            let partialHeaderLen = 0;
            if (conn.rxBuffer.length >= 1 && conn.rxBuffer[conn.rxBuffer.length - 1] === 0xDE) {
              partialHeaderLen = 1;
            }
            if (conn.rxBuffer.length >= 2 && conn.rxBuffer[conn.rxBuffer.length - 2] === 0xDE && conn.rxBuffer[conn.rxBuffer.length - 1] === 0xAD) {
              partialHeaderLen = 2;
            }
            if (conn.rxBuffer.length >= 3 && conn.rxBuffer[conn.rxBuffer.length - 3] === 0xDE && conn.rxBuffer[conn.rxBuffer.length - 2] === 0xAD && conn.rxBuffer[conn.rxBuffer.length - 1] === 0xBE) {
              partialHeaderLen = 3;
            }

            const safeLimit = conn.rxBuffer.length - partialHeaderLen;
            const lastNl = conn.rxBuffer.subarray(0, safeLimit).lastIndexOf(10);
            if (lastNl !== -1) {
              const textBytes = conn.rxBuffer.subarray(0, lastNl + 1);
              conn.rxBuffer = conn.rxBuffer.subarray(lastNl + 1);
              processTextString(textDecoder.decode(textBytes));
            } else if (conn.rxBuffer.length > 8192) {
              conn.rxBuffer = conn.rxBuffer.subarray(safeLimit);
            }
            break;
          }

          // If text bytes precede magicIdx, parse them as ASCII line telemetry
          if (magicIdx > 0) {
            const textBytes = conn.rxBuffer.subarray(0, magicIdx);
            conn.rxBuffer = conn.rxBuffer.subarray(magicIdx);
            processTextString(textDecoder.decode(textBytes));
          }

          // Need at least 8 bytes for 4-byte magic + 4-byte length
          if (conn.rxBuffer.length < 8) break;

          // 4 bytes of frame length (Big-Endian)
          const frameLen = ((conn.rxBuffer[4] << 24) >>> 0) +
                           (conn.rxBuffer[5] << 16) +
                           (conn.rxBuffer[6] << 8) +
                           conn.rxBuffer[7];

          if (frameLen <= 0 || frameLen > 200000) {
            // Discard corrupted magic header and resync
            conn.rxBuffer = conn.rxBuffer.subarray(4);
            continue;
          }

          // Check if entire raw JPEG payload has arrived
          if (conn.rxBuffer.length < 8 + frameLen) break;

          // Extract raw JPEG payload bytes and render frame
          const jpegBytes = conn.rxBuffer.slice(8, 8 + frameLen);
          conn.rxBuffer = conn.rxBuffer.subarray(8 + frameLen);
          await renderBtVideoFrame(jpegBytes);
        }
      }
    } catch (e) {
      logTerminal(`Serial read stream note (${conn.role}): ${e.message}`, 'warn', conn.role);
    } finally {
      if (conn.reader) {
        try { conn.reader.releaseLock(); } catch (err) {}
        conn.reader = null;
      }
    }
  }

  // ----------------- SERIAL COMMAND DISPATCHER ----------------- //
  async function sendToWriter(conn, data, priority) {
    if (!conn.writer || !conn.connected) return;

    if (conn.isSending) {
      if (!priority) return;
      let waitCount = 0;
      while (conn.isSending && waitCount < 8) {
        await new Promise(r => setTimeout(r, 20));
        waitCount++;
      }
      if (conn.isSending) return;
    }

    conn.isSending = true;
    try {
      if (conn.writer.ready) {
        await conn.writer.ready;
      }
      if (typeof data === 'string') {
        const encoder = new TextEncoder();
        await conn.writer.write(encoder.encode(data));
      } else if (data instanceof Uint8Array) {
        await conn.writer.write(data);
      }
    } catch (e) {
      const now = Date.now();
      if (now - conn.lastSendErrorLogged > 3500) {
        conn.lastSendErrorLogged = now;
        logTerminal(`Send Error (${conn.role}): ${e.message}`, 'err', conn.role);
      }

      try {
        if (conn.writer) {
          conn.writer.releaseLock();
          conn.writer = null;
        }
      } catch (err) {}

      if (conn.port && conn.port.writable) {
        try {
          conn.writer = conn.port.writable.getWriter();
        } catch (err) {
          disconnectSerial(conn);
        }
      } else {
        disconnectSerial(conn);
      }
    } finally {
      conn.isSending = false;
    }
  }

  async function sendSerialCommand(data, target = 'both', priority = false) {
    if (target === 'master' || target === 'both') {
      if (connMaster.connected) await sendToWriter(connMaster, data, priority);
    }
    if (target === 'slave' || target === 'both') {
      if (connSlave.connected) await sendToWriter(connSlave, data, priority);
    }
  }

  async function sendEsp32Command(data, priority = false) {
    return sendSerialCommand(data, 'both', priority);
  }

  // Terminal Send Action with Target Selection
  function submitTermInput() {
    const val = termInput.value.trim();
    if (!val) return;
    const target = termTarget ? termTarget.value : 'both';
    logTerminal(`TX [${target.toUpperCase()}] > ${val}`, 'normal', target);
    sendSerialCommand(val + '\n', target, true);
    termInput.value = '';
  }

  if (btnTermSend) btnTermSend.addEventListener('click', submitTermInput);
  if (termInput) {
    termInput.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') submitTermInput();
    });
  }

  // ----------------- WEBSOCKET BACKEND RELAY & AUTO-RECONNECT ----------------- //
  let telemetryReconnectTimer = null;
  let videoReconnectTimer = null;
  lastVideoPacketTime = Date.now();

  function initSockets() {
    const loc = window.location;
    const wsProto = loc.protocol === 'https:' ? 'wss:' : 'ws:';

    function connectTelemetry() {
      clearTimeout(telemetryReconnectTimer);
      try {
        telemetryWs = new WebSocket(`${wsProto}//${loc.host}/ws/telemetry`);
        telemetryWs.onopen = () => {
          logTerminal('Telemetry WebSocket linked', 'dim');
        };
        telemetryWs.onmessage = (event) => {
          try {
            const msg = JSON.parse(event.data);
            if (msg.type === 'telemetry') {
              state.connected = !!msg.connected;
              if (droneUdpPill) {
                droneUdpPill.className = state.connected ? 'pill-badge pill-green' : 'pill-badge pill-darkblue';
              }
              if (droneUdpText) {
                droneUdpText.textContent = `DRONE UDP :${msg.udp_port || '8090'} (${state.connected ? 'ONLINE' : 'STANDBY'})`;
              }

              // Store backend telemetry flags in state
              if (msg.is_fast_fly) state.is_fast_fly = true;
              state.is_fast_drop = !!msg.is_fast_drop;
              state.is_emergency_stop = !!msg.is_emergency_stop;
              state.is_gyro_correction = !!msg.is_gyro_correction;
              state.is_no_head_mode = !!msg.is_no_head_mode;
              state.is_fixed_height = msg.is_fixed_height !== undefined ? !!msg.is_fixed_height : true;
              state.gear = msg.gear || 2;
              state.packets_sent = msg.packets_sent || 0;
              state.packets_received = msg.packets_received || 0;
              state.device_type = msg.device_type || 'GL-21B';

              // If user is not currently active on keys/joysticks, sync stick values from backend
              if (state.axisThrottle === 0 && state.axisYaw === 0 && state.axisPitch === 0 && state.axisRoll === 0 && !window.missionRunner?.isRunning) {
                if (typeof msg.roll === 'number') state.roll = msg.roll;
                if (typeof msg.pitch === 'number') state.pitch = msg.pitch;
                if (typeof msg.throttle === 'number') state.throttle = msg.throttle;
                if (typeof msg.yaw === 'number') state.yaw = msg.yaw;
              }

              if (msg.hardware_imu && window.droneImu) {
                window.droneImu.injectHardwareTelemetry(msg.hardware_imu);
              }
            }
          } catch (e) {}
        };
        telemetryWs.onclose = () => {
          telemetryReconnectTimer = setTimeout(connectTelemetry, 1500);
        };
        telemetryWs.onerror = () => {
          try { telemetryWs.close(); } catch (e) {}
        };
      } catch (e) {
        telemetryReconnectTimer = setTimeout(connectTelemetry, 2000);
      }
    }

    function connectVideo() {
      clearTimeout(videoReconnectTimer);
      try {
        videoWs = new WebSocket(`${wsProto}//${loc.host}/ws/video`);
        videoWs.binaryType = 'blob';
        videoWs.onopen = () => {
          logTerminal('Live Video WebSocket linked', 'dim');
        };
        videoWs.onmessage = async (event) => {
          if (activeVideoSource === 'webcam' || activeVideoSource === 'drone_bluetooth') return;

          if (window.createImageBitmap) {
            try {
              const bmp = await createImageBitmap(event.data);
              if (latestFrameBitmap && latestFrameBitmap.close) {
                latestFrameBitmap.close();
              }
              latestFrameBitmap = bmp;
              lastVideoPacketTime = Date.now();
              state.hasLiveVideo = true;
              if (standbyOverlay && !standbyOverlay.classList.contains('hide')) {
                standbyOverlay.classList.add('hide');
              }
              drawVideoFrame();
              return;
            } catch (err) {}
          }

          // Fallback to Image element
          try {
            const oldUrl = currentBlobUrl;
            currentBlobUrl = URL.createObjectURL(event.data);
            fallbackImg.onload = () => {
              lastVideoPacketTime = Date.now();
              state.hasLiveVideo = true;
              if (standbyOverlay && !standbyOverlay.classList.contains('hide')) {
                standbyOverlay.classList.add('hide');
              }
              drawVideoFrame();
              if (oldUrl) URL.revokeObjectURL(oldUrl);
            };
            fallbackImg.src = currentBlobUrl;
          } catch (e) {}
        };
        videoWs.onclose = () => {
          videoReconnectTimer = setTimeout(connectVideo, 1200);
        };
        videoWs.onerror = () => {
          try { videoWs.close(); } catch (e) {}
        };
      } catch (e) {
        videoReconnectTimer = setTimeout(connectVideo, 2000);
      }
    }

    connectTelemetry();
    connectVideo();
  }

  // ----------------- VIDEO FEED & ROTATION ENGINE ----------------- //
  let videoRotation = parseInt(localStorage.getItem('drone_video_rotation') || '0', 10) || 0;
  let activeVideoSource = localStorage.getItem('drone_video_source') || 'drone_bluetooth';
  let webcamStream = null;
  let webcamVideoElement = null;
  let webcamAnimFrame = null;

  let fpvTick = 0;

  function drawVideoFrame() {
    if (!videoCanvas) return;
    fpvTick += 0.016;

    try {
      const hasLiveStream = latestFrameBitmap && (Date.now() - lastVideoPacketTime < 2500);
      const isWebcam = (activeVideoSource === 'webcam' && webcamVideoElement && webcamVideoElement.readyState >= 2);

      // If activeVideoSource is drone_bluetooth and no live frames arriving yet, render clean standby screen
      if (activeVideoSource === 'drone_bluetooth' && !hasLiveStream) {
        if (videoCanvas.width !== 640 || videoCanvas.height !== 360) {
          videoCanvas.width = 640;
          videoCanvas.height = 360;
        }
        const ctx = videoCanvas.getContext('2d');
        ctx.fillStyle = '#080c14';
        ctx.fillRect(0, 0, 640, 360);

        // Tech grid
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.04)';
        ctx.lineWidth = 1;
        for (let x = 40; x < 640; x += 40) {
          ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, 360); ctx.stroke();
        }
        for (let y = 30; y < 360; y += 30) {
          ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(640, y); ctx.stroke();
        }

        // Reticle
        ctx.strokeStyle = 'rgba(6, 182, 212, 0.4)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(320, 150, 26, 0, Math.PI * 2);
        ctx.stroke();

        ctx.fillStyle = '#06b6d4';
        ctx.font = '600 13px Inter, monospace';
        ctx.textAlign = 'center';
        ctx.fillText('ESP32 BLUETOOTH FPV — STANDBY', 320, 195);

        ctx.fillStyle = 'rgba(255, 255, 255, 0.6)';
        ctx.font = '11.5px Inter, sans-serif';
        ctx.fillText('Awaiting Drone Wi-Fi Connection...', 320, 220);

        ctx.fillStyle = 'rgba(255, 255, 255, 0.35)';
        ctx.font = '10.5px Inter, sans-serif';
        ctx.fillText('Power ON your drone, or type SSID:<name> in terminal', 320, 240);
        return;
      }

      // If activeVideoSource is synthetic OR no live camera frames arriving, render high-fidelity synthetic FPV HUD
      if (activeVideoSource === 'synthetic' || (!hasLiveStream && !isWebcam)) {
        if (videoCanvas.width !== 640 || videoCanvas.height !== 360) {
          videoCanvas.width = 640;
          videoCanvas.height = 360;
        }
        DroneHUD.renderSyntheticFPV(videoCanvas, state, window.droneImu?.currentIMU, fpvTick);
        return;
      }

      const ctx = videoCanvas.getContext('2d');
      const source = isWebcam ? webcamVideoElement : (latestFrameBitmap || fallbackImg);
      if (!source) {
        DroneHUD.renderSyntheticFPV(videoCanvas, state, window.droneImu?.currentIMU, fpvTick);
        return;
      }

      const rawW = source.videoWidth || source.naturalWidth || source.width || 1280;
      const rawH = source.videoHeight || source.naturalHeight || source.height || 720;
      if (rawW <= 0 || rawH <= 0) {
        DroneHUD.renderSyntheticFPV(videoCanvas, state, window.droneImu?.currentIMU, fpvTick);
        return;
      }

      const isRotated90 = (videoRotation === 90 || videoRotation === 270);
      const canvasW = isRotated90 ? rawH : rawW;
      const canvasH = isRotated90 ? rawW : rawH;

      if (videoCanvas.width !== canvasW || videoCanvas.height !== canvasH) {
        videoCanvas.width = canvasW;
        videoCanvas.height = canvasH;
      }

      ctx.save();
      ctx.imageSmoothingEnabled = true;
      ctx.imageSmoothingQuality = 'medium';

      if (videoRotation === 0) {
        ctx.drawImage(source, 0, 0, canvasW, canvasH);
      } else {
        ctx.fillStyle = '#000000';
        ctx.fillRect(0, 0, canvasW, canvasH);
        ctx.translate(canvasW / 2, canvasH / 2);
        ctx.rotate((videoRotation * Math.PI) / 180);
        ctx.drawImage(source, -rawW / 2, -rawH / 2, rawW, rawH);
      }
      ctx.restore();
    } catch (err) {
      console.warn('drawVideoFrame error:', err);
      try {
        DroneHUD.renderSyntheticFPV(videoCanvas, state, window.droneImu?.currentIMU, fpvTick);
      } catch (e) {}
    }
  }

  // Continuous 60 FPS Video & Synthetic HUD Render Loop
  function videoLoop() {
    drawVideoFrame();
    requestAnimationFrame(videoLoop);
  }
  requestAnimationFrame(videoLoop);

  async function startWebcamFeed() {
    stopWebcamFeed();
    try {
      webcamVideoElement = document.createElement('video');
      webcamVideoElement.setAttribute('autoplay', '');
      webcamVideoElement.setAttribute('muted', '');
      webcamVideoElement.setAttribute('playsinline', '');
      
      webcamStream = await navigator.mediaDevices.getUserMedia({
        video: { width: { ideal: 1280 }, height: { ideal: 720 } }
      });
      webcamVideoElement.srcObject = webcamStream;
      await webcamVideoElement.play();

      state.hasLiveVideo = true;
      if (standbyOverlay) standbyOverlay.classList.add('hide');

      function loop() {
        if (activeVideoSource === 'webcam' && webcamVideoElement && webcamVideoElement.readyState >= 2) {
          drawVideoFrame();
          webcamAnimFrame = requestAnimationFrame(loop);
        }
      }
      loop();
      logTerminal('Local Webcam / USB FPV Receiver active', 'ack');
    } catch (err) {
      logTerminal(`Camera access error: ${err.message}`, 'err');
      alert(`Could not start local camera stream: ${err.message}`);
      if (selectCameraFeed) selectCameraFeed.value = 'drone_rtsp';
      activeVideoSource = 'drone_rtsp';
      localStorage.setItem('drone_video_source', 'drone_rtsp');
    }
  }

  function stopWebcamFeed() {
    if (webcamAnimFrame) {
      cancelAnimationFrame(webcamAnimFrame);
      webcamAnimFrame = null;
    }
    if (webcamStream) {
      webcamStream.getTracks().forEach(t => t.stop());
      webcamStream = null;
    }
    if (webcamVideoElement) {
      webcamVideoElement.srcObject = null;
      webcamVideoElement = null;
    }
  }

  async function applyCameraSource(sourceKey, customUrl = null) {
    activeVideoSource = sourceKey;
    localStorage.setItem('drone_video_source', sourceKey);
    if (selectCameraFeed) selectCameraFeed.value = sourceKey;

    if (sourceKey === 'webcam') {
      startWebcamFeed();
      if (standbyStreamUrl) standbyStreamUrl.textContent = 'Active Feed: Local Browser Webcam / USB FPV Dongle';
      return;
    }

    // Stop webcam when using network feeds
    stopWebcamFeed();

    let targetUrl = '';
    if (sourceKey === 'drone_bluetooth') {
      targetUrl = 'bluetooth://ESP32_Drone';
      if (standbyStreamUrl) standbyStreamUrl.textContent = 'Active Feed: ESP32 FPV Video Stream (USB COM9 / Bluetooth)';
    } else if (sourceKey === 'drone_rtsp') {
      targetUrl = 'rtsp://192.168.1.1:7070/webcam';
      if (standbyStreamUrl) standbyStreamUrl.textContent = 'Active Feed: Direct Drone RTSP (Requires Laptop on Drone Wi-Fi)';
    } else if (sourceKey === 'drone_http') {
      targetUrl = 'http://192.168.1.1:8080/?action=stream';
      if (standbyStreamUrl) standbyStreamUrl.textContent = 'Active Feed: Drone HTTP MJPEG (Port 8080)';
    } else if (sourceKey === 'synthetic') {
      targetUrl = 'synthetic';
    } else if (sourceKey === 'custom') {
      targetUrl = customUrl || localStorage.getItem('drone_rtsp_url') || 'rtsp://192.168.1.1:7070/webcam';
    }

    state.rtspUrl = targetUrl;
    localStorage.setItem('drone_rtsp_url', targetUrl);
    if (standbyStreamUrl) standbyStreamUrl.textContent = `Target Feed: ${targetUrl}`;

    // Dispatch to Node.js Backend over Telemetry WS and HTTP Config
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ rtsp_url: targetUrl }));
    }
    fetch('/api/config', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ rtsp_url: targetUrl })
    }).catch(() => {});

    logTerminal(`Camera feed switched to: ${sourceKey} (${targetUrl})`, 'ack');
  }

  initSockets();

  // ----------------- UNIFIED FLIGHT COMMAND DISPATCHER ----------------- //
  let lastBtStickTime = 0;
  let lastBtRoll = 128, lastBtPitch = 128, lastBtThrottle = 128, lastBtYaw = 128;

  function triggerSwarmTakeoff() {
    sendSerialCommand('T\n', 'both', true);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'takeoff' }));
    }
    state.isAirborne = true;
    if (window.droneImu) window.droneImu.setAirborne(true);
    logTerminal('TX > SWARM TAKEOFF [T]', 'ack');
  }

  function triggerSwarmLand() {
    sendSerialCommand('L\n', 'both', true);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'land' }));
    }
    state.isAirborne = false;
    if (window.droneImu) window.droneImu.setAirborne(false);
    logTerminal('TX > SWARM LAND [L]', 'ack');
  }

  function triggerSwarmEmergency() {
    sendSerialCommand('S\n', 'both', true);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'emergency_stop' }));
    }
    state.isAirborne = false;
    if (window.droneImu) window.droneImu.setAirborne(false);
    logTerminal('TX > SWARM EMERGENCY STOP [S]', 'err');
  }

  function triggerSwarmCalibrate() {
    sendSerialCommand('G\n', 'both', true);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'calibrate_gyro' }));
    }
    logTerminal('TX > SWARM GYRO CALIBRATION [G]', 'ack');
  }

  function triggerStatusQuery() {
    sendSerialCommand('P\n', 'both', true);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'status_query' }));
    }
    logTerminal('TX > STATUS QUERY [P]', 'ack');
  }

  function toggleSwarmSync() {
    sendSerialCommand('M\n', 'both', true);
    setSwarmSyncState(!swarmSyncEnabled);
    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify({ action: 'swarm_sync', enabled: swarmSyncEnabled }));
    }
    logTerminal(`TX > SWARM SYNC TOGGLE [M] (Now: ${swarmSyncEnabled ? 'ENABLED' : 'DISABLED'})`, 'ack');
  }

  function dispatchFlightCommand(payload) {
    if (!payload) return;

    if (payload.action === 'takeoff') {
      triggerSwarmTakeoff();
      return;
    } else if (payload.action === 'land') {
      triggerSwarmLand();
      return;
    } else if (payload.action === 'emergency_stop') {
      triggerSwarmEmergency();
      return;
    } else if (payload.action === 'calibrate_gyro') {
      triggerSwarmCalibrate();
      return;
    } else if (payload.action === 'status_query') {
      triggerStatusQuery();
      return;
    } else if (payload.action === 'swarm_sync') {
      toggleSwarmSync();
      return;
    } else if (payload.action === 'handshake') {
      sendSerialCommand('H\n', 'both', true);
      logTerminal('TX > HANDSHAKE [H]', 'out');
    }

    // Stick or other continuous actions
    if (payload.action === 'stick') {
      if (typeof payload.roll === 'number') state.roll = payload.roll;
      if (typeof payload.pitch === 'number') state.pitch = payload.pitch;
      if (typeof payload.throttle === 'number') state.throttle = payload.throttle;
      if (typeof payload.yaw === 'number') state.yaw = payload.yaw;

      if (connMaster.connected || connSlave.connected) {
        const r = payload.roll !== undefined ? payload.roll : 128;
        const p = payload.pitch !== undefined ? payload.pitch : 128;
        const t = payload.throttle !== undefined ? payload.throttle : 128;
        const y = payload.yaw !== undefined ? payload.yaw : 128;

        const now = Date.now();
        const stickChanged = (r !== lastBtRoll || p !== lastBtPitch || t !== lastBtThrottle || y !== lastBtYaw);
        
        // Rate-limit stick frames over serial: send when sticks change, or 5 Hz heartbeat
        if (stickChanged || (now - lastBtStickTime >= 200)) {
          lastBtStickTime = now;
          lastBtRoll = r;
          lastBtPitch = p;
          lastBtThrottle = t;
          lastBtYaw = y;
          const cs = (r ^ p ^ t ^ y) & 0xFF;
          const pkt = new Uint8Array([0x66, r, p, t, y, 0x00, cs, 0x99]);
          sendSerialCommand(pkt, 'both', false);
        }
      }
    }

    if (telemetryWs && telemetryWs.readyState === WebSocket.OPEN) {
      telemetryWs.send(JSON.stringify(payload));
    }
  }

  // Expose globally for MissionRunner
  window.droneDispatchFlightCommand = dispatchFlightCommand;

  // ----------------- 25Hz ACTIVE FLIGHT LOOP & TELEMETRY UI ----------------- //
  setInterval(() => {
    state.heartbeatCounter++;
    if (heartbeatText) {
      heartbeatText.textContent = `25Hz HEARTBEAT #${state.heartbeatCounter % 1000}`;
    }

    // Check peer timeout: if no fresh slave packet for > 4.5 seconds, mark offline
    if (slaveDrone.lastSeen > 0 && (Date.now() - slaveDrone.lastSeen > 4500)) {
      setEspNowPeerOnline(0);
    }

    // Compute raw values
    const deadzone = (v) => Math.abs(v) < 0.05 ? 0 : v;
    const cleanThrottle = deadzone(state.axisThrottle);
    const cleanYaw = deadzone(state.axisYaw);
    const cleanPitch = deadzone(state.axisPitch);
    const cleanRoll = deadzone(state.axisRoll);

    if (!window.missionRunner?.isRunning) {
      // Dynamic speed gear scaling according to protocol spec: Gear 1 (30%): 40, Gear 2 (60%): 60, Gear 3 (100%): 127
      const halfLen = state.gear === 1 ? 40 : state.gear === 3 ? 127 : 60;
      state.roll = Math.max(1, Math.min(255, Math.round(128 + (cleanRoll * halfLen))));
      state.pitch = Math.max(1, Math.min(255, Math.round(128 + (cleanPitch * halfLen))));
      state.throttle = Math.max(0, Math.min(255, Math.round(128 + (cleanThrottle * 127))));
      state.yaw = Math.max(1, Math.min(255, Math.round(128 + (cleanYaw * 127))));

      // Send continuous 25Hz stick frame
      dispatchFlightCommand({
        action: 'stick',
        roll: state.roll,
        pitch: state.pitch,
        throttle: state.throttle,
        yaw: state.yaw
      });
    }

    // Dynamic flight state detection for manual control, simulation, and autonomous missions:
    const isMovingStick = (Math.abs(cleanPitch) > 0.05 || Math.abs(cleanRoll) > 0.05 || Math.abs(cleanYaw) > 0.05);
    const isApplyingThrottle = (cleanThrottle > 0.05 || state.throttle > 135);

    if ((state.is_fast_fly || isApplyingThrottle || window.missionRunner?.isRunning) && !state.is_fast_drop && !state.is_emergency_stop) {
      if (!state.isAirborne) {
        state.isAirborne = true;
        if (window.droneImu) window.droneImu.setAirborne(true);
      }
    } else if (state.is_fast_drop || state.is_emergency_stop || (state.axisThrottle < -0.85 && state.throttle <= 20)) {
      if (state.isAirborne) {
        state.isAirborne = false;
        if (window.droneImu) window.droneImu.setAirborne(false);
      }
    }

    if (armedStatusBadge) {
      if (state.isAirborne) {
        armedStatusBadge.className = 'badge-armed';
        armedStatusBadge.textContent = 'ARMED / FLYING';
      } else {
        armedStatusBadge.className = 'badge-disarmed';
        armedStatusBadge.textContent = 'DISARMED';
      }
    }

    // Feed state to DroneIMULogger (authoritative 25Hz physics source)
    if (window.droneImu) {
      window.droneImu.update({
        roll: state.roll,
        pitch: state.pitch,
        throttle: state.throttle,
        yaw: state.yaw,
        is_airborne: state.isAirborne,
        is_fast_fly: state.is_fast_fly,
        is_fast_drop: state.is_fast_drop,
        is_emergency_stop: state.is_emergency_stop,
        is_gyro_correction: state.is_gyro_correction,
        is_no_head_mode: state.is_no_head_mode,
        is_fixed_height: state.is_fixed_height,
        gear: state.gear,
        packets_sent: state.packets_sent,
        packets_received: state.packets_received,
        device_type: state.device_type
      });
    }

    // Update UI Metrics from physical IMU state or simulation
    const thrPct = Math.round((state.throttle / 255) * 100);
    const hasLiveMasterImu = masterDrone.lastSeen > 0 && (Date.now() - masterDrone.lastSeen < 2500);
    const rollAngle = hasLiveMasterImu ? masterDrone.roll : (window.droneImu ? window.droneImu.currentIMU.rollDeg : parseFloat(((state.roll - 128) * (28.5 / 127.0)).toFixed(1)));
    const pitchAngle = hasLiveMasterImu ? masterDrone.pitch : (window.droneImu ? window.droneImu.currentIMU.pitchDeg : parseFloat(((state.pitch - 128) * (28.5 / 127.0)).toFixed(1)));
    const yawHeading = hasLiveMasterImu ? masterDrone.yaw : (window.droneImu ? window.droneImu.currentIMU.yawDeg : Math.round((state.yaw - 128) * (180.0 / 127.0)));

    if (dispThrottlePct) dispThrottlePct.textContent = `${thrPct}%`;
    if (dispThrottleRaw) dispThrottleRaw.textContent = `RAW: ${state.throttle}`;
    if (dispPitchDeg) dispPitchDeg.textContent = `${pitchAngle > 0 ? '+' : ''}${pitchAngle.toFixed(1)}°`;
    if (dispPitchRaw) dispPitchRaw.textContent = `RAW: ${state.pitch}`;
    if (dispRollDeg) dispRollDeg.textContent = `${rollAngle > 0 ? '+' : ''}${rollAngle.toFixed(1)}°`;
    if (dispRollRaw) dispRollRaw.textContent = `RAW: ${state.roll}`;
    if (dispYawDeg) dispYawDeg.textContent = `${yawHeading.toFixed(1)}°`;
    if (dispYawRaw) dispYawRaw.textContent = `RAW: ${state.yaw}`;

    if (hudPitchRollTag) hudPitchRollTag.textContent = `PITCH: ${pitchAngle.toFixed(1)}° | ROLL: ${rollAngle.toFixed(1)}°`;
    if (hudThrTag) hudThrTag.textContent = `THR: ${thrPct}%`;

    // Render Master Node 1 Artificial Horizon Sphere
    DroneHUD.renderAttitudeSphere(attitudeCanvasMaster, rollAngle, pitchAngle);
    if (attitudeCanvas) DroneHUD.renderAttitudeSphere(attitudeCanvas, rollAngle, pitchAngle);

    // Render Slave Node 2 Artificial Horizon Sphere
    DroneHUD.renderAttitudeSphere(attitudeCanvasSlave, slaveDrone.roll, slaveDrone.pitch);

    // Refresh Gauges & Relative Kinematics UI
    updateMasterUI();
    updateSlaveUI();
    updateRelativeKinematicsUI();
    updateAppliedThrustUI();
  }, 40);

  // ----------------- ACTION BUTTON EVENTS ----------------- //
  if (btnTakeoff) btnTakeoff.addEventListener('click', triggerSwarmTakeoff);
  if (btnLand) btnLand.addEventListener('click', triggerSwarmLand);
  if (btnEmergency) btnEmergency.addEventListener('click', triggerSwarmEmergency);
  if (btnCalibrate) btnCalibrate.addEventListener('click', triggerSwarmCalibrate);
  if (btnStatusQuery) btnStatusQuery.addEventListener('click', triggerStatusQuery);
  if (btnHandshake) btnHandshake.addEventListener('click', () => dispatchFlightCommand({ action: 'handshake' }));

  if (btnSwarmTakeoff) btnSwarmTakeoff.addEventListener('click', triggerSwarmTakeoff);
  if (btnSwarmLand) btnSwarmLand.addEventListener('click', triggerSwarmLand);
  if (btnSwarmEmergency) btnSwarmEmergency.addEventListener('click', triggerSwarmEmergency);
  if (btnSwarmCalibrate) btnSwarmCalibrate.addEventListener('click', triggerSwarmCalibrate);
  if (btnToggleSwarmSync) btnToggleSwarmSync.addEventListener('click', toggleSwarmSync);

  if (btnBtTakeoff) btnBtTakeoff.addEventListener('click', triggerSwarmTakeoff);
  if (btnBtLand) btnBtLand.addEventListener('click', triggerSwarmLand);
  if (btnBtStop) btnBtStop.addEventListener('click', triggerSwarmEmergency);
  if (btnBtPing) btnBtPing.addEventListener('click', triggerStatusQuery);
  updateBridgeControlAvailability();

  // Thrust Unit Selector Listeners
  if (btnThrustUnitPct) btnThrustUnitPct.addEventListener('click', () => setThrustUnit('pct'));
  if (btnThrustUnitGf) btnThrustUnitGf.addEventListener('click', () => setThrustUnit('gf'));
  if (btnThrustUnitN) btnThrustUnitN.addEventListener('click', () => setThrustUnit('n'));
  if (btnThrustUnitTwr) btnThrustUnitTwr.addEventListener('click', () => setThrustUnit('twr'));
  setThrustUnit(thrustUnit);

  // ----------------- VIRTUAL JOYSTICKS ----------------- //
  new VirtualJoystick('leftJoystickWrapper', 'leftJoystickNipple', (x, y) => {
    state.axisYaw = x;
    state.axisThrottle = y;
  });

  new VirtualJoystick('rightJoystickWrapper', 'rightJoystickNipple', (x, y) => {
    state.axisRoll = x;
    state.axisPitch = y;
  });

  // ----------------- KEYBOARD FLIGHT CONTROLS ----------------- //
  const keyState = {};
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA' || e.target.tagName === 'SELECT') return;
    keyState[e.code] = true;

    if (e.code === 'KeyT') {
      e.preventDefault();
      triggerSwarmTakeoff();
    } else if (e.code === 'KeyL') {
      e.preventDefault();
      triggerSwarmLand();
    } else if (e.code === 'Space' || e.code === 'Escape' || e.code === 'KeyS') {
      e.preventDefault();
      triggerSwarmEmergency();
    } else if (e.code === 'KeyG' || e.code === 'KeyC') {
      e.preventDefault();
      triggerSwarmCalibrate();
    } else if (e.code === 'KeyP') {
      e.preventDefault();
      triggerStatusQuery();
    } else if (e.code === 'KeyM') {
      e.preventDefault();
      toggleSwarmSync();
    } else if (e.code === 'KeyH') {
      e.preventDefault();
      dispatchFlightCommand({ action: 'handshake' });
    } else if (e.code === 'KeyI' && imuModal) {
      imuModal.classList.toggle('hide');
    } else if (e.code === 'KeyE' && window.droneImu) {
      window.droneImu.downloadCSV();
    }

    processKeyboardAxes();
  });

  window.addEventListener('keyup', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA' || e.target.tagName === 'SELECT') return;
    keyState[e.code] = false;
    processKeyboardAxes();
  });

  function processKeyboardAxes() {
    let kt = 0, ky = 0, kp = 0, kr = 0;
    if (keyState['KeyW']) kt += 1.0;
    if (keyState['KeyS']) kt -= 1.0;
    if (keyState['KeyA']) ky -= 1.0;
    if (keyState['KeyD']) ky += 1.0;

    if (keyState['ArrowUp']) kp += 1.0;
    if (keyState['ArrowDown']) kp -= 1.0;
    if (keyState['ArrowLeft']) kr -= 1.0;
    if (keyState['ArrowRight']) kr += 1.0;

    state.axisThrottle = kt;
    state.axisYaw = ky;
    state.axisPitch = kp;
    state.axisRoll = kr;
  }

  // ----------------- MODALS MANAGEMENT ----------------- //
  if (btnEsp32Setup) btnEsp32Setup.addEventListener('click', () => connectionModal.classList.remove('hide'));
  if (btnCloseConnectionModal) btnCloseConnectionModal.addEventListener('click', () => connectionModal.classList.add('hide'));

  if (btnSelectWifiMode) {
    btnSelectWifiMode.addEventListener('click', () => {
      state.connectionMode = 'wifi';
      localStorage.setItem('drone_link_mode', 'wifi');
      cardWifiMode.classList.add('active');
      cardBtMode.classList.remove('active');
      connectionModal.classList.add('hide');
      updateBridgeControlAvailability();
      logTerminal('Switched to Direct Wi-Fi Connection Mode', 'normal');
    });
  }

  if (btnSelectBtMode) {
    btnSelectBtMode.addEventListener('click', () => {
      state.connectionMode = 'bluetooth';
      localStorage.setItem('drone_link_mode', 'bluetooth');
      cardBtMode.classList.add('active');
      cardWifiMode.classList.remove('active');
      connectionModal.classList.add('hide');
      updateBridgeControlAvailability();
      logTerminal('Switched to ESP32 Bluetooth Bridge Mode', 'normal');
    });
  }

  if (btnImuStudio && imuModal) btnImuStudio.addEventListener('click', () => imuModal.classList.remove('hide'));
  if (btnCloseImu && imuModal) btnCloseImu.addEventListener('click', () => imuModal.classList.add('hide'));
  if (btnOpenImuFromCockpit && imuModal) btnOpenImuFromCockpit.addEventListener('click', () => imuModal.classList.remove('hide'));
  if (btnCockpitExportCsv && window.droneImu) btnCockpitExportCsv.addEventListener('click', () => window.droneImu.downloadCSV('current'));
  if (btnExportExcelHeader && window.droneImu) btnExportExcelHeader.addEventListener('click', () => window.droneImu.downloadCSV('current'));
  
  const btnCockpitResetLogs = document.getElementById('btnCockpitResetLogs');
  if (btnCockpitResetLogs && window.droneImu) {
    btnCockpitResetLogs.addEventListener('click', () => {
      window.droneImu.clearLogs();
      logTerminal('Flight log buffer wiped and reset to 0.0', 'success');
    });
  }

  if (btnMissions && missionModal) btnMissions.addEventListener('click', () => missionModal.classList.remove('hide'));
  if (btnCloseMission && missionModal) btnCloseMission.addEventListener('click', () => missionModal.classList.add('hide'));

  if (btnGuide && guideModal) btnGuide.addEventListener('click', () => guideModal.classList.remove('hide'));
  if (btnCloseGuide && guideModal) btnCloseGuide.addEventListener('click', () => guideModal.classList.add('hide'));

  if (btnOpenStream) {
    btnOpenStream.addEventListener('click', () => {
      if (standbyOverlay) standbyOverlay.classList.toggle('hide');
    });
  }

  // Snapshot Photo Capture Handler
  function capturePhoto() {
    if (!videoCanvas) return;
    try {
      if (videoFlashOverlay) {
        videoFlashOverlay.classList.add('flash');
        setTimeout(() => videoFlashOverlay.classList.remove('flash'), 150);
      }

      const dataUrl = videoCanvas.toDataURL('image/jpeg', 0.95);
      const link = document.createElement('a');
      const now = new Date();
      const pad = (n, l = 2) => String(n).padStart(l, '0');
      const ts = `${now.getFullYear()}${pad(now.getMonth()+1)}${pad(now.getDate())}_${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
      link.href = dataUrl;
      link.download = `drone_snapshot_${ts}.jpg`;
      document.body.appendChild(link);
      link.click();
      document.body.removeChild(link);
      logTerminal(`Photo snapshot captured: drone_snapshot_${ts}.jpg`, 'ack');
    } catch (e) {
      logTerminal(`Snapshot capture error: ${e.message}`, 'err');
    }
  }

  if (btnCapturePhoto) btnCapturePhoto.addEventListener('click', capturePhoto);

  // Video Recording Handler
  let mediaRecorder = null;
  let recordedChunks = [];
  let isRecordingVideo = false;

  function toggleVideoRecording() {
    if (!videoCanvas) return;

    if (!isRecordingVideo) {
      try {
        const stream = videoCanvas.captureStream(30);
        recordedChunks = [];
        const mimeType = MediaRecorder.isTypeSupported('video/webm;codecs=vp9') ? 'video/webm;codecs=vp9' : 'video/webm';
        mediaRecorder = new MediaRecorder(stream, { mimeType });

        mediaRecorder.ondataavailable = (event) => {
          if (event.data && event.data.size > 0) {
            recordedChunks.push(event.data);
          }
        };

        mediaRecorder.onstop = () => {
          const blob = new Blob(recordedChunks, { type: 'video/webm' });
          const url = URL.createObjectURL(blob);
          const link = document.createElement('a');
          const now = new Date();
          const pad = (n, l = 2) => String(n).padStart(l, '0');
          const ts = `${now.getFullYear()}${pad(now.getMonth()+1)}${pad(now.getDate())}_${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
          link.href = url;
          link.download = `drone_flight_video_${ts}.webm`;
          document.body.appendChild(link);
          link.click();
          document.body.removeChild(link);
          URL.revokeObjectURL(url);
          logTerminal(`Video recording saved: drone_flight_video_${ts}.webm`, 'ack');
        };

        mediaRecorder.start(250);
        isRecordingVideo = true;
        if (btnRecordVideo) {
          btnRecordVideo.classList.add('recording');
          btnRecordVideo.setAttribute('title', 'Stop Recording Video (Recording Active)');
        }
        logTerminal('Video recording started [LIVE]', 'ack');
      } catch (err) {
        logTerminal(`Could not start video recording: ${err.message}`, 'err');
      }
    } else {
      if (mediaRecorder && mediaRecorder.state !== 'inactive') {
        mediaRecorder.stop();
      }
      isRecordingVideo = false;
      if (btnRecordVideo) {
        btnRecordVideo.classList.remove('recording');
        btnRecordVideo.setAttribute('title', 'Start / Stop Video Recording');
      }
    }
  }

  if (btnRecordVideo) btnRecordVideo.addEventListener('click', toggleVideoRecording);

  // Video Rotation Button Handler
  if (rotateAngleLabel) rotateAngleLabel.textContent = `${videoRotation}°`;
  if (btnRotateStream) {
    btnRotateStream.addEventListener('click', () => {
      videoRotation = (videoRotation + 90) % 360;
      localStorage.setItem('drone_video_rotation', videoRotation);
      if (rotateAngleLabel) rotateAngleLabel.textContent = `${videoRotation}°`;
      btnRotateStream.setAttribute('title', `Rotate Video 90° Clockwise (Current: ${videoRotation}°)`);
      drawVideoFrame();
      logTerminal(`Camera stream rotated to ${videoRotation}°`, 'ack');
    });
  }

  // Dual Camera Lens Toggle Handler (Front vs Bottom Downward Camera)
  const btnToggleCameraLens = document.getElementById('btnToggleCameraLens');
  const cameraLensLabel = document.getElementById('cameraLensLabel');
  let currentCameraId = 1; // 1 = Front FPV, 2 = Bottom Downward Optical Flow

  if (btnToggleCameraLens) {
    btnToggleCameraLens.addEventListener('click', () => {
      currentCameraId = currentCameraId === 1 ? 2 : 1;
      const isBottom = currentCameraId === 2;
      if (cameraLensLabel) {
        cameraLensLabel.textContent = isBottom ? 'BOTTOM CAM' : 'FRONT CAM';
      }
      btnToggleCameraLens.className = isBottom ? 'btn-slate btn-highlight btn-xs' : 'btn-slate btn-xs';

      // Send UDP [0x06, camera_id] command to drone via backend
      dispatchFlightCommand({ action: 'switch_camera', camera_id: currentCameraId });
      logTerminal(`Switched to: ${isBottom ? 'BOTTOM (Downward Facing Camera)' : 'FRONT (Primary FPV Camera)'}`, 'ack');
    });
  }

  // Camera Feed Selector Handler
  if (selectCameraFeed) {
    selectCameraFeed.value = activeVideoSource;
    selectCameraFeed.addEventListener('change', (e) => {
      const chosen = e.target.value;
      if (chosen === 'custom') {
        const prev = localStorage.getItem('drone_rtsp_url') || state.rtspUrl || 'rtsp://192.168.1.1:7070/webcam';
        const entered = prompt('Enter Custom Video Stream URL (RTSP or HTTP):', prev);
        if (entered && entered.trim()) {
          applyCameraSource('custom', entered.trim());
        } else {
          selectCameraFeed.value = activeVideoSource;
        }
      } else {
        applyCameraSource(chosen);
      }
    });
  }

  // Initial startup for active video source if webcam was persisted
  if (activeVideoSource === 'webcam') {
    startWebcamFeed();
  }

  window.addEventListener('resize', () => {
    drawVideoFrame();
  });

  if (btnSaveConfig) {
    btnSaveConfig.addEventListener('click', () => {
      state.droneIp = cfgDroneIp.value.trim();
      state.udpPort = cfgUdpPort.value.trim();
      state.rtspUrl = cfgRtspUrl.value.trim();
      localStorage.setItem('drone_ip', state.droneIp);
      localStorage.setItem('drone_udp_port', state.udpPort);
      localStorage.setItem('drone_rtsp_url', state.rtspUrl);
      logTerminal(`Settings updated: Drone IP ${state.droneIp}:${state.udpPort}`, 'ack');
      settingsModal.classList.add('hide');
    });
  }

  // Resize attitude spheres initially
  if (attitudeCanvasMaster) {
    attitudeCanvasMaster.width = 220;
    attitudeCanvasMaster.height = 220;
  }
  if (attitudeCanvasSlave) {
    attitudeCanvasSlave.width = 220;
    attitudeCanvasSlave.height = 220;
  }
  if (attitudeCanvas) {
    attitudeCanvas.width = 220;
    attitudeCanvas.height = 220;
  }
});
