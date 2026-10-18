#pragma once
// =============================================================================
//  web_ui.h  –  Modern Glassmorphism Web Dashboard for EN2533 Zeven
//  Stored in flash PROGMEM - no filesystem flashing required.
// =============================================================================
#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>Zeven ESP32-S3 Quadruped Telemetry & Control</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&family=JetBrains+Mono:wght@400;500;600;700&display=swap" rel="stylesheet">
<style>
  :root {
    --bg-dark: #070b14;
    --card-bg: rgba(15, 23, 42, 0.75);
    --card-border: rgba(56, 189, 248, 0.2);
    --accent-cyan: #38bdf8;
    --accent-blue: #0284c7;
    --accent-amber: #fbbf24;
    --accent-orange: #fb923c;
    --accent-green: #34d399;
    --accent-red: #f87171;
    --text-main: #f1f5f9;
    --text-muted: #94a3b8;
    --b: #1e293b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
  body {
    background: radial-gradient(circle at 50% 10%, #0f172a 0%, var(--bg-dark) 100%);
    color: var(--text-main);
    font-family: 'Inter', system-ui, sans-serif;
    min-height: 100vh;
    padding: 16px;
    display: flex;
    flex-direction: column;
    gap: 16px;
    overflow-x: hidden;
  }
  header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 12px 20px;
    background: var(--card-bg);
    backdrop-filter: blur(12px);
    border: 1px solid var(--card-border);
    border-radius: 12px;
  }
  .title-group { display: flex; align-items: baseline; gap: 12px; }
  .title-group h1 { font-size: 1.35rem; font-weight: 700; color: var(--accent-cyan); letter-spacing: -0.5px; }
  .status-badge {
    padding: 4px 10px;
    border-radius: 20px;
    font-size: 0.75rem;
    font-weight: 600;
    display: inline-flex;
    align-items: center;
    gap: 6px;
    background: rgba(52, 211, 153, 0.15);
    color: var(--accent-green);
    border: 1px solid rgba(52, 211, 153, 0.3);
  }
  .status-dot { width: 8px; height: 8px; border-radius: 50%; background: currentColor; box-shadow: 0 0 8px currentColor; }
  
  .grid-container {
    display: grid;
    grid-template-columns: 1.3fr 1fr;
    gap: 16px;
  }
  @media(max-width: 1050px) {
    .grid-container { grid-template-columns: 1fr; }
  }

  .card {
    background: var(--card-bg);
    backdrop-filter: blur(12px);
    border: 1px solid var(--card-border);
    border-radius: 14px;
    padding: 18px;
    display: flex;
    flex-direction: column;
    gap: 14px;
    box-shadow: 0 8px 32px 0 rgba(0, 0, 0, 0.37);
  }
  .card-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    border-bottom: 1px solid rgba(255,255,255,0.08);
    padding-bottom: 8px;
  }
  .card-title { font-size: 0.95rem; font-weight: 700; text-transform: uppercase; letter-spacing: 0.5px; color: var(--accent-cyan); }
  .hex-pill {
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.8rem;
    padding: 2px 8px;
    background: rgba(56, 189, 248, 0.1);
    color: var(--accent-cyan);
    border: 1px solid rgba(56, 189, 248, 0.3);
    border-radius: 6px;
  }

  /* ------------------------------------------------------------- */
  /* Five-Bar Linkage 4-Leg Display (like robot_monitor.html)       */
  /* ------------------------------------------------------------- */
  .legs-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }
  .leg-cell {
    position: relative;
    background: #090e1a;
    border: 1px solid var(--b);
    border-radius: 8px;
    overflow: hidden;
  }
  .leg-cell span {
    position: absolute;
    top: 6px;
    left: 8px;
    font: 600 11px 'JetBrains Mono', monospace;
    color: var(--text-muted);
    z-index: 2;
  }
  .leg-cell em {
    position: absolute;
    top: 6px;
    right: 8px;
    font: 700 10.5px 'JetBrains Mono', monospace;
    font-style: normal;
    z-index: 2;
  }
  .leg-canvas {
    width: 100%;
    height: 180px;
    display: block;
  }
  .leg-stride-badge {
    position: absolute;
    bottom: 6px;
    right: 8px;
    font: 600 10.5px 'JetBrains Mono', monospace;
    color: var(--accent-cyan);
    z-index: 2;
  }

  /* Joint Angles Table & Bidirectional Meters */
  table {
    width: 100%;
    border-collapse: collapse;
    font-family: 'JetBrains Mono', monospace;
    font-size: 11.5px;
    margin-top: 6px;
  }
  th {
    color: var(--text-muted);
    text-align: left;
    font-weight: 600;
    padding: 6px;
    border-bottom: 1px solid var(--b);
    font-size: 11px;
    text-transform: uppercase;
  }
  td {
    padding: 5px 6px;
    border-bottom: 1px solid #141e33;
  }
  .meter {
    position: relative;
    height: 8px;
    background: #070b14;
    border-radius: 4px;
    min-width: 90px;
    overflow: hidden;
  }
  .meter u {
    position: absolute;
    left: 50%;
    top: 0;
    bottom: 0;
    width: 1px;
    background: #334155;
    z-index: 1;
  }
  .meter i {
    position: absolute;
    top: 0;
    height: 8px;
    border-radius: 4px;
    transition: width 0.05s ease, left 0.05s ease;
  }

  /* Sensors Section */
  .sensor-subgroup {
    background: rgba(255,255,255,0.02);
    border: 1px solid rgba(255,255,255,0.05);
    border-radius: 8px;
    padding: 10px;
  }
  .subgroup-title {
    display: flex;
    justify-content: space-between;
    font-size: 0.75rem;
    color: var(--text-muted);
    font-weight: 600;
    margin-bottom: 6px;
  }
  .ir-bar-container {
    display: flex;
    gap: 4px;
    justify-content: space-between;
    margin-top: 4px;
  }
  .ir-cell {
    flex: 1;
    height: 24px;
    background: #101726;
    border-radius: 4px;
    display: flex;
    align-items: center;
    justify-content: center;
    font-size: 0.65rem;
    font-family: 'JetBrains Mono', monospace;
    color: var(--text-muted);
    border: 1px solid rgba(255,255,255,0.1);
    transition: all 0.1s ease;
  }
  .ir-cell.active {
    background: var(--accent-green);
    color: #000;
    box-shadow: 0 0 10px var(--accent-green);
    font-weight: bold;
  }
  .tof-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
  .metric-box {
    background: #0f1624;
    padding: 8px;
    border-radius: 6px;
    text-align: center;
  }
  .metric-val { font-family: 'JetBrains Mono', monospace; font-size: 1.05rem; font-weight: bold; color: var(--accent-amber); }
  .metric-lbl { font-size: 0.65rem; color: var(--text-muted); }

  .imu-details {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px;
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.75rem;
  }
  .color-preview-box {
    width: 22px;
    height: 22px;
    border-radius: 4px;
    border: 1px solid rgba(255,255,255,0.3);
    display: inline-block;
    vertical-align: middle;
  }

  /* Tuning Controls */
  .slider-group {
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .slider-item {
    display: flex;
    flex-direction: column;
    gap: 4px;
  }
  .slider-label {
    display: flex;
    justify-content: space-between;
    font-size: 0.8rem;
    color: var(--text-main);
  }
  .slider-item input[type="range"] {
    width: 100%;
    accent-color: var(--accent-cyan);
    cursor: pointer;
  }
  .btn-row {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 8px;
    margin-top: 6px;
  }
  button {
    padding: 10px;
    border-radius: 8px;
    border: 1px solid rgba(255,255,255,0.15);
    background: linear-gradient(135deg, #1a2744 0%, #101a2e 100%);
    color: var(--text-main);
    font-weight: 600;
    cursor: pointer;
    transition: all 0.2s ease;
    font-family: inherit;
  }
  button:hover { background: #23355c; border-color: var(--accent-cyan); }
  button:active { transform: scale(0.98); }
  button.primary { background: linear-gradient(135deg, var(--accent-blue) 0%, #0369a1 100%); color: #fff; border: none; }
  button.danger { background: linear-gradient(135deg, var(--accent-red) 0%, #991b1b 100%); color: #fff; border: none; }

  /* Directional D-Pad Layout */
  .dpad-container {
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    padding: 6px;
  }
  .dpad-layout {
    display: grid;
    grid-template-columns: repeat(3, 76px);
    grid-template-rows: repeat(3, 72px);
    gap: 8px;
    justify-content: center;
    align-content: center;
    margin: 4px auto 10px;
  }
  .dpad-key {
    background: linear-gradient(135deg, #1e293b 0%, #0f172a 100%);
    border: 1px solid var(--card-border);
    border-radius: 12px;
    color: var(--accent-cyan);
    font-weight: 700;
    font-size: 0.8rem;
    cursor: pointer;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    touch-action: none;
    transition: all 0.15s ease;
    box-shadow: 0 4px 12px rgba(0,0,0,0.4);
    font-family: 'JetBrains Mono', monospace;
  }
  .dpad-key:hover {
    border-color: var(--accent-cyan);
    background: #23355c;
  }
  .dpad-key:active, .dpad-key.active {
    background: linear-gradient(135deg, var(--accent-blue) 0%, #0369a1 100%);
    color: #fff;
    box-shadow: 0 0 16px var(--accent-cyan);
    transform: scale(0.95);
  }
  .dpad-key.dpad-stop {
    background: #1c1421;
    color: var(--accent-red);
    border-color: rgba(248, 113, 113, 0.3);
  }
  .dpad-key.dpad-stop:hover {
    border-color: var(--accent-red);
  }
  .dpad-key.dpad-stop:active {
    background: #991b1b;
    color: #fff;
  }
  .key-hint {
    margin-top: 8px;
    font-size: 0.72rem;
    color: var(--text-muted);
    text-align: center;
  }
</style>
</head>
<body>

<header>
  <div class="title-group">
    <h1>ZEVEN S3 QUADRUPED</h1>
    <span style="font-size: 0.8rem; color: var(--text-muted);" class="mono">ESP32-S3 FreeRTOS Monitor</span>
  </div>
  <div id="connStatus" class="status-badge">
    <span class="status-dot"></span>
    <span id="connText">DEMO SIMULATION</span>
  </div>
</header>

<div class="grid-container">
  <!-- LEFT COLUMN: 5-BAR LINKAGE LEGS & JOINT ANGLES TABLE (from robot_monitor.html) -->
  <div class="card">
    <div class="card-header">
      <span class="card-title">5-Bar Linkage Kinematics & Link Angles</span>
      <span id="gaitBadge" class="hex-pill">GAIT: TROT</span>
    </div>

    <!-- 4-Leg Canvas Display (FL, FR, RL, RR) -->
    <div class="legs-grid" id="legs-container">
      <div class="leg-cell">
        <span>FL — Front Left</span>
        <em id="st-FL" style="color:var(--accent-green)">STANCE</em>
        <canvas id="cv-FL" class="leg-canvas" width="320" height="200"></canvas>
        <div id="stride-FL" class="leg-stride-badge">stride 60.0 mm</div>
      </div>
      <div class="leg-cell">
        <span>FR — Front Right</span>
        <em id="st-FR" style="color:var(--accent-orange)">SWING</em>
        <canvas id="cv-FR" class="leg-canvas" width="320" height="200"></canvas>
        <div id="stride-FR" class="leg-stride-badge">stride 60.0 mm</div>
      </div>
      <div class="leg-cell">
        <span>RL — Rear Left</span>
        <em id="st-RL" style="color:var(--accent-orange)">SWING</em>
        <canvas id="cv-RL" class="leg-canvas" width="320" height="200"></canvas>
        <div id="stride-RL" class="leg-stride-badge">stride 60.0 mm</div>
      </div>
      <div class="leg-cell">
        <span>RR — Rear Right</span>
        <em id="st-RR" style="color:var(--accent-green)">STANCE</em>
        <canvas id="cv-RR" class="leg-canvas" width="320" height="200"></canvas>
        <div id="stride-RR" class="leg-stride-badge">stride 60.0 mm</div>
      </div>
    </div>

    <!-- Joint Angle Table with 0°..180° Meters (90° Middle) -->
    <table>
      <thead>
        <tr><th>Joint Name</th><th>Link / Channel</th><th>Angle (Offset)</th><th>0° to 180° (Mid: 90°)</th></tr>
      </thead>
      <tbody id="joint-rows">
        <tr><td>left_front_1</td><td>link1 (Ch 0)</td><td id="v-0">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-0"></i></div></td></tr>
        <tr><td>left_front_2</td><td>link2 (Ch 1)</td><td id="v-1">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-1"></i></div></td></tr>
        <tr><td>left_back_1</td><td>link3 (Ch 2)</td><td id="v-2">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-2"></i></div></td></tr>
        <tr><td>left_back_2</td><td>link4 (Ch 3)</td><td id="v-3">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-3"></i></div></td></tr>
        <tr><td>right_front_1</td><td>link5 (Ch 4)</td><td id="v-4">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-4"></i></div></td></tr>
        <tr><td>right_front_2</td><td>link6 (Ch 5)</td><td id="v-5">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-5"></i></div></td></tr>
        <tr><td>right_back_1</td><td>link7 (Ch 6)</td><td id="v-6">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-6"></i></div></td></tr>
        <tr><td>right_back_2</td><td>link8 (Ch 7)</td><td id="v-7">90.0° (+0.0°)</td><td><div class="meter"><u title="90° Mid"></u><i id="m-7"></i></div></td></tr>
      </tbody>
    </table>
  </div>

  <!-- RIGHT COLUMN: SENSORS TELEMETRY, PARAMETERS & CONTROLLER -->
  <div style="display: flex; flex-direction: column; gap: 16px;">
    <!-- SENSOR READINGS -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">Sensors Telemetry</span>
        <span class="hex-pill" id="sensorStatusBadge">ACTIVE</span>
      </div>

      <!-- 8-Channel IR -->
      <div class="sensor-subgroup">
        <div class="subgroup-title">
          <span>8-CH IR LINE SENSOR (I2C: 0x12)</span>
          <span class="hex-pill" id="irHexVal">HEX: 0x18</span>
        </div>
        <div class="ir-bar-container" id="irBar">
          <div class="ir-cell" id="ir0">S1</div>
          <div class="ir-cell" id="ir1">S2</div>
          <div class="ir-cell" id="ir2">S3</div>
          <div class="ir-cell active" id="ir3">S4</div>
          <div class="ir-cell active" id="ir4">S5</div>
          <div class="ir-cell" id="ir5">S6</div>
          <div class="ir-cell" id="ir6">S7</div>
          <div class="ir-cell" id="ir7">S8</div>
        </div>
      </div>

      <!-- 3x ToF Sensors -->
      <div class="sensor-subgroup">
        <div class="subgroup-title">
          <span>3x VL53L0X TOF (DISTANCE)</span>
          <span class="hex-pill" id="tofHexSummary">HEX: 0x00C8</span>
        </div>
        <div class="tof-grid">
          <div class="metric-box">
            <div class="metric-val" id="tof0">200 mm</div>
            <div class="metric-lbl">FRONT (<span id="tof0Hex">0x00C8</span>)</div>
          </div>
          <div class="metric-box">
            <div class="metric-val" id="tof1">350 mm</div>
            <div class="metric-lbl">LEFT (<span id="tof1Hex">0x015E</span>)</div>
          </div>
          <div class="metric-box">
            <div class="metric-val" id="tof2">342 mm</div>
            <div class="metric-lbl">RIGHT (<span id="tof2Hex">0x0156</span>)</div>
          </div>
        </div>
      </div>

      <!-- IMU & Color -->
      <div class="sensor-subgroup">
        <div class="subgroup-title">
          <span>MPU-6050 & FASTLED LDR COLOR</span>
          <span class="hex-pill" id="imuHexBadge">IMU HEX</span>
        </div>
        <div class="imu-details">
          <div>ACC: <span id="imuAcc" style="color:var(--accent-cyan)">X:0 Y:0 Z:981</span></div>
          <div>GYR: <span id="imuGyr" style="color:var(--accent-cyan)">X:0 Y:0 Z:0</span></div>
          <div style="grid-column: span 2; display: flex; align-items: center; justify-content: space-between;">
            <div>COLOR: <span id="colorHexText">COLOR:0x01 (GREEN)</span> <span id="colorSwatch" class="color-preview-box" style="background-color: #34d399;" title="GREEN"></span></div>
            <button onclick="requestColor()" style="padding: 4px 10px; font-size: 0.72rem; border-radius: 6px; background: linear-gradient(135deg, var(--accent-cyan) 0%, var(--accent-blue) 100%); color: #000; font-weight: bold;">SCAN COLOR</button>
          </div>
          <div style="grid-column: span 2;">LINE ERR: <span id="lineErrVal" style="color:var(--accent-amber)">0.0 mm</span></div>
        </div>
      </div>
    </div>

    <!-- TUNING PARAMETERS -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">Live Parameter Tuning</span>
        <button class="primary" style="padding: 4px 12px; font-size: 0.75rem;" onclick="sendParams()">SAVE & APPLY</button>
      </div>
      <div class="slider-group">
        <div class="slider-item">
          <div class="slider-label"><span>Distance from Ground (mm)</span><span id="val_ground">100.0 mm</span></div>
          <input type="range" id="p_ground" min="50.0" max="150.0" step="1.0" value="100.0" oninput="updateLabel('ground', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Stride Length (mm)</span><span id="val_stride">75.0 mm</span></div>
          <input type="range" id="p_stride" min="50.0" max="150.0" step="1.0" value="75.0" oninput="updateLabel('stride', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Min Stride for Turn (Inner)</span><span id="val_turn_min">50.0 mm</span></div>
          <input type="range" id="p_turn_min" min="50.0" max="150.0" step="1.0" value="50.0" oninput="updateLabel('turn_min', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Max Stride for Turn (Outer)</span><span id="val_turn_max">100.0 mm</span></div>
          <input type="range" id="p_turn_max" min="50.0" max="150.0" step="1.0" value="100.0" oninput="updateLabel('turn_max', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Kp (Proportional)</span><span id="val_kp">0.0256</span></div>
          <input type="range" id="p_kp" min="0.001" max="0.100" step="0.0005" value="0.0256" oninput="updateLabel('kp', this.value, '')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Ki (Integral)</span><span id="val_ki">0.0072</span></div>
          <input type="range" id="p_ki" min="0.000" max="0.050" step="0.0002" value="0.0072" oninput="updateLabel('ki', this.value, '')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Kd (Derivative)</span><span id="val_kd">0.0017</span></div>
          <input type="range" id="p_kd" min="0.000" max="0.020" step="0.0001" value="0.0017" oninput="updateLabel('kd', this.value, '')">
        </div>
      </div>
    </div>

    <!-- DIRECTIONAL D-PAD, JOYSTICK & KEYBOARD CONTROLLER -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">Motion Controller & Joystick</span>
        <span class="hex-pill" id="ctrlMode">IDLE</span>
      </div>
      <div style="display: flex; flex-wrap: wrap; justify-content: space-around; align-items: center; gap: 16px; padding: 8px 0;">
        <!-- D-PAD & KEYBOARD -->
        <div class="dpad-container" style="padding: 0;">
          <div class="dpad-layout" style="margin: 0 auto 6px;">
            <div></div>
            <button id="btnFwd" class="dpad-key" onpointerdown="startMove('front')" onpointerup="stopMove()" onpointerleave="stopMove()">
              <span style="font-size: 1.1rem;">▲</span>
              <span>FWD</span>
            </button>
            <div></div>

            <button id="btnLeft" class="dpad-key" onpointerdown="startMove('left')" onpointerup="stopMove()" onpointerleave="stopMove()">
              <span style="font-size: 1.1rem;">◀</span>
              <span>LEFT</span>
            </button>
            <button id="btnStop" class="dpad-key dpad-stop" onclick="stopRobot()">
              <span style="font-size: 1.0rem;">■</span>
              <span>STOP</span>
            </button>
            <button id="btnRight" class="dpad-key" onpointerdown="startMove('right')" onpointerup="stopMove()" onpointerleave="stopMove()">
              <span style="font-size: 1.1rem;">▶</span>
              <span>RIGHT</span>
            </button>

            <div></div>
            <button id="btnBwd" class="dpad-key" onpointerdown="startMove('back')" onpointerup="stopMove()" onpointerleave="stopMove()">
              <span style="font-size: 1.1rem;">▼</span>
              <span>BWD</span>
            </button>
            <div></div>
          </div>
          <div class="key-hint" style="text-align: center; font-size: 0.72rem; color: var(--text-muted);">
            Keys: <b>W / A / S / D</b> or <b>Arrows</b>
          </div>
        </div>

        <!-- ANALOG VIRTUAL JOYSTICK -->
        <div style="display: flex; flex-direction: column; align-items: center; justify-content: center;">
          <div id="joyZone" style="position: relative; width: 140px; height: 140px; border-radius: 50%; background: radial-gradient(circle, #1e293b 0%, #0f172a 100%); border: 2px solid var(--card-border); touch-action: none; user-select: none; box-shadow: inset 0 2px 8px rgba(0,0,0,0.6), 0 4px 12px rgba(0,0,0,0.4); display: flex; align-items: center; justify-content: center; cursor: grab;">
            <div style="position: absolute; width: 100%; height: 1px; background: rgba(255,255,255,0.08);"></div>
            <div style="position: absolute; height: 100%; width: 1px; background: rgba(255,255,255,0.08);"></div>
            <div style="position: absolute; width: 68px; height: 68px; border-radius: 50%; border: 1px dashed rgba(255,255,255,0.12);"></div>
            <div id="joyKnob" style="position: absolute; width: 48px; height: 48px; border-radius: 50%; background: linear-gradient(135deg, var(--accent-cyan) 0%, var(--accent-blue) 100%); box-shadow: 0 4px 14px rgba(56, 189, 248, 0.4); pointer-events: none; transition: transform 0.05s ease-out; transform: translate(0px, 0px);"></div>
          </div>
          <div style="margin-top: 8px; font-family: 'JetBrains Mono', monospace; font-size: 0.72rem; color: var(--accent-cyan);" id="joyValues">JOY: VX: 0.00 | VZ: 0.00</div>
          <div style="font-size: 0.68rem; color: var(--text-muted); margin-top: 2px;">Drag or Touch to steer</div>
        </div>
      </div>
      <div class="btn-row">
        <button onclick="setMode('follow_line')">FOLLOW LINE (PID)</button>
        <button class="primary" onclick="setMode('trot')">TROT GAIT</button>
        <button onclick="setMode('walk')">WALK GAIT</button>
        <button class="danger" onclick="stopRobot()">EMERGENCY STOP</button>
      </div>
    </div>
  </div>
</div>

<script>
  // Robot Geometry Constants (from Lowrie 70/112mm kinematics)
  const GEOM = { bx: 24.0, l1: 70.0, l2: 112.0, ground: 100.0 };
  const LEGS = ['FL', 'FR', 'RL', 'RR'];
  const LEG_JOINTS = {
    FL: [0, 1], // Motor 1, Motor 2
    RL: [2, 3],
    FR: [4, 5],
    RR: [6, 7]
  };

  // Canvas elements and trails
  const cv = {}, trail = {}, lab = {}, strideBadges = {};
  LEGS.forEach(l => {
    cv[l] = document.getElementById('cv-' + l);
    trail[l] = [];
    lab[l] = document.getElementById('st-' + l);
    strideBadges[l] = document.getElementById('stride-' + l);
  });

  // 2R Chain Solver
  function solve2R(px, py, cx, cy, sign) {
    const dx = cx - px, dy = cy - py;
    const d = Math.hypot(dx, dy);
    if (d < 1e-5 || d > GEOM.l1 + GEOM.l2 || d < Math.abs(GEOM.l1 - GEOM.l2)) return 0;
    const a = Math.atan2(dy, dx);
    const cos_alpha = (GEOM.l1 * GEOM.l1 + d * d - GEOM.l2 * GEOM.l2) / (2 * GEOM.l1 * d);
    const alpha = Math.acos(Math.max(-1, Math.min(1, cos_alpha)));
    return a + sign * alpha;
  }

  // Reference standing angles
  function getStandThetas(ground) {
    const tl = solve2R(-GEOM.bx / 2, 0, 0, -ground, -1);
    const tr = solve2R(+GEOM.bx / 2, 0, 0, -ground, +1);
    return [tl, tr];
  }
  let standThetas = getStandThetas(GEOM.ground);

  // Forward Kinematics (FK) - exact algorithm from robot_monitor.html
  function fk(g, st, d1, d2) {
    const tl = st[0] + d1, tr = st[1] + d2, Dx = -g.bx / 2, Ax = g.bx / 2;
    const E = { x: Dx + g.l1 * Math.cos(tl), y: g.l1 * Math.sin(tl) };
    const B = { x: Ax + g.l1 * Math.cos(tr), y: g.l1 * Math.sin(tr) };
    const dx = B.x - E.x, dy = B.y - E.y, d = Math.hypot(dx, dy), h2 = g.l2 * g.l2 - d * d / 4;
    if (h2 < 0) return null;
    const h = Math.sqrt(h2), mx = E.x + dx / 2, my = E.y + dy / 2, rx = -dy / d, ry = dx / d;
    const p1 = { x: mx + h * rx, y: my + h * ry }, p2 = { x: mx - h * rx, y: my - h * ry };
    return { D: { x: Dx, y: 0 }, A: { x: Ax, y: 0 }, E, B, C: p1.y <= p2.y ? p1 : p2 };
  }

  function drawLine(ctx, a, b, col, w) {
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
    ctx.strokeStyle = col; ctx.lineWidth = w; ctx.lineCap = 'round'; ctx.stroke();
  }
  function drawDot(ctx, p, col, r) {
    ctx.beginPath(); ctx.arc(p[0], p[1], r, 0, Math.PI * 2); ctx.fillStyle = col; ctx.fill();
  }

  // Draw 5-Bar Linkage Leg (exact visual style from robot_monitor.html)
  function drawLeg(l, anglesDeg, isStance, strideVal) {
    const c = cv[l].getContext('2d'), w = cv[l].width, h = cv[l].height;
    c.clearRect(0, 0, w, h);

    const sc = 1.35, ox = w / 2, oy = 36;
    const T = p => [ox + p.x * sc, oy - p.y * sc];
    const gy = oy + GEOM.ground * sc;

    // Ground dashed line
    c.setLineDash([4, 4]); c.strokeStyle = 'rgba(255,255,255,0.2)';
    c.beginPath(); c.moveTo(0, gy); c.lineTo(w, gy); c.stroke(); c.setLineDash([]);

    const jIdx = LEG_JOINTS[l];
    const a1 = (anglesDeg[jIdx[0]] !== undefined) ? anglesDeg[jIdx[0]] : 90.0;
    const a2 = (anglesDeg[jIdx[1]] !== undefined) ? anglesDeg[jIdx[1]] : 90.0;
    const d1_deg = (a1 > 30 && a1 < 150) ? (a1 - 90.0) : a1;
    const d2_deg = (a2 > 30 && a2 < 150) ? (a2 - 90.0) : a2;
    const d1_rad = d1_deg * Math.PI / 180;
    const d2_rad = d2_deg * Math.PI / 180;

    const p = fk(GEOM, standThetas, d1_rad, d2_rad);
    if (!p) return;

    // Purple foot trajectory trail
    const tr = trail[l]; tr.push(p.C);
    if (tr.length > 90) tr.shift();
    c.fillStyle = 'rgba(192, 132, 252, 0.45)';
    tr.forEach(q => { const s = T(q); c.fillRect(s[0] - 1, s[1] - 1, 2, 2); });

    // Linkage bars
    drawLine(c, T(p.D), T(p.A), 'rgba(255,255,255,0.3)', 3); // base separation
    drawLine(c, T(p.D), T(p.E), '#fb923c', 4.5); // Motor D -> Elbow E (orange)
    drawLine(c, T(p.E), T(p.C), '#fb923c', 4.5); // Elbow E -> Foot C
    drawLine(c, T(p.A), T(p.B), '#38bdf8', 4.5); // Motor A -> Elbow B (cyan)
    drawLine(c, T(p.B), T(p.C), '#38bdf8', 4.5); // Elbow B -> Foot C

    // Pivots & joints
    drawDot(c, T(p.D), '#fed7aa', 3.5);
    drawDot(c, T(p.A), '#bae6fd', 3.5);
    drawDot(c, T(p.E), '#fb923c', 3.5);
    drawDot(c, T(p.B), '#38bdf8', 3.5);
    drawDot(c, T(p.C), isStance ? '#34d399' : '#fb923c', 6);

    // Stance / Swing label
    lab[l].textContent = isStance ? 'STANCE' : 'SWING';
    lab[l].style.color = isStance ? 'var(--accent-green)' : 'var(--accent-orange)';

    if (strideBadges[l]) {
      strideBadges[l].textContent = `stride ${(strideVal || 60).toFixed(1)} mm`;
    }

    c.fillStyle = '#94a3b8'; c.font = "10.5px 'JetBrains Mono', monospace";
    c.fillText(`foot (${p.C.x.toFixed(1)}, ${p.C.y.toFixed(1)}) mm`, 8, h - 8);
  }

  // Telemetry rendering
  function renderTelemetry(d) {
    if (d.angles) {
      for (let i = 0; i < 8; i++) {
        const v = d.angles[i];
        const delta = v - 90.0;
        const sign = delta >= 0 ? '+' : '';
        const txt = document.getElementById('v-' + i);
        if (txt) {
          txt.innerHTML = `${v.toFixed(1)}° <span style="font-size:0.75rem; color:var(--text-muted);">(${sign}${delta.toFixed(1)}°)</span>`;
        }
        const m = document.getElementById('m-' + i);
        if (m) {
          // Meter 0 to 180 deg: middle (50%) is 90 deg (or 0 offset)
          const f = Math.max(-1, Math.min(1, delta / 90.0)) * 50;
          m.style.left = (f >= 0 ? 50 : 50 + f) + '%';
          m.style.width = Math.max(1, Math.abs(f)) + '%';
          m.style.background = delta >= 0 ? 'var(--accent-cyan)' : 'var(--accent-orange)';
        }
      }

      // Draw each leg linkage
      LEGS.forEach((l, idx) => {
        const isSt = (d.stances ? d.stances[l] : (idx % 2 === 0));
        const strVal = (d.strides ? d.strides[l] : 60);
        drawLeg(l, d.angles, isSt, strVal);
      });
    }

    if (d.ir) {
      document.getElementById('irHexVal').innerText = 'HEX: ' + d.ir.hex;
      for (let i = 0; i < 8; i++) {
        const cell = document.getElementById('ir' + i);
        if (cell) {
          if (d.ir.vals[i] > 0.5) cell.classList.add('active');
          else cell.classList.remove('active');
        }
      }
    }

    if (d.tof) {
      for (let i = 0; i < 3; i++) {
        const mmEl = document.getElementById('tof' + i);
        const hexEl = document.getElementById('tof' + i + 'Hex');
        if (mmEl) mmEl.innerText = (d.tof[i].mm < 60000 ? d.tof[i].mm + ' mm' : 'OUT');
        if (hexEl) hexEl.innerText = d.tof[i].hex;
      }
      document.getElementById('tofHexSummary').innerText = 'F: ' + d.tof[0].hex;
    }

    if (d.imu) {
      document.getElementById('imuAcc').innerText = `X:${d.imu.ax} Y:${d.imu.ay} Z:${d.imu.az}`;
      document.getElementById('imuGyr').innerText = `X:${d.imu.gx} Y:${d.imu.gy} Z:${d.imu.gz}`;
      document.getElementById('imuHexBadge').innerText = d.imu.hex;
    }

    if (d.color) {
      document.getElementById('colorHexText').innerText = d.color.hex;
      const colors = ['#f87171', '#34d399', '#38bdf8'];
      const names = ['RED', 'GREEN', 'BLUE'];
      const id = (d.color.id !== undefined && d.color.id >= 0 && d.color.id <= 2) ? d.color.id : 0;
      document.getElementById('colorSwatch').style.backgroundColor = colors[id];
      document.getElementById('colorSwatch').title = names[id];
    }

    if (d.line_err !== undefined) {
      document.getElementById('lineErrVal').innerText = d.line_err.toFixed(1) + ' mm';
    }
  }

  // WebSocket Connection & Reconnect
  let ws, isDemoMode = false;
  let _demoInterval = null;   // handle to cancel demo simulation
  let _demoPhase = 0;         // animation phase for demo simulation
  let _wsReconnectMs = 1000;  // back-off: 1s → 2s → 4s … 30s max
  let _wsReconnectTimer = null;

  function connectWS() {
    if (window.location.protocol === 'file:') {
      startDemoMode();
      return;
    }
    const uri = (location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws";
    ws = new WebSocket(uri);
    ws.onopen = () => {
      _wsReconnectMs = 1000;  // reset back-off on successful connect
      if (_wsReconnectTimer) { clearTimeout(_wsReconnectTimer); _wsReconnectTimer = null; }
      document.getElementById('connStatus').style.background = 'rgba(52, 211, 153, 0.15)';
      document.getElementById('connStatus').style.color = 'var(--accent-green)';
      document.getElementById('connText').innerText = 'CONNECTED';
      // Stop demo simulation now that we have a real connection
      isDemoMode = false;
      if (_demoInterval) { clearInterval(_demoInterval); _demoInterval = null; }
    };
    ws.onclose = () => {
      document.getElementById('connStatus').style.background = 'rgba(251, 191, 36, 0.15)';
      document.getElementById('connStatus').style.color = 'var(--accent-amber)';
      document.getElementById('connText').innerText = 'RECONNECTING...';
      startDemoMode();
      // Exponential back-off reconnect
      _wsReconnectTimer = setTimeout(() => {
        _wsReconnectMs = Math.min(_wsReconnectMs * 2, 30000);
        connectWS();
      }, _wsReconnectMs);
    };

    ws.onerror = (err) => {
      console.warn("WebSocket error:", err);
    };

    ws.onmessage = (evt) => {
      try {
        if (typeof evt.data === 'string') {
          if (evt.data.startsWith('T,')) {
            const parsed = parseCSVTelemetry(evt.data);
            if (parsed) renderTelemetry(parsed);
          } else {
            renderTelemetry(JSON.parse(evt.data));
          }
        }
      } catch(e) {
        console.error("Telemetry parse error:", e);
      }
    };
  }

  function parseCSVTelemetry(str) {
    const p = str.split(',');
    if (p[0] !== 'T' || p.length < 21) return null;
    const angles = [];
    for (let i = 0; i < 8; i++) angles.push(parseFloat(p[1 + i]) || 0);
    const irByte = parseInt(p[9]) || 0;
    const irVals = [];
    for (let i = 0; i < 8; i++) irVals.push((irByte >> (7 - i)) & 1);
    const irHex = '0x' + irByte.toString(16).toUpperCase().padStart(2, '0');

    const tof = [];
    for (let i = 0; i < 3; i++) {
      const mm = parseInt(p[10 + i]) || 0;
      const hex = mm < 60000 ? '0x' + mm.toString(16).toUpperCase().padStart(4, '0') : '0xFFFF';
      tof.push({ mm: mm, hex: hex });
    }

    const ax = parseInt(p[13]) || 0, ay = parseInt(p[14]) || 0, az = parseInt(p[15]) || 0;
    const gx = parseInt(p[16]) || 0, gy = parseInt(p[17]) || 0, gz = parseInt(p[18]) || 0;
    const toHex16 = (v) => ((v < 0 ? v + 65536 : v) & 0xFFFF).toString(16).toUpperCase().padStart(4, '0');
    const imuHex = `AX:0x${toHex16(ax)} AY:0x${toHex16(ay)} AZ:0x${toHex16(az)}`;

    const colorId = parseInt(p[19]) || 0;
    const lineErr = parseFloat(p[20]) || 0;

    return {
      angles: angles,
      ir: { hex: irHex, vals: irVals },
      tof: tof,
      imu: { ax: ax, ay: ay, az: az, gx: gx, gy: gy, gz: gz, hex: imuHex },
      color: { id: colorId, hex: 'COLOR:0x0' + colorId },
      line_err: lineErr
    };
  }

  // Active Direction Tracking
  let currentAction = 'stop'; // Idle stopped at startup

  function startMove(act) {
    currentAction = act;
    document.querySelectorAll('.dpad-key').forEach(b => b.classList.remove('active'));
    if (act === 'front') document.getElementById('btnFwd')?.classList.add('active');
    else if (act === 'back') document.getElementById('btnBwd')?.classList.add('active');
    else if (act === 'left') document.getElementById('btnLeft')?.classList.add('active');
    else if (act === 'right') document.getElementById('btnRight')?.classList.add('active');

    document.getElementById('ctrlMode').innerText = act.toUpperCase() + ' (MAX STRIDE)';

    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "action", action: act }));
    }
  }

  function stopMove() {
    if (currentAction === 'stop') return;
    currentAction = 'stop';
    document.querySelectorAll('.dpad-key').forEach(b => b.classList.remove('active'));
    document.getElementById('ctrlMode').innerText = 'STOPPED';

    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "action", action: "stop" }));
    }
  }

  function stopRobot() {
    stopMove();
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "stop" }));
    }
  }

  // Virtual Joystick Pointer Handlers
  let joyActive = false;
  let joyLastSend = 0;

  function initJoystick() {
    const joyZone = document.getElementById('joyZone');
    const joyKnob = document.getElementById('joyKnob');
    const joyValText = document.getElementById('joyValues');
    if (!joyZone || !joyKnob) return;

    function handleJoyMove(clientX, clientY) {
      const rect = joyZone.getBoundingClientRect();
      const centerX = rect.left + rect.width / 2;
      const centerY = rect.top + rect.height / 2;
      const maxRadius = (rect.width - 48) / 2;

      let dx = clientX - centerX;
      let dy = clientY - centerY;
      const dist = Math.hypot(dx, dy);

      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }

      joyKnob.style.transform = `translate(${dx}px, ${dy}px)`;

      // Normalized coordinates: vx (+1 fwd, -1 bwd), vz (+1 right, -1 left)
      const vx = parseFloat((-dy / maxRadius).toFixed(2));
      const vz = parseFloat((dx / maxRadius).toFixed(2));

      if (joyValText) {
        joyValText.innerText = `JOY: VX: ${vx >= 0 ? '+' : ''}${vx.toFixed(2)} | VZ: ${vz >= 0 ? '+' : ''}${vz.toFixed(2)}`;
      }
      document.getElementById('ctrlMode').innerText = `JOY (${vx.toFixed(2)}, ${vz.toFixed(2)})`;

      const now = Date.now();
      if (now - joyLastSend >= 40) { // 25 Hz
        joyLastSend = now;
        if (ws && ws.readyState === WebSocket.OPEN) {
          ws.send(JSON.stringify({ cmd: "joy", vx: vx, vz: vz }));
        }
      }
    }

    function handleJoyRelease() {
      if (!joyActive) return;
      joyActive = false;
      joyKnob.style.transition = 'transform 0.15s ease-out';
      joyKnob.style.transform = 'translate(0px, 0px)';
      setTimeout(() => { joyKnob.style.transition = 'transform 0.05s ease-out'; }, 150);
      if (joyValText) joyValText.innerText = 'JOY: VX: 0.00 | VZ: 0.00';
      document.getElementById('ctrlMode').innerText = 'STOPPED';

      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ cmd: "joy", vx: 0.0, vz: 0.0 }));
      }
    }

    joyZone.addEventListener('pointerdown', e => {
      joyActive = true;
      joyZone.setPointerCapture(e.pointerId);
      handleJoyMove(e.clientX, e.clientY);
    });

    joyZone.addEventListener('pointermove', e => {
      if (!joyActive) return;
      handleJoyMove(e.clientX, e.clientY);
    });

    joyZone.addEventListener('pointerup', e => {
      joyZone.releasePointerCapture(e.pointerId);
      handleJoyRelease();
    });

    joyZone.addEventListener('pointercancel', e => {
      joyZone.releasePointerCapture(e.pointerId);
      handleJoyRelease();
    });
  }

  // Keyboard Navigation (WASD / Arrow Keys)
  window.addEventListener('keydown', e => {
    if (e.repeat) return;
    const k = e.key.toLowerCase();
    if (k === 'w' || e.key === 'ArrowUp') startMove('front');
    else if (k === 's' || e.key === 'ArrowDown') startMove('back');
    else if (k === 'a' || e.key === 'ArrowLeft') startMove('left');
    else if (k === 'd' || e.key === 'ArrowRight') startMove('right');
    else if (k === ' ' || e.key === 'Escape') stopRobot();
  });

  window.addEventListener('keyup', e => {
    const k = e.key.toLowerCase();
    if (['w', 's', 'a', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(k)) {
      stopMove();
    }
  });

  function startDemoMode() {
    if (isDemoMode) return;
    isDemoMode = true;
    _demoPhase = 0;
    document.getElementById('connText').innerText = 'DEMO SIMULATION';
    _demoInterval = setInterval(() => {
      if (!isDemoMode) return;
      _demoPhase += 0.08;
      const t = _demoPhase % (2 * Math.PI);
      const sinT = Math.sin(t);
      const cosT = Math.cos(t);

      // Movements move with max stride
      const maxStride = parseFloat(document.getElementById('p_turn_max')?.value || 100);
      let dirL = 0, dirR = 0;
      let activeStride = maxStride;

      if (currentAction === 'front') {
        dirL = +1.0; dirR = +1.0;
      } else if (currentAction === 'back') {
        dirL = -1.0; dirR = -1.0;
      } else if (currentAction === 'left') {
        // TURN LEFT: One leg forward (right side) and other leg back (left side)
        dirL = -1.0; dirR = +1.0;
      } else if (currentAction === 'right') {
        // TURN RIGHT: One leg forward (left side) and other leg back (right side)
        dirL = +1.0; dirR = -1.0;
      } else {
        // Stopped / stand pose
        dirL = 0; dirR = 0;
        activeStride = 0;
      }

      // Trot gait with left/right direction multipliers (spot turning)
      const dL = sinT * 24 * dirL;
      const dR = sinT * 24 * dirR;
      const invL = -sinT * 24 * dirL;
      const invR = -sinT * 24 * dirR;

      renderTelemetry({
        angles: [
          90 + dL, 90 - dL * 1.05,       // FL (Left)
          90 + invL, 90 - invL * 1.05,   // RL (Left)
          90 + invR, 90 - invR * 1.05,   // FR (Right)
          90 + dR, 90 - dR * 1.05        // RR (Right)
        ],
        stances: {
          FL: currentAction !== 'stop' && (sinT >= 0),
          RR: currentAction !== 'stop' && (sinT >= 0),
          FR: currentAction !== 'stop' && (sinT < 0),
          RL: currentAction !== 'stop' && (sinT < 0)
        },
        strides: {
          FL: Math.abs(activeStride),
          RL: Math.abs(activeStride),
          FR: Math.abs(activeStride),
          RR: Math.abs(activeStride)
        },
        ir: {
          hex: '0x' + (Math.abs(Math.sin(_demoPhase * 0.5)) > 0.5 ? '18' : '3C'),
          vals: [0, 0, 0, 1, 1, 0, 0, 0]
        },
        tof: [
          { mm: 185 + Math.floor(Math.sin(_demoPhase) * 25), hex: '0x00B9' },
          { mm: 350 + Math.floor(Math.cos(_demoPhase) * 35), hex: '0x015E' },
          { mm: 340 + Math.floor(-Math.cos(_demoPhase) * 35), hex: '0x0154' }
        ],
        imu: {
          ax: Math.floor(Math.sin(_demoPhase) * 45),
          ay: Math.floor(Math.cos(_demoPhase) * 45),
          az: 981,
          gx: 0, gy: 0, gz: 0,
          hex: 'AX:0x0000 AY:0x0000 AZ:0x03D5'
        },
        color: { id: (Math.floor(_demoPhase / 4)) % 3, hex: 'COLOR:0x0' + ((Math.floor(_demoPhase / 4)) % 3) },
        line_err: Math.sin(_demoPhase * 0.5) * 5.5
      });
    }, 45);
  }

  let _paramDebounce = null;
  function updateLabel(id, val, suffix) {
    const el = document.getElementById('val_' + id);
    if (el) el.innerText = val + suffix;
    if (id === 'ground') {
      GEOM.ground = parseFloat(val);
      standThetas = getStandThetas(GEOM.ground);
    }
    // Live update parameters to robot over WebSocket
    if (_paramDebounce) clearTimeout(_paramDebounce);
    _paramDebounce = setTimeout(sendParams, 60);
  }

  function sendParams() {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({
      cmd: "params",
      ground: parseFloat(document.getElementById('p_ground').value),
      stride: parseFloat(document.getElementById('p_stride').value),
      turn_min: parseFloat(document.getElementById('p_turn_min').value),
      turn_max: parseFloat(document.getElementById('p_turn_max').value),
      kp: parseFloat(document.getElementById('p_kp').value),
      ki: parseFloat(document.getElementById('p_ki').value),
      kd: parseFloat(document.getElementById('p_kd').value)
    }));
  }

  function setMode(mode) {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ cmd: "mode", mode: mode }));
  }

  function stopRobot() {
    stopMove();
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "stop" }));
    }
  }

  function requestColor() {
    if (isDemoMode) {
      const curId = Math.floor(Math.random() * 3);
      const names = ['RED (0)', 'GREEN (1)', 'BLUE (2)'];
      const colors = ['#f87171', '#34d399', '#38bdf8'];
      document.getElementById('colorHexText').innerText = `COLOR:0x0${curId} (${names[curId]})`;
      document.getElementById('colorSwatch').style.backgroundColor = colors[curId];
      return;
    }
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    document.getElementById('colorHexText').innerText = 'READING...';
    ws.send(JSON.stringify({ cmd: "read_color" }));
  }

  window.onload = () => {
    connectWS();
    initJoystick();
  };
</script>
</body>
</html>

)rawliteral";
