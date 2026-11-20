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

  /* Navigation Tabs */
  .nav-tabs {
    display: inline-flex;
    background: rgba(15, 23, 42, 0.85);
    padding: 3px;
    border-radius: 10px;
    border: 1px solid var(--card-border);
    gap: 4px;
  }
  .nav-tab {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 6px 14px;
    border-radius: 7px;
    border: none;
    background: transparent;
    color: var(--text-muted);
    font-size: 0.82rem;
    font-weight: 600;
    cursor: pointer;
    transition: all 0.2s ease;
  }
  .nav-tab:hover {
    color: var(--text-main);
    background: rgba(255, 255, 255, 0.05);
  }
  .nav-tab.active {
    background: linear-gradient(135deg, rgba(56, 189, 248, 0.2) 0%, rgba(2, 132, 199, 0.3) 100%);
    color: var(--accent-cyan);
    border: 1px solid rgba(56, 189, 248, 0.4);
    box-shadow: 0 0 12px rgba(56, 189, 248, 0.2);
  }

  /* Trims Page Layout */
  .settings-page {
    display: flex;
    flex-direction: column;
    gap: 16px;
    width: 100%;
  }
  .trims-grid {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 16px;
    margin-top: 10px;
  }
  @media(max-width: 900px) {
    .trims-grid { grid-template-columns: 1fr; }
  }
  .trim-group-card {
    background: rgba(10, 16, 30, 0.75);
    border: 1px solid rgba(255, 255, 255, 0.08);
    border-radius: 12px;
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 12px;
    backdrop-filter: blur(8px);
  }
  .trim-group-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    border-bottom: 1px solid rgba(255, 255, 255, 0.06);
    padding-bottom: 8px;
    font-size: 0.85rem;
  }
  .trim-item {
    background: rgba(15, 23, 42, 0.65);
    border: 1px solid rgba(255, 255, 255, 0.06);
    border-radius: 8px;
    padding: 10px 12px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    transition: all 0.2s ease;
  }
  .trim-item:hover {
    border-color: rgba(56, 189, 248, 0.3);
    background: rgba(20, 30, 52, 0.7);
  }
  .trim-item-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .ch-badge {
    display: inline-block;
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.68rem;
    font-weight: 700;
    padding: 2px 6px;
    border-radius: 4px;
    background: rgba(56, 189, 248, 0.15);
    color: var(--accent-cyan);
    margin-right: 6px;
    border: 1px solid rgba(56, 189, 248, 0.25);
  }
  .trim-name {
    font-size: 0.82rem;
    font-weight: 600;
    color: var(--text-main);
  }
  .trim-val-pill {
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.82rem;
    font-weight: 700;
    padding: 2px 8px;
    border-radius: 6px;
    transition: all 0.15s ease;
  }
  .trim-val-pill.pos {
    background: rgba(56, 189, 248, 0.15);
    color: var(--accent-cyan);
    border: 1px solid rgba(56, 189, 248, 0.3);
  }
  .trim-val-pill.neg {
    background: rgba(251, 146, 60, 0.15);
    color: var(--accent-orange);
    border: 1px solid rgba(251, 146, 60, 0.3);
  }
  .trim-val-pill.zero {
    background: rgba(52, 211, 153, 0.15);
    color: var(--accent-green);
    border: 1px solid rgba(52, 211, 153, 0.3);
  }
  .trim-slider-row input[type="range"] {
    width: 100%;
    accent-color: var(--accent-cyan);
    cursor: pointer;
  }
  .trim-btn-row {
    display: flex;
    align-items: center;
    gap: 5px;
    flex-wrap: wrap;
  }
  .trim-btn-row button {
    padding: 3px 8px;
    font-size: 0.72rem;
    font-family: 'JetBrains Mono', monospace;
    border-radius: 5px;
    background: rgba(255, 255, 255, 0.05);
    border: 1px solid rgba(255, 255, 255, 0.1);
    color: var(--text-muted);
  }
  .trim-btn-row button:hover {
    color: var(--text-main);
    background: rgba(255, 255, 255, 0.15);
    border-color: var(--accent-cyan);
  }
  .trim-btn-row button.zero-btn {
    background: rgba(52, 211, 153, 0.1);
    color: var(--accent-green);
    border-color: rgba(52, 211, 153, 0.25);
  }
  .eff-angle {
    margin-left: auto;
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.72rem;
    color: var(--text-muted);
  }
  .trim-toast {
    padding: 10px 16px;
    background: rgba(52, 211, 153, 0.15);
    border: 1px solid rgba(52, 211, 153, 0.35);
    border-radius: 8px;
    color: var(--accent-green);
    font-size: 0.82rem;
    font-weight: 600;
    text-align: center;
    margin-top: 8px;
    animation: fadeIn 0.3s ease;
  }
  @keyframes fadeIn {
    from { opacity: 0; transform: translateY(-6px); }
    to { opacity: 1; transform: translateY(0); }
  }
</style>
</head>
<body>

<header>
  <div class="title-group">
    <h1>ZEVEN S3 QUADRUPED</h1>
    <span style="font-size: 0.8rem; color: var(--text-muted);" class="mono">ESP32-S3 FreeRTOS Monitor</span>
  </div>

  <nav class="nav-tabs">
    <button class="nav-tab active" id="tab-dashboard" onclick="switchPage('dashboard')">
      <svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="3" width="7" height="7"/><rect x="14" y="3" width="7" height="7"/><rect x="14" y="14" width="7" height="7"/><rect x="3" y="14" width="7" height="7"/></svg>
      <span>Dashboard</span>
    </button>
    <button class="nav-tab" id="tab-settings" onclick="switchPage('settings')">
      <svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M19.4 15a1.65 1.65 0 0 0 .33 1.82l.06.06a2 2 0 0 1 0 2.83 2 2 0 0 1-2.83 0l-.06-.06a1.65 1.65 0 0 0-1.82-.33 1.65 1.65 0 0 0-1 1.51V21a2 2 0 0 1-2 2 2 2 0 0 1-2-2v-.09A1.65 1.65 0 0 0 9 19.4a1.65 1.65 0 0 0-1.82.33l-.06.06a2 2 0 0 1-2.83 0 2 2 0 0 1 0-2.83l.06-.06a1.65 1.65 0 0 0 .33-1.82 1.65 1.65 0 0 0-1.51-1H3a2 2 0 0 1-2-2 2 2 0 0 1 2-2h.09A1.65 1.65 0 0 0 4.6 9a1.65 1.65 0 0 0-.33-1.82l-.06-.06a2 2 0 0 1 0-2.83 2 2 0 0 1 2.83 0l.06.06a1.65 1.65 0 0 0 1.82.33H9a1.65 1.65 0 0 0 1-1.51V3a2 2 0 0 1 2-2 2 2 0 0 1 2 2v.09a1.65 1.65 0 0 0 1 1.51 1.65 1.65 0 0 0 1.82-.33l.06-.06a2 2 0 0 1 2.83 0 2 2 0 0 1 0 2.83l-.06.06a1.65 1.65 0 0 0-.33 1.82V9a1.65 1.65 0 0 0 1.51 1H21a2 2 0 0 1 2 2 2 2 0 0 1-2 2h-.09a1.65 1.65 0 0 0-1.51 1z"/></svg>
      <span>Servo Trims</span>
    </button>
  </nav>

  <div id="connStatus" class="status-badge">
    <span class="status-dot"></span>
    <span id="connText">DEMO SIMULATION</span>
  </div>
</header>

<div class="grid-container" id="page-dashboard">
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

      <!-- 3x ToF Sensors (Wall Following & Proximity) -->
      <div class="sensor-subgroup">
        <div class="subgroup-title">
          <span>3x VL53L0X TOF (WALL FOLLOWING)</span>
          <span class="hex-pill" id="wallZoneStatus" style="color: var(--accent-cyan); font-weight: 700;">OPEN AREA (>16cm)</span>
        </div>
        <div class="tof-grid">
          <div class="metric-box">
            <div class="metric-val" id="tof0">200 mm</div>
            <div class="metric-lbl">FRONT (<span id="tof0Hex">0x00C8</span>)</div>
          </div>
          <div class="metric-box">
            <div class="metric-val" id="tof1">350 mm</div>
            <div class="metric-lbl">LEFT: <span id="tof1Status" style="font-weight:700; color:#34d399;">OPEN (>16cm)</span></div>
          </div>
          <div class="metric-box">
            <div class="metric-val" id="tof2">342 mm</div>
            <div class="metric-lbl">RIGHT: <span id="tof2Status" style="font-weight:700; color:#34d399;">OPEN (>16cm)</span></div>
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
          <div class="slider-label"><span>Leg Lifting Height (mm)</span><span id="val_lift">30.0 mm</span></div>
          <input type="range" id="p_lift" min="10.0" max="60.0" step="1.0" value="30.0" oninput="updateLabel('lift', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Stride Length (mm)</span><span id="val_stride">75.0 mm</span></div>
          <input type="range" id="p_stride" min="50.0" max="150.0" step="1.0" value="75.0" oninput="updateLabel('stride', this.value, ' mm')">
        </div>
        <div class="slider-item">
          <div class="slider-label"><span>Walking Speed (Gait Pace)</span><span id="val_speed" style="font-weight: 700; color: var(--accent-cyan);">1.0x (1200 ms)</span></div>
          <input type="range" id="p_speed" min="0.5" max="5.0" step="0.1" value="1.0" oninput="updateLabel('speed', this.value, 'x')">
          <div style="display: flex; gap: 6px; margin-top: 4px;">
            <button type="button" style="flex: 1; padding: 4px 4px; font-size: 0.68rem;" onclick="setSpeedPreset(1.0)">1.0x (Med)</button>
            <button type="button" style="flex: 1; padding: 4px 4px; font-size: 0.68rem;" onclick="setSpeedPreset(2.0)">2.0x (Fast)</button>
            <button type="button" style="flex: 1; padding: 4px 4px; font-size: 0.68rem;" onclick="setSpeedPreset(3.5)">3.5x (Turbo)</button>
            <button type="button" class="primary" style="flex: 1.2; padding: 4px 4px; font-size: 0.68rem; background: linear-gradient(135deg, #f59e0b 0%, #ef4444 100%); border: none; font-weight: bold;" onclick="setSpeedPreset(5.0)">⚡ MAX (5.0x)</button>
          </div>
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
      <div class="btn-row" style="margin-top: 6px;">
        <button id="btnWallAuto" style="flex: 1.4; font-weight: 700; background: linear-gradient(135deg, #0284c7 0%, #0369a1 100%); border: 1px solid rgba(56, 189, 248, 0.4); box-shadow: 0 4px 12px rgba(2, 132, 199, 0.35);" onclick="setMode('follow_wall_auto')">🧱 WALL FOLLOW (AUTO)</button>
        <button id="btnWallLeft" style="flex: 1; background: #1e293b; border: 1px solid #38bdf8;" onclick="setMode('follow_wall_left')">🧱 WALL (LEFT)</button>
        <button id="btnWallRight" style="flex: 1; background: #1e293b; border: 1px solid #38bdf8;" onclick="setMode('follow_wall_right')">🧱 WALL (RIGHT)</button>
      </div>

      <!-- BALL GRAB MECHANISM CONTROLS (GPIO 4) -->
      <div style="margin-top: 14px; padding: 12px 14px; background: rgba(15, 23, 42, 0.75); border: 1px solid var(--card-border); border-radius: 12px; display: flex; flex-direction: column; gap: 10px;">
        <div style="display: flex; justify-content: space-between; align-items: center;">
          <span style="font-size: 0.85rem; font-weight: 700; color: var(--accent-cyan); display: flex; align-items: center; gap: 6px;">
            <span>⚽</span> Ball Mechanism (GPIO 4)
          </span>
          <span id="grabStatusBadge" class="hex-pill" style="background: rgba(56, 189, 248, 0.15); color: var(--accent-cyan); font-weight: 600;">IDLE (90°)</span>
        </div>
        <div style="display: flex; gap: 10px; flex-wrap: wrap;">
          <button type="button" id="btnGetBall" class="primary" style="flex: 1.5; min-width: 140px; padding: 10px 14px; font-weight: 700; font-size: 0.82rem; background: linear-gradient(135deg, #10b981 0%, #059669 100%); border: none; box-shadow: 0 4px 12px rgba(16, 185, 129, 0.35); display: flex; align-items: center; justify-content: center; gap: 8px;" onclick="getBall()">
            <span style="font-size: 1.1rem;">⚽</span> GET BALL
          </button>
          <button type="button" id="btnReleaseBall" class="primary" style="flex: 1.5; min-width: 140px; padding: 10px 14px; font-weight: 700; font-size: 0.82rem; background: linear-gradient(135deg, #f59e0b 0%, #d97706 100%); border: none; box-shadow: 0 4px 12px rgba(245, 158, 11, 0.35); display: flex; align-items: center; justify-content: center; gap: 8px;" onclick="releaseBall()">
            <span style="font-size: 1.1rem;">⚡</span> RELEASE BALL
          </button>
          <button type="button" id="btnAbortBall" style="flex: 0.8; min-width: 90px; padding: 10px 10px; font-size: 0.78rem; font-weight: 600; background: rgba(239, 68, 68, 0.15); border: 1px solid rgba(239, 68, 68, 0.4); color: #fca5a5;" onclick="abortBall()">
            ABORT
          </button>
        </div>
        <div style="font-size: 0.70rem; color: var(--text-muted); display: flex; justify-content: space-between;">
          <span>Keys: <b>V</b> (Get Ball) / <b>R</b> (Release Ball)</span>
          <span id="grabDegLabel" style="font-family: 'JetBrains Mono', monospace; color: var(--accent-cyan);">Servo: 90.0°</span>
        </div>
      </div>
    </div>
  </div>
</div>

<!-- SETTINGS PAGE: SERVO TRIMS CALIBRATION -->
<div id="page-settings" class="settings-page" style="display: none;">
  <div class="card" style="width: 100%;">
    <div class="card-header">
      <div>
        <span class="card-title">⚙️ Hardware Servo Trim Calibration</span>
        <div style="font-size: 0.78rem; color: var(--text-muted); margin-top: 4px;">
          Calibrate zero-point offsets in degrees (-30.0° to +30.0°) for each joint. Trims are applied live to mechanical neutral and can be permanently saved to ESP32 Flash (NVS).
        </div>
      </div>
      <div style="display: flex; gap: 8px; align-items: center; flex-wrap: wrap;">
        <button class="primary" style="padding: 7px 14px; font-size: 0.78rem;" onclick="saveTrimsToFlash()">💾 SAVE TO FLASH (NVS)</button>
        <button style="padding: 7px 14px; font-size: 0.78rem;" onclick="testStandPose()">⚡ STAND POSE TEST</button>
        <button class="danger" style="padding: 7px 14px; font-size: 0.78rem;" onclick="resetAllTrims()">↺ RESET ALL (0°)</button>
      </div>
    </div>

    <div id="trimToast" class="trim-toast" style="display: none;"></div>

    <div class="trims-grid">
      <!-- FRONT LEFT (FL) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan); font-weight: 700;">FRONT LEFT LEG (FL)</span>
          <span class="hex-pill">CH 0 & CH 1</span>
        </div>
        <!-- FL1: Ch 0 -->
        <div class="trim-item" id="trim-card-0">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 0</span>
              <span class="trim-name">left_front_1 (FL Motor 1 / link1)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-0">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-0" oninput="onTrimInput(0, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(0, -1.0)">-1°</button>
            <button onclick="stepTrim(0, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(0, 0)">0.0°</button>
            <button onclick="stepTrim(0, +0.1)">+0.1°</button>
            <button onclick="stepTrim(0, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-0">Eff: 90.0°</span>
          </div>
        </div>
        <!-- FL2: Ch 1 -->
        <div class="trim-item" id="trim-card-1">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 1</span>
              <span class="trim-name">left_front_2 (FL Motor 2 / link2)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-1">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-1" oninput="onTrimInput(1, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(1, -1.0)">-1°</button>
            <button onclick="stepTrim(1, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(1, 0)">0.0°</button>
            <button onclick="stepTrim(1, +0.1)">+0.1°</button>
            <button onclick="stepTrim(1, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-1">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- FRONT RIGHT (FR) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-orange); font-weight: 700;">FRONT RIGHT LEG (FR)</span>
          <span class="hex-pill">CH 4 & CH 5</span>
        </div>
        <!-- FR1: Ch 4 -->
        <div class="trim-item" id="trim-card-4">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 4</span>
              <span class="trim-name">right_front_1 (FR Motor 1 / link5)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-4">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-4" oninput="onTrimInput(4, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(4, -1.0)">-1°</button>
            <button onclick="stepTrim(4, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(4, 0)">0.0°</button>
            <button onclick="stepTrim(4, +0.1)">+0.1°</button>
            <button onclick="stepTrim(4, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-4">Eff: 90.0°</span>
          </div>
        </div>
        <!-- FR2: Ch 5 -->
        <div class="trim-item" id="trim-card-5">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 5</span>
              <span class="trim-name">right_front_2 (FR Motor 2 / link6)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-5">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-5" oninput="onTrimInput(5, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(5, -1.0)">-1°</button>
            <button onclick="stepTrim(5, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(5, 0)">0.0°</button>
            <button onclick="stepTrim(5, +0.1)">+0.1°</button>
            <button onclick="stepTrim(5, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-5">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- REAR LEFT (RL) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan); font-weight: 700;">REAR LEFT LEG (RL)</span>
          <span class="hex-pill">CH 2 & CH 3</span>
        </div>
        <!-- RL1: Ch 2 -->
        <div class="trim-item" id="trim-card-2">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 2</span>
              <span class="trim-name">left_back_1 (RL Motor 1 / link3)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-2">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-2" oninput="onTrimInput(2, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(2, -1.0)">-1°</button>
            <button onclick="stepTrim(2, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(2, 0)">0.0°</button>
            <button onclick="stepTrim(2, +0.1)">+0.1°</button>
            <button onclick="stepTrim(2, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-2">Eff: 90.0°</span>
          </div>
        </div>
        <!-- RL2: Ch 3 -->
        <div class="trim-item" id="trim-card-3">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 3</span>
              <span class="trim-name">left_back_2 (RL Motor 2 / link4)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-3">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-3" oninput="onTrimInput(3, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(3, -1.0)">-1°</button>
            <button onclick="stepTrim(3, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(3, 0)">0.0°</button>
            <button onclick="stepTrim(3, +0.1)">+0.1°</button>
            <button onclick="stepTrim(3, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-3">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- REAR RIGHT (RR) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-orange); font-weight: 700;">REAR RIGHT LEG (RR)</span>
          <span class="hex-pill">CH 6 & CH 7</span>
        </div>
        <!-- RR1: Ch 6 -->
        <div class="trim-item" id="trim-card-6">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 6</span>
              <span class="trim-name">right_back_1 (RR Motor 1 / link7)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-6">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-6" oninput="onTrimInput(6, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(6, -1.0)">-1°</button>
            <button onclick="stepTrim(6, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(6, 0)">0.0°</button>
            <button onclick="stepTrim(6, +0.1)">+0.1°</button>
            <button onclick="stepTrim(6, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-6">Eff: 90.0°</span>
          </div>
        </div>
        <!-- RR2: Ch 7 -->
        <div class="trim-item" id="trim-card-7">
          <div class="trim-item-header">
            <div>
              <span class="ch-badge">CH 7</span>
              <span class="trim-name">right_back_2 (RR Motor 2 / link8)</span>
            </div>
            <span class="trim-val-pill zero" id="trim-val-7">0.0°</span>
          </div>
          <div class="trim-slider-row">
            <input type="range" min="-30" max="30" step="0.5" value="0" id="slider-trim-7" oninput="onTrimInput(7, this.value)">
          </div>
          <div class="trim-btn-row">
            <button onclick="stepTrim(7, -1.0)">-1°</button>
            <button onclick="stepTrim(7, -0.1)">-0.1°</button>
            <button class="zero-btn" onclick="setTrim(7, 0)">0.0°</button>
            <button onclick="stepTrim(7, +0.1)">+0.1°</button>
            <button onclick="stepTrim(7, +1.0)">+1°</button>
            <span class="eff-angle" id="eff-7">Eff: 90.0°</span>
          </div>
        </div>
      </div>
    </div>
  </div>
</div>

<script>
  // Servo Trims Management
  let currentTrims = [0, 0, 0, 0, 0, 0, 0, 0];
  let _trimDebounce = null;
  let lastAngles = [90, 90, 90, 90, 90, 90, 90, 90];

  function switchPage(page) {
    const dashPage = document.getElementById('page-dashboard');
    const settPage = document.getElementById('page-settings');
    const tabDash  = document.getElementById('tab-dashboard');
    const tabSett  = document.getElementById('tab-settings');

    if (page === 'settings') {
      dashPage.style.display = 'none';
      settPage.style.display = 'flex';
      tabDash.classList.remove('active');
      tabSett.classList.add('active');
      updateAllTrimDisplays();
    } else {
      dashPage.style.display = 'grid';
      settPage.style.display = 'none';
      tabDash.classList.add('active');
      tabSett.classList.remove('active');
    }
  }

  function updateTrimUI(ch, val) {
    const v = Math.round(parseFloat(val) * 10) / 10;
    currentTrims[ch] = v;
    const pill = document.getElementById('trim-val-' + ch);
    const slider = document.getElementById('slider-trim-' + ch);
    const eff = document.getElementById('eff-' + ch);

    if (slider) slider.value = v;
    if (pill) {
      pill.textContent = (v > 0 ? '+' : '') + v.toFixed(1) + '°';
      pill.className = 'trim-val-pill ' + (Math.abs(v) < 0.01 ? 'zero' : (v > 0 ? 'pos' : 'neg'));
    }
    if (eff) {
      const effAng = (lastAngles[ch] || 90.0) + v;
      eff.textContent = `Eff: ${effAng.toFixed(1)}°`;
    }
  }

  function updateAllTrimDisplays() {
    for (let i = 0; i < 8; i++) {
      updateTrimUI(i, currentTrims[i]);
    }
  }

  function onTrimInput(ch, val) {
    updateTrimUI(ch, val);
    if (_trimDebounce) clearTimeout(_trimDebounce);
    _trimDebounce = setTimeout(() => {
      sendTrims(false);
    }, 40);
  }

  function stepTrim(ch, delta) {
    let v = Math.round((currentTrims[ch] + delta) * 10) / 10;
    v = Math.max(-30.0, Math.min(30.0, v));
    updateTrimUI(ch, v);
    sendTrims(false);
  }

  function setTrim(ch, val) {
    updateTrimUI(ch, val);
    sendTrims(false);
  }

  function resetAllTrims() {
    for (let i = 0; i < 8; i++) {
      updateTrimUI(i, 0.0);
    }
    sendTrims(false);
    showTrimToast('↺ All servo trims reset to 0.0°');
  }

  function saveTrimsToFlash() {
    sendTrims(true);
    showTrimToast('💾 Successfully saved all trims to ESP32 Flash (NVS)!');
  }

  function testStandPose() {
    stopRobot();
    showTrimToast('⚡ Robot standing at neutral mid pose (90°)');
  }

  function showTrimToast(msg) {
    const t = document.getElementById('trimToast');
    if (t) {
      t.textContent = msg;
      t.style.display = 'block';
      setTimeout(() => { t.style.display = 'none'; }, 3500);
    }
  }

  function sendTrims(save = false) {
    if (isDemoMode) {
      showTrimToast(save ? '💾 Trims saved (Simulation Mode)' : 'Applied live (Simulation Mode)');
      return;
    }
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({
      cmd: "trims",
      trims: currentTrims,
      save: save
    }));
  }

  function handleTrimsUpdate(trims) {
    if (Array.isArray(trims) && trims.length >= 8) {
      for (let i = 0; i < 8; i++) {
        currentTrims[i] = parseFloat(trims[i]) || 0.0;
      }
      updateAllTrimDisplays();
    }
  }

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
        lastAngles[i] = v;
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
        const eff = document.getElementById('eff-' + i);
        if (eff) {
          const effAng = v + currentTrims[i];
          eff.textContent = `Eff: ${effAng.toFixed(1)}°`;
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
      const THRESH_OPEN_MM = 160; // > 16 cm is considered open area
      for (let i = 0; i < 3; i++) {
        const mmEl = document.getElementById('tof' + i);
        const hexEl = document.getElementById('tof' + i + 'Hex');
        const val = d.tof[i].mm;
        // Readings < 10 mm indicate out-of-range (> max distance, open space)
        if (mmEl) mmEl.innerText = (val >= 10 && val < 60000 ? val + ' mm' : '> 1.2 m (OPEN)');
        if (hexEl) hexEl.innerText = d.tof[i].hex;
      }

      const dF = d.tof[0].mm;
      const dL = d.tof[1].mm;
      const dR = d.tof[2].mm;
      // Below 10 mm means out-of-range -> open space (> 16 cm)
      const leftOpen = (dL < 10 || dL > THRESH_OPEN_MM || dL >= 60000);
      const rightOpen = (dR < 10 || dR > THRESH_OPEN_MM || dR >= 60000);
      const frontBlocked = (dF >= 10 && dF <= 140);

      const elLStatus = document.getElementById('tof1Status');
      if (elLStatus) {
        elLStatus.innerText = leftOpen ? 'OPEN (>16cm)' : 'WALL (' + dL + 'mm)';
        elLStatus.style.color = leftOpen ? '#34d399' : '#38bdf8';
      }
      const elRStatus = document.getElementById('tof2Status');
      if (elRStatus) {
        elRStatus.innerText = rightOpen ? 'OPEN (>16cm)' : 'WALL (' + dR + 'mm)';
        elRStatus.style.color = rightOpen ? '#34d399' : '#38bdf8';
      }

      const wallBadge = document.getElementById('wallZoneStatus');
      if (wallBadge) {
        if (frontBlocked) {
          wallBadge.innerText = 'FRONT BLOCKED (' + dF + 'mm)';
          wallBadge.style.color = '#f87171';
        } else if (!leftOpen && !rightOpen) {
          wallBadge.innerText = 'CORRIDOR (BOTH WALLS)';
          wallBadge.style.color = '#f59e0b';
        } else if (!leftOpen) {
          wallBadge.innerText = 'LEFT WALL DETECTED';
          wallBadge.style.color = '#38bdf8';
        } else if (!rightOpen) {
          wallBadge.innerText = 'RIGHT WALL DETECTED';
          wallBadge.style.color = '#38bdf8';
        } else {
          wallBadge.innerText = 'OPEN AREA (>16cm)';
          wallBadge.style.color = '#34d399';
        }
      }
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

    if (d.grab) {
      const gDeg = d.grab.deg !== undefined ? d.grab.deg : 90.0;
      const gState = d.grab.state || 0;
      const degLbl = document.getElementById('grabDegLabel');
      if (degLbl) degLbl.textContent = `Servo: ${gDeg.toFixed(1)}°`;

      const badge = document.getElementById('grabStatusBadge');
      if (badge) {
        const stateLabels = [
          `IDLE (${gDeg.toFixed(0)}°)`,
          `LOWERING (${gDeg.toFixed(0)}°)`,
          `WALK TO BALL`,
          `STOPPING`,
          `HOLDING BALL`,
          `LIFTING UP`,
          `RELEASING (${gDeg.toFixed(0)}°)`
        ];
        const lbl = stateLabels[gState] || `STATE ${gState} (${gDeg.toFixed(0)}°)`;
        badge.textContent = lbl;
        if (gState === 0) {
          badge.style.background = 'rgba(56, 189, 248, 0.15)';
          badge.style.color = 'var(--accent-cyan)';
        } else if (gState >= 1 && gState <= 5) {
          badge.style.background = 'rgba(16, 185, 129, 0.2)';
          badge.style.color = '#34d399';
        } else {
          badge.style.background = 'rgba(245, 158, 11, 0.2)';
          badge.style.color = '#fbbf24';
        }
      }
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
    ws.binaryType = "arraybuffer";
    ws.onopen = () => {
      _wsReconnectMs = 1000;  // reset back-off on successful connect
      if (_wsReconnectTimer) { clearTimeout(_wsReconnectTimer); _wsReconnectTimer = null; }
      document.getElementById('connStatus').style.background = 'rgba(52, 211, 153, 0.15)';
      document.getElementById('connStatus').style.color = 'var(--accent-green)';
      document.getElementById('connText').innerText = 'CONNECTED';
      // Stop demo simulation now that we have a real connection
      isDemoMode = false;
      if (_demoInterval) { clearInterval(_demoInterval); _demoInterval = null; }
      // Fetch latest saved trims from robot
      ws.send(JSON.stringify({ cmd: "get_trims" }));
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
        if (evt.data instanceof ArrayBuffer) {
          const dv = new DataView(evt.data);
          if (dv.getUint8(0) === 0xAA && dv.getUint8(1) === 0x01) {
            const angles = [];
            for (let i = 0; i < 8; i++) {
              angles.push(dv.getInt16(2 + i * 2, true) / 10.0);
            }
            const grabDeg = dv.getInt16(18, true) / 10.0;
            const grabState = dv.getUint8(20);
            const irMask = dv.getUint8(21);
            const irHex = "0x" + irMask.toString(16).toUpperCase().padStart(2, '0');
            const irVals = [];
            for (let i = 0; i < 8; i++) {
              irVals.push((irMask >> (7 - i)) & 1);
            }
            const tof = [];
            for (let i = 0; i < 3; i++) {
              const mm = dv.getUint16(22 + i * 2, true);
              tof.push({ mm: mm, hex: "0x" + mm.toString(16).toUpperCase().padStart(4, '0') });
            }
            const ax = dv.getInt16(28, true);
            const ay = dv.getInt16(30, true);
            const az = dv.getInt16(32, true);
            const gx = dv.getInt16(34, true);
            const gy = dv.getInt16(36, true);
            const gz = dv.getInt16(38, true);
            const colorId = dv.getUint8(40);
            const line_err = dv.getInt16(41, true) / 10.0;

            renderTelemetry({
              angles: angles,
              grab: { deg: grabDeg, state: grabState },
              ir: { hex: irHex, vals: irVals },
              tof: tof,
              imu: {
                ax: ax, ay: ay, az: az,
                gx: gx, gy: gy, gz: gz,
                hex: `AX:0x${(ax & 0xFFFF).toString(16).toUpperCase().padStart(4, '0')} AY:0x${(ay & 0xFFFF).toString(16).toUpperCase().padStart(4, '0')} AZ:0x${(az & 0xFFFF).toString(16).toUpperCase().padStart(4, '0')}`
              },
              color: { id: colorId, hex: `COLOR:0x0${colorId}` },
              line_err: line_err
            });
          }
        } else if (typeof evt.data === 'string') {
          if (evt.data.startsWith('T,')) {
            const parsed = parseCSVTelemetry(evt.data);
            if (parsed) renderTelemetry(parsed);
          } else {
            const parsed = JSON.parse(evt.data);
            if (parsed.type === 'trims') {
              handleTrimsUpdate(parsed.trims);
            } else {
              renderTelemetry(parsed);
            }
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

  // Ball Grab Mechanism Handlers
  let _demoGrabTimeout = null;
  let demoGrabAngle = 90.0;
  let demoGrabState = 0;

  function getBall() {
    const badge = document.getElementById('grabStatusBadge');
    if (badge) {
      badge.textContent = 'GRABBING...';
      badge.style.background = 'rgba(16, 185, 129, 0.2)';
      badge.style.color = '#34d399';
    }
    if (isDemoMode) {
      simulateGrabSequence();
      return;
    }
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "grab" }));
    }
  }

  function releaseBall() {
    const badge = document.getElementById('grabStatusBadge');
    if (badge) {
      badge.textContent = 'RELEASING...';
      badge.style.background = 'rgba(245, 158, 11, 0.2)';
      badge.style.color = '#fbbf24';
    }
    if (isDemoMode) {
      simulateReleaseSequence();
      return;
    }
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "release" }));
    }
  }

  function abortBall() {
    const badge = document.getElementById('grabStatusBadge');
    if (badge) {
      badge.textContent = 'ABORTING...';
      badge.style.background = 'rgba(239, 68, 68, 0.2)';
      badge.style.color = '#f87171';
    }
    if (isDemoMode) {
      if (_demoGrabTimeout) clearTimeout(_demoGrabTimeout);
      demoGrabAngle = 90.0;
      demoGrabState = 0;
      return;
    }
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "abort_grab" }));
    }
  }

  function simulateGrabSequence() {
    if (_demoGrabTimeout) clearTimeout(_demoGrabTimeout);
    demoGrabState = 1; // Lowering
    demoGrabAngle = 20.0;
    _demoGrabTimeout = setTimeout(() => {
      demoGrabState = 2; // Walk
      _demoGrabTimeout = setTimeout(() => {
        demoGrabState = 4; // Hold
        _demoGrabTimeout = setTimeout(() => {
          demoGrabState = 5; // Lift up
          demoGrabAngle = 90.0;
          _demoGrabTimeout = setTimeout(() => {
            demoGrabState = 0; // Idle
          }, 800);
        }, 1200);
      }, 1000);
    }, 800);
  }

  function simulateReleaseSequence() {
    if (_demoGrabTimeout) clearTimeout(_demoGrabTimeout);
    demoGrabState = 6; // Release
    demoGrabAngle = 120.0;
    _demoGrabTimeout = setTimeout(() => {
      demoGrabAngle = 90.0;
      demoGrabState = 0; // Idle
    }, 1500);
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
    else if (k === 'v') getBall();
    else if (k === 'r') releaseBall();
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
        line_err: Math.sin(_demoPhase * 0.5) * 5.5,
        grab: { deg: demoGrabAngle, state: demoGrabState }
      });
    }, 45);
  }

  let _paramDebounce = null;
  function updateLabel(id, val, suffix) {
    const el = document.getElementById('val_' + id);
    if (id === 'speed') {
      const spd = parseFloat(val);
      const ms = Math.max(240, Math.round(1200 / spd));
      const tag = spd >= 4.5 ? ' ⚡ MAX' : (spd >= 3.0 ? ' (Turbo)' : (spd >= 2.0 ? ' (Fast)' : ''));
      if (el) {
        el.innerText = `${spd.toFixed(1)}x (${ms} ms)${tag}`;
        el.style.color = spd >= 4.0 ? 'var(--accent-red)' : (spd >= 2.5 ? 'var(--accent-amber)' : 'var(--accent-cyan)');
      }
    } else {
      if (el) el.innerText = val + suffix;
    }
    if (id === 'ground') {
      GEOM.ground = parseFloat(val);
      standThetas = getStandThetas(GEOM.ground);
    }
    // Live update parameters to robot over WebSocket
    if (_paramDebounce) clearTimeout(_paramDebounce);
    _paramDebounce = setTimeout(sendParams, 60);
  }

  function setSpeedPreset(val) {
    const slider = document.getElementById('p_speed');
    if (slider) {
      slider.value = val;
      updateLabel('speed', val, 'x');
      sendParams();
    }
  }

  function sendParams() {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    const spd = parseFloat(document.getElementById('p_speed')?.value || 1.0);
    const cycleMs = Math.max(240, Math.round(1200 / spd));
    ws.send(JSON.stringify({
      cmd: "params",
      speed: spd,
      cycle_ms: cycleMs,
      ground: parseFloat(document.getElementById('p_ground').value),
      lift: parseFloat(document.getElementById('p_lift').value),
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
    const ctrlEl = document.getElementById('ctrlMode');
    if (ctrlEl) {
      if (mode === 'follow_wall_auto') ctrlEl.innerText = 'WALL FOLLOW (AUTO)';
      else if (mode === 'follow_wall_left') ctrlEl.innerText = 'WALL (LEFT)';
      else if (mode === 'follow_wall_right') ctrlEl.innerText = 'WALL (RIGHT)';
      else if (mode === 'follow_line') ctrlEl.innerText = 'LINE FOLLOW (PID)';
      else ctrlEl.innerText = mode.toUpperCase();
    }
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
    updateAllTrimDisplays();
  };
</script>
</body>
</html>

)rawliteral";
