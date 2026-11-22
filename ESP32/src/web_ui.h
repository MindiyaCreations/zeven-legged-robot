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
<title>Zeven ESP32-S3 Quadruped Telemetry & Calibration</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&family=JetBrains+Mono:wght@400;500;600;700&display=swap" rel="stylesheet">
<style>
  :root {
    --bg-dark: #070b14;
    --card-bg: rgba(15, 23, 42, 0.78);
    --card-border: rgba(56, 189, 248, 0.22);
    --accent-cyan: #38bdf8;
    --accent-blue: #0284c7;
    --accent-amber: #fbbf24;
    --accent-orange: #fb923c;
    --accent-green: #34d399;
    --accent-red: #f87171;
    --accent-purple: #c084fc;
    --text-main: #f1f5f9;
    --text-muted: #94a3b8;
    --b: #1e293b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
  body {
    background: radial-gradient(circle at 50% 8%, #0f172a 0%, var(--bg-dark) 100%);
    color: var(--text-main);
    font-family: 'Inter', system-ui, sans-serif;
    min-height: 100vh;
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 14px;
    overflow-x: hidden;
  }
  header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 10px 18px;
    background: var(--card-bg);
    backdrop-filter: blur(12px);
    border: 1px solid var(--card-border);
    border-radius: 12px;
    flex-wrap: wrap;
    gap: 10px;
  }
  .title-group { display: flex; align-items: baseline; gap: 12px; }
  .title-group h1 { font-size: 1.25rem; font-weight: 700; color: var(--accent-cyan); letter-spacing: -0.5px; }
  .mono { font-family: 'JetBrains Mono', monospace; }
  .status-badge {
    padding: 4px 10px;
    border-radius: 20px;
    font-size: 0.75rem;
    font-weight: 700;
    display: flex;
    align-items: center;
    gap: 6px;
    background: rgba(251, 191, 36, 0.15);
    color: var(--accent-amber);
    border: 1px solid currentColor;
    font-family: 'JetBrains Mono', monospace;
  }

  /* Full-page red overlay while the robot is not connected */
  .disc-overlay {
    position: fixed;
    inset: 0;
    z-index: 1000;
    display: none;
    align-items: center;
    justify-content: center;
    padding: 16px;
    background: rgba(127, 29, 29, 0.55);
    backdrop-filter: blur(5px) grayscale(0.7);
    -webkit-backdrop-filter: blur(5px) grayscale(0.7);
  }
  .disc-overlay.show { display: flex; }
  .disc-card {
    text-align: center;
    padding: 28px 40px;
    border-radius: 16px;
    background: rgba(15, 23, 42, 0.94);
    border: 2px solid var(--accent-red);
    animation: disc-pulse 1.6s ease-in-out infinite;
  }
  .disc-card svg { color: var(--accent-red); }
  .disc-title {
    color: var(--accent-red);
    font: 800 2rem 'JetBrains Mono', monospace;
    letter-spacing: 4px;
    margin-top: 6px;
  }
  .disc-sub { color: #e2e8f0; margin-top: 8px; font-size: 0.85rem; }
  @keyframes disc-pulse {
    0%, 100% { box-shadow: 0 0 18px rgba(248, 113, 113, 0.35); }
    50%      { box-shadow: 0 0 42px rgba(248, 113, 113, 0.75); }
  }

  /* Task 1 grid navigation card */
  .t1-body { display: grid; grid-template-columns: minmax(150px, 200px) 1fr; gap: 12px; align-items: start; }
  @media (max-width: 560px) { .t1-body { grid-template-columns: 1fr; } }
  .t1-map { width: 100%; height: auto; display: block; background: #020617; border-radius: 10px; border: 1px solid var(--card-border); }
  .t1-info { display: flex; flex-direction: column; font-size: 0.76rem; min-width: 0; }
  .t1-row { display: flex; justify-content: space-between; gap: 10px; padding: 3px 0; border-bottom: 1px dashed rgba(148, 163, 184, 0.15); }
  .t1-row span { color: var(--text-muted); white-space: nowrap; }
  .t1-row b { text-align: right; overflow-wrap: anywhere; }
  .t1-event { margin-top: 10px; padding: 7px 9px; border-radius: 8px; background: rgba(56, 189, 248, 0.08); border-left: 3px solid var(--accent-cyan); font-size: 0.78rem; }
  .t1-btns { margin-top: 10px; flex-wrap: wrap; }
  .t1-btns button { flex: 1 1 120px; padding: 7px 6px; font-size: 0.70rem; font-weight: 700; }
  .t1-log-head { display: flex; justify-content: space-between; align-items: center; margin-top: 10px; font-size: 0.70rem; color: var(--text-muted); font-weight: 700; letter-spacing: 0.5px; }
  .t1-log-head button { padding: 2px 8px; font-size: 0.65rem; }
  .t1-log { margin-top: 4px; max-height: 150px; overflow-y: auto; font-size: 0.68rem; line-height: 1.45; background: #020617; border-radius: 8px; padding: 6px 8px; border: 1px solid var(--card-border); }
  .t1-log:empty::before { content: 'No events yet'; color: var(--text-muted); }
  .t1-log .fail { color: var(--accent-red); }
  .t1-log .done { color: var(--accent-green); }
  .t2-steps { list-style: none; margin: 0; padding: 0; display: flex; flex-direction: column; gap: 4px; font-size: 0.74rem; }
  .t2-steps li { display: flex; gap: 8px; align-items: baseline; padding: 4px 8px; border-radius: 6px; color: var(--text-muted); border: 1px solid transparent; }
  .t2-steps li b { min-width: 16px; font-family: 'JetBrains Mono', monospace; }
  .t2-steps li.now { color: var(--text-main); border-color: var(--accent-cyan); background: rgba(56, 189, 248, 0.10); }
  .t2-steps li.done { color: var(--accent-green); }
  .t3-steps { max-height: 230px; overflow-y: auto; }
  .t3-stations { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .t3-station { border: 1px solid var(--card-border); border-radius: 8px; padding: 6px 8px; font-size: 0.72rem; display: flex; align-items: center; gap: 8px; }
  .t3-station.box { border-color: var(--accent-amber); box-shadow: 0 0 0 1px var(--accent-amber) inset; }
  .t3-swatch { width: 18px; height: 18px; border-radius: 50%; border: 2px solid #475569; flex: none; }
  .t2-steps li.failed { color: var(--accent-red); border-color: var(--accent-red); background: rgba(248, 113, 113, 0.10); }
  .status-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: currentColor;
    animation: pulse 1.8s infinite;
  }
  @keyframes pulse { 0%, 100% { opacity: 1; transform: scale(1); } 50% { opacity: 0.4; transform: scale(0.85); } }

  .grid-container {
    display: grid;
    grid-template-columns: 1.15fr 0.95fr;
    gap: 14px;
    align-items: start;
  }
  @media (max-width: 980px) {
    .grid-container { grid-template-columns: 1fr; }
  }

  .card {
    background: var(--card-bg);
    backdrop-filter: blur(14px);
    border: 1px solid var(--card-border);
    border-radius: 12px;
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 12px;
    box-shadow: 0 8px 24px rgba(0, 0, 0, 0.4);
  }
  .card-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    border-bottom: 1px solid rgba(255, 255, 255, 0.08);
    padding-bottom: 8px;
  }
  .card-title {
    font-size: 0.92rem;
    font-weight: 700;
    color: var(--accent-cyan);
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .hex-pill {
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.74rem;
    padding: 2px 8px;
    background: rgba(56, 189, 248, 0.12);
    color: var(--accent-cyan);
    border: 1px solid rgba(56, 189, 248, 0.3);
    border-radius: 6px;
    font-weight: 600;
  }

  /* Sensor Telemetry Components */
  .sensor-subgroup {
    background: rgba(255, 255, 255, 0.025);
    border: 1px solid rgba(255, 255, 255, 0.07);
    border-radius: 9px;
    padding: 10px;
    display: flex;
    flex-direction: column;
    gap: 8px;
  }
  .subgroup-title {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 0.75rem;
    color: var(--text-muted);
    font-weight: 600;
  }

  /* 8-Channel IR Bar */
  .ir-bar-container {
    display: flex;
    gap: 5px;
    justify-content: space-between;
  }
  .ir-cell {
    flex: 1;
    height: 28px;
    background: #0d1424;
    border-radius: 5px;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    font-size: 0.65rem;
    font-family: 'JetBrains Mono', monospace;
    color: var(--text-muted);
    border: 1px solid rgba(255, 255, 255, 0.1);
    transition: all 0.1s ease;
  }
  .ir-cell.active {
    background: linear-gradient(135deg, #10b981 0%, #34d399 100%);
    color: #000;
    box-shadow: 0 0 12px rgba(52, 211, 153, 0.7);
    font-weight: bold;
    border-color: #34d399;
  }
  .centroid-track {
    position: relative;
    height: 12px;
    background: #090e1a;
    border: 1px solid var(--b);
    border-radius: 6px;
    overflow: hidden;
    margin-top: 2px;
  }
  .centroid-center {
    position: absolute;
    left: 50%;
    top: 0;
    bottom: 0;
    width: 2px;
    background: rgba(255, 255, 255, 0.25);
    z-index: 1;
  }
  .centroid-needle {
    position: absolute;
    top: 1px;
    width: 10px;
    height: 10px;
    border-radius: 50%;
    background: var(--accent-amber);
    box-shadow: 0 0 8px var(--accent-amber);
    transform: translateX(-50%);
    transition: left 0.05s ease-out;
    left: 50%;
  }

  /* 3x ToF Grid */
  .tof-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
  .metric-box {
    background: #0d1526;
    padding: 8px;
    border-radius: 8px;
    border: 1px solid rgba(255, 255, 255, 0.06);
    text-align: center;
    display: flex;
    flex-direction: column;
    gap: 3px;
  }
  .metric-val {
    font-family: 'JetBrains Mono', monospace;
    font-size: 1.15rem;
    font-weight: 700;
    color: var(--accent-amber);
  }
  .metric-lbl {
    font-size: 0.68rem;
    color: var(--text-muted);
    font-weight: 600;
  }
  .metric-sub {
    font-size: 0.62rem;
    color: var(--text-muted);
    font-family: 'JetBrains Mono', monospace;
  }
  .meter-bar {
    height: 5px;
    background: #070b14;
    border-radius: 3px;
    overflow: hidden;
    margin-top: 2px;
  }
  .meter-bar-fill {
    height: 100%;
    background: var(--accent-cyan);
    transition: width 0.08s ease, background 0.2s ease;
    width: 0%;
  }

  /* IMU Grid & Attitude */
  .imu-grid {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 8px;
  }
  .imu-card {
    background: #0d1526;
    padding: 8px;
    border-radius: 8px;
    border: 1px solid rgba(255, 255, 255, 0.06);
    display: flex;
    flex-direction: column;
    gap: 4px;
    font-family: 'JetBrains Mono', monospace;
  }
  .imu-angle-row {
    display: flex;
    justify-content: space-between;
    font-size: 0.82rem;
  }

  /* Color Sensor Preview */
  .color-strip {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    flex-wrap: wrap;
  }
  .color-preview-box {
    width: 24px;
    height: 24px;
    border-radius: 6px;
    border: 2px solid rgba(255, 255, 255, 0.3);
    box-shadow: 0 0 10px rgba(0, 0, 0, 0.5);
  }
  .rgb-bars {
    display: flex;
    gap: 6px;
    flex: 1;
    min-width: 140px;
  }
  .rgb-bar-item {
    flex: 1;
    display: flex;
    flex-direction: column;
    gap: 2px;
    font-size: 0.64rem;
    font-family: 'JetBrains Mono', monospace;
  }

  /* D-Pad Buttons */
  .dpad-container {
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    padding: 4px;
  }
  .dpad-layout {
    display: grid;
    grid-template-columns: repeat(3, 76px);
    grid-template-rows: repeat(3, 68px);
    gap: 8px;
    justify-content: center;
    align-content: center;
    margin: 4px auto;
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
    transition: all 0.12s ease;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.4);
    font-family: 'JetBrains Mono', monospace;
  }
  .dpad-key:hover { border-color: var(--accent-cyan); background: #23355c; }
  .dpad-key:active, .dpad-key.active {
    background: linear-gradient(135deg, var(--accent-blue) 0%, #0369a1 100%);
    color: #fff;
    box-shadow: 0 0 16px var(--accent-cyan);
    transform: scale(0.95);
  }
  .dpad-key.dpad-stop {
    background: #1c1421;
    color: var(--accent-red);
    border-color: rgba(248, 113, 113, 0.35);
  }
  .dpad-key.dpad-stop:active { background: #991b1b; color: #fff; }
  .dpad-key.dpad-uturn {
    color: var(--accent-purple);
    border-color: rgba(192, 132, 252, 0.35);
  }
  .dpad-key.dpad-uturn:active { background: #7e22ce; color: #fff; }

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
  .nav-tab.active { background: var(--accent-blue); color: #fff; }

  /* Buttons */
  button {
    padding: 8px 12px;
    border-radius: 8px;
    border: 1px solid rgba(255, 255, 255, 0.15);
    background: linear-gradient(135deg, #1a2744 0%, #101a2e 100%);
    color: var(--text-main);
    font-weight: 600;
    cursor: pointer;
    transition: all 0.2s ease;
    font-family: inherit;
    font-size: 0.78rem;
  }
  button:hover { background: #23355c; border-color: var(--accent-cyan); }
  button:active { transform: scale(0.98); }
  button.primary { background: linear-gradient(135deg, var(--accent-blue) 0%, #0369a1 100%); color: #fff; border: none; }
  button.success { background: linear-gradient(135deg, #10b981 0%, #059669 100%); color: #fff; border: none; }
  button.warning { background: linear-gradient(135deg, #f59e0b 0%, #d97706 100%); color: #fff; border: none; }
  button.danger  { background: linear-gradient(135deg, var(--accent-red) 0%, #991b1b 100%); color: #fff; border: none; }

  .btn-row {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 8px;
  }

  /* Dedicated Mode Boxes & High-Tech Toggle Switches */
  .mode-box {
    background: rgba(30, 41, 59, 0.55);
    border: 1px solid rgba(255, 255, 255, 0.08);
    border-radius: 10px;
    padding: 10px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    transition: all 0.25s ease;
  }
  .mode-box.active-mode {
    border-color: var(--accent-cyan);
    background: rgba(56, 189, 248, 0.06);
    box-shadow: 0 0 14px rgba(56, 189, 248, 0.15);
  }
  .mode-radio-group {
    display: flex;
    gap: 6px;
    flex-wrap: wrap;
  }
  .mode-chip {
    flex: 1;
    padding: 6px 8px;
    border-radius: 6px;
    background: rgba(15, 23, 42, 0.6);
    border: 1px solid rgba(255, 255, 255, 0.1);
    color: var(--text-muted);
    font-size: 0.72rem;
    font-weight: 600;
    cursor: pointer;
    text-align: center;
    transition: all 0.2s;
  }
  .mode-chip:hover {
    border-color: var(--accent-cyan);
    color: var(--text-main);
  }
  .mode-chip.selected {
    background: rgba(56, 189, 248, 0.2);
    border-color: var(--accent-cyan);
    color: var(--accent-cyan);
    font-weight: 700;
  }
  .switch-container {
    display: flex;
    align-items: center;
    justify-content: space-between;
    background: rgba(15, 23, 42, 0.65);
    padding: 7px 10px;
    border-radius: 8px;
    border: 1px solid rgba(255, 255, 255, 0.08);
  }
  .switch-label-group {
    display: flex;
    flex-direction: column;
    gap: 2px;
  }
  .switch-title {
    font-size: 0.78rem;
    font-weight: 700;
    color: var(--text-main);
  }
  .switch-state-text {
    font-size: 0.67rem;
    color: var(--text-muted);
    font-family: 'JetBrains Mono', monospace;
  }
  .toggle-switch {
    position: relative;
    display: inline-block;
    width: 50px;
    height: 26px;
    flex-shrink: 0;
  }
  .toggle-switch input {
    opacity: 0;
    width: 0;
    height: 0;
  }
  .toggle-slider {
    position: absolute;
    cursor: pointer;
    top: 0; left: 0; right: 0; bottom: 0;
    background-color: #1e293b;
    border: 1px solid #475569;
    transition: 0.25s cubic-bezier(0.4, 0, 0.2, 1);
    border-radius: 26px;
  }
  .toggle-slider:before {
    position: absolute;
    content: "";
    height: 18px;
    width: 18px;
    left: 3px;
    bottom: 3px;
    background-color: #94a3b8;
    transition: 0.25s cubic-bezier(0.4, 0, 0.2, 1);
    border-radius: 50%;
  }
  .toggle-switch input:checked + .toggle-slider {
    background-color: #059669;
    border-color: #34d399;
    box-shadow: 0 0 10px rgba(52, 211, 153, 0.4);
  }
  .toggle-switch input:checked + .toggle-slider:before {
    transform: translateX(24px);
    background-color: #ffffff;
  }

  /* Sliders & Forms */
  .slider-group {
    display: flex;
    flex-direction: column;
    gap: 10px;
  }
  .slider-item {
    display: flex;
    flex-direction: column;
    gap: 4px;
  }
  .slider-label {
    display: flex;
    justify-content: space-between;
    font-size: 0.78rem;
    color: var(--text-main);
  }
  .slider-item input[type="range"] {
    width: 100%;
    accent-color: var(--accent-cyan);
    cursor: pointer;
  }

  /* Calibration Accordion / Sub-Tabs */
  .cal-subtabs {
    display: flex;
    gap: 4px;
    overflow-x: auto;
    padding-bottom: 4px;
    border-bottom: 1px solid rgba(255, 255, 255, 0.08);
  }
  .cal-subtab {
    padding: 5px 10px;
    border-radius: 6px;
    background: transparent;
    border: 1px solid rgba(255, 255, 255, 0.1);
    color: var(--text-muted);
    font-size: 0.74rem;
    white-space: nowrap;
    cursor: pointer;
  }
  .cal-subtab.active {
    background: rgba(56, 189, 248, 0.2);
    border-color: var(--accent-cyan);
    color: var(--accent-cyan);
    font-weight: 700;
  }
  .cal-panel { display: none; }
  .cal-panel.active { display: flex; flex-direction: column; gap: 10px; }

  /* Toast */
  .trim-toast {
    background: linear-gradient(135deg, rgba(16, 185, 129, 0.25) 0%, rgba(5, 150, 105, 0.35) 100%);
    border: 1px solid var(--accent-green);
    color: #a7f3d0;
    padding: 8px 14px;
    border-radius: 8px;
    font-size: 0.8rem;
    text-align: center;
    font-weight: 600;
    animation: fadeIn 0.3s ease;
  }
  @keyframes fadeIn { from { opacity: 0; transform: translateY(-6px); } to { opacity: 1; transform: translateY(0); } }

  /* Trims Page Grid */
  .trims-grid {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 12px;
  }
  @media (max-width: 900px) { .trims-grid { grid-template-columns: 1fr; } }
  .trim-group-card {
    background: rgba(15, 23, 42, 0.6);
    border: 1px solid rgba(56, 189, 248, 0.2);
    border-radius: 10px;
    padding: 12px;
    display: flex;
    flex-direction: column;
    gap: 10px;
  }
  .trim-group-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 0.82rem;
    font-weight: 700;
  }
  .trim-item {
    background: #090e1a;
    border: 1px solid var(--b);
    border-radius: 8px;
    padding: 8px 10px;
    display: flex;
    flex-direction: column;
    gap: 6px;
  }
  .trim-item-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 0.76rem;
  }
  .ch-badge {
    padding: 2px 6px;
    border-radius: 4px;
    background: rgba(56, 189, 248, 0.15);
    color: var(--accent-cyan);
    font-weight: 700;
    font-family: 'JetBrains Mono', monospace;
  }
  .trim-val-pill {
    padding: 2px 7px;
    border-radius: 4px;
    font-family: 'JetBrains Mono', monospace;
    font-size: 0.76rem;
    font-weight: 700;
  }
  .trim-val-pill.pos { background: rgba(52, 211, 153, 0.2); color: #34d399; }
  .trim-val-pill.neg { background: rgba(248, 113, 113, 0.2); color: #f87171; }
  .trim-val-pill.zero { background: rgba(148, 163, 184, 0.2); color: #94a3b8; }
  .trim-btn-row {
    display: flex;
    gap: 4px;
    align-items: center;
  }
  .trim-btn-row button {
    padding: 3px 6px;
    font-size: 0.7rem;
    flex: 1;
  }
</style>
</head>
<body>

<header>
  <div class="title-group">
    <h1>ZEVEN S3 QUADRUPED</h1>
    <span style="font-size: 0.78rem; color: var(--accent-cyan);" class="mono">UDP: :8888 | REST /api/settings | WS /ws</span>
  </div>

  <nav class="nav-tabs">
    <button class="nav-tab active" id="tab-dashboard" onclick="switchPage('dashboard')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="3" width="7" height="7"/><rect x="14" y="3" width="7" height="7"/><rect x="14" y="14" width="7" height="7"/><rect x="3" y="14" width="7" height="7"/></svg>
      <span>Dashboard</span>
    </button>
    <button class="nav-tab" id="tab-settings" onclick="switchPage('settings')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M19.4 15a1.65 1.65 0 0 0 .33 1.82l.06.06a2 2 0 0 1 0 2.83 2 2 0 0 1-2.83 0l-.06-.06a1.65 1.65 0 0 0-1.82-.33 1.65 1.65 0 0 0-1 1.51V21a2 2 0 0 1-2 2 2 2 0 0 1-2-2v-.09A1.65 1.65 0 0 0 9 19.4a1.65 1.65 0 0 0-1.82.33l-.06.06a2 2 0 0 1-2.83 0 2 2 0 0 1 0-2.83l.06-.06a1.65 1.65 0 0 0 .33-1.82 1.65 1.65 0 0 0-1.51-1H3a2 2 0 0 1-2-2 2 2 0 0 1 2-2h.09A1.65 1.65 0 0 0 4.6 9a1.65 1.65 0 0 0-.33-1.82l-.06-.06a2 2 0 0 1 0-2.83 2 2 0 0 1 2.83 0l.06.06a1.65 1.65 0 0 0 1.82.33H9a1.65 1.65 0 0 0 1-1.51V3a2 2 0 0 1 2-2 2 2 0 0 1 2 2v.09a1.65 1.65 0 0 0 1 1.51 1.65 1.65 0 0 0 1.82-.33l.06-.06a2 2 0 0 1 2.83 0 2 2 0 0 1 0 2.83l-.06.06a1.65 1.65 0 0 0-.33 1.82V9a1.65 1.65 0 0 0 1.51 1H21a2 2 0 0 1 2 2 2 2 0 0 1-2 2h-.09a1.65 1.65 0 0 0-1.51 1z"/></svg>
      <span>Servo Trims</span>
    </button>
  </nav>

  <div id="connStatus" class="status-badge">
    <span class="status-dot"></span>
    <span id="connText">CONNECTING...</span>
  </div>
</header>

<div id="trimToast" class="trim-toast" style="display: none;"></div>

<div id="discOverlay" class="disc-overlay" role="alertdialog" aria-live="assertive" aria-labelledby="discTitle">
  <div class="disc-card">
    <svg width="44" height="44" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><line x1="2" y1="2" x2="22" y2="22"/><path d="M8.5 16.5a5 5 0 0 1 7 0"/><path d="M2 8.82a15 15 0 0 1 4.17-2.65"/><path d="M10.66 5c4.01-.36 8.14.9 11.34 3.76"/><path d="M16.85 11.25a10 10 0 0 1 2.22 1.68"/><path d="M5 13a10 10 0 0 1 5.24-2.76"/><line x1="12" y1="20" x2="12.01" y2="20"/></svg>
    <div class="disc-title" id="discTitle">DISCONNECTED</div>
    <div class="disc-sub" id="discSub">Connecting to robot...</div>
  </div>
</div>

<!-- DASHBOARD PAGE: SENSORS TELEMETRY (LEFT) + MOTION & CALIBRATION (RIGHT) -->
<div class="grid-container" id="page-dashboard">

  <!-- LEFT COLUMN: COMPLETE SENSORS TELEMETRY & JUNCTION CENTER -->
  <div style="display: flex; flex-direction: column; gap: 14px;">

    <!-- 1. 8-CH IR LINE TRACKING & JUNCTION CLASSIFICATION -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>📡</span> 8-Channel IR Line Tracking & Junctions
        </span>
        <span id="junctionBadge" class="hex-pill" style="background: rgba(52, 211, 153, 0.2); color: #34d399;">ON LINE</span>
      </div>

      <div class="sensor-subgroup">
        <div class="subgroup-title">
          <span>YAHBOOM 8-CH TRACKER (I2C1: 0x12)</span>
          <span class="mono" id="irHexVal">MASK: 0x18 (00011000)</span>
        </div>
        <div class="ir-bar-container" id="irBar">
          <div class="ir-cell" id="ir0"><span>S1</span><span style="font-size:0.55rem">-35</span></div>
          <div class="ir-cell" id="ir1"><span>S2</span><span style="font-size:0.55rem">-25</span></div>
          <div class="ir-cell" id="ir2"><span>S3</span><span style="font-size:0.55rem">-15</span></div>
          <div class="ir-cell active" id="ir3"><span>S4</span><span style="font-size:0.55rem">-5</span></div>
          <div class="ir-cell active" id="ir4"><span>S5</span><span style="font-size:0.55rem">+5</span></div>
          <div class="ir-cell" id="ir5"><span>S6</span><span style="font-size:0.55rem">+15</span></div>
          <div class="ir-cell" id="ir6"><span>S7</span><span style="font-size:0.55rem">+25</span></div>
          <div class="ir-cell" id="ir7"><span>S8</span><span style="font-size:0.55rem">+35</span></div>
        </div>

        <!-- Centroid Error Gauge -->
        <div style="display: flex; justify-content: space-between; align-items: center; margin-top: 4px;">
          <span style="font-size: 0.72rem; color: var(--text-muted);">Centroid Position:</span>
          <span id="lineErrVal" class="mono" style="font-size: 0.88rem; font-weight: 700; color: var(--accent-amber);">0.0 mm</span>
        </div>
        <div class="centroid-track">
          <div class="centroid-center"></div>
          <div id="centroidNeedle" class="centroid-needle"></div>
        </div>
        <div style="display: flex; justify-content: space-between; font-size: 0.62rem; color: var(--text-muted); font-family: 'JetBrains Mono', monospace;">
          <span>-35 mm (LEFT)</span>
          <span>CENTER (0)</span>
          <span>+35 mm (RIGHT)</span>
        </div>
      </div>
    </div>

    <!-- 2. 3x VL53L0X LASER TOF DISTANCES & WALL FOLLOWING ZONES -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>📏</span> 3× VL53L0X Laser Distance Sensors
        </span>
        <span id="wallZoneStatus" class="hex-pill" style="color: var(--accent-green);">OPEN CORRIDOR (>16cm)</span>
      </div>

      <!-- Live Wall Follow Active Sensor & Error Indicator Banner -->
      <div id="wallFollowLiveBanner" style="display: none; background: rgba(56, 189, 248, 0.12); border: 1px solid rgba(56, 189, 248, 0.35); border-radius: 6px; padding: 6px 10px; margin-bottom: 10px; font-family: 'JetBrains Mono', monospace; font-size: 0.75rem;">
        <div style="display: flex; justify-content: space-between; align-items: center;">
          <span>🎯 ACTIVE SENSOR: <b id="wfActiveSensor" style="color: #38bdf8;">LEFT TOF</b></span>
          <span>ERROR: <b id="wfActiveError" style="color: #fbbf24;">0.0 mm</b></span>
        </div>
      </div>

      <div class="tof-grid">
        <!-- FRONT -->
        <div class="metric-box" id="boxTof0">
          <div class="metric-lbl">FRONT SENSOR</div>
          <div class="metric-val" id="tof0">200 mm</div>
          <div class="metric-sub" id="tof0Raw">Raw: 200 mm</div>
          <div class="meter-bar"><div id="tof0Bar" class="meter-bar-fill" style="width: 50%;"></div></div>
        </div>
        <!-- LEFT -->
        <div class="metric-box" id="boxTof1">
          <div class="metric-lbl">LEFT WALL</div>
          <div class="metric-val" id="tof1">350 mm</div>
          <div class="metric-sub" id="tof1Raw">Raw: 350 mm</div>
          <div class="meter-bar"><div id="tof1Bar" class="meter-bar-fill" style="width: 80%;"></div></div>
        </div>
        <!-- RIGHT -->
        <div class="metric-box" id="boxTof2">
          <div class="metric-lbl">RIGHT WALL</div>
          <div class="metric-val" id="tof2">340 mm</div>
          <div class="metric-sub" id="tof2Raw">Raw: 340 mm</div>
          <div class="meter-bar"><div id="tof2Bar" class="meter-bar-fill" style="width: 78%;"></div></div>
        </div>
      </div>

      <div style="display: flex; justify-content: space-between; font-size: 0.72rem; color: var(--text-muted); padding: 0 4px;">
        <span>Left Wall: <b id="tof1Status" style="color: #34d399;">OPEN (>16cm)</b></span>
        <span>Right Wall: <b id="tof2Status" style="color: #34d399;">OPEN (>16cm)</b></span>
      </div>
    </div>

    <!-- 3. BOSCH BMI160 6-AXIS IMU (ATTITUDE & INERTIAL FORCES) -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>🧭</span> BMI160 IMU Attitude & Accelerations
        </span>
        <div style="display: flex; align-items: center; gap: 8px;">
          <button style="padding: 2px 8px; font-size: 0.65rem;" onclick="calibrateIMU()">🎯 CALIBRATE</button>
          <span id="imuStatusBadge" class="hex-pill">I2C0: 0x68</span>
        </div>
      </div>

      <div class="imu-grid">
        <div class="imu-card">
          <div class="subgroup-title"><span>ORIENTATION (DEG)</span></div>
          <div class="imu-angle-row"><span>Pitch:</span><b id="imuPitch" style="color: var(--accent-cyan);">0.0°</b></div>
          <div class="imu-angle-row"><span>Roll:</span><b id="imuRoll" style="color: var(--accent-cyan);">0.0°</b></div>
          <div class="imu-angle-row"><span>Yaw (Kalman):</span><b id="imuYaw" style="color: var(--accent-amber);">0.0°</b></div>
        </div>
        <div class="imu-card">
          <div class="subgroup-title"><span>ACCELEROMETER (mg)</span></div>
          <div style="font-size: 0.74rem;">X: <span id="imuAx" style="color: var(--accent-amber);">0</span> mg</div>
          <div style="font-size: 0.74rem;">Y: <span id="imuAy" style="color: var(--accent-amber);">0</span> mg</div>
          <div style="font-size: 0.74rem;">Z: <span id="imuAz" style="color: var(--accent-amber);">1000</span> mg</div>
        </div>
        <div class="imu-card" style="grid-column: span 2;">
          <div class="subgroup-title"><span>GYROSCOPE RATES (mdeg/s)</span></div>
          <div style="display: flex; justify-content: space-between; font-size: 0.74rem;">
            <span>Gx: <b id="imuGx" style="color: var(--accent-cyan);">0</b></span>
            <span>Gy: <b id="imuGy" style="color: var(--accent-cyan);">0</b></span>
            <span>Gz: <b id="imuGz" style="color: var(--accent-cyan);">0</b></span>
          </div>
        </div>
      </div>
    </div>

    <!-- 4. COLOR DETECTION & BALL MECHANISM -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>🎨</span> Color Sensor & Ball Mechanism
        </span>
        <span id="grabStatusBadge" class="hex-pill" style="color: var(--accent-cyan);">IDLE (75°)</span>
      </div>

      <div class="color-strip">
        <div style="display: flex; align-items: center; gap: 16px; flex-wrap: wrap;">
          <div style="display: flex; align-items: center; gap: 8px;">
            <div id="colorSwatch1" class="color-preview-box" style="background: #34d399;" title="Sensor 1"></div>
            <div>
              <div id="colorNameText1" style="font-size: 0.85rem; font-weight: 700; color: #34d399;">S1: GREEN (0x01)</div>
              <div style="font-size: 0.65rem; color: var(--text-muted);">Sensor 1 (LDR 9 | LED 11)</div>
            </div>
          </div>
          <div style="display: flex; align-items: center; gap: 8px;">
            <div id="colorSwatch2" class="color-preview-box" style="background: #f87171;" title="Sensor 2"></div>
            <div>
              <div id="colorNameText2" style="font-size: 0.85rem; font-weight: 700; color: #f87171;">S2: RED (0x00)</div>
              <div style="font-size: 0.65rem; color: var(--text-muted);">Sensor 2 (LDR 10 | LED 3)</div>
            </div>
          </div>
        </div>
        <button class="primary" style="padding: 5px 12px;" onclick="requestColor()">⚡ SCAN COLOR</button>
      </div>

      <!-- Gripper Buttons -->
      <div style="display: flex; gap: 8px; margin-top: 4px;">
        <button class="success" style="flex: 1.4; padding: 9px;" onclick="getBall()">⚽ GET BALL</button>
        <button class="warning" style="flex: 1.4; padding: 9px;" onclick="releaseBall()">⚡ RELEASE BALL</button>
        <button class="danger" style="flex: 0.8; padding: 9px;" onclick="abortBall()">ABORT</button>
      </div>
      <div style="display: flex; justify-content: space-between; font-size: 0.68rem; color: var(--text-muted);">
        <span>Keys: <b>V</b> (Get) / <b>R</b> (Release)</span>
        <span id="grabDegLabel" class="mono" style="color: var(--accent-cyan);">Gripper: 75.0°</span>
      </div>
    </div>

  </div>

  <!-- RIGHT COLUMN: MOTION CONTROLS + CONSTANT CALIBRATION & TUNING -->
  <div style="display: flex; flex-direction: column; gap: 14px;">

    <!-- TASK 1: GRID NAVIGATION STATE & DEBUG -->
    <div class="card" id="task1Card">
      <div class="card-header">
        <span class="card-title">
          <span>🧭</span> Task 1 · Grid Navigation
        </span>
        <span id="t1State" class="hex-pill" style="color: var(--text-muted);">IDLE</span>
      </div>
      <div class="t1-body">
        <svg id="t1Map" class="t1-map" viewBox="0 0 220 220" role="img" aria-label="Task 1 grid map with the robot position"></svg>
        <div class="t1-info">
          <div class="t1-row"><span>State</span><b id="t1StateTxt">IDLE</b></div>
          <div class="t1-row"><span>Start facing</span><b id="t1Facing">–</b></div>
          <div class="t1-row"><span>Node → next</span><b id="t1Node">–</b></div>
          <div class="t1-row"><span>Heading</span><b id="t1Heading">–</b></div>
          <div class="t1-row"><span>Route</span><b id="t1Route" class="mono">–</b></div>
          <div class="t1-row"><span>Ball holder</span><b id="t1Ball">–</b></div>
          <div class="t1-row"><span>Front ToF</span><b id="t1Front" class="mono">–</b></div>
          <div class="t1-row"><span>Line / junction</span><b id="t1Junc" class="mono">–</b></div>
          <div class="t1-row"><span>Leg distance</span><b id="t1Dist" class="mono">–</b></div>
        </div>
      </div>
      <div id="t1Event" class="t1-event">Idle</div>
      <div class="btn-row t1-btns">
        <button class="primary" onclick="task1Cmd('start_north')">▶ START · FACING N</button>
        <button class="primary" onclick="task1Cmd('start_west')">▶ START · FACING W</button>
        <button class="success" onclick="task1Cmd('start_north_full')" title="Task 1 facing North, then Task 2">▶▶ START → END · N</button>
        <button class="success" onclick="task1Cmd('start_west_full')" title="Task 1 facing West, then Task 2">▶▶ START → END · W</button>
        <button onclick="task1Cmd('ball')" title="Act as if the ball holder was just seen ahead (tests the recovery routes)">⚾ SIMULATE BALL</button>
        <button class="danger" onclick="task1Cmd('stop')">■ STOP</button>
      </div>
      <div class="t1-log-head"><span>EVENT LOG</span><button onclick="clearTaskLog('t1Log')">clear</button></div>
      <div id="t1Log" class="t1-log mono" aria-live="polite"></div>
    </div>

    <!-- TASK 2: WALL / LEFT OPENING / LINE STATE & DEBUG -->
    <div class="card" id="task2Card">
      <div class="card-header">
        <span class="card-title">
          <span>🧱</span> Task 2 · Wall, Opening &amp; Line
        </span>
        <span id="t2State" class="hex-pill" style="color: var(--text-muted);">IDLE</span>
      </div>
      <div class="t1-body">
        <ol id="t2Steps" class="t2-steps">
          <li data-step="1"><b>1</b><span>Wall follow until the box is ahead</span></li>
          <li data-step="2"><b>2</b><span>Push the box: left wall, opening, wall again</span></li>
          <li data-step="3"><b>3</b><span>Back up to the opening's middle (IMU heading)</span></li>
          <li data-step="4"><b>4</b><span>Turn left 90°</span></li>
          <li data-step="5"><b>5</b><span>Wall follow until a line is found</span></li>
        </ol>
        <div class="t1-info">
          <div class="t1-row"><span>State</span><b id="t2StateTxt">IDLE</b></div>
          <div class="t1-row"><span>Front ToF</span><b id="t2Front" class="mono">–</b></div>
          <div class="t1-row"><span>Left wall</span><b id="t2Left" class="mono">–</b></div>
          <div class="t1-row"><span>Opening</span><b id="t2Gap" class="mono">–</b></div>
          <div class="t1-row"><span>Opening edges</span><b id="t2Edges" class="mono">–</b></div>
          <div class="t1-row"><span>Move to middle</span><b id="t2Back" class="mono">–</b></div>
          <div class="t1-row"><span>Distance travelled</span><b id="t2Dist" class="mono">–</b></div>
          <div class="t1-row"><span>Line</span><b id="t2Line" class="mono">–</b></div>
        </div>
      </div>
      <div id="t2Event" class="t1-event">Idle</div>
      <div class="btn-row t1-btns">
        <button class="primary" onclick="task2Cmd('start')">▶ START TASK 2</button>
        <button class="danger" onclick="task2Cmd('stop')">■ STOP</button>
      </div>
      <div class="t1-log-head"><span>EVENT LOG</span><button onclick="clearTaskLog('t2Log')">clear</button></div>
      <div id="t2Log" class="t1-log mono" aria-live="polite"></div>
    </div>

    <!-- TASK 3: COLOUR STATIONS & BALL PLACE STATE & DEBUG -->
    <div class="card" id="task3Card">
      <div class="card-header">
        <span class="card-title">
          <span>🎨</span> Task 3 · Colour Stations &amp; Ball Place
        </span>
        <span id="t3State" class="hex-pill" style="color: var(--text-muted);">IDLE</span>
      </div>
      <div id="t3Stations" class="t3-stations"></div>
      <div class="t1-body" style="margin-top: 10px;">
        <ol id="t3Steps" class="t2-steps t3-steps"></ol>
        <div class="t1-info">
          <div class="t1-row"><span>State</span><b id="t3StateTxt">IDLE</b></div>
          <div class="t1-row"><span>Step</span><b id="t3Step" class="mono">–</b></div>
          <div class="t1-row"><span>Ball colour (grab)</span><b id="t3Ball" class="mono">–</b></div>
          <div class="t1-row"><span>Target junction</span><b id="t3Box" class="mono">–</b></div>
          <div class="t1-row"><span>Line / junction</span><b id="t3Junc" class="mono">–</b></div>
          <div class="t1-row"><span>Distance travelled</span><b id="t3Dist" class="mono">–</b></div>
        </div>
      </div>
      <div id="t3Event" class="t1-event">Idle</div>
      <div class="btn-row t1-btns">
        <button class="primary" onclick="task3Cmd('start')">▶ START TASK 3</button>
        <button class="danger" onclick="task3Cmd('stop')">■ STOP</button>
      </div>
      <div class="t1-log-head"><span>EVENT LOG</span><button onclick="clearTaskLog('t3Log')">clear</button></div>
      <div id="t3Log" class="t1-log mono" aria-live="polite"></div>
    </div>

    <!-- MOTION CONTROLLER (D-PAD & MODES - NO JOYSTICK) -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>🎮</span> Navigation & Mode Controller
        </span>
        <span class="hex-pill" id="ctrlMode">STOPPED</span>
      </div>

      <!-- Directional D-Pad with U-Turn -->
      <div class="dpad-container">
        <div class="dpad-layout">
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

          <button id="btnUTurnL" class="dpad-key dpad-uturn" onclick="triggerUTurn()">
            <span style="font-size: 1.0rem;">↺</span>
            <span>U-TURN</span>
          </button>
          <button id="btnBwd" class="dpad-key" onpointerdown="startMove('back')" onpointerup="stopMove()" onpointerleave="stopMove()">
            <span style="font-size: 1.1rem;">▼</span>
            <span>BWD</span>
          </button>
          <button id="btnUTurnR" class="dpad-key dpad-uturn" onclick="triggerUTurn()">
            <span style="font-size: 1.0rem;">↷</span>
            <span>U-TURN</span>
          </button>
        </div>
        <div class="key-hint">Keyboard: <b>W / A / S / D</b> (Move) | <b>U</b> (U-Turn) | <b>Space</b> (Stop)</div>
      </div>

      <!-- 1. DEDICATED LINE FOLLOWING CONTROLLER -->
      <div class="mode-box" id="boxLineFollow">
        <div style="display: flex; justify-content: space-between; align-items: center;">
          <span style="font-size: 0.80rem; font-weight: 700; color: #38bdf8; display: flex; align-items: center; gap: 5px;">
            <span>🛣️</span> LINE FOLLOWING
          </span>
          <span id="lineStatusBadge" class="hex-pill" style="font-size: 0.65rem;">STOPPED</span>
        </div>

        <!-- Line Sub-mode Selection (Smooth vs 90° turns) -->
        <div class="mode-radio-group">
          <button type="button" id="btnLineSmooth" class="mode-chip selected" onclick="selectLineSubMode('follow_line')">
            PID SMOOTH
          </button>
          <button type="button" id="btnLine90" class="mode-chip" onclick="selectLineSubMode('follow_line_90')">
            ⮑ 90° JUNCTIONS
          </button>
        </div>

        <!-- Line Run Switch -->
        <div class="switch-container" style="cursor: pointer;" onclick="clickLineSwitchContainer(event)">
          <div class="switch-label-group">
            <span class="switch-title">Line Follow Run Switch</span>
            <span class="switch-state-text" id="lineSwitchLabel">SWITCH: OFF (STANDBY)</span>
          </div>
          <label class="toggle-switch" onclick="event.stopPropagation()">
            <input type="checkbox" id="lineRunSwitch" onchange="toggleLineFollow(this.checked)">
            <span class="toggle-slider"></span>
          </label>
        </div>

        <!-- Action Control Buttons -->
        <div style="display: flex; gap: 8px;">
          <button class="primary" style="flex: 1.4; padding: 7px; font-weight: 700; font-size: 0.75rem;" onclick="startLineFollowBtn()">
            ▶ START LINE FOLLOW
          </button>
          <button class="danger" style="flex: 1; padding: 7px; font-weight: 700; font-size: 0.75rem;" onclick="stopRobot()">
            ⏹ STOP
          </button>
        </div>
      </div>

      <!-- 2. DEDICATED WALL FOLLOWING CONTROLLER -->
      <div class="mode-box" id="boxWallFollow" style="margin-top: 10px;">
        <div style="display: flex; justify-content: space-between; align-items: center;">
          <span style="font-size: 0.80rem; font-weight: 700; color: #38bdf8; display: flex; align-items: center; gap: 5px;">
            <span>🧱</span> WALL FOLLOWING
          </span>
          <span id="wallStatusBadge" class="hex-pill" style="font-size: 0.65rem;">STOPPED</span>
        </div>

        <!-- Wall Sub-mode Selection (Auto vs Left vs Right) -->
        <div class="mode-radio-group">
          <button type="button" id="btnWallAuto" class="mode-chip selected" onclick="selectWallSubMode('follow_wall_auto')">
            WALL AUTO
          </button>
          <button type="button" id="btnWallLeft" class="mode-chip" onclick="selectWallSubMode('follow_wall_left')">
            LEFT WALL
          </button>
          <button type="button" id="btnWallRight" class="mode-chip" onclick="selectWallSubMode('follow_wall_right')">
            RIGHT WALL
          </button>
        </div>

        <!-- Wall Run Switch -->
        <div class="switch-container" style="cursor: pointer;" onclick="clickWallSwitchContainer(event)">
          <div class="switch-label-group">
            <span class="switch-title">Wall Follow Run Switch</span>
            <span class="switch-state-text" id="wallSwitchLabel">SWITCH: OFF (STANDBY)</span>
          </div>
          <label class="toggle-switch" onclick="event.stopPropagation()">
            <input type="checkbox" id="wallRunSwitch" onchange="toggleWallFollow(this.checked)">
            <span class="toggle-slider"></span>
          </label>
        </div>

        <!-- Action Control Buttons -->
        <div style="display: flex; gap: 8px;">
          <button style="flex: 1.4; padding: 7px; font-weight: 700; font-size: 0.75rem; background: linear-gradient(135deg, #0284c7 0%, #0369a1 100%);" onclick="startWallFollowBtn()">
            ▶ START WALL FOLLOW
          </button>
          <button class="danger" style="flex: 1; padding: 7px; font-weight: 700; font-size: 0.75rem;" onclick="stopRobot()">
            ⏹ STOP
          </button>
        </div>
      </div>

      <!-- Master Emergency Stop -->
      <div style="margin-top: 10px;">
        <button class="danger" style="width: 100%; padding: 8px; font-weight: 800; font-size: 0.80rem; letter-spacing: 0.5px;" onclick="stopRobot()">
          🚨 EMERGENCY STOP (SPACE)
        </button>
      </div>

      <!-- Autonomous IMU Precision Turn Maneuvers -->
      <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin-top: 8px;">
        PRECISION IMU TURNS:
      </div>
      <div class="btn-row" style="margin-top: 3px;">
        <button style="flex: 1; padding: 4px; font-size: 0.70rem;" onclick="triggerTurn('left')">↰ 90° LEFT</button>
        <button style="flex: 1; padding: 4px; font-size: 0.70rem;" onclick="triggerTurn('right')">↱ 90° RIGHT</button>
        <button style="flex: 1.1; padding: 4px; font-size: 0.70rem;" onclick="triggerTurn('left_line')">⮢ LEFT LINE</button>
        <button style="flex: 1.1; padding: 4px; font-size: 0.70rem;" onclick="triggerTurn('right_line')">⮣ RIGHT LINE</button>
        <button style="flex: 1.1; padding: 4px; font-size: 0.70rem; background: #6366f1; color: white;" onclick="triggerTurn('uturn')">↺ 180° U-TURN</button>
        <button style="flex: 1.1; padding: 4px; font-size: 0.70rem; background: #7c3aed; color: white;" onclick="triggerTurn('uturn_line')">↺ 120° U-LINE</button>
      </div>

      <!-- Speed Presets -->
      <div style="display: flex; gap: 6px; margin-top: 4px;">
        <button style="flex: 1; padding: 5px;" onclick="setSpeedPreset(1.0)">1.0x (Med)</button>
        <button style="flex: 1; padding: 5px;" onclick="setSpeedPreset(2.0)">2.0x (Fast)</button>
        <button style="flex: 1; padding: 5px;" onclick="setSpeedPreset(3.5)">3.5x (Turbo)</button>
        <button class="warning" style="flex: 1.3; padding: 5px; font-weight: bold;" onclick="setSpeedPreset(5.0)">⚡ MAX 5.0x</button>
      </div>
    </div>

    <!-- CONSTANT CALIBRATION & TUNING HUB -->
    <div class="card">
      <div class="card-header">
        <span class="card-title">
          <span>⚙️</span> Constant Calibration & Tuning (NVS Flash)
        </span>
        <button class="primary" style="padding: 4px 10px; font-size: 0.72rem;" onclick="saveAllSettings()">💾 SAVE ALL</button>
      </div>

      <!-- Calibration Sub-Tabs -->
      <div class="cal-subtabs">
        <button class="cal-subtab active" onclick="switchCalTab('gait')">Gait</button>
        <button class="cal-subtab" onclick="switchCalTab('line')">Line PID</button>
        <button class="cal-subtab" onclick="switchCalTab('wall')">Wall PID</button>
        <button class="cal-subtab" onclick="switchCalTab('tof')">ToF Offsets</button>
        <button class="cal-subtab" onclick="switchCalTab('gripper')">Gripper</button>
        <button class="cal-subtab" onclick="switchCalTab('task')">Tasks</button>
      </div>

      <!-- 1. GAIT CALIBRATION PANEL -->
      <div class="cal-panel active" id="cal-gait">
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Ground Clearance (mm)</span><span id="val_ground">100.0 mm</span></div>
            <input type="range" id="p_ground" min="50" max="150" step="1" value="100" oninput="onGaitSliderInput('ground', this.value, ' mm')" onchange="applyGaitCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Leg Lift Height (mm)</span><span id="val_lift">30.0 mm</span></div>
            <input type="range" id="p_lift" min="10" max="60" step="1" value="30" oninput="onGaitSliderInput('lift', this.value, ' mm')" onchange="applyGaitCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Stride Length (mm)</span><span id="val_stride">75.0 mm</span></div>
            <input type="range" id="p_stride" min="50" max="120" step="1" value="75" oninput="onGaitSliderInput('stride', this.value, ' mm')" onchange="applyGaitCal(false)">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyGaitCal(true)">💾 SAVE GAIT TO FLASH</button>
      </div>

      <!-- 2. LINE PID PANEL -->
      <div class="cal-panel" id="cal-line">
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Line Kp (Proportional)</span><span id="val_line_kp">0.0256</span></div>
            <input type="range" id="p_line_kp" min="0.001" max="0.100" step="0.0001" value="0.0256" oninput="updateCalLabel('line_kp', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Line Ki (Integral)</span><span id="val_line_ki">0.0072</span></div>
            <input type="range" id="p_line_ki" min="0.000" max="0.050" step="0.0002" value="0.0072" oninput="updateCalLabel('line_ki', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Line Kd (Derivative)</span><span id="val_line_kd">0.0017</span></div>
            <input type="range" id="p_line_kd" min="0.000" max="0.020" step="0.0001" value="0.0017" oninput="updateCalLabel('line_kd', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Max Steering</span><span id="val_line_steer">0.6226</span></div>
            <input type="range" id="p_line_steer" min="0.2" max="1.0" step="0.0001" value="0.6226" oninput="updateCalLabel('line_steer', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Junction Forward Distance (mm)</span><span id="val_line_junc_fwd">35.0 mm</span></div>
            <input type="range" id="p_line_junc_fwd" min="0" max="150" step="1" value="35" oninput="updateCalLabel('line_junc_fwd', this.value, ' mm')">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyLineCal(true)">💾 SAVE LINE PID TO FLASH</button>
      </div>

      <!-- 3. WALL PID PANEL -->
      <div class="cal-panel" id="cal-wall">
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Wall Kp (Proportional)</span><span id="val_wall_kp">0.0150</span></div>
            <input type="range" id="p_wall_kp" min="0.001" max="0.080" step="0.001" value="0.0150" oninput="updateCalLabel('wall_kp', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Wall Ki (Integral)</span><span id="val_wall_ki">0.0000</span></div>
            <input type="range" id="p_wall_ki" min="0.000" max="0.020" step="0.0005" value="0.0000" oninput="updateCalLabel('wall_ki', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Wall Kd (Derivative)</span><span id="val_wall_kd">0.0020</span></div>
            <input type="range" id="p_wall_kd" min="0.000" max="0.020" step="0.0005" value="0.0020" oninput="updateCalLabel('wall_kd', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Max Steering</span><span id="val_wall_steer">0.50</span></div>
            <input type="range" id="p_wall_steer" min="0.10" max="1.00" step="0.05" value="0.50" oninput="updateCalLabel('wall_steer', this.value, '')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Wall Size (L + R distance, one-wall target = ½)</span><span id="val_wall_size">240 mm (centre 120 mm)</span></div>
            <input type="range" id="p_wall_size" min="60" max="600" step="2" value="240" oninput="updateWallSizeLabel(this.value)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Min Valid Wall (WALL_FOLLOW_MIN, mm)</span><span id="val_wall_min">40.0 mm</span></div>
            <input type="range" id="p_wall_min" min="10" max="200" step="1" value="40" oninput="updateCalLabel('wall_min', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Max Valid Wall (WALL_FOLLOW_MAX, mm)</span><span id="val_wall_max">220.0 mm</span></div>
            <input type="range" id="p_wall_max" min="50" max="500" step="1" value="220" oninput="updateCalLabel('wall_max', this.value, ' mm')">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyWallCal(true)">💾 SAVE WALL PID & BOUNDS TO FLASH</button>
      </div>

      <!-- 4. TOF OFFSETS PANEL -->
      <div class="cal-panel" id="cal-tof">
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Front ToF Offset (mm)</span><span id="val_tof_front">0 mm</span></div>
            <input type="range" id="p_tof_front" min="-500" max="100" step="1" value="0" oninput="updateCalLabel('tof_front', this.value, ' mm')" onchange="applyTofCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Left ToF Offset (mm)</span><span id="val_tof_left">0 mm</span></div>
            <input type="range" id="p_tof_left" min="-300" max="300" step="1" value="0" oninput="updateCalLabel('tof_left', this.value, ' mm')" onchange="applyTofCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Right ToF Offset (mm)</span><span id="val_tof_right">0 mm</span></div>
            <input type="range" id="p_tof_right" min="-300" max="300" step="1" value="0" oninput="updateCalLabel('tof_right', this.value, ' mm')" onchange="applyTofCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>LPF Alpha Filter Coefficient</span><span id="val_tof_alpha">0.40</span></div>
            <input type="range" id="p_tof_alpha" min="0.01" max="1.00" step="0.01" value="0.40" oninput="updateCalLabel('tof_alpha', this.value, '')" onchange="applyTofCal(false)">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyTofCal(true)">💾 SAVE TOF CALIBRATION TO FLASH</button>
      </div>

      <!-- 5. GRIPPER CALIBRATION PANEL -->
      <div class="cal-panel" id="cal-gripper">
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Gripper Home Angle (°)</span><span id="val_grip_home">75.0°</span></div>
            <input type="range" id="p_grip_home" min="0" max="180" step="1" value="75" oninput="updateCalLabel('grip_home', this.value, '°')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Gripper Grab Angle (°)</span><span id="val_grip_grab">20.0°</span></div>
            <input type="range" id="p_grip_grab" min="0" max="180" step="1" value="20" oninput="updateCalLabel('grip_grab', this.value, '°')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Gripper Release Angle (°)</span><span id="val_grip_rel">140.0°</span></div>
            <input type="range" id="p_grip_rel" min="0" max="180" step="1" value="140" oninput="updateCalLabel('grip_rel', this.value, '°')">
          </div>
        </div>
        <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin: 10px 0 4px;">GRAB BALL</div>
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Approach: front ToF distance to stop at</span><span id="val_grip_tof">40 mm</span></div>
            <input type="range" id="p_grip_tof" min="10" max="300" step="1" value="40" oninput="updateCalLabel('grip_tof', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Approach: distance tolerance (±)</span><span id="val_grip_tof_tol">5 mm</span></div>
            <input type="range" id="p_grip_tof_tol" min="1" max="50" step="1" value="5" oninput="updateCalLabel('grip_tof_tol', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Total robot height while grabbing</span><span id="val_grip_grab_h">65 mm</span></div>
            <input type="range" id="p_grip_grab_h" min="50" max="150" step="1" value="65" oninput="updateCalLabel('grip_grab_h', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Front movement distance</span><span id="val_grip_grab_fwd">5 mm</span></div>
            <input type="range" id="p_grip_grab_fwd" min="0" max="100" step="1" value="5" oninput="updateCalLabel('grip_grab_fwd', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Gripping time (how long the gripper takes to close)</span><span id="val_grip_grab_t">2.0 s</span></div>
            <input type="range" id="p_grip_grab_t" min="0" max="10" step="0.1" value="2.0" oninput="updateCalLabel('grip_grab_t', Number(this.value).toFixed(1), ' s')">
          </div>
        </div>
        <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin: 10px 0 4px;">RELEASE BALL</div>
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Back leg height</span><span id="val_grip_rel_back">125 mm</span></div>
            <input type="range" id="p_grip_rel_back" min="50" max="150" step="1" value="125" oninput="updateCalLabel('grip_rel_back', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Front leg height</span><span id="val_grip_rel_front">75 mm</span></div>
            <input type="range" id="p_grip_rel_front" min="50" max="150" step="1" value="75" oninput="updateCalLabel('grip_rel_front', this.value, ' mm')">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Releasing time (how long the gripper takes to open)</span><span id="val_grip_rel_t">2.0 s</span></div>
            <input type="range" id="p_grip_rel_t" min="0" max="10" step="0.1" value="2.0" oninput="updateCalLabel('grip_rel_t', Number(this.value).toFixed(1), ' s')">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyGripperCal(true)">💾 SAVE GRIPPER TO FLASH</button>
      </div>

      <!-- 6. TASK CONSTANTS PANEL -->
      <div class="cal-panel" id="cal-task">
        <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin-bottom: 4px;">TASK 1 · GRID NAVIGATION</div>
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Reverse after ball (TASK1_REVERSE_BALL_GRAB)</span><span id="val_task_t1_rev">10.0 cm</span></div>
            <input type="range" id="p_task_t1_rev" min="0" max="100" step="0.5" value="10" oninput="updateCalLabel('task_t1_rev', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
        </div>
        <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin: 10px 0 4px;">TASK 2 · WALL, LEFT OPENING &amp; LINE</div>
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Minimum opening length (TASK2_MIN_GAP)</span><span id="val_task_t2_gap">15.0 cm</span></div>
            <input type="range" id="p_task_t2_gap" min="1" max="100" step="0.5" value="15" oninput="updateCalLabel('task_t2_gap', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Turn-point correction, + = further back (TASK2_BACK_DIS)</span><span id="val_task_t2_trim">0.0 cm</span></div>
            <input type="range" id="p_task_t2_trim" min="-20" max="20" step="0.5" value="0" oninput="updateCalLabel('task_t2_trim', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
        </div>
        <div style="font-size: 0.70rem; color: var(--accent-cyan); font-weight: 700; margin: 10px 0 4px;">TASK 3 · COLOUR STATIONS &amp; BALL PLACE</div>
        <div class="slider-group">
          <div class="slider-item">
            <div class="slider-label"><span>Forward past the T before reading (TASK3_DETECT_COLOR_FRONT_DIS)</span><span id="val_task_t3_fwd">10.0 cm</span></div>
            <input type="range" id="p_task_t3_fwd" min="0" max="100" step="0.5" value="10" oninput="updateCalLabel('task_t3_fwd', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Forward after the colour read, before the left turn</span><span id="val_task_t3_pre">10.0 cm</span></div>
            <input type="range" id="p_task_t3_pre" min="0" max="100" step="0.5" value="10.0" oninput="updateCalLabel('task_t3_pre', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Forward from both walls to the release point</span><span id="val_task_t3_rel">5.0 cm</span></div>
            <input type="range" id="p_task_t3_rel" min="0" max="100" step="0.5" value="5.0" oninput="updateCalLabel('task_t3_rel', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Forward after the last T, before stopping</span><span id="val_task_t3_end">10.0 cm</span></div>
            <input type="range" id="p_task_t3_end" min="0" max="100" step="0.5" value="10" oninput="updateCalLabel('task_t3_end', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Back after the ball drop (TASK3_BALL_PLACE_BACK_DIS)</span><span id="val_task_t3_back">10.0 cm</span></div>
            <input type="range" id="p_task_t3_back" min="0" max="100" step="0.5" value="10" oninput="updateCalLabel('task_t3_back', Number(this.value).toFixed(1), ' cm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Body height while reading the colour</span><span id="val_task_t3_read_h">80 mm</span></div>
            <input type="range" id="p_task_t3_read_h" min="50" max="150" step="1" value="80" oninput="updateCalLabel('task_t3_read_h', this.value, ' mm')" onchange="applyTaskCal(false)">
          </div>
          <div class="slider-item">
            <div class="slider-label"><span>Ball goes to station (BOX)</span><span id="val_task_t3_box">0 · RED</span></div>
            <input type="range" id="p_task_t3_box" min="0" max="2" step="1" value="0" oninput="updateCalLabel('task_t3_box', this.value, t3BoxSuffix(this.value))" onchange="applyTaskCal(false)">
          </div>
        </div>
        <button class="primary" style="margin-top: 6px;" onclick="applyTaskCal(true)">💾 SAVE TASK CONSTANTS TO FLASH</button>
      </div>

      <!-- Master Action Buttons -->
      <div style="display: flex; gap: 8px; margin-top: 6px; padding-top: 8px; border-top: 1px solid rgba(255, 255, 255, 0.08);">
        <button style="flex: 1;" onclick="reloadAllSettings()">↺ RELOAD FLASH</button>
        <button class="danger" style="flex: 1;" onclick="factoryResetSettings()">⚠ FACTORY RESET</button>
      </div>
    </div>

  </div>

</div>

<!-- SERVO TRIMS CALIBRATION PAGE (TAB 2) -->
<div id="page-settings" class="settings-page" style="display: none;">
  <div class="card" style="width: 100%;">
    <div class="card-header">
      <div>
        <span class="card-title">⚙️ Hardware Servo Trim Calibration</span>
        <div style="font-size: 0.74rem; color: var(--text-muted); margin-top: 2px;">
          Fine-tune zero-point offsets in degrees (-15.0° to +15.0°). Saved to ESP32 Flash (NVS).
        </div>
      </div>
      <div style="display: flex; gap: 8px; align-items: center; flex-wrap: wrap;">
        <button class="primary" onclick="saveTrimsToFlash()">💾 SAVE TRIMS TO FLASH</button>
        <button onclick="testStandPose()">⚡ STAND POSE TEST</button>
        <button class="danger" onclick="resetAllTrims()">↺ RESET (0°)</button>
      </div>
    </div>

    <div class="trims-grid">
      <!-- FRONT LEFT (FL) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan);">FRONT LEFT (FL)</span>
          <span class="hex-pill">CH 0 & CH 1</span>
        </div>
        <!-- Ch 0 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 0</span> <span style="font-weight:600;">FL Upper Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-0">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-0" oninput="onTrimInput(0, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(0, -1.0)">-1°</button>
            <button onclick="stepTrim(0, -0.1)">-0.1°</button>
            <button onclick="setTrim(0, 0)">0°</button>
            <button onclick="stepTrim(0, +0.1)">+0.1°</button>
            <button onclick="stepTrim(0, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-0">Eff: 90.0°</span>
          </div>
        </div>
        <!-- Ch 1 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 1</span> <span style="font-weight:600;">FL Lower Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-1">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-1" oninput="onTrimInput(1, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(1, -1.0)">-1°</button>
            <button onclick="stepTrim(1, -0.1)">-0.1°</button>
            <button onclick="setTrim(1, 0)">0°</button>
            <button onclick="stepTrim(1, +0.1)">+0.1°</button>
            <button onclick="stepTrim(1, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-1">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- REAR LEFT (RL) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan);">REAR LEFT (RL)</span>
          <span class="hex-pill">CH 2 & CH 3</span>
        </div>
        <!-- Ch 2 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 2</span> <span style="font-weight:600;">RL Upper Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-2">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-2" oninput="onTrimInput(2, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(2, -1.0)">-1°</button>
            <button onclick="stepTrim(2, -0.1)">-0.1°</button>
            <button onclick="setTrim(2, 0)">0°</button>
            <button onclick="stepTrim(2, +0.1)">+0.1°</button>
            <button onclick="stepTrim(2, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-2">Eff: 90.0°</span>
          </div>
        </div>
        <!-- Ch 3 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 3</span> <span style="font-weight:600;">RL Lower Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-3">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-3" oninput="onTrimInput(3, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(3, -1.0)">-1°</button>
            <button onclick="stepTrim(3, -0.1)">-0.1°</button>
            <button onclick="setTrim(3, 0)">0°</button>
            <button onclick="stepTrim(3, +0.1)">+0.1°</button>
            <button onclick="stepTrim(3, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-3">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- FRONT RIGHT (FR) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan);">FRONT RIGHT (FR)</span>
          <span class="hex-pill">CH 4 & CH 5</span>
        </div>
        <!-- Ch 4 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 4</span> <span style="font-weight:600;">FR Upper Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-4">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-4" oninput="onTrimInput(4, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(4, -1.0)">-1°</button>
            <button onclick="stepTrim(4, -0.1)">-0.1°</button>
            <button onclick="setTrim(4, 0)">0°</button>
            <button onclick="stepTrim(4, +0.1)">+0.1°</button>
            <button onclick="stepTrim(4, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-4">Eff: 90.0°</span>
          </div>
        </div>
        <!-- Ch 5 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 5</span> <span style="font-weight:600;">FR Lower Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-5">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-5" oninput="onTrimInput(5, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(5, -1.0)">-1°</button>
            <button onclick="stepTrim(5, -0.1)">-0.1°</button>
            <button onclick="setTrim(5, 0)">0°</button>
            <button onclick="stepTrim(5, +0.1)">+0.1°</button>
            <button onclick="stepTrim(5, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-5">Eff: 90.0°</span>
          </div>
        </div>
      </div>

      <!-- REAR RIGHT (RR) -->
      <div class="trim-group-card">
        <div class="trim-group-header">
          <span style="color: var(--accent-cyan);">REAR RIGHT (RR)</span>
          <span class="hex-pill">CH 6 & CH 7</span>
        </div>
        <!-- Ch 6 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 6</span> <span style="font-weight:600;">RR Upper Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-6">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-6" oninput="onTrimInput(6, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(6, -1.0)">-1°</button>
            <button onclick="stepTrim(6, -0.1)">-0.1°</button>
            <button onclick="setTrim(6, 0)">0°</button>
            <button onclick="stepTrim(6, +0.1)">+0.1°</button>
            <button onclick="stepTrim(6, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-6">Eff: 90.0°</span>
          </div>
        </div>
        <!-- Ch 7 -->
        <div class="trim-item">
          <div class="trim-item-header">
            <div><span class="ch-badge">CH 7</span> <span style="font-weight:600;">RR Lower Link</span></div>
            <span class="trim-val-pill zero" id="trim-val-7">0.0°</span>
          </div>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="slider-trim-7" oninput="onTrimInput(7, this.value)">
          <div class="trim-btn-row">
            <button onclick="stepTrim(7, -1.0)">-1°</button>
            <button onclick="stepTrim(7, -0.1)">-0.1°</button>
            <button onclick="setTrim(7, 0)">0°</button>
            <button onclick="stepTrim(7, +0.1)">+0.1°</button>
            <button onclick="stepTrim(7, +1.0)">+1°</button>
            <span class="mono" style="font-size: 0.68rem; color: var(--accent-cyan);" id="eff-7">Eff: 90.0°</span>
          </div>
        </div>
      </div>
    </div>
  </div>
</div>

<script>
  let currentTrims = [0, 0, 0, 0, 0, 0, 0, 0];
  let lastAngles = [90, 90, 90, 90, 90, 90, 90, 90];
  let currentAction = 'stop';

  // Manual-drive heartbeat: while a move is held the robot expects a message
  // at least every 500 ms, otherwise it stops (Wi-Fi drop, tab closed).
  let _moveHb = null;
  function startMoveHeartbeat() {
    stopMoveHeartbeat();
    _moveHb = setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('{"cmd":"hb"}');
    }, 150);
  }
  function stopMoveHeartbeat() {
    if (_moveHb) { clearInterval(_moveHb); _moveHb = null; }
  }
  let _trimDebounce = null;

  function switchPage(p) {
    document.querySelectorAll('.nav-tab').forEach(t => t.classList.remove('active'));
    document.getElementById('tab-' + p).classList.add('active');
    document.getElementById('page-dashboard').style.display = (p === 'dashboard' ? 'grid' : 'none');
    document.getElementById('page-settings').style.display = (p === 'settings' ? 'block' : 'none');
  }

  function switchCalTab(tab) {
    document.querySelectorAll('.cal-subtab').forEach(b => b.classList.remove('active'));
    document.querySelectorAll('.cal-panel').forEach(p => p.classList.remove('active'));
    event.currentTarget.classList.add('active');
    document.getElementById('cal-' + tab).classList.add('active');
  }

  function showTrimToast(msg) {
    const t = document.getElementById('trimToast');
    if (t) {
      t.textContent = msg;
      t.style.display = 'block';
      setTimeout(() => { t.style.display = 'none'; }, 3200);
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
    for (let i = 0; i < 8; i++) updateTrimUI(i, currentTrims[i]);
  }

  function onTrimInput(ch, val) {
    updateTrimUI(ch, val);
    if (_trimDebounce) clearTimeout(_trimDebounce);
    _trimDebounce = setTimeout(() => { sendTrims(false); }, 40);
  }

  function stepTrim(ch, delta) {
    let v = Math.round((currentTrims[ch] + delta) * 10) / 10;
    v = Math.max(-15.0, Math.min(15.0, v));
    updateTrimUI(ch, v);
    sendTrims(false);
  }

  function setTrim(ch, val) {
    updateTrimUI(ch, val);
    sendTrims(false);
  }

  function resetAllTrims() {
    for (let i = 0; i < 8; i++) updateTrimUI(i, 0.0);
    sendTrims(false);
    showTrimToast('↺ All servo trims reset to 0.0°');
  }

  function saveTrimsToFlash() {
    sendTrims(true);
    showTrimToast('💾 Trims saved to ESP32 Flash (NVS)!');
  }

  function testStandPose() {
    stopRobot();
    showTrimToast('⚡ Robot standing at neutral ready pose');
  }

  function sendTrims(save = false) {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ cmd: "trims", trims: currentTrims, save: save }));
  }

  // Calibration Form Input Listeners
  let _gaitDebounce = null;
  function onGaitSliderInput(id, val, suffix) {
    updateCalLabel(id, val, suffix);
    clearTimeout(_gaitDebounce);
    _gaitDebounce = setTimeout(() => { applyGaitCal(false); }, 50);
  }

  function updateCalLabel(id, val, suffix) {
    const el = document.getElementById('val_' + id);
    if (el) el.innerText = val + suffix;
  }

  // Following a single wall, the robot holds half the wall size (the centre line)
  const wallSizeSuffix = (v) => ' mm (centre ' + (parseFloat(v) / 2) + ' mm)';
  function updateWallSizeLabel(v) {
    updateCalLabel('wall_size', v, wallSizeSuffix(v));
  }

  function sendApiOrWs(endpoint, payload, saveMsg) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(payload));
    } else {
      fetch(endpoint, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      }).catch(e => console.warn('REST error:', e));
    }
    if (saveMsg) showTrimToast(saveMsg);
  }

  function applyGaitCal(save = false) {
    const payload = {
      cmd: "set_gait",
      ground: parseFloat(document.getElementById('p_ground').value),
      lift: parseFloat(document.getElementById('p_lift').value),
      stride: parseFloat(document.getElementById('p_stride').value),
      save: save
    };
    sendApiOrWs('/api/settings/gait', payload, save ? '💾 Gait saved via REST/WS' : null);
  }

  // t is the /api/turn/<t> name; the WS action names the U-turns without a "turn_" prefix
  function triggerTurn(t) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "action", action: t.startsWith('uturn') ? t : "turn_" + t }));
    } else {
      fetch('/api/turn/' + t, { method: 'POST' }).catch(e => console.warn(e));
    }
    showTrimToast('⚡ Executing: ' + t.toUpperCase());
  }

  function applyLineCal(save = false) {
    const payload = {
      cmd: "set_line_pid",
      kp: parseFloat(document.getElementById('p_line_kp').value),
      ki: parseFloat(document.getElementById('p_line_ki').value),
      kd: parseFloat(document.getElementById('p_line_kd').value),
      max_steer: parseFloat(document.getElementById('p_line_steer').value),
      junction_forward_mm: parseFloat(document.getElementById('p_line_junc_fwd').value),
      save: save
    };
    sendApiOrWs('/api/settings/line', payload, save ? '💾 Line PID saved via REST/WS' : 'Line PID applied');
  }

  function applyWallCal(save = false) {
    const payload = {
      cmd: "set_wall_pid",
      kp: parseFloat(document.getElementById('p_wall_kp').value),
      ki: parseFloat(document.getElementById('p_wall_ki').value),
      kd: parseFloat(document.getElementById('p_wall_kd').value),
      max_steer: parseFloat(document.getElementById('p_wall_steer').value),
      wall_size: parseFloat(document.getElementById('p_wall_size').value),
      min_dist: parseFloat(document.getElementById('p_wall_min').value),
      max_dist: parseFloat(document.getElementById('p_wall_max').value),
      save: save
    };
    sendApiOrWs('/api/settings/wall', payload, save ? '💾 Wall PID & Bounds saved via REST/WS' : 'Wall PID applied');
  }

  function applyTofCal(save = false) {
    const payload = {
      cmd: "set_tof_cal",
      front_offset: parseInt(document.getElementById('p_tof_front').value),
      left_offset: parseInt(document.getElementById('p_tof_left').value),
      right_offset: parseInt(document.getElementById('p_tof_right').value),
      lpf_alpha: parseFloat(document.getElementById('p_tof_alpha').value),
      save: save
    };
    sendApiOrWs('/api/settings/tof', payload, save ? '💾 ToF Offsets saved via REST/WS' : null);
  }

  function applyGripperCal(save = false) {
    const payload = {
      cmd: "set_gripper_cal",
      home: parseFloat(document.getElementById('p_grip_home').value),
      grab: parseFloat(document.getElementById('p_grip_grab').value),
      release: parseFloat(document.getElementById('p_grip_rel').value),
      grab_height: parseFloat(document.getElementById('p_grip_grab_h').value),
      grab_walk: parseFloat(document.getElementById('p_grip_grab_fwd').value),
      release_back: parseFloat(document.getElementById('p_grip_rel_back').value),
      release_front: parseFloat(document.getElementById('p_grip_rel_front').value),
      grab_time: parseFloat(document.getElementById('p_grip_grab_t').value),
      grab_tof_mm: parseFloat(document.getElementById('p_grip_tof').value),
      grab_tof_tol_mm: parseFloat(document.getElementById('p_grip_tof_tol').value),
      release_time: parseFloat(document.getElementById('p_grip_rel_t').value),
      save: save
    };
    sendApiOrWs('/api/settings/gripper', payload, save ? '💾 Gripper angles saved via REST/WS' : 'Gripper applied');
  }

  // Task constants: applied live on release of a slider, saved with the button
  function applyTaskCal(save = false) {
    const payload = {
      cmd: "set_task",
      t1_reverse_cm: parseFloat(document.getElementById('p_task_t1_rev').value),
      t2_min_gap_cm: parseFloat(document.getElementById('p_task_t2_gap').value),
      t2_back_trim_cm: parseFloat(document.getElementById('p_task_t2_trim').value),
      t3_color_fwd_cm: parseFloat(document.getElementById('p_task_t3_fwd').value),
      t3_place_back_cm: parseFloat(document.getElementById('p_task_t3_back').value),
      t3_box: parseFloat(document.getElementById('p_task_t3_box').value),
      t3_read_height: parseFloat(document.getElementById('p_task_t3_read_h').value),
      t3_pre_turn_cm: parseFloat(document.getElementById('p_task_t3_pre').value),
      t3_release_fwd_cm: parseFloat(document.getElementById('p_task_t3_rel').value),
      t3_end_fwd_cm: parseFloat(document.getElementById('p_task_t3_end').value),
      save: save
    };
    sendApiOrWs('/api/settings/task', payload, save ? '💾 Task constants saved via REST/WS' : 'Task constants applied');
  }

  function saveAllSettings() {
    sendApiOrWs('/api/settings/save', { cmd: "save_all" }, '💾 ALL settings saved to Flash (REST/WS)!');
  }

  function reloadAllSettings() {
    sendApiOrWs('/api/settings/reload', { cmd: "reload_all" }, '↺ Reloaded settings from Flash (REST/WS)');
  }

  function factoryResetSettings() {
    if (!confirm("Are you sure you want to reset all parameters to factory defaults?")) return;
    sendApiOrWs('/api/settings/reset', { cmd: "factory_reset" }, '⚠ Reset to factory defaults');
  }

  // Navigation & Direction Commands
  function startMove(act) {
    currentAction = act;
    document.querySelectorAll('.dpad-key').forEach(b => b.classList.remove('active'));
    if (act === 'front') document.getElementById('btnFwd')?.classList.add('active');
    else if (act === 'back') document.getElementById('btnBwd')?.classList.add('active');
    else if (act === 'left') document.getElementById('btnLeft')?.classList.add('active');
    else if (act === 'right') document.getElementById('btnRight')?.classList.add('active');

    document.getElementById('ctrlMode').innerText = act.toUpperCase();
    syncAutonomousSwitches('manual');
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "action", action: act }));
    }
    startMoveHeartbeat();
  }

  function stopMove() {
    stopMoveHeartbeat();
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
    } else {
      fetch('/api/action', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: "stop" })
      }).catch(e => console.warn(e));
    }
    syncAutonomousSwitches('stop');
  }

  function triggerUTurn() {
    document.getElementById('ctrlMode').innerText = 'U-TURN (180°)';
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "uturn" }));
    }
  }

  // Autonomous Line Following & Wall Following Switch Controllers
  let selectedLineMode = 'follow_line';
  let selectedWallMode = 'follow_wall_auto';

  function selectLineSubMode(mode) {
    selectedLineMode = mode;
    document.getElementById('btnLineSmooth')?.classList.toggle('selected', mode === 'follow_line');
    document.getElementById('btnLine90')?.classList.toggle('selected', mode === 'follow_line_90');
    // Selecting line sub-mode immediately engages line following and begins motion
    const switchEl = document.getElementById('lineRunSwitch');
    if (switchEl) switchEl.checked = true;
    setMode(selectedLineMode);
  }

  function selectWallSubMode(mode) {
    selectedWallMode = mode;
    document.getElementById('btnWallAuto')?.classList.toggle('selected', mode === 'follow_wall_auto');
    document.getElementById('btnWallLeft')?.classList.toggle('selected', mode === 'follow_wall_left');
    document.getElementById('btnWallRight')?.classList.toggle('selected', mode === 'follow_wall_right');
    // Selecting wall sub-mode immediately engages wall following and begins motion
    const switchEl = document.getElementById('wallRunSwitch');
    if (switchEl) switchEl.checked = true;
    setMode(selectedWallMode);
  }

  function toggleLineFollow(enabled) {
    if (enabled) {
      setMode(selectedLineMode);
    } else {
      stopRobot();
    }
  }

  function clickLineSwitchContainer(e) {
    const sw = document.getElementById('lineRunSwitch');
    if (!sw) return;
    sw.checked = !sw.checked;
    toggleLineFollow(sw.checked);
  }

  function startLineFollowBtn() {
    selectLineSubMode(selectedLineMode);
  }

  function toggleWallFollow(enabled) {
    if (enabled) {
      setMode(selectedWallMode);
    } else {
      stopRobot();
    }
  }

  function clickWallSwitchContainer(e) {
    const sw = document.getElementById('wallRunSwitch');
    if (!sw) return;
    sw.checked = !sw.checked;
    toggleWallFollow(sw.checked);
  }

  function startWallFollowBtn() {
    selectWallSubMode(selectedWallMode);
  }

  function syncAutonomousSwitches(mode) {
    const lineSw = document.getElementById('lineRunSwitch');
    const wallSw = document.getElementById('wallRunSwitch');
    const lineBadge = document.getElementById('lineStatusBadge');
    const wallBadge = document.getElementById('wallStatusBadge');
    const lineLbl = document.getElementById('lineSwitchLabel');
    const wallLbl = document.getElementById('wallSwitchLabel');
    const boxLine = document.getElementById('boxLineFollow');
    const boxWall = document.getElementById('boxWallFollow');

    if (mode === 'follow_line' || mode === 'follow_line_90') {
      selectedLineMode = mode;
      document.getElementById('btnLineSmooth')?.classList.toggle('selected', mode === 'follow_line');
      document.getElementById('btnLine90')?.classList.toggle('selected', mode === 'follow_line_90');
      if (lineSw) lineSw.checked = true;
      if (wallSw) wallSw.checked = false;
      if (lineBadge) {
        lineBadge.innerText = (mode === 'follow_line_90') ? '90° RUNNING' : 'RUNNING';
        lineBadge.style.background = 'rgba(52, 211, 153, 0.2)';
        lineBadge.style.color = '#34d399';
      }
      if (lineLbl) lineLbl.innerText = 'SWITCH: ON (MOVING)';
      if (boxLine) boxLine.classList.add('active-mode');

      if (wallBadge) {
        wallBadge.innerText = 'STOPPED';
        wallBadge.style.background = 'rgba(255, 255, 255, 0.05)';
        wallBadge.style.color = 'var(--text-muted)';
      }
      if (wallLbl) wallLbl.innerText = 'SWITCH: OFF (STANDBY)';
      if (boxWall) boxWall.classList.remove('active-mode');
    } else if (mode.startsWith('follow_wall')) {
      selectedWallMode = mode;
      document.getElementById('btnWallAuto')?.classList.toggle('selected', mode === 'follow_wall_auto');
      document.getElementById('btnWallLeft')?.classList.toggle('selected', mode === 'follow_wall_left');
      document.getElementById('btnWallRight')?.classList.toggle('selected', mode === 'follow_wall_right');
      if (wallSw) wallSw.checked = true;
      if (lineSw) lineSw.checked = false;
      if (wallBadge) {
        wallBadge.innerText = (mode === 'follow_wall_left') ? 'LEFT RUNNING' :
                              (mode === 'follow_wall_right') ? 'RIGHT RUNNING' : 'AUTO RUNNING';
        wallBadge.style.background = 'rgba(56, 189, 248, 0.2)';
        wallBadge.style.color = '#38bdf8';
      }
      if (wallLbl) wallLbl.innerText = 'SWITCH: ON (MOVING)';
      if (boxWall) boxWall.classList.add('active-mode');

      if (lineBadge) {
        lineBadge.innerText = 'STOPPED';
        lineBadge.style.background = 'rgba(255, 255, 255, 0.05)';
        lineBadge.style.color = 'var(--text-muted)';
      }
      if (lineLbl) lineLbl.innerText = 'SWITCH: OFF (STANDBY)';
      if (boxLine) boxLine.classList.remove('active-mode');
    } else {
      // STOPPED or manual motion
      if (lineSw) lineSw.checked = false;
      if (wallSw) wallSw.checked = false;
      if (lineBadge) {
        lineBadge.innerText = 'STOPPED';
        lineBadge.style.background = 'rgba(255, 255, 255, 0.05)';
        lineBadge.style.color = 'var(--text-muted)';
      }
      if (lineLbl) lineLbl.innerText = 'SWITCH: OFF (STANDBY)';
      if (boxLine) boxLine.classList.remove('active-mode');

      if (wallBadge) {
        wallBadge.innerText = 'STOPPED';
        wallBadge.style.background = 'rgba(255, 255, 255, 0.05)';
        wallBadge.style.color = 'var(--text-muted)';
      }
      if (wallLbl) wallLbl.innerText = 'SWITCH: OFF (STANDBY)';
      if (boxWall) boxWall.classList.remove('active-mode');
    }
  }

  function setMode(mode) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "mode", mode: mode }));
    } else {
      fetch('/api/mode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ mode: mode })
      }).catch(e => console.warn(e));
    }
    const ctrlEl = document.getElementById('ctrlMode');
    if (ctrlEl) {
      if (mode === 'follow_wall_auto') ctrlEl.innerText = 'WALL FOLLOW (AUTO)';
      else if (mode === 'follow_wall_left') ctrlEl.innerText = 'WALL (LEFT)';
      else if (mode === 'follow_wall_right') ctrlEl.innerText = 'WALL (RIGHT)';
      else if (mode === 'follow_line') ctrlEl.innerText = 'LINE (SMOOTH PID)';
      else if (mode === 'follow_line_90') ctrlEl.innerText = 'LINE (90° TURNS)';
      else ctrlEl.innerText = mode.toUpperCase();
    }
    syncAutonomousSwitches(mode);
  }

  function setSpeedPreset(spd) {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    const cycleMs = Math.max(240, Math.round(1200 / spd));
    ws.send(JSON.stringify({ cmd: "params", speed: spd, cycle_ms: cycleMs }));
    showTrimToast(`⚡ Speed preset: ${spd.toFixed(1)}x (${cycleMs} ms)`);
  }

  // Ball Mechanism
  function getBall() {
    document.getElementById('grabStatusBadge').textContent = 'GRABBING...';
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ cmd: "grab" }));
  }

  function releaseBall() {
    document.getElementById('grabStatusBadge').textContent = 'RELEASING (TILT)...';
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ cmd: "release" }));
  }

  function abortBall() {
    document.getElementById('grabStatusBadge').textContent = 'ABORTING...';
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ cmd: "abort_grab" }));
  }

  function requestColor() {
    if (ws && ws.readyState === WebSocket.OPEN) {
      const txt1 = document.getElementById('colorNameText1');
      const txt2 = document.getElementById('colorNameText2');
      if (txt1) txt1.innerText = 'S1: READING...';
      if (txt2) txt2.innerText = 'S2: READING...';
      ws.send(JSON.stringify({ cmd: "read_color" }));
    }
  }

  function calibrateIMU() {
    if (ws && ws.readyState === WebSocket.OPEN) {
      document.getElementById('imuYaw').innerText = 'CALIBRATING...';
      ws.send(JSON.stringify({ cmd: "calibrate_imu" }));
    }
  }

  // Keyboard Shortcuts
  window.addEventListener('keydown', e => {
    if (e.repeat) return;
    const k = e.key.toLowerCase();
    if (k === 'w' || e.key === 'ArrowUp') startMove('front');
    else if (k === 's' || e.key === 'ArrowDown') startMove('back');
    else if (k === 'a' || e.key === 'ArrowLeft') startMove('left');
    else if (k === 'd' || e.key === 'ArrowRight') startMove('right');
    else if (k === 'u') triggerUTurn();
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

  // Telemetry Renderer
  function renderTelemetry(d) {
    if (d.angles) {
      for (let i = 0; i < 8; i++) {
        // Telemetry angles already include the trim: keep the untrimmed command
        // for the trim-slider preview, show the telemetry value as effective.
        lastAngles[i] = d.angles[i] - currentTrims[i];
        const eff = document.getElementById('eff-' + i);
        if (eff) eff.textContent = `Eff: ${d.angles[i].toFixed(1)}°`;
      }
    }

    // 8-CH IR Tracking & Centroid
    if (d.ir) {
      document.getElementById('irHexVal').innerText = `MASK: ${d.ir.hex} (${d.ir.binary || ''})`;
      for (let i = 0; i < 8; i++) {
        const cell = document.getElementById('ir' + i);
        if (cell) {
          if (d.ir.vals[i]) cell.classList.add('active');
          else cell.classList.remove('active');
        }
      }
    }

    if (d.line_err !== undefined) {
      document.getElementById('lineErrVal').innerText = (d.line_err >= 0 ? '+' : '') + d.line_err.toFixed(1) + ' mm';
      const needle = document.getElementById('centroidNeedle');
      if (needle) {
        // Map -35mm..+35mm to 0%..100%
        const pct = Math.max(0, Math.min(100, ((d.line_err + 35) / 70) * 100));
        needle.style.left = pct + '%';
      }
    }

    if (d.junction !== undefined) {
      const badge = document.getElementById('junctionBadge');
      if (badge) {
        const names = ['ON LINE', 'T-JUNCTION / CROSS', '90° LEFT TURN', '90° RIGHT TURN', 'LINE LOST'];
        const colors = ['#34d399', '#fbbf24', '#38bdf8', '#38bdf8', '#f87171'];
        const jId = Math.min(4, Math.max(0, d.junction));
        badge.innerText = names[jId];
        badge.style.color = colors[jId];
        badge.style.background = `rgba(${jId === 4 ? '248, 113, 113' : (jId === 1 ? '251, 191, 36' : '52, 211, 153')}, 0.2)`;
      }
    }

    // 3x ToF
    if (d.tof) {
      for (let i = 0; i < 3; i++) {
        const mmEl = document.getElementById('tof' + i);
        const rawEl = document.getElementById('tof' + i + 'Raw');
        const barEl = document.getElementById('tof' + i + 'Bar');
        const val = d.tof[i].mm;
        const raw = d.tof[i].raw;

        if (mmEl) mmEl.innerText = (val >= 10 && val < 60000 ? val + ' mm' : '> 1.2 m (OPEN)');
        if (rawEl) rawEl.innerText = `Raw: ${raw < 60000 ? raw + ' mm' : 'Open'}`;
        if (barEl) {
          const pct = Math.max(5, Math.min(100, (val / 400.0) * 100));
          barEl.style.width = pct + '%';
          barEl.style.background = (val <= 100 ? 'var(--accent-red)' : (val <= 160 ? 'var(--accent-cyan)' : 'var(--accent-green)'));
        }
      }

      const dF = d.tof[0].mm, dL = d.tof[1].mm, dR = d.tof[2].mm;
      const leftOpen = (dL < 10 || dL > 160 || dL >= 60000);
      const rightOpen = (dR < 10 || dR > 160 || dR >= 60000);
      const frontBlocked = (dF >= 10 && dF <= 100);

      const elL = document.getElementById('tof1Status');
      if (elL) {
        elL.innerText = leftOpen ? 'OPEN (>16cm)' : `WALL (${dL}mm)`;
        elL.style.color = leftOpen ? '#34d399' : '#38bdf8';
      }
      const elR = document.getElementById('tof2Status');
      if (elR) {
        elR.innerText = rightOpen ? 'OPEN (>16cm)' : `WALL (${dR}mm)`;
        elR.style.color = rightOpen ? '#34d399' : '#38bdf8';
      }

      const wallBadge = document.getElementById('wallZoneStatus');
      const liveBanner = document.getElementById('wallFollowLiveBanner');
      const activeSensorEl = document.getElementById('wfActiveSensor');
      const activeErrEl = document.getElementById('wfActiveError');
      const boxTof0 = document.getElementById('boxTof0');
      const boxTof1 = document.getElementById('boxTof1');
      const boxTof2 = document.getElementById('boxTof2');

      // Reset ToF card borders
      if (boxTof0) boxTof0.style.borderColor = '';
      if (boxTof1) boxTof1.style.borderColor = '';
      if (boxTof2) boxTof2.style.borderColor = '';

      if (d.wall && d.wall.source > 0) {
        // Wall follow is active!
        if (liveBanner) liveBanner.style.display = 'block';

        let sName = '';
        let sColor = '#38bdf8';
        let errStr = '';

        if (d.wall.source === 1) { // LEFT_TOF
          sName = 'LEFT TOF SENSOR';
          sColor = '#38bdf8';
          errStr = `${d.wall.err >= 0 ? '+' : ''}${d.wall.err.toFixed(1)} mm`;
          if (boxTof1) boxTof1.style.borderColor = '#38bdf8';
        } else if (d.wall.source === 2) { // RIGHT_TOF
          sName = 'RIGHT TOF SENSOR';
          sColor = '#38bdf8';
          errStr = `${d.wall.err >= 0 ? '+' : ''}${d.wall.err.toFixed(1)} mm`;
          if (boxTof2) boxTof2.style.borderColor = '#38bdf8';
        } else if (d.wall.source === 3) { // DUAL_TOF
          sName = 'DUAL TOF (CORRIDOR)';
          sColor = '#a855f7';
          errStr = `${d.wall.err >= 0 ? '+' : ''}${d.wall.err.toFixed(1)} mm`;
          if (boxTof1) boxTof1.style.borderColor = '#a855f7';
          if (boxTof2) boxTof2.style.borderColor = '#a855f7';
        } else if (d.wall.source === 4) { // IMU_HOLD
          sName = 'IMU HEADING HOLD';
          sColor = '#fbbf24';
          errStr = `${d.wall.err >= 0 ? '+' : ''}${d.wall.err.toFixed(1)}° (Yaw Err)`;
        }

        if (activeSensorEl) {
          activeSensorEl.innerText = sName;
          activeSensorEl.style.color = sColor;
        }
        if (activeErrEl) {
          activeErrEl.innerText = errStr;
          activeErrEl.style.color = (Math.abs(d.wall.err) > 30 ? '#f87171' : (Math.abs(d.wall.err) > 10 ? '#fbbf24' : '#34d399'));
        }

        if (wallBadge) {
          wallBadge.innerText = `WALL RUNNING: ${sName}`;
          wallBadge.style.color = sColor;
        }
      } else {
        if (liveBanner) liveBanner.style.display = 'none';

        if (wallBadge) {
          if (frontBlocked) {
            wallBadge.innerText = `FRONT BLOCKED (${dF}mm)`;
            wallBadge.style.color = '#f87171';
          } else if (!leftOpen && !rightOpen) {
            wallBadge.innerText = 'CORRIDOR (BOTH WALLS)';
            wallBadge.style.color = '#fbbf24';
          } else if (!leftOpen) {
            wallBadge.innerText = 'LEFT WALL DETECTED';
            wallBadge.style.color = '#38bdf8';
          } else if (!rightOpen) {
            wallBadge.innerText = 'RIGHT WALL DETECTED';
            wallBadge.style.color = '#38bdf8';
          } else {
            wallBadge.innerText = 'OPEN CORRIDOR (>16cm)';
            wallBadge.style.color = '#34d399';
          }
        }
      }
    }

    // IMU
    if (d.imu) {
      document.getElementById('imuPitch').innerText = d.imu.pitch.toFixed(1) + '°';
      document.getElementById('imuRoll').innerText  = d.imu.roll.toFixed(1) + '°';
      if (document.getElementById('imuYaw') && d.imu.yaw !== undefined) {
        document.getElementById('imuYaw').innerText = (d.imu.yaw >= 0 ? '+' : '') + d.imu.yaw.toFixed(1) + '°';
      }
      document.getElementById('imuAx').innerText = d.imu.ax;
      document.getElementById('imuAy').innerText = d.imu.ay;
      document.getElementById('imuAz').innerText = d.imu.az;
      document.getElementById('imuGx').innerText = d.imu.gx;
      document.getElementById('imuGy').innerText = d.imu.gy;
      document.getElementById('imuGz').innerText = d.imu.gz;
    }

    // Color (Dual Sensors)
    if (d.color) {
      const colors = ['#f87171', '#34d399', '#38bdf8', '#94a3b8'];
      const names  = ['RED', 'GREEN', 'BLUE', 'UNKNOWN'];

      const id1 = (d.color.s1 !== undefined && d.color.s1 >= 0 && d.color.s1 <= 2) ? d.color.s1 :
                  (d.color.id !== undefined && d.color.id >= 0 && d.color.id <= 2 ? d.color.id : 1);
      const sw1 = document.getElementById('colorSwatch1');
      const txt1 = document.getElementById('colorNameText1');
      if (sw1) sw1.style.backgroundColor = colors[id1];
      if (txt1) {
        txt1.innerText = `S1: ${names[id1]} (0x0${id1})`;
        txt1.style.color = colors[id1];
      }

      const id2 = (d.color.s2 !== undefined && d.color.s2 >= 0 && d.color.s2 <= 2) ? d.color.s2 :
                  (d.color.id2 !== undefined && d.color.id2 >= 0 && d.color.id2 <= 2 ? d.color.id2 : 0);
      const sw2 = document.getElementById('colorSwatch2');
      const txt2 = document.getElementById('colorNameText2');
      if (sw2) sw2.style.backgroundColor = colors[id2];
      if (txt2) {
        txt2.innerText = `S2: ${names[id2]} (0x0${id2})`;
        txt2.style.color = colors[id2];
      }
    }

    // Gripper
    if (d.grab) {
      const gDeg = d.grab.deg !== undefined ? d.grab.deg : 75.0;
      const gState = d.grab.state || 0;
      document.getElementById('grabDegLabel').innerText = `Gripper: ${gDeg.toFixed(1)}°`;

      const badge = document.getElementById('grabStatusBadge');
      if (badge) {
        const stateLabels = [
          `IDLE (${gDeg.toFixed(0)}°)`,
          `LOWERING (${gDeg.toFixed(0)}°)`,
          `WALK TO BALL`,
          `STOPPING`,
          `HOLDING BALL`,
          `LIFTING UP`,
          `RELEASING (TILT)`
        ];
        badge.innerText = stateLabels[gState] || `STATE ${gState}`;
        badge.style.color = (gState === 0 ? 'var(--accent-cyan)' : (gState === 6 ? '#fbbf24' : '#34d399'));
      }
    }
  }

  // Populate Setting Values from Robot JSON
  // Show a setting loaded from the robot on its slider and label (skipped while
  // that slider is being dragged). The label shows the slider's own value, i.e.
  // exactly what SAVE sends back. suffix may be a function of that value.
  function setCal(id, v, suffix) {
    const el = document.getElementById('p_' + id);
    if (!el || v === undefined || v === null || document.activeElement === el) return;
    el.value = v;
    const shown = Number(el.value).toFixed((String(el.step).split('.')[1] || '').length);
    updateCalLabel(id, shown, typeof suffix === 'function' ? suffix(shown) : suffix);
  }

  // [slider id (p_<id> / val_<id>), settings group, JSON key, label suffix]
  const CAL_FIELDS = [
    ['ground', 'gait', 'ground', ' mm'], ['lift', 'gait', 'lift', ' mm'], ['stride', 'gait', 'stride', ' mm'],
    ['line_kp', 'line', 'kp', ''], ['line_ki', 'line', 'ki', ''], ['line_kd', 'line', 'kd', ''],
    ['line_steer', 'line', 'max_steer', ''], ['line_junc_fwd', 'line', 'junction_forward_mm', ' mm'],
    ['wall_kp', 'wall', 'kp', ''], ['wall_ki', 'wall', 'ki', ''], ['wall_kd', 'wall', 'kd', ''],
    ['wall_steer', 'wall', 'max_steer', ''], ['wall_size', 'wall', 'wall_size', wallSizeSuffix],
    ['wall_min', 'wall', 'min_dist', ' mm'], ['wall_max', 'wall', 'max_dist', ' mm'],
    ['tof_front', 'tof', 'front_offset', ' mm'], ['tof_left', 'tof', 'left_offset', ' mm'],
    ['tof_right', 'tof', 'right_offset', ' mm'], ['tof_alpha', 'tof', 'lpf_alpha', ''],
    ['grip_home', 'gripper', 'home', '°'], ['grip_grab', 'gripper', 'grab', '°'],
    ['grip_rel', 'gripper', 'release', '°'],
    ['grip_grab_h', 'gripper', 'grab_height', ' mm'], ['grip_grab_fwd', 'gripper', 'grab_walk', ' mm'],
    ['grip_rel_back', 'gripper', 'release_back', ' mm'], ['grip_rel_front', 'gripper', 'release_front', ' mm'],
    ['grip_grab_t', 'gripper', 'grab_time', ' s'], ['grip_rel_t', 'gripper', 'release_time', ' s'],
    ['grip_tof', 'gripper', 'grab_tof_mm', ' mm'], ['grip_tof_tol', 'gripper', 'grab_tof_tol_mm', ' mm'],
    ['task_t1_rev', 'task', 't1_reverse_cm', ' cm'],
    ['task_t2_gap', 'task', 't2_min_gap_cm', ' cm'],
    ['task_t2_trim', 'task', 't2_back_trim_cm', ' cm'],
    ['task_t3_fwd', 'task', 't3_color_fwd_cm', ' cm'],
    ['task_t3_back', 'task', 't3_place_back_cm', ' cm'],
    ['task_t3_box', 'task', 't3_box', (v) => t3BoxSuffix(v)],
    ['task_t3_read_h', 'task', 't3_read_height', ' mm'],
    ['task_t3_pre', 'task', 't3_pre_turn_cm', ' cm'], ['task_t3_rel', 'task', 't3_release_fwd_cm', ' cm'],
    ['task_t3_end', 'task', 't3_end_fwd_cm', ' cm'],
  ];

  function populateSettings(cfg) {
    for (const [id, group, key, suffix] of CAL_FIELDS) {
      if (cfg[group]) setCal(id, cfg[group][key], suffix);
    }
    if (cfg.trims && Array.isArray(cfg.trims)) {
      for (let i = 0; i < 8; i++) currentTrims[i] = cfg.trims[i] || 0.0;
      updateAllTrimDisplays();
    }
  }

  // ---------------------------------------------------------------------------
  // Task 1: grid navigation state, map and event log (firmware Task1Controller)
  // ---------------------------------------------------------------------------
  // Node grid positions [column W->E, row S->N], as in task1_routes.h
  const T1_POS = [[2, 0], [1, 0], [0, 0], [0, 1], [1, 1], [2, 1], [2, 2], [1, 2], [0, 2]];
  const T1_HEADING = { N: 'NORTH', E: 'EAST', S: 'SOUTH', W: 'WEST' };
  const T1_ANGLE = { N: 0, E: 90, S: 180, W: 270 };
  const T1_START = [190, 196]; // START box (south-east of node 0)
  const t1xy = (n) => [50 + T1_POS[n][0] * 60, 170 - T1_POS[n][1] * 60];

  function task1Cmd(action) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "task1", action: action }));
    }
    const msg = { start_north: '▶ Task 1: start facing NORTH', start_west: '▶ Task 1: start facing WEST',
                  start_north_full: '▶▶ Full run (Task 1 → Task 2) facing NORTH', start_west_full: '▶▶ Full run (Task 1 → Task 2) facing WEST',
                  ball: '⚾ Task 1: simulated ball', stop: '■ Task 1: stop' };
    showTrimToast(msg[action] || action);
  }

  function setT1(id, text) {
    const el = document.getElementById(id);
    if (el) el.textContent = text;
  }

  function renderTask1(s) {
    const color = s.state === 'DONE' ? 'var(--accent-green)'
      : s.state === 'FAILED' ? 'var(--accent-red)'
      : s.active ? 'var(--accent-cyan)' : 'var(--text-muted)';
    const pill = document.getElementById('t1State');
    pill.textContent = s.state.replace(/_/g, ' ');
    pill.style.color = color;

    const started = s.active || s.node >= 0 || s.state !== 'IDLE';
    setT1('t1StateTxt', s.state + '  (' + (s.state_ms / 1000).toFixed(1) + ' s)');
    setT1('t1Facing', started ? T1_HEADING[s.facing] : '–');
    setT1('t1Node', started ? (s.node >= 0 ? s.node : 'start') + ' → ' + (s.target >= 0 ? s.target : '–') : '–');
    setT1('t1Heading', started ? T1_HEADING[s.heading] : '–');
    setT1('t1Route', started && s.route.length
      ? s.route.map((n, i) => (i === s.route_idx && s.active ? '[' + n + ']' : String(n))).join(' ') + (s.recovering ? '  (recovery)' : '')
      : '–');
    setT1('t1Ball', s.ball_handled ? 'at node ' + s.ball_node + ' · ' + (s.grab_enabled ? 'grabbed' : 'signalled')
      : s.ball_node >= 0 ? 'at node ' + s.ball_node + ' · ' + (s.grab_enabled ? 'grabbing…' : 'blinking red…')
      : started ? 'searching' : '–');
    setT1('t1Front', s.front_mm === null ? 'out of range' : s.front_mm + ' mm (ball ≤ ' + s.ball_detect_mm + ')');
    setT1('t1Junc', s.junction + ' · 0x' + s.line_mask.toString(16).toUpperCase().padStart(2, '0'));
    setT1('t1Dist', s.dist_mm + ' mm');
    const ev = document.getElementById('t1Event');
    ev.textContent = s.event;
    ev.style.borderLeftColor = color;
    if (s.active) setT1('ctrlMode', 'TASK 1');
    drawTask1Map(s);
  }

  function drawTask1Map(s) {
    const svg = document.getElementById('t1Map');
    if (!svg) return;
    const line = (x1, y1, x2, y2, st) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" style="${st}"/>`;
    const grid = 'stroke:#475569;stroke-width:5;stroke-linecap:round';
    let g = '';
    // Arena lines as on the sheet (rows/columns with their extensions to the edges)
    g += line(10, 170, 210, 170, grid) + line(50, 110, 170, 110, grid) + line(10, 50, 210, 50, grid);
    g += line(50, 10, 50, 170, grid) + line(110, 50, 110, 170, grid) + line(170, 50, 170, 210, grid);
    g += `<rect x="12" y="12" width="36" height="36" rx="4" style="fill:rgba(52,211,153,0.10);stroke:var(--accent-green);stroke-dasharray:3 2"/>`;
    g += `<text x="30" y="34" text-anchor="middle" style="fill:var(--accent-green);font:700 9px sans-serif">END</text>`;
    g += `<text x="${T1_START[0]}" y="${T1_START[1] + 18}" text-anchor="middle" style="fill:var(--text-muted);font:700 8px sans-serif">START</text>`;

    // Planned route: done part dim, remaining part bright
    if (s.route && s.route.length > 1 && (s.active || s.state === 'DONE')) {
      const pts = s.route.map(t1xy);
      const split = Math.max(0, Math.min(s.route_idx - 1, pts.length - 1));
      const poly = (arr, st) => arr.length > 1 ? `<polyline points="${arr.map((p) => p.join(',')).join(' ')}" style="fill:none;${st}"/>` : '';
      g += poly(pts.slice(0, split + 1), 'stroke:rgba(56,189,248,0.30);stroke-width:3');
      g += poly(pts.slice(split), 'stroke:var(--accent-cyan);stroke-width:3;stroke-dasharray:6 4');
    }

    // Nodes (target ringed, ball holder blue)
    for (let n = 0; n < 9; n++) {
      const [x, y] = t1xy(n);
      const isBall = n === s.ball_node;
      g += `<circle cx="${x}" cy="${y}" r="9" style="fill:${isBall ? '#1d4ed8' : '#0f172a'};stroke:${n === s.target ? 'var(--accent-amber)' : '#64748b'};stroke-width:${n === s.target ? 3 : 1.5}"/>`;
      g += `<text x="${x}" y="${y + 3.5}" text-anchor="middle" style="fill:#e2e8f0;font:700 10px sans-serif">${n}</text>`;
      if (isBall) g += `<text x="${x + 13}" y="${y - 9}" style="fill:#93c5fd;font:700 8px sans-serif">${s.ball_handled ? '✓' : 'BALL'}</text>`;
    }

    // Robot: at the last node, partway towards the target while driving
    if (s.active || s.state === 'DONE' || s.state === 'FAILED') {
      let [x, y] = s.node >= 0 ? t1xy(s.node) : T1_START;
      if (s.target >= 0 && s.node >= 0 && /FOLLOW|RETURN|REVERSE|SIGNAL|STOP|GRAB/.test(s.state)) {
        const [tx, ty] = t1xy(s.target);
        x += (tx - x) * 0.4; y += (ty - y) * 0.4;
      } else if (s.state === 'DONE') {
        [x, y] = [30, 30]; // Centre of the NW square
      }
      const c = s.state === 'FAILED' ? 'var(--accent-red)' : 'var(--accent-amber)';
      g += `<g transform="translate(${x},${y}) rotate(${T1_ANGLE[s.heading] || 0})"><polygon points="0,-11 8,7 0,3 -8,7" style="fill:${c};stroke:#020617;stroke-width:1.5"/></g>`;
    }
    svg.innerHTML = g;
  }

  function appendTaskLog(logId, m) {
    const log = document.getElementById(logId);
    if (!log) return;
    const row = document.createElement('div');
    row.textContent = '[' + (m.t / 1000).toFixed(1) + 's] ' + m.state + ': ' + m.msg;
    if (/FAILED/.test(m.msg)) row.className = 'fail';
    else if (/complete/.test(m.msg)) row.className = 'done';
    const atBottom = log.scrollHeight - log.scrollTop - log.clientHeight < 20;
    log.appendChild(row);
    while (log.children.length > 100) log.removeChild(log.firstChild);
    if (atBottom) log.scrollTop = log.scrollHeight;
  }

  function clearTaskLog(logId) {
    const log = document.getElementById(logId);
    if (log) log.textContent = '';
  }

  // ---------------------------------------------------------------------------
  // Task 2: wall follow -> left opening -> back up -> turn left -> line
  // ---------------------------------------------------------------------------
  function task2Cmd(action) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "task2", action: action }));
    }
    showTrimToast(action === 'start' ? '▶ Task 2: start' : '■ Task 2: stop');
  }

  function renderTask2(s) {
    const color = s.state === 'DONE' ? 'var(--accent-green)'
      : s.state === 'FAILED' ? 'var(--accent-red)'
      : s.active ? 'var(--accent-cyan)' : 'var(--text-muted)';
    const pill = document.getElementById('t2State');
    pill.textContent = s.state.replace(/_/g, ' ');
    pill.style.color = color;
    if (s.step > 0) t2LastStep = s.step;
    document.querySelectorAll('#t2Steps li').forEach((li) => {
      const n = Number(li.dataset.step);
      const failedHere = s.state === 'FAILED' && n === t2LastStep;
      li.className = failedHere ? 'failed' : s.step === 6 || (s.active && n < s.step) ? 'done' : s.active && n === s.step ? 'now' : '';
    });

    const started = s.active || s.state !== 'IDLE';
    setT1('t2StateTxt', s.state + (s.step >= 1 && s.step <= 5 ? '  · step ' + s.step : '') + '  (' + (s.state_ms / 1000).toFixed(1) + ' s)');
    setT1('t2Front', (s.front_mm === null ? 'out of range' : s.front_mm + ' mm') + ' (box ≤ ' + s.block_mm + ')');
    setT1('t2Left', s.left_mm === null ? 'no wall' : 'wall ' + s.left_mm + ' mm');
    const gapText = {
      no_wall_yet: 'waiting for the left wall first',
      searching: 'searching (no wall ≥ ' + s.min_gap_mm + ' mm)',
      maybe: 'no wall ' + s.no_wall_mm + ' / ' + s.min_gap_mm + ' mm',
      open: 'open · ' + s.no_wall_mm + ' mm so far, waiting for the wall',
      passed: s.no_wall_mm + ' mm wide',
    };
    const searchingGap = s.state === 'FIND_GAP' || s.gap_state === 'passed';
    setT1('t2Gap', searchingGap ? gapText[s.gap_state] : started ? '–' : 'needs no wall ≥ ' + s.min_gap_mm + ' mm');
    setT1('t2Edges', s.gap_state === 'passed'
      ? s.gap_start_mm + ' → ' + s.gap_end_mm + ' mm · middle ' + s.gap_mid_mm + ' mm'
      : s.gap_state === 'open' || s.gap_state === 'maybe' ? 'near ' + s.gap_start_mm + ' mm' : '–');
    const corr = ' (correction ' + (s.trim_cm >= 0 ? '+' : '') + Number(s.trim_cm).toFixed(1) + ' cm)';
    setT1('t2Back', s.move_mm !== 0
      ? (s.move_mm > 0 ? 'back ' : 'forward ') + Math.abs(s.move_mm) + ' mm' + (s.state === 'BACK' ? ' · done ' + s.dist_mm : '') + corr
      : '–' + corr);
    const distWhat = { FIND_BLOCK: ' since start', FIND_GAP: ' since the box', BACK: ' moving to the middle', FIND_LINE: ' since the turn' };
    setT1('t2Dist', s.dist_mm + ' mm' + (distWhat[s.state] || ''));
    setT1('t2Line', '0x' + s.line_mask.toString(16).toUpperCase().padStart(2, '0'));
    const ev = document.getElementById('t2Event');
    ev.textContent = s.event;
    ev.style.borderLeftColor = color;
    if (s.active) setT1('ctrlMode', 'TASK 2');
  }
  let t2LastStep = 0;

  // ---------------------------------------------------------------------------
  // Task 3: colour stations (red, blue, green) and ball placing
  // ---------------------------------------------------------------------------
  const T3_STATIONS = ['RED', 'BLUE', 'GREEN'];
  const T3_EXPECT = [0, 2, 1];                        // colour id each station expects
  const COLOR_IDS = ['RED', 'GREEN', 'BLUE'];         // firmware colour ids
  const COLOR_CSS = ['#ef4444', '#22c55e', '#3b82f6'];
  const t3BoxSuffix = (v) => ' · ' + (T3_STATIONS[Math.round(Number(v))] || '?');

  function task3Cmd(action) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "task3", action: action }));
    }
    showTrimToast(action === 'start' ? '▶ Task 3: start' : '■ Task 3: stop');
  }

  function renderTask3(s) {
    const color = s.state === 'DONE' ? 'var(--accent-green)'
      : s.state === 'FAILED' ? 'var(--accent-red)'
      : s.active ? 'var(--accent-cyan)' : 'var(--text-muted)';
    const pill = document.getElementById('t3State');
    pill.textContent = s.state;
    pill.style.color = color;

    // Stations: expected colour, colour read, ball station
    const st = document.getElementById('t3Stations');
    st.innerHTML = '';
    for (let i = 0; i < 3; i++) {
      const read = s.colors[i];
      const div = document.createElement('div');
      div.className = 't3-station' + (i === s.box ? ' box' : '');
      const sw = document.createElement('span');
      sw.className = 't3-swatch';
      sw.style.background = read >= 0 ? COLOR_CSS[read] : 'transparent';
      const txt = document.createElement('span');
      txt.textContent = T3_STATIONS[i] + (i === s.box ? ' ★ ball' : '') + ' · ' +
        (read < 0 ? 'not read' : 'read ' + COLOR_IDS[read] + (read === T3_EXPECT[i] ? ' ✓' : ' ✗'));
      div.append(sw, txt);
      st.appendChild(div);
    }

    // Program
    const ol = document.getElementById('t3Steps');
    ol.innerHTML = '';
    (s.steps || []).forEach((label, i) => {
      const li = document.createElement('li');
      const b = document.createElement('b');
      b.textContent = i + 1;
      const t = document.createElement('span');
      t.textContent = label;
      li.append(b, t);
      if (s.state === 'DONE' || (s.active && i < s.pc)) li.className = 'done';
      else if (s.active && i === s.pc) li.className = 'now';
      else if (s.state === 'FAILED' && i === s.pc) li.className = 'failed';
      ol.appendChild(li);
    });
    const now = ol.querySelector('.now, .failed');
    if (now) now.scrollIntoView({ block: 'nearest' });

    const started = s.state !== 'IDLE';
    setT1('t3StateTxt', s.state + '  (' + (s.step_ms / 1000).toFixed(1) + ' s in step)');
    setT1('t3Step', started && s.steps.length ? (s.pc + 1) + ' / ' + s.steps.length + ' · ' + s.steps[s.pc] : '–');
    setT1('t3Ball', s.ball_color >= 0 ? COLOR_IDS[s.ball_color] : 'not read yet (uses Tasks-tab BOX)');
    setT1('t3Box', T3_STATIONS[s.box] + ' (Go&Place only where the colour read matches)');
    setT1('t3Junc', s.junction + ' · 0x' + s.line_mask.toString(16).toUpperCase().padStart(2, '0'));
    setT1('t3Dist', s.dist_mm + ' mm');
    const ev = document.getElementById('t3Event');
    ev.textContent = s.event;
    ev.style.borderLeftColor = color;
    if (s.active) setT1('ctrlMode', 'TASK 3');
  }

  // WebSocket connection. No simulated values: while the robot is not
  // connected the page is covered by the red DISCONNECTED overlay.
  const LINK_TIMEOUT_MS = 4000;    // No message this long = robot gone (IMU calibration blocks ~2.4 s)
  const CONNECT_TIMEOUT_MS = 4000; // A connect attempt that hangs this long is retried
  const pageLoadMs = Date.now();
  let ws = null, linkUp = false, everConnected = false;
  let lastRxMs = 0, linkLostMs = 0, reconnectTimer = null;

  function updateLinkUi() {
    const fileMode = location.protocol === 'file:';
    // Short grace on first load so a fast LAN connect does not flash the overlay
    const show = !linkUp && (everConnected || fileMode || Date.now() - pageLoadMs > 1500);
    document.getElementById('discOverlay').classList.toggle('show', show);
    if (show) {
      document.getElementById('discSub').innerText = fileMode
        ? "Open this page from the robot's IP address"
        : everConnected
          ? 'Link lost ' + Math.round((Date.now() - linkLostMs) / 1000) + ' s ago, reconnecting...'
          : 'Connecting to robot...';
    }
    const [text, color, bg] = linkUp ? ['CONNECTED', 'var(--accent-green)', 'rgba(52, 211, 153, 0.15)']
      : show ? ['DISCONNECTED', 'var(--accent-red)', 'rgba(248, 113, 113, 0.15)']
      : ['CONNECTING...', 'var(--accent-amber)', 'rgba(251, 191, 36, 0.15)'];
    const badge = document.getElementById('connStatus');
    badge.style.color = color;
    badge.style.background = bg;
    document.getElementById('connText').innerText = text;
  }

  // Tear down the current socket (closed, silent or stuck connecting) and retry
  function dropConnection() {
    if (ws) {
      ws.onopen = ws.onclose = ws.onmessage = ws.onerror = null;
      try { ws.close(); } catch (e) {}
      ws = null;
    }
    stopMoveHeartbeat();
    if (linkUp) {
      linkUp = false;
      linkLostMs = Date.now();
    }
    updateLinkUi();
    clearTimeout(reconnectTimer);
    reconnectTimer = setTimeout(connectWS, 1000);
  }

  // A robot that loses power never closes its socket, so the browser can take
  // minutes to fire onclose; telemetry (10 Hz) going silent is detected here.
  function linkWatchdog() {
    if (ws) {
      const silentMs = Date.now() - lastRxMs;
      if ((ws.readyState === WebSocket.OPEN && silentMs > LINK_TIMEOUT_MS) ||
          (ws.readyState === WebSocket.CONNECTING && silentMs > CONNECT_TIMEOUT_MS)) {
        dropConnection();
        return;
      }
    }
    updateLinkUi();
  }

  function connectWS() {
    if (location.protocol === 'file:') {
      updateLinkUi();
      return;
    }
    const uri = (location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws";
    ws = new WebSocket(uri);
    ws.binaryType = "arraybuffer";
    lastRxMs = Date.now();

    ws.onopen = () => {
      lastRxMs = Date.now();
      linkUp = true;
      everConnected = true;
      updateLinkUi();
      ws.send(JSON.stringify({ cmd: "get_settings" }));
    };

    ws.onclose = dropConnection;

    ws.onmessage = (evt) => {
      lastRxMs = Date.now();
      try {
        if (evt.data instanceof ArrayBuffer) {
          const dv = new DataView(evt.data);
          if (dv.getUint8(0) === 0xAA && dv.getUint8(1) === 0x01) {
            const angles = [];
            for (let i = 0; i < 8; i++) angles.push(dv.getInt16(2 + i * 2, true) / 10.0);
            const grabDeg   = dv.getInt16(18, true) / 10.0;
            const grabState = dv.getUint8(20);
            const irMask    = dv.getUint8(21);
            const lineErr   = dv.getInt16(22, true) / 10.0;
            const junction  = dv.getUint8(24);
            const tofRaw = [dv.getUint16(25, true), dv.getUint16(27, true), dv.getUint16(29, true)];
            const tofLpf = [dv.getUint16(31, true), dv.getUint16(33, true), dv.getUint16(35, true)];
            const ax = dv.getInt16(37, true);
            const ay = dv.getInt16(39, true);
            const az = dv.getInt16(41, true);
            const gx = dv.getInt16(43, true);
            const gy = dv.getInt16(45, true);
            const gz = dv.getInt16(47, true);
            const pitch = dv.getInt16(49, true);
            const roll  = dv.getInt16(51, true);
            const yaw   = dv.getInt16(53, true) / 10.0;
            const colorId = dv.getUint8(55);
            const color2Id = dv.byteLength >= 70 ? dv.getUint8(62) : 0;
            const ctrlMode = dv.byteLength >= 70 ? dv.getUint8(69) : 0;
            const wallSource = dv.byteLength >= 73 ? dv.getUint8(70) : 0;
            const wallErr = dv.byteLength >= 73 ? dv.getInt16(71, true) / 10.0 : 0.0;

            const irVals = [];
            for (let i = 0; i < 8; i++) irVals.push((irMask >> (7 - i)) & 1);

            renderTelemetry({
              angles: angles,
              grab: { deg: grabDeg, state: grabState },
              ir: { hex: '0x' + irMask.toString(16).toUpperCase().padStart(2, '0'), binary: irMask.toString(2).padStart(8, '0'), vals: irVals },
              line_err: lineErr,
              junction: junction,
              tof: [
                { mm: tofLpf[0], raw: tofRaw[0] },
                { mm: tofLpf[1], raw: tofRaw[1] },
                { mm: tofLpf[2], raw: tofRaw[2] }
              ],
              imu: { ax: ax, ay: ay, az: az, gx: gx, gy: gy, gz: gz, pitch: pitch, roll: roll, yaw: yaw },
              color: { id: colorId, s1: colorId, s2: color2Id },
              ctrlMode: ctrlMode,
              wall: { source: wallSource, err: wallErr }
            });
          }
        } else if (typeof evt.data === 'string') {
          const parsed = JSON.parse(evt.data);
          if (parsed.type === 'settings') {
            populateSettings(parsed);
          } else if (parsed.type === 'task1') {
            renderTask1(parsed);
          } else if (parsed.type === 'task1_log') {
            appendTaskLog('t1Log', parsed);
          } else if (parsed.type === 'task2') {
            renderTask2(parsed);
          } else if (parsed.type === 'task2_log') {
            appendTaskLog('t2Log', parsed);
          } else if (parsed.type === 'task3') {
            renderTask3(parsed);
          } else if (parsed.type === 'task3_log') {
            appendTaskLog('t3Log', parsed);
          } else if (parsed.type === 'trims') {
            for (let i = 0; i < 8; i++) currentTrims[i] = parsed.trims[i] || 0.0;
            updateAllTrimDisplays();
          }
        }
      } catch(e) {
        console.error("WS Parse err:", e);
      }
    };
  }

  window.onload = () => {
    connectWS();
    setInterval(linkWatchdog, 500);
    drawTask1Map({ state: 'IDLE', active: false, node: -1, target: -1, ball_node: -1, route: [] });
    updateAllTrimDisplays();
  };
</script>
</body>
</html>
)rawliteral";
