import gzip
import re
import os

base_dir = os.path.dirname(os.path.abspath(__file__))
if os.path.exists(os.path.join(base_dir, 'src', 'web_ui.h')):
    ui_path = os.path.join(base_dir, 'src', 'web_ui.h')
    out_path = os.path.join(base_dir, 'src', 'web_ui_gz.h')
else:
    ui_path = os.path.join(base_dir, 'ESP32', 'src', 'web_ui.h')
    out_path = os.path.join(base_dir, 'ESP32', 'src', 'web_ui_gz.h')

with open(ui_path, 'r', encoding='utf-8') as f:
    content = f.read()

prefix = 'R"rawliteral('
suffix = ')rawliteral";'

start = content.find(prefix)
if start == -1:
    print('Failed to find prefix')
    exit(1)
start += len(prefix)

end = content.find(suffix, start)
if end == -1:
    print('Failed to find suffix')
    exit(1)

html_str = content[start:end]
html_bytes = html_str.encode('utf-8')
gz_bytes = gzip.compress(html_bytes, 9)

print(f'Original: {len(html_bytes)} bytes, Gzipped: {len(gz_bytes)} bytes')

lines = [
    '// Auto-generated gzipped web interface',
    '#pragma once',
    '#include <Arduino.h>',
    '',
    f'// Gzipped size: {len(gz_bytes)} bytes (original {len(html_bytes)} bytes)',
    f'const uint32_t INDEX_HTML_GZ_LEN = {len(gz_bytes)};',
    'const uint8_t INDEX_HTML_GZ[] PROGMEM = {'
]

for i in range(0, len(gz_bytes), 16):
    chunk = gz_bytes[i:i+16]
    hex_str = ', '.join(f'0x{b:02x}' for b in chunk)
    if i + 16 < len(gz_bytes):
        lines.append(f'  {hex_str},')
    else:
        lines.append(f'  {hex_str}')

lines.append('};')
lines.append('')

with open(out_path, 'w', encoding='utf-8') as f:
    f.write('\n'.join(lines))

print('web_ui_gz.h generated successfully.')
