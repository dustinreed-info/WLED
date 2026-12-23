'use strict';
const assert = require('node:assert/strict');
const { it } = require('node:test');
const fs = require('node:fs');
const path = require('node:path');
const os = require('node:os');
const { spawnSync } = require('node:child_process');

function extract(source, signature) {
  const start = source.indexOf(signature);
  assert.ok(start >= 0, `Missing production function ${signature}`);
  const brace = source.indexOf('{', start);
  let depth = 0;
  let quote = '', comment = '';
  for (let end = brace; end < source.length; end++) {
    const char = source[end], next = source[end + 1];
    if (comment === 'line') { if (char === '\n') comment = ''; continue; }
    if (comment === 'block') { if (char === '*' && next === '/') { comment = ''; end++; } continue; }
    if (quote) {
      if (char === '\\') end++;
      else if (char === quote) quote = '';
      continue;
    }
    if (char === '/' && next === '/') { comment = 'line'; end++; continue; }
    if (char === '/' && next === '*') { comment = 'block'; end++; continue; }
    if (char === '"' || char === "'") { quote = char; continue; }
    if (source[end] === '{') depth++;
    if (source[end] === '}' && --depth === 0) return source.slice(start, end + 1);
  }
  throw new Error(`Unclosed production function ${signature}`);
}

it('color accuracy, Q8.8 gamma/WB, SK6812 auto-white, dithering, and ABL rounding regressions', t => {
  const compiler = process.env.CXX || 'g++';
  const probe = spawnSync(compiler, ['--version'], { encoding: 'utf8' });
  if (probe.error?.code === 'ENOENT') return t.skip('Host C++ compiler is unavailable');
  assert.equal(probe.status, 0, probe.stderr);

  const root = path.resolve(__dirname, '..');
  const read = name => fs.readFileSync(path.join(root, 'wled00', name), 'utf8');
  const colors = read('colors.cpp');
  const busMgr = read('bus_manager.cpp');
  const constants = read('const.h');
  const pixelBusH = read('src/WLEDpixelBus/WLEDpixelBus.h');

  const defines = constants.split('\n').filter(line =>
    /^#define (?:RGBW_MODE_\w+|AW_GLOBAL_DISABLED|TYPE_SK6812_RGBW|TYPE_WS2805|TYPE_WS2812_WWA|TYPE_WS2812_RGB|TYPE_TM1814|TYPE_TM1815|TYPE_APA102|REALTIME_MODE_\w+|REALTIME_OVERRIDE_\w+)\s/.test(line)
  ).join('\n');

  let source = fs.readFileSync(path.join(__dirname, '../test/color/fixture.h'), 'utf8');
  source = source.replace('/* CONSTANTS */', defines);

  // Extract production GammaCurve, Kelvin WB, and WLEDGamma table generator from colors.cpp
  source += extract(colors, 'void colorKtoRGB(') + '\n';
  source += extract(colors, 'struct GammaCurve {') + ';\n';
  source += extract(colors, 'uint32_t colorBalanceFromKelvin(') + '\n';
  source += extract(colors, 'void getKelvinBalanceLinearQ16(') + '\n';
  source += extract(colors, 'uint16_t approximateKelvinFromRGB(') + '\n';
  source += 'uint8_t WLEDGamma::gammaT[256];\n';
  source += 'uint8_t WLEDGamma::gammaT_inv[256];\n';
  source += 'uint16_t WLEDGamma::gammaT16[256];\n';
  source += extract(colors, 'void WLEDGamma::calcGammaTable(') + '\n';

  // Extract production Bus & BusDigital color pipeline from bus_manager.cpp
  source += extract(busMgr, 'void Bus::calculateCCTQ8(') + '\n';
  source += extract(busMgr, 'CctPixel Bus::calculateCCT(') + '\n';
  source += extract(busMgr, 'uint32_t Bus::autoWhiteCalc(') + '\n';
  source += extract(busMgr, 'void Bus::autoWhiteCalcQ8(') + '\n';
  source += extract(busMgr, 'void BusDigital::estimateCurrent(') + '\n';
  source += extract(busMgr, 'void BusDigital::applyBriLimit(') + '\n';
  source += extract(busMgr, 'bool BusDigital::needsRealtimeDitherRefresh(') + '\n';
  source += extract(busMgr, 'void BusDigital::resetDitherClock(') + '\n';
  source += extract(busMgr, 'void BusDigital::advanceDitherClock(') + '\n';
  source += extract(busMgr, 'void BusDigital::show(') + '\n';
  source += extract(busMgr, 'void BusDigital::encodePixelQ8(') + '\n';
  source += extract(busMgr, 'void BusDigital::setPixelColor(') + '\n';
  source += extract(busMgr, 'void BusDigital::setPixelColorQ8(') + '\n';

  // Extract production ABL 8-bit scaling from WLEDpixelBus.h
  const scale8 = extract(pixelBusH, 'inline void scalePixel8Bit(');
  source += `
#include "strip_monitor.h"
struct TestColorEncoder {
  uint8_t _pixelFormat = 4, _bytesPerPixel = 4;
  uint32_t _invertMask = 0;
  uint8_t _idxR = 1, _idxG = 0, _idxB = 2, _idxW = 3, _idxCW = 4;
  ${scale8}
  ${extract(pixelBusH, 'bool    hasInvertedChannels(')}
  ${extract(pixelBusH, 'uint8_t getBytesPerPixel(')}
  ${extract(pixelBusH, 'bool sumWhiteChannels(const uint8_t*')}
};
struct TestOutput {
  TestColorEncoder _encoder;
  uint8_t* _pixelData = nullptr;
  uint16_t _numPixels = 0;
  ${extract(pixelBusH, 'bool sumWhiteChannels(uint16_t skip')}
};
`;

  source += fs.readFileSync(path.join(__dirname, '../test/color/cases.cpp'), 'utf8');

  const temp = fs.mkdtempSync(path.join(os.tmpdir(), 'wled-color-'));
  try {
    const cpp = path.join(temp, 'color.cpp');
    const binary = path.join(temp, 'test');
    fs.writeFileSync(cpp, source);
    const sanitize = process.env.WLED_REALTIME_SANITIZE === '1' ? ['-fsanitize=address,undefined', '-fno-omit-frame-pointer'] : [];
    const build = spawnSync(compiler, ['-std=c++17', '-O0', '-Wall', '-Wextra', ...sanitize, '-I', path.join(root, 'wled00'), cpp, '-o', binary], { encoding: 'utf8' });
    assert.equal(build.status, 0, `${build.stdout}\n${build.stderr}`);
    const run = spawnSync(binary, [], { encoding: 'utf8' });
    t.diagnostic(run.stdout.trim().split('\n').at(-1));
    assert.equal(run.status, 0, `${run.stdout}\n${run.stderr}`);
  } finally {
    fs.rmSync(temp, { recursive: true, force: true });
  }
});
