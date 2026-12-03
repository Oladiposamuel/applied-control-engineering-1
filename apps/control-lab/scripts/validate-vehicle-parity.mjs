import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
import '../dist/vehicle-model.js';

const fixture = JSON.parse(gunzipSync(readFileSync(new URL('./vehicle-parity.json.gz', import.meta.url))));
let count = 0;
for (const { config, rows } of fixture) {
  const actual = VehicleModel.simulate(config);
  assert.equal(actual.length, rows.length);
  for (const [i,row] of rows.entries()) {
    assert.deepEqual(Object.keys(actual[i]),Object.keys(row));
    for (const [key, expected] of Object.entries(row)) {
      const value = actual[i][key], label = config.id + '/' + i + '/' + key;
      if (typeof expected === 'number') assert.ok(Math.abs(value-expected) <= 1e-7 + 1e-9*Math.abs(expected), label);
      else assert.equal(value, expected, label);
    }
    count++;
  }
}
console.log(`Vehicle parity verified for ${count} samples across ${fixture.length} scenarios.`);
