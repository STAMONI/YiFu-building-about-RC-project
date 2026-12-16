const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const source = fs.readFileSync(path.join(__dirname, "../scripts/web_map_aligner.py"), "utf8");
const geometry = source.match(/<script id="geometry">([\s\S]*?)<\/script>/)[1];
const {rotateAboutCenter, transformPoint, screenDeltaToWorld} = vm.runInNewContext(
  geometry + "\n({rotateAboutCenter, transformPoint, screenDeltaToWorld})"
);

function near(actual, expected) {
  assert.equal(actual.length, expected.length);
  actual.forEach((value, index) => {
    assert.ok(Math.abs(value - expected[index]) < 1e-10, value + " ≠ " + expected[index]);
  });
}

test("positive yaw is counterclockwise and uses the lower-left map corner", () => {
  const pose = rotateAboutCenter([-0.1, -0.1, 0], 7.2, 4.4, Math.PI / 2);
  near(pose, [5.7, -1.5, Math.PI / 2]);
  near(transformPoint(pose, 1, 0), [5.7, -0.5]);
});

test("center is invariant for initially rotated maps and the conversion is reversible", () => {
  const original = [1.2, -4.5, -0.73];
  const width = 360 * 0.02;
  const height = 110 * 0.03;
  const center = transformPoint(original, width / 2, height / 2);
  for (const yaw of [-Math.PI, -0.6, 0, 0.33, Math.PI]) {
    const rotated = rotateAboutCenter(original, width, height, yaw);
    near(transformPoint(rotated, width / 2, height / 2), center);
    near(rotateAboutCenter(rotated, width, height, original[2]), original);
  }
});

test("mouse deltas convert to world meters, with Y increasing upwards", () => {
  near(screenDeltaToWorld(20, -30, 100), [0.2, 0.3]);
  near(screenDeltaToWorld(-20, 30, 50), [-0.4, -0.6]);
});
