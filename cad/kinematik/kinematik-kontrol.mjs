import { readFileSync } from 'node:fs';
import { strict as assert } from 'node:assert';

const xml = readFileSync(new URL('./robot_kolu.urdf', import.meta.url), 'utf8');
const characteristicLength = 0.40;
const identity = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const add = (a, b) => a.map((x, i) => x + b[i]);
const sub = (a, b) => a.map((x, i) => x - b[i]);
const scale = (a, k) => a.map(x => x * k);
const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
const cross = ([a,b,c], [x,y,z]) => [b*z-c*y, c*x-a*z, a*y-b*x];
const transpose = m => m[0].map((_, i) => m.map(row => row[i]));
const multiply = (a, b) => {
  const columns = transpose(b);
  return a.map(row => columns.map(col => dot(row, col)));
};
const transform = (m, v) => m.map(row => dot(row, v));
const radians = x => x * Math.PI / 180;
const degrees = x => x * 180 / Math.PI;

function attribute(element, name) {
  const match = element.match(new RegExp('\\b' + name + '="([^"]+)"'));
  assert.ok(match, 'Missing attribute ' + name);
  return match[1];
}

function tag(body, name) {
  const match = body.match(new RegExp('<' + name + '\\b[^>]*>'));
  assert.ok(match, 'Missing element ' + name);
  return match[0];
}

const elements = [...xml.matchAll(/<joint\s+([^>]+)>([\s\S]*?)<\/joint>/g)];
const chain = elements.filter(([_, heading]) => attribute(heading, 'type') !== 'prismatic')
  .map(([_, heading, body]) => {
    const joint = {
      name: attribute(heading, 'name'),
      parent: attribute(tag(body, 'parent'), 'link'),
      child: attribute(tag(body, 'child'), 'link'),
      offset: attribute(tag(body, 'origin'), 'xyz').split(' ').map(Number),
      type: attribute(heading, 'type'),
    };
    assert.equal(attribute(tag(body, 'origin'), 'rpy'), '0 0 0');
    if (joint.type === 'revolute') {
      joint.axis = attribute(tag(body, 'axis'), 'xyz').split(' ').map(Number);
      joint.bounds = ['lower', 'upper'].map(key => Number(attribute(tag(body, 'limit'), key)));
      assert.ok(Math.abs(Math.hypot(...joint.axis) - 1) < 1e-9);
    }
    return joint;
  });
assert.equal(chain.length, 7);
for (let i = 1; i < chain.length; i++) assert.equal(chain[i].parent, chain[i - 1].child);
assert.equal(chain.at(-1).child, 'tool0');

function rotation(axis, angle) {
  const [x,y,z] = axis, c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  return [[c+x*x*t, x*y*t-z*s, x*z*t+y*s],
          [y*x*t+z*s, c+y*y*t, y*z*t-x*s],
          [z*x*t-y*s, z*y*t+x*s, c+z*z*t]];
}

function evaluate(q) {
  let position = [0, 0, 0], orientation = identity, index = 0;
  const pivots = [];
  for (const joint of chain) {
    position = add(position, transform(orientation, joint.offset));
    if (joint.type === 'revolute') {
      pivots.push({position, axis: transform(orientation, joint.axis)});
      orientation = multiply(orientation, rotation(joint.axis, q[index++]));
    }
  }
  const jacobian = transpose(pivots.map(pivot =>
    [...scale(cross(pivot.axis, sub(position, pivot.position)), 1 / characteristicLength), ...pivot.axis]));
  return {position, orientation, jacobian};
}

function singularValues(jacobian) {
  const gram = multiply(jacobian, transpose(jacobian));
  for (let step = 0; step < 250; step++) {
    let p = 0, q = 1, largest = 0;
    for (let i = 0; i < 6; i++) {
      for (let j = i + 1; j < 6; j++) {
        if (Math.abs(gram[i][j]) > largest) {
          largest = Math.abs(gram[i][j]); p = i; q = j;
        }
      }
    }
    if (largest < 1e-14) break;
    const a = gram[p][p], b = gram[p][q], d = gram[q][q];
    const angle = 0.5 * Math.atan2(2 * b, d - a);
    const c = Math.cos(angle), s = Math.sin(angle);
    for (let k = 0; k < 6; k++) {
      if (k === p || k === q) continue;
      const x = gram[k][p], y = gram[k][q];
      gram[k][p] = gram[p][k] = c * x - s * y;
      gram[k][q] = gram[q][k] = s * x + c * y;
    }
    gram[p][p] = c*c*a - 2*s*c*b + s*s*d;
    gram[q][q] = s*s*a + 2*s*c*b + c*c*d;
    gram[p][q] = gram[q][p] = 0;
  }
  return gram.map((row, i) => Math.sqrt(Math.max(0, row[i]))).sort((a, b) => b - a);
}

function determinant(input) {
  const matrix = input.map(row => [...row]);
  let product = 1;
  for (let i = 0; i < matrix.length; i++) {
    let pivot = i;
    for (let j = i + 1; j < matrix.length; j++)
      if (Math.abs(matrix[j][i]) > Math.abs(matrix[pivot][i])) pivot = j;
    if (Math.abs(matrix[pivot][i]) < 1e-15) return 0;
    if (pivot !== i) {
      [matrix[i], matrix[pivot]] = [matrix[pivot], matrix[i]];
      product *= -1;
    }
    product *= matrix[i][i];
    for (let j = i + 1; j < matrix.length; j++) {
      const factor = matrix[j][i] / matrix[i][i];
      for (let k = i + 1; k < matrix.length; k++) matrix[j][k] -= factor * matrix[i][k];
    }
  }
  return product;
}

function verifyJacobian(q) {
  const h = 1e-6;
  const {orientation, jacobian} = evaluate(q);
  const referenceColumns = transpose(orientation);
  const analyticColumns = transpose(jacobian);
  for (let i = 0; i < q.length; i++) {
    const plus = [...q], minus = [...q];
    plus[i] += h; minus[i] -= h;
    const a = evaluate(plus), b = evaluate(minus);
    const plusColumns = transpose(a.orientation), minusColumns = transpose(b.orientation);
    const angular = referenceColumns.reduce((sum, col, k) =>
      add(sum, cross(col, scale(sub(plusColumns[k], minusColumns[k]), 1 / (2*h)))), [0,0,0]);
    const numeric = [...scale(sub(a.position, b.position), 1 / (2*h*characteristicLength)), ...scale(angular, 0.5)];
    assert.ok(Math.hypot(...sub(numeric, analyticColumns[i])) < 1e-7, 'Jacobian column ' + i);
  }
}

function printPose(label, q) {
  const {position, jacobian} = evaluate(q);
  const sigma = singularValues(jacobian);
  const min = sigma.at(-1);
  const condition = min > 1e-7 ? (sigma[0]/min).toFixed(2) : 'infinite';
  console.log(label + ': q=[' + q.map(v => degrees(v).toFixed(3)).join(', ') + '] deg');
  console.log('  TCP=[' + position.map(v => (1000*v).toFixed(1)).join(', ') + '] mm, sigma_min=' +
    min.toExponential(3) + ', condition=' + condition);
  return min;
}

function findExample() {
  const zero = [0, 0, 0, 0, 0, 0];
  if (Math.abs(determinant(evaluate(zero).jacobian)) < 1e-12) return zero;
  for (const jointIndex of [2, 4, 1, 3]) {
    const [lower, upper] = chain[jointIndex].bounds;
    const at = value => zero.map((x, i) => i === jointIndex ? value : x);
    const det = value => determinant(evaluate(at(value)).jacobian);
    let last = lower;
    for (let step = 1; step <= 120; step++) {
      const next = lower + (upper - lower)*step/120;
      if (det(last) * det(next) <= 0) {
        let l = last, r = next;
        for (let k = 0; k < 50; k++) {
          const mid = (l+r) / 2;
          if (det(l) * det(mid) <= 0) r = mid;
          else l = mid;
        }
        return at((l+r) / 2);
      }
      last = next;
    }
  }
  return null;
}

const zero = [0, 0, 0, 0, 0, 0];
assert.ok(Math.hypot(...sub(evaluate(zero).position, [0.382, -0.098, 0.367])) < 1e-10);
verifyJacobian(zero);
verifyJacobian([31, -22, 40, 19, -24, 38].map(radians));
assert.equal(elements.length, 9);
const jaw = name => elements.find(([_, heading]) => attribute(heading, 'name') === name)[2];
assert.deepEqual(['left_jaw','right_jaw'].map(name => attribute(tag(jaw(name), 'axis'), 'xyz')), ['1 0 0', '-1 0 0']);
for (const name of ['left_jaw','right_jaw']) assert.equal(Number(attribute(tag(jaw(name), 'limit'), 'upper')), 0.02);
assert.equal(attribute(tag(jaw('right_jaw'), 'mimic'), 'joint'), 'left_jaw');
console.log('CAD zero pose and analytic Jacobian verified; 6 revolute joints and synchronized jaws.');
const CLI = process.argv.slice(2);
if (CLI.length) {
  const q = CLI.map(Number).map(radians);
  assert.ok(q.length === 6 && q.every(Number.isFinite), 'Provide six finite angles in degrees.');
  q.forEach((value, i) => {
    const [low, high] = chain[i].bounds;
    assert.ok(value >= low - 1e-8 && value <= high + 1e-8, 'Outside draft bounds: ' + chain[i].name);
  });
  printPose('Requested pose', q);
} else {
  printPose('CAD zero pose', zero);
  printPose('Sample nonsingular pose', [31, -22, 40, 19, -24, 38].map(radians));
  const example = findExample();
  if (example) assert.ok(printPose('Singular pose in the draft range', example) < 1e-6);
  else console.log('No sign-changing singularity found in the tested one-joint sweeps.');
}
