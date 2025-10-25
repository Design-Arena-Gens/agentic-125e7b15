// Rotating Hexagon Physics Simulation — p5.js
// Implements elastic sphere-sphere and sphere-wall collisions in a rotating container

let spheres = [];
let hexagon = {
  center: null,
  radius: 200, // circumradius (distance from center to vertex)
  angle: 0,
  rotationSpeed: 1.0 // radians per second, CCW
};

let ui = {};
let isPaused = true;
let fpsEMA = 0;
let lastMillis = 0;

let params = {
  numSpheres: 60,
  sphereRadius: 6,
  variableMass: false,
  restitutionWall: 0.9,
  restitutionSphere: 0.95,
  gravity: 1.0,
  friction: 0.04, // tangential friction on wall collisions [0..1]
  airResistance: 0.01, // continuous velocity damping [0..1]
  rotationSpeed: 1.0, // rad/s
  initVelMultiplier: 1.5,
  enableTrails: false,
  borderThickness: 3,
  bgColor: '#0b0c0e'
};

function setup() {
  const container = document.getElementById('canvas-container');
  const rect = container.getBoundingClientRect();
  const cnv = createCanvas(Math.max(300, rect.width), Math.max(300, rect.height));
  cnv.parent('canvas-container');

  pixelDensity(1);
  colorMode(RGB, 255);

  hexagon.center = createVector(width / 2, height / 2);
  hexagon.radius = 0.42 * Math.min(width, height);
  hexagon.angle = 0;
  hexagon.rotationSpeed = params.rotationSpeed;

  initUI();
  resetSimulation();

  lastMillis = millis();
}

function windowResized() {
  const container = document.getElementById('canvas-container');
  const rect = container.getBoundingClientRect();
  resizeCanvas(Math.max(300, rect.width), Math.max(300, rect.height));
  hexagon.center.set(width / 2, height / 2);
  hexagon.radius = 0.42 * Math.min(width, height);

  // Re-clamp spheres inside the new hexagon
  for (const s of spheres) {
    clampInsideHexagon(s);
  }
}

function draw() {
  const now = millis();
  const dt = constrain((now - lastMillis) / 1000, 0.001, 0.033); // clamp to [1ms..33ms]
  lastMillis = now;

  // Update FPS EMA for a stable readout
  const instantFps = 1 / dt;
  fpsEMA = fpsEMA === 0 ? instantFps : lerp(fpsEMA, instantFps, 0.1);
  updateStats();

  if (!params.enableTrails) {
    clear();
    background(color(params.bgColor));
  } else {
    // Trail effect by drawing translucent overlay
    noStroke();
    const c = color(params.bgColor);
    fill(red(c), green(c), blue(c), 24);
    rect(0, 0, width, height);
  }

  // Draw and update hexagon
  push();
  stroke(220);
  strokeWeight(params.borderThickness);
  noFill();
  const verts = getHexagonVertices(hexagon.center, hexagon.radius, hexagon.angle);
  beginShape();
  for (const v of verts) vertex(v.x, v.y);
  endShape(CLOSE);
  pop();

  if (!isPaused) {
    // Advance rotation
    hexagon.angle += hexagon.rotationSpeed * dt;

    // Physics integration
    stepPhysics(dt, verts);
  }

  // Draw spheres
  noStroke();
  fill(230);
  for (const s of spheres) {
    circle(s.pos.x, s.pos.y, 2 * s.radius);
  }
}

function stepPhysics(dt, hexVerts) {
  const gravityVec = createVector(0, params.gravity);
  const airDamp = constrain(params.airResistance, 0, 1);

  // Integrate forces
  for (const s of spheres) {
    // air resistance: exponential like damping
    s.vel.mult(max(0, 1 - airDamp * dt));

    // gravity
    s.vel.add(p5.Vector.mult(gravityVec, dt));

    // integrate position
    s.pos.add(p5.Vector.mult(s.vel, dt));
  }

  // Wall collisions (moving walls due to rotation)
  resolveWallCollisions(hexVerts, dt);

  // Sphere-sphere collisions
  resolveSphereCollisions();
}

function resolveWallCollisions(hexVerts, dt) {
  const nSides = 6;
  for (const s of spheres) {
    let worstPenetration = -Infinity;
    let hitInfo = null;

    for (let i = 0; i < nSides; i++) {
      const a = hexVerts[i];
      const b = hexVerts[(i + 1) % nSides];
      const edge = p5.Vector.sub(b, a);
      const edgeLen = edge.mag();
      if (edgeLen === 0) continue;
      const edgeDir = p5.Vector.mult(edge, 1 / edgeLen);
      // outward normal (for CCW vertices, outward is right-hand side)
      const nOut = createVector(edgeDir.y, -edgeDir.x);

      const ap = p5.Vector.sub(s.pos, a);
      const signedDist = p5.Vector.dot(nOut, ap); // >0 means outside along outward normal
      const penetration = signedDist + s.radius; // >0 means overlap beyond boundary

      if (penetration > 0) {
        // compute closest point on segment for contact
        let t = p5.Vector.dot(ap, edgeDir);
        t = constrain(t, 0, edgeLen);
        const contactPoint = p5.Vector.add(a, p5.Vector.mult(edgeDir, t));
        const r = p5.Vector.sub(contactPoint, hexagon.center);
        const wallVel = createVector(-hexagon.rotationSpeed * r.y, hexagon.rotationSpeed * r.x);

        const vRel = p5.Vector.sub(s.vel, wallVel);
        const vRelN = p5.Vector.dot(vRel, nOut);

        if (penetration > worstPenetration) {
          worstPenetration = penetration;
          hitInfo = { nOut, penetration, contactPoint, wallVel, vRelN };
        }
      }
    }

    if (hitInfo) {
      const { nOut, penetration, contactPoint, wallVel, vRelN } = hitInfo;
      // position correction: push inside
      s.pos.add(p5.Vector.mult(nOut, -penetration - 0.01));

      // Only apply bounce if moving towards outside (along outward normal)
      if (vRelN > 0) {
        const e = constrain(params.restitutionWall, 0, 1);
        const vRel = p5.Vector.sub(s.vel, wallVel);

        // Split rel velocity
        const vRelNormal = p5.Vector.mult(nOut, vRelN);
        const vRelTangent = p5.Vector.sub(vRel, vRelNormal);

        // Reflect normal with restitution
        const vRelNormalAfter = p5.Vector.mult(vRelNormal, -e);
        // Apply friction to tangential component on impact
        const tangentialKeep = max(0, 1 - params.friction);
        const vRelTangentAfter = p5.Vector.mult(vRelTangent, tangentialKeep);

        const vAfter = p5.Vector.add(vRelNormalAfter, vRelTangentAfter).add(wallVel);
        s.vel.set(vAfter);
      }

      // clamp inside after correction
      clampInsideHexagon(s);
    }
  }
}

function resolveSphereCollisions() {
  const e = constrain(params.restitutionSphere, 0, 1);
  for (let i = 0; i < spheres.length; i++) {
    const a = spheres[i];
    for (let j = i + 1; j < spheres.length; j++) {
      const b = spheres[j];
      const delta = p5.Vector.sub(b.pos, a.pos);
      const distSq = delta.x * delta.x + delta.y * delta.y;
      const minDist = a.radius + b.radius;
      if (distSq === 0) continue;
      if (distSq < minDist * minDist) {
        const dist = Math.sqrt(distSq);
        const n = p5.Vector.mult(delta, 1 / dist); // from a to b

        // relative velocity along normal
        const vRel = p5.Vector.sub(b.vel, a.vel);
        const vRelN = p5.Vector.dot(vRel, n);

        if (vRelN < 0) {
          const invMassA = 1 / a.mass;
          const invMassB = 1 / b.mass;
          const j = -(1 + e) * vRelN / (invMassA + invMassB);

          const impulse = p5.Vector.mult(n, j);
          a.vel.sub(p5.Vector.mult(impulse, invMassA));
          b.vel.add(p5.Vector.mult(impulse, invMassB));
        }

        // Positional correction to resolve overlap
        const overlap = minDist - dist;
        if (overlap > 0) {
          const invMassA = 1 / a.mass;
          const invMassB = 1 / b.mass;
          const totalInv = invMassA + invMassB;
          const correction = p5.Vector.mult(n, overlap / (totalInv + 1e-6));
          a.pos.sub(p5.Vector.mult(correction, invMassA));
          b.pos.add(p5.Vector.mult(correction, invMassB));
        }
      }
    }
  }
}

function getHexagonVertices(center, radius, angle) {
  const verts = [];
  for (let i = 0; i < 6; i++) {
    const a = angle + (TWO_PI / 6) * i;
    verts.push(createVector(center.x + radius * Math.cos(a), center.y + radius * Math.sin(a)));
  }
  return verts;
}

function clampInsideHexagon(s) {
  const verts = getHexagonVertices(hexagon.center, hexagon.radius, hexagon.angle);
  let maxPen = -Infinity, bestN = null;
  for (let i = 0; i < 6; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % 6];
    const edge = p5.Vector.sub(b, a);
    const len = edge.mag();
    if (len === 0) continue;
    const dir = p5.Vector.mult(edge, 1 / len);
    const nOut = createVector(dir.y, -dir.x);
    const ap = p5.Vector.sub(s.pos, a);
    const pen = p5.Vector.dot(nOut, ap) + s.radius;
    if (pen > maxPen) { maxPen = pen; bestN = nOut; }
  }
  if (maxPen > 0 && bestN) s.pos.add(p5.Vector.mult(bestN, -maxPen));
}

function resetSimulation() {
  spheres = [];
  hexagon.angle = 0;

  const apothem = hexagon.radius * Math.cos(PI / 6);
  const spawnRadius = apothem * 0.95;

  for (let i = 0; i < params.numSpheres; i++) {
    const r = params.sphereRadius;

    // random point within circle, then accept if inside hexagon
    let pos;
    for (let tries = 0; tries < 200; tries++) {
      const rr = spawnRadius - r - 2;
      const ang = random(TWO_PI);
      const rad = Math.sqrt(random()) * rr; // uniform in circle
      pos = createVector(hexagon.center.x + rad * Math.cos(ang), hexagon.center.y + rad * Math.sin(ang));
      if (pointInsideHexagon(pos, hexagon.center, hexagon.radius, hexagon.angle, r + 1)) {
        break;
      }
    }

    const dir = p5.Vector.fromAngle(random(TWO_PI));
    const speed = params.initVelMultiplier * (0.5 + random());
    const vel = p5.Vector.mult(dir, speed);

    const massVariation = params.variableMass ? random(0.5, 2.0) : 1.0;
    const mass = Math.max(0.1, (r * r) * massVariation);

    spheres.push({ pos, vel, radius: r, mass });
  }
}

function pointInsideHexagon(p, center, radius, angle, padding) {
  const verts = getHexagonVertices(center, radius, angle);
  for (let i = 0; i < 6; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % 6];
    const edge = p5.Vector.sub(b, a);
    const len = edge.mag();
    if (len === 0) continue;
    const dir = p5.Vector.mult(edge, 1 / len);
    const nOut = createVector(dir.y, -dir.x);
    const ap = p5.Vector.sub(p, a);
    const d = p5.Vector.dot(nOut, ap);
    if (d + padding > 0) return false; // outside
  }
  return true;
}

function updateStats() {
  const fpsElem = document.getElementById('fps');
  if (fpsElem) fpsElem.textContent = `FPS: ${nf(fpsEMA, 2, 0)}`;
  const countElem = document.getElementById('count');
  if (countElem) countElem.textContent = `Spheres: ${spheres.length}`;
}

function initUI() {
  ui.numSpheres = sel('#numSpheres');
  ui.sphereSize = sel('#sphereSize');
  ui.variableMass = sel('#variableMass');
  ui.wallRestitution = sel('#wallRestitution');
  ui.sphereRestitution = sel('#sphereRestitution');
  ui.gravity = sel('#gravity');
  ui.friction = sel('#friction');
  ui.airResistance = sel('#airResistance');
  ui.rotationSpeed = sel('#rotationSpeed');
  ui.initVel = sel('#initVel');
  ui.enableTrails = sel('#enableTrails');
  ui.borderThickness = sel('#borderThickness');
  ui.bgColor = sel('#bgColor');
  ui.startPause = sel('#startPause');
  ui.reset = sel('#reset');

  const bindSlider = (elem, paramKey, fmt = (v)=>v) => {
    const output = document.getElementById(elem.elt.id + 'Val');
    const update = () => { params[paramKey] = parseFloat(elem.value()); if (output) output.textContent = String(fmt(params[paramKey])); if (paramKey === 'numSpheres') adjustSphereCount(); if (paramKey === 'sphereRadius') updateSphereSizes(); if (paramKey === 'rotationSpeed') hexagon.rotationSpeed = params.rotationSpeed; };
    elem.input(update);
    update();
  };

  bindSlider(ui.numSpheres, 'numSpheres', (v)=>nf(v,1,0));
  bindSlider(ui.sphereSize, 'sphereRadius', (v)=>nf(v,1,0));
  ui.variableMass.changed(() => { params.variableMass = ui.variableMass.elt.checked; });
  bindSlider(ui.wallRestitution, 'restitutionWall', (v)=>nf(v,1,2));
  bindSlider(ui.sphereRestitution, 'restitutionSphere', (v)=>nf(v,1,2));
  bindSlider(ui.gravity, 'gravity', (v)=>nf(v,1,1));
  bindSlider(ui.friction, 'friction', (v)=>nf(v,1,2));
  bindSlider(ui.airResistance, 'airResistance', (v)=>nf(v,1,2));
  bindSlider(ui.rotationSpeed, 'rotationSpeed', (v)=>nf(v,1,2));
  bindSlider(ui.initVel, 'initVelMultiplier', (v)=>nf(v,1,1));
  ui.enableTrails.changed(() => { params.enableTrails = ui.enableTrails.elt.checked; });
  bindSlider(ui.borderThickness, 'borderThickness', (v)=>nf(v,1,0));
  ui.bgColor.input(() => { params.bgColor = ui.bgColor.elt.value; });

  ui.startPause.mousePressed(() => {
    isPaused = !isPaused;
    ui.startPause.elt.textContent = isPaused ? 'Resume' : 'Pause';
    ui.startPause.elt.setAttribute('aria-pressed', String(!isPaused));
  });

  ui.reset.mousePressed(() => {
    resetSimulation();
  });
}

function adjustSphereCount() {
  const target = Math.floor(params.numSpheres);
  const current = spheres.length;
  if (target > current) {
    for (let i = 0; i < target - current; i++) {
      const r = params.sphereRadius;
      const dir = p5.Vector.fromAngle(random(TWO_PI));
      const speed = params.initVelMultiplier * (0.5 + random());
      const vel = p5.Vector.mult(dir, speed);
      const pos = hexagon.center.copy();
      pos.add(p5.Vector.mult(dir, random(10, hexagon.radius * 0.5)));
      const massVariation = params.variableMass ? random(0.5, 2.0) : 1.0;
      const mass = Math.max(0.1, (r * r) * massVariation);
      spheres.push({ pos, vel, radius: r, mass });
    }
  } else if (target < current) {
    spheres.splice(target, current - target);
  }
}

function updateSphereSizes() {
  const r = params.sphereRadius;
  for (const s of spheres) {
    const massVariation = params.variableMass ? (s.mass / max(0.1, s.radius * s.radius)) : 1.0;
    s.radius = r;
    s.mass = Math.max(0.1, (r * r) * massVariation);
    clampInsideHexagon(s);
  }
}
