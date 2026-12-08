import * as THREE from 'three';

/**
 * Deterministic 4x4 ArUco payload matrix for ID #12 (DICT_4X4_50 style)
 * 1 = white cell, 0 = black cell
 */
export const ARUCO_12_MATRIX: number[][] = [
  [1, 0, 1, 1],
  [0, 1, 0, 0],
  [1, 1, 0, 1],
  [0, 0, 1, 0],
];

export function createArucoTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#FFFFFF';
  ctx.fillRect(0, 0, size, size);

  const margin = 20;
  const boardSize = size - margin * 2;
  const cell = boardSize / 6;

  ctx.fillStyle = '#0F172A';
  ctx.fillRect(margin, margin, boardSize, boardSize);

  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      ctx.fillStyle = ARUCO_12_MATRIX[r][c] === 1 ? '#FFFFFF' : '#0F172A';
      ctx.fillRect(
        margin + (c + 1) * cell,
        margin + (r + 1) * cell,
        cell + 0.5,
        cell + 0.5
      );
    }
  }

  ctx.fillStyle = '#475569';
  ctx.font = 'bold 13px monospace';
  ctx.textAlign = 'center';
  ctx.fillText('ID:12  4x4', size / 2, size - 5);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.magFilter = THREE.NearestFilter;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

/**
 * Deterministic 6x6 inner payloads resembling AprilTag 36h11 IDs #0..#3
 */
const APRILTAG_36H11_PATTERNS: number[][][] = [
  [
    [1, 0, 1, 1, 0, 1],
    [0, 1, 0, 0, 1, 0],
    [1, 1, 0, 1, 1, 0],
    [0, 0, 1, 0, 1, 1],
    [1, 0, 1, 0, 0, 1],
    [0, 1, 1, 1, 0, 0],
  ],
  [
    [0, 1, 1, 0, 1, 0],
    [1, 0, 0, 1, 1, 1],
    [0, 1, 1, 0, 0, 1],
    [1, 1, 0, 1, 0, 0],
    [0, 0, 1, 1, 1, 0],
    [1, 0, 0, 0, 1, 1],
  ],
  [
    [1, 1, 0, 1, 0, 0],
    [0, 0, 1, 1, 1, 0],
    [1, 0, 1, 0, 0, 1],
    [0, 1, 0, 1, 1, 1],
    [1, 1, 0, 0, 1, 0],
    [0, 1, 1, 0, 0, 1],
  ],
  [
    [0, 0, 1, 1, 0, 1],
    [1, 1, 0, 0, 1, 0],
    [0, 1, 1, 1, 0, 1],
    [1, 0, 0, 1, 1, 0],
    [0, 1, 0, 1, 0, 1],
    [1, 0, 1, 0, 1, 0],
  ],
];

export function createAprilTagTexture(tagId: number, maxAnisotropy: number): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  // White quiet zone
  ctx.fillStyle = '#FFFFFF';
  ctx.fillRect(0, 0, size, size);

  const margin = 18;
  const boardSize = size - margin * 2;
  const cell = boardSize / 8; // 1-cell black border + 6x6 data + 1-cell black border

  // Thick black AprilTag frame
  ctx.fillStyle = '#0F172A';
  ctx.fillRect(margin, margin, boardSize, boardSize);

  const pat = APRILTAG_36H11_PATTERNS[tagId % APRILTAG_36H11_PATTERNS.length];
  for (let r = 0; r < 6; r++) {
    for (let c = 0; c < 6; c++) {
      ctx.fillStyle = pat[r][c] === 1 ? '#FFFFFF' : '#0F172A';
      ctx.fillRect(
        margin + (c + 1) * cell,
        margin + (r + 1) * cell,
        cell + 0.5,
        cell + 0.5
      );
    }
  }

  ctx.fillStyle = '#0369A1';
  ctx.font = 'bold 13px monospace';
  ctx.textAlign = 'center';
  ctx.fillText(`AT36h11 #${tagId}`, size / 2, size - 4);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.magFilter = THREE.NearestFilter;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export const POOL_PANEL_COUNT = 28;

export function createPoolOuterWallTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const w = 2048;
  const h = 256;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;

  // Rich sky-blue PVC base calibrated so it matches the reference photo under ACESFilmic lighting
  const bgGrad = ctx.createLinearGradient(0, 0, 0, h);
  bgGrad.addColorStop(0, '#62A3E4');
  bgGrad.addColorStop(0.55, '#5394D8');
  bgGrad.addColorStop(1, '#4786CA');
  ctx.fillStyle = bgGrad;
  ctx.fillRect(0, 0, w, h);

  // Subtle matte PVC surface micro-grain
  ctx.fillStyle = 'rgba(255, 255, 255, 0.03)';
  for (let i = 0; i < 600; i++) {
    const gx = (i * 97) % w;
    const gy = (i * 53) % h;
    ctx.fillRect(gx, gy, 3, 2);
  }

  // 28 crisp vertical folding panel seams around the circumference
  const panelW = w / POOL_PANEL_COUNT;
  for (let i = 0; i < POOL_PANEL_COUNT; i++) {
    const x = i * panelW;

    // Gentle center panel curvature shading
    const panelGrad = ctx.createLinearGradient(x, 0, x + panelW, 0);
    panelGrad.addColorStop(0.0, 'rgba(22, 58, 102, 0.28)');
    panelGrad.addColorStop(0.07, 'rgba(255, 255, 255, 0.14)');
    panelGrad.addColorStop(0.5, 'rgba(255, 255, 255, 0.03)');
    panelGrad.addColorStop(0.93, 'rgba(255, 255, 255, 0.10)');
    panelGrad.addColorStop(1.0, 'rgba(22, 58, 102, 0.30)');
    ctx.fillStyle = panelGrad;
    ctx.fillRect(x, 0, panelW, h);

    // Distinct recessed vertical fold groove line
    ctx.fillStyle = '#2B64A0';
    ctx.fillRect(x - 1.8, 0, 3.6, h);

    // Subtle crisp bevel highlight adjacent to seam
    ctx.fillStyle = 'rgba(195, 228, 255, 0.42)';
    ctx.fillRect(x + 2.2, 0, 1.8, h);
  }

  // Top dark-navy binding edge overlap & bottom welded seam trim
  ctx.fillStyle = '#142036';
  ctx.fillRect(0, 0, w, 12);
  ctx.fillStyle = 'rgba(28, 68, 114, 0.48)';
  ctx.fillRect(0, h - 7, w, 7);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export function createPoolInnerWallTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const w = 2048;
  const h = 256;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;

  // Deep dark-navy PVC interior wall matching the photo
  const bgGrad = ctx.createLinearGradient(0, 0, 0, h);
  bgGrad.addColorStop(0, '#182640');
  bgGrad.addColorStop(0.5, '#142036');
  bgGrad.addColorStop(1, '#101A2C');
  ctx.fillStyle = bgGrad;
  ctx.fillRect(0, 0, w, h);

  // Matching 28 vertical interior folding panel seams
  const panelW = w / POOL_PANEL_COUNT;
  for (let i = 0; i < POOL_PANEL_COUNT; i++) {
    const x = i * panelW;
    const panelGrad = ctx.createLinearGradient(x, 0, x + panelW, 0);
    panelGrad.addColorStop(0.0, 'rgba(0, 0, 0, 0.35)');
    panelGrad.addColorStop(0.08, 'rgba(80, 118, 175, 0.14)');
    panelGrad.addColorStop(0.5, 'rgba(255, 255, 255, 0.02)');
    panelGrad.addColorStop(0.92, 'rgba(80, 118, 175, 0.10)');
    panelGrad.addColorStop(1.0, 'rgba(0, 0, 0, 0.38)');
    ctx.fillStyle = panelGrad;
    ctx.fillRect(x, 0, panelW, h);

    ctx.fillStyle = '#09101C';
    ctx.fillRect(x - 1.5, 0, 3.0, h);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export function createPoolWallBumpTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const w = 1024;
  const h = 128;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#B8B8B8';
  ctx.fillRect(0, 0, w, h);

  const panelW = w / POOL_PANEL_COUNT;
  for (let i = 0; i < POOL_PANEL_COUNT; i++) {
    const x = i * panelW;
    // Slightly raised rigid panel board with deep recessed fold seam
    ctx.fillStyle = '#E0E0E0';
    ctx.fillRect(x + 3, 4, panelW - 6, h - 8);

    ctx.fillStyle = '#282828';
    ctx.fillRect(x - 1.5, 0, 3, h);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export function createWaterSurfaceTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  // Rich cobalt-navy pool water matching the photo (blue water over dark navy liner)
  const grad = ctx.createRadialGradient(
    size * 0.5,
    size * 0.5,
    size * 0.05,
    size * 0.5,
    size * 0.5,
    size * 0.65
  );
  grad.addColorStop(0, '#2B5B9E');
  grad.addColorStop(0.55, '#1D437D');
  grad.addColorStop(1, '#122D59');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);

  // Soft sparkling pool ripple highlights
  ctx.strokeStyle = 'rgba(205, 232, 255, 0.30)';
  ctx.lineWidth = 2.4;
  for (let i = 0; i < 20; i++) {
    const yBase = (i / 20) * size;
    ctx.beginPath();
    for (let x = 0; x <= size; x += 14) {
      const y =
        yBase +
        Math.sin((x / size) * Math.PI * 6 + i * 1.1) * 9 +
        Math.cos((x / size) * Math.PI * 8 - i * 0.7) * 4.5;
      if (x === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  // Secondary cross-ripples & bright glints
  ctx.strokeStyle = 'rgba(235, 247, 255, 0.22)';
  ctx.lineWidth = 1.5;
  for (let i = 0; i < 16; i++) {
    const xBase = (i / 16) * size;
    ctx.beginPath();
    for (let y = 0; y <= size; y += 14) {
      const x = xBase + Math.sin((y / size) * Math.PI * 6 + i * 1.4) * 10;
      if (y === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  // Subtle scattered specular water shimmer patches
  for (let i = 0; i < 28; i++) {
    const sx = ((i * 151 + 37) % size);
    const sy = ((i * 109 + 71) % size);
    const rx = 14 + (i % 4) * 8;
    const ry = 5 + (i % 3) * 3;
    const rg = ctx.createRadialGradient(sx, sy, 1, sx, sy, rx);
    rg.addColorStop(0, 'rgba(235, 248, 255, 0.26)');
    rg.addColorStop(1, 'rgba(235, 248, 255, 0.0)');
    ctx.fillStyle = rg;
    ctx.beginPath();
    ctx.ellipse(sx, sy, rx, ry, 0.2, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(2.2, 2.2);
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export function createTankFloorGridTexture(
  _lengthX: number,
  _widthY: number,
  maxAnisotropy: number
): THREE.CanvasTexture {
  const size = 1024;
  const cx = size / 2;
  const cy = size / 2;
  const radiusPx = size / 2;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  // Dark-navy anti-slip PVC pool floor matching the reference photo
  ctx.fillStyle = '#142035';
  ctx.fillRect(0, 0, size, size);

  // Subtle embossed diagonal anti-slip PVC ribs (visible in product thumbnail)
  ctx.strokeStyle = 'rgba(42, 66, 104, 0.36)';
  ctx.lineWidth = 3;
  for (let d = -size; d <= size * 2; d += 22) {
    ctx.beginPath();
    ctx.moveTo(d, 0);
    ctx.lineTo(d - size, size);
    ctx.stroke();
  }

  // Subtle underwater caustic glow pools on the navy bottom
  for (let i = 0; i < 18; i++) {
    const gx = ((i * 197 + 91) % size);
    const gy = ((i * 149 + 67) % size);
    const r = 45 + (i % 4) * 24;
    const rg = ctx.createRadialGradient(gx, gy, 4, gx, gy, r);
    rg.addColorStop(0, 'rgba(110, 175, 240, 0.14)');
    rg.addColorStop(1, 'rgba(110, 175, 240, 0.0)');
    ctx.fillStyle = rg;
    ctx.fillRect(gx - r, gy - r, r * 2, r * 2);
  }

  // Subtle concentric calibration rings (20 cm, 40 cm, 60 cm)
  ctx.strokeStyle = 'rgba(130, 185, 235, 0.20)';
  ctx.lineWidth = 2;
  for (const frac of [1 / 3, 2 / 3]) {
    ctx.beginPath();
    ctx.arc(cx, cy, radiusPx * frac, 0, Math.PI * 2);
    ctx.stroke();
  }

  // Subtle principal X / Y axes on the navy floor
  ctx.strokeStyle = 'rgba(239, 68, 68, 0.28)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, cy);
  ctx.lineTo(size, cy);
  ctx.stroke();

  ctx.strokeStyle = 'rgba(34, 197, 94, 0.28)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(cx, 0);
  ctx.lineTo(cx, size);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

export function createContactShadowTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  const grad = ctx.createRadialGradient(
    size / 2,
    size / 2,
    size * 0.12,
    size / 2,
    size / 2,
    size * 0.5
  );
  grad.addColorStop(0, 'rgba(15, 23, 42, 0.24)');
  grad.addColorStop(0.65, 'rgba(15, 23, 42, 0.10)');
  grad.addColorStop(1, 'rgba(15, 23, 42, 0.0)');

  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

export function createAxisLabelSprite(
  text: string,
  colorHex: string,
  bgHex = 'rgba(255, 255, 255, 0.94)'
): THREE.Sprite {
  const canvas = document.createElement('canvas');
  canvas.width = 224;
  canvas.height = 68;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = bgHex;
  ctx.strokeStyle = colorHex;
  ctx.lineWidth = 4;
  const r = 12;
  const x = 6;
  const y = 6;
  const w = 212;
  const h = 56;
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.lineTo(x + w - r, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + r);
  ctx.lineTo(x + w, y + h - r);
  ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
  ctx.lineTo(x + r, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - r);
  ctx.lineTo(x, y + r);
  ctx.quadraticCurveTo(x, y, x + r, y);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = colorHex;
  ctx.font = '700 26px "Noto Sans KR", "JetBrains Mono", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, canvas.width / 2, canvas.height / 2 + 1);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;

  const mat = new THREE.SpriteMaterial({
    map: tex,
    depthTest: false,
    transparent: true,
  });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(0.17, 0.052, 1);
  sprite.renderOrder = 22;
  return sprite;
}
