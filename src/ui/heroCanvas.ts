interface HeroNode {
  x: number;
  y: number;
  parent: number;
  depth: number;
}

interface HeroObstacle {
  x: number;
  y: number;
  w: number;
  h: number;
}

/**
 * Lightweight animated blueprint canvas for the landing page hero.
 * Showcases a stylized RRT*-like growth tree, a smooth Ackermann-style trajectory,
 * and an autonomous vehicle beacon with a gentle LiDAR pulse.
 * Automatically pauses when off-screen, when the tab is hidden, or when
 * prefers-reduced-motion is enabled.
 */
export class HeroCanvas {
  private readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private readonly container: HTMLElement;
  private readonly obstacles: HeroObstacle[] = [
    { x: 0.24, y: 0.22, w: 0.08, h: 0.34 },
    { x: 0.48, y: 0.42, w: 0.09, h: 0.38 },
    { x: 0.69, y: 0.14, w: 0.07, h: 0.3 },
  ];
  private readonly treeNodes: HeroNode[] = [];
  private readonly reducedMotion: boolean;

  private width = 960;
  private height = 520;
  private dpr = 1;
  private rafId: number | null = null;
  private isVisible = true;
  private startTime = 0;
  private observer: IntersectionObserver | null = null;

  constructor(canvas: HTMLCanvasElement, container: HTMLElement) {
    this.canvas = canvas;
    this.container = container;
    const context = canvas.getContext('2d');
    if (!context) {
      throw new Error('HeroCanvas could not initialize 2D context.');
    }
    this.ctx = context;
    this.reducedMotion = window.matchMedia?.('(prefers-reduced-motion: reduce)').matches ?? false;

    this.buildStylizedTree();
    this.resize();
    this.startTime = performance.now();

    window.addEventListener('resize', this.handleResize);
    document.addEventListener('visibilitychange', this.handleVisibility);

    if ('IntersectionObserver' in window) {
      this.observer = new IntersectionObserver(
        (entries) => {
          this.isVisible = entries.some((e) => e.isIntersecting);
          this.syncLoop();
        },
        { threshold: 0.05 },
      );
      this.observer.observe(this.container);
    }

    if (this.reducedMotion) {
      this.drawFrame(0.38);
    } else {
      this.syncLoop();
    }
  }

  destroy(): void {
    if (this.rafId !== null) {
      window.cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    window.removeEventListener('resize', this.handleResize);
    document.removeEventListener('visibilitychange', this.handleVisibility);
    this.observer?.disconnect();
    this.observer = null;
  }

  private readonly handleResize = (): void => {
    this.resize();
    if (this.reducedMotion || !this.isVisible) {
      this.drawFrame(0.38);
    }
  };

  private readonly handleVisibility = (): void => {
    this.syncLoop();
  };

  private syncLoop(): void {
    if (this.reducedMotion) {
      return;
    }
    if (this.isVisible && !document.hidden) {
      if (this.rafId === null) {
        this.rafId = window.requestAnimationFrame(this.tick);
      }
    } else if (this.rafId !== null) {
      window.cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
  }

  private readonly tick = (now: number): void => {
    const elapsedSec = (now - this.startTime) / 1000;
    const progress = (elapsedSec * 0.075) % 1;
    this.drawFrame(progress);
    this.rafId = window.requestAnimationFrame(this.tick);
  };

  private resize(): void {
    const rect = this.container.getBoundingClientRect();
    this.width = Math.max(320, Math.floor(rect.width));
    this.height = Math.max(260, Math.floor(rect.height));
    this.dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.canvas.width = Math.floor(this.width * this.dpr);
    this.canvas.height = Math.floor(this.height * this.dpr);
    this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
  }

  private isInsideObstacle(x: number, y: number, pad = 0.02): boolean {
    for (const o of this.obstacles) {
      if (x >= o.x - pad && x <= o.x + o.w + pad && y >= o.y - pad && y <= o.y + o.h + pad) {
        return true;
      }
    }
    return false;
  }

  private buildStylizedTree(): void {
    // Deterministic lightweight PRNG (Mulberry32)
    let state = 1337;
    const rand = () => {
      state = (state + 0x6d2b79f5) >>> 0;
      let t = Math.imul(state ^ (state >>> 15), 1 | state);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };

    this.treeNodes.push({ x: 0.09, y: 0.74, parent: -1, depth: 0 });

    for (let i = 0; i < 155; i++) {
      const tx = 0.06 + rand() * 0.88;
      const ty = 0.08 + rand() * 0.84;
      if (this.isInsideObstacle(tx, ty)) {
        continue;
      }

      let nearest = 0;
      let bestDist = Infinity;
      for (let j = 0; j < this.treeNodes.length; j++) {
        const n = this.treeNodes[j];
        const d = Math.hypot(tx - n.x, ty - n.y);
        if (d < bestDist) {
          bestDist = d;
          nearest = j;
        }
      }

      const base = this.treeNodes[nearest];
      const step = Math.min(0.068, bestDist);
      if (step < 0.015) {
        continue;
      }
      const nx = base.x + ((tx - base.x) / bestDist) * step;
      const ny = base.y + ((ty - base.y) / bestDist) * step;
      const midX = (base.x + nx) * 0.5;
      const midY = (base.y + ny) * 0.5;
      if (this.isInsideObstacle(nx, ny, 0.01) || this.isInsideObstacle(midX, midY, 0.008)) {
        continue;
      }
      this.treeNodes.push({ x: nx, y: ny, parent: nearest, depth: base.depth + 1 });
    }
  }

  private sampleTrajectory(t: number): { x: number; y: number; theta: number } {
    // Smooth cubic Bezier path weaving around the 3 obstacles
    const pts = [
      { x: 0.09, y: 0.74 },
      { x: 0.24, y: 0.79 },
      { x: 0.37, y: 0.65 },
      { x: 0.42, y: 0.28 },
      { x: 0.56, y: 0.22 },
      { x: 0.64, y: 0.61 },
      { x: 0.79, y: 0.64 },
      { x: 0.9, y: 0.28 },
    ];
    const segs = pts.length - 1;
    const clamped = Math.max(0, Math.min(0.9999, t));
    const scaled = clamped * segs;
    const idx = Math.floor(scaled);
    const local = scaled - idx;

    const p0 = pts[Math.max(0, idx - 1)];
    const p1 = pts[idx];
    const p2 = pts[Math.min(segs, idx + 1)];
    const p3 = pts[Math.min(segs, idx + 2)];

    const u = local;
    const u2 = u * u;
    const u3 = u2 * u;

    const x =
      0.5 *
      (2 * p1.x +
        (-p0.x + p2.x) * u +
        (2 * p0.x - 5 * p1.x + 4 * p2.x - p3.x) * u2 +
        (-p0.x + 3 * p1.x - 3 * p2.x + p3.x) * u3);
    const y =
      0.5 *
      (2 * p1.y +
        (-p0.y + p2.y) * u +
        (2 * p0.y - 5 * p1.y + 4 * p2.y - p3.y) * u2 +
        (-p0.y + 3 * p1.y - 3 * p2.y + p3.y) * u3);

    const dx =
      0.5 *
      ((-p0.x + p2.x) +
        2 * (2 * p0.x - 5 * p1.x + 4 * p2.x - p3.x) * u +
        3 * (-p0.x + 3 * p1.x - 3 * p2.x + p3.x) * u2);
    const dy =
      0.5 *
      ((-p0.y + p2.y) +
        2 * (2 * p0.y - 5 * p1.y + 4 * p2.y - p3.y) * u +
        3 * (-p0.y + 3 * p1.y - 3 * p2.y + p3.y) * u2);

    return {
      x: x * this.width,
      y: y * this.height,
      theta: Math.atan2(dy * this.height, dx * this.width),
    };
  }

  private drawFrame(t: number): void {
    const { ctx, width, height } = this;
    ctx.clearRect(0, 0, width, height);

    // 1. Subtle blueprint grid
    const step = 38;
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.065)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= width; x += step) {
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, height);
    }
    for (let y = 0; y <= height; y += step) {
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(width, y + 0.5);
    }
    ctx.stroke();

    // 2. Stylized obstacles
    for (const o of this.obstacles) {
      const ox = o.x * width;
      const oy = o.y * height;
      const ow = o.w * width;
      const oh = o.h * height;
      ctx.fillStyle = 'rgba(15, 29, 52, 0.65)';
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.22)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.roundRect(ox, oy, ow, oh, 8);
      ctx.fill();
      ctx.stroke();

      // Subtle diagonal blueprint hatching
      ctx.save();
      ctx.clip();
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.07)';
      ctx.lineWidth = 1;
      for (let d = -oh; d < ow + oh; d += 12) {
        ctx.beginPath();
        ctx.moveTo(ox + d, oy);
        ctx.lineTo(ox + d + oh * 0.6, oy + oh);
        ctx.stroke();
      }
      ctx.restore();
    }

    // 3. RRT*-inspired search tree
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 1; i < this.treeNodes.length; i++) {
      const n = this.treeNodes[i];
      const p = this.treeNodes[n.parent];
      ctx.moveTo(p.x * width, p.y * height);
      ctx.lineTo(n.x * width, n.y * height);
    }
    ctx.strokeStyle = 'rgba(34, 197, 94, 0.16)';
    ctx.stroke();

    // Tree nodes glow
    ctx.fillStyle = 'rgba(56, 189, 248, 0.22)';
    for (let i = 0; i < this.treeNodes.length; i += 2) {
      const n = this.treeNodes[i];
      ctx.beginPath();
      ctx.arc(n.x * width, n.y * height, 1.8, 0, Math.PI * 2);
      ctx.fill();
    }

    // 4. Secondary planned overlay (dashed amber D*-like route)
    ctx.save();
    ctx.setLineDash([7, 7]);
    ctx.strokeStyle = 'rgba(251, 146, 60, 0.3)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i <= 90; i++) {
      const p = this.sampleTrajectory(i / 90);
      const wave = Math.sin((i / 90) * Math.PI * 3) * 14;
      const sx = p.x;
      const sy = p.y + wave;
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    }
    ctx.stroke();
    ctx.restore();

    // 5. Primary glowing smooth trajectory (Hybrid A*-like)
    const samples = 120;
    const grad = ctx.createLinearGradient(width * 0.08, 0, width * 0.92, 0);
    grad.addColorStop(0, 'rgba(34, 197, 94, 0.9)');
    grad.addColorStop(0.5, 'rgba(56, 189, 248, 0.95)');
    grad.addColorStop(1, 'rgba(167, 139, 250, 0.92)');

    ctx.save();
    ctx.lineCap = 'round';
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.2)';
    ctx.lineWidth = 9;
    ctx.beginPath();
    for (let i = 0; i <= samples; i++) {
      const p = this.sampleTrajectory(i / samples);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();

    ctx.strokeStyle = grad;
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    for (let i = 0; i <= samples; i++) {
      const p = this.sampleTrajectory(i / samples);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();

    // 6. Start & Goal beacons
    const startPt = this.sampleTrajectory(0);
    const goalPt = this.sampleTrajectory(1);
    this.drawBeacon(startPt.x, startPt.y, '#22c55e', 'S');
    this.drawBeacon(goalPt.x, goalPt.y, '#f43f5e', 'G');

    // 7. Animated Ackermann vehicle moving along the path
    const pose = this.sampleTrajectory(t);
    const pulse = (t * 6) % 1;
    ctx.beginPath();
    ctx.arc(pose.x, pose.y, 12 + pulse * 36, 0, Math.PI * 2);
    ctx.strokeStyle = `rgba(56, 189, 248, ${(1 - pulse) * 0.48})`;
    ctx.lineWidth = 1.6;
    ctx.stroke();

    ctx.save();
    ctx.translate(pose.x, pose.y);
    ctx.rotate(pose.theta);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.roundRect(-14, -8.5, 28, 17, 4);
    ctx.fill();
    ctx.stroke();

    // Headlight beam
    ctx.fillStyle = 'rgba(250, 204, 21, 0.9)';
    ctx.fillRect(10, -5.5, 3, 3.2);
    ctx.fillRect(10, 2.3, 3, 3.2);
    ctx.restore();
  }

  private drawBeacon(x: number, y: number, color: string, label: string): void {
    const { ctx } = this;
    ctx.save();
    ctx.beginPath();
    ctx.arc(x, y, 16, 0, Math.PI * 2);
    ctx.fillStyle = color === '#22c55e' ? 'rgba(34, 197, 94, 0.16)' : 'rgba(244, 63, 94, 0.16)';
    ctx.fill();

    ctx.beginPath();
    ctx.arc(x, y, 9.5, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = '#e6eefc';
    ctx.lineWidth = 1.8;
    ctx.stroke();

    ctx.fillStyle = '#061220';
    ctx.font = '800 10px "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, x, y + 0.5);
    ctx.restore();
  }
}
