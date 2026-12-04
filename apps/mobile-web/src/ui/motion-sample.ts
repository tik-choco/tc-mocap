import { copy, type Language } from './copy';
import { drawSkeleton } from './framing';

export function motionSample(canvas: HTMLCanvasElement, button: HTMLButtonElement) {
  let language: Language = 'ja';
  let request: number | undefined;
  let startedAt = 0;
  let elapsed = 0;

  function draw(time: number): void {
    const phase = time * Math.PI / 1200;
    const sway = 12 * Math.sin(phase);
    const wave = 18 * Math.sin(phase * 2);
    const joints: [joint: number, u: number, v: number][] = [
      [0, 160 + sway, 27],
      [5, 137 + sway, 53], [6, 183 + sway, 53],
      [7, 118 + sway, 84], [8, 205 + sway, 44],
      [9, 108 + sway, 113], [10, 208 + sway + wave, 16],
      [11, 145 + sway, 99], [12, 175 + sway, 99],
      [13, 141 + sway / 2, 130], [14, 179 + sway / 2, 130],
      [15, 136, 158], [16, 184, 158],
    ];
    drawSkeleton(canvas, {
      width: 320, height: 176, mirrored: false,
      points: joints.map(([joint, u, v]) => ({ joint, u, v, score: 1 })),
    });
  }

  function updateLabel(): void {
    button.textContent = copy[request === undefined ? 'samplePlay' : 'samplePause'][language];
  }

  function frame(now: number): void {
    elapsed = now - startedAt;
    draw(elapsed);
    request = requestAnimationFrame(frame);
  }

  function pause(): void {
    if (request === undefined) return;
    cancelAnimationFrame(request);
    request = undefined;
    updateLabel();
  }

  button.addEventListener('click', () => {
    if (request !== undefined) {
      pause();
      return;
    }
    startedAt = performance.now() - elapsed;
    request = requestAnimationFrame(frame);
    updateLabel();
  });
  draw(0);
  return { pause, setLanguage(value: Language) { language = value; updateLabel(); } };
}
