import type { PoseTrackingSnapshot } from '../teleop/types';
import type { RetargetState } from '../teleop/WristRetargeter';

export type TeleopStatusTone = 'neutral' | 'active' | 'paused' | 'lost';

export interface TeleopPanelCallbacks {
  onRetryCamera: () => void;
  onRecalibrate: () => void;
}

export class TeleopPanel {
  private readonly statusEl: HTMLDivElement;
  private readonly videoEl: HTMLVideoElement;
  private readonly canvasEl: HTMLCanvasElement;
  private readonly readoutEl: HTMLDivElement;
  private readonly recalibrateBtn: HTMLButtonElement;
  private readonly retryBtn: HTMLButtonElement;

  constructor(container: HTMLElement, callbacks: TeleopPanelCallbacks) {
    container.innerHTML = '';

    this.statusEl = document.createElement('div');
    this.statusEl.className = 'teleop-status teleop-neutral';
    this.statusEl.textContent = 'Status: Camera idle';
    container.appendChild(this.statusEl);

    const previewWrap = document.createElement('div');
    previewWrap.className = 'teleop-preview-wrap';

    this.videoEl = document.createElement('video');
    this.videoEl.className = 'teleop-video';
    this.videoEl.autoplay = true;
    this.videoEl.playsInline = true;
    this.videoEl.muted = true;

    this.canvasEl = document.createElement('canvas');
    this.canvasEl.className = 'teleop-canvas';

    previewWrap.append(this.videoEl, this.canvasEl);
    container.appendChild(previewWrap);

    const actionRow = document.createElement('div');
    actionRow.className = 'panel-actions';
    actionRow.style.marginTop = '8px';
    actionRow.style.marginBottom = '0';

    this.recalibrateBtn = document.createElement('button');
    this.recalibrateBtn.type = 'button';
    this.recalibrateBtn.className = 'btn-primary';
    this.recalibrateBtn.textContent = 'Recalibrate Neutral';
    this.recalibrateBtn.addEventListener('click', () => callbacks.onRecalibrate());

    this.retryBtn = document.createElement('button');
    this.retryBtn.type = 'button';
    this.retryBtn.className = 'btn-action';
    this.retryBtn.textContent = 'Retry Camera';
    this.retryBtn.hidden = true;
    this.retryBtn.addEventListener('click', () => callbacks.onRetryCamera());

    actionRow.append(this.recalibrateBtn, this.retryBtn);
    container.appendChild(actionRow);

    this.readoutEl = document.createElement('div');
    this.readoutEl.className = 'teleop-readout';
    this.readoutEl.textContent = 'Target: --';
    container.appendChild(this.readoutEl);

    const hint = document.createElement('div');
    hint.className = 'teleop-hint';
    hint.textContent =
      'Calibrate with both hands at mid-height (2s). Left wrist: Left/Right & Up/Down. Right wrist height (gold): Depth (raise = farther, lower = closer).';
    container.appendChild(hint);
  }

  public getVideoElement(): HTMLVideoElement {
    return this.videoEl;
  }

  public getCanvasElement(): HTMLCanvasElement {
    return this.canvasEl;
  }

  public syncCanvasSize(): void {
    const w = this.videoEl.videoWidth || 640;
    const h = this.videoEl.videoHeight || 480;
    if (this.canvasEl.width !== w || this.canvasEl.height !== h) {
      this.canvasEl.width = w;
      this.canvasEl.height = h;
    }
  }

  public clearOverlay(): void {
    const ctx = this.canvasEl.getContext('2d');
    if (ctx) {
      ctx.clearRect(0, 0, this.canvasEl.width, this.canvasEl.height);
    }
    this.readoutEl.textContent = 'Target: --';
  }

  public updateReadout(
    snapshot: PoseTrackingSnapshot,
    retarget: RetargetState
  ): void {
    const fps = `${snapshot.fps.toFixed(0)} fps`;
    if (!snapshot.tracked || !snapshot.sample) {
      this.readoutEl.textContent = `Left wrist: not visible • ${fps}`;
      return;
    }

    if (retarget.phase === 'calibrating') {
      this.readoutEl.textContent =
        `Hold BOTH hands neutral (${retarget.calibrationRemainingS.toFixed(1)}s) • ${fps}`;
      return;
    }

    if (!retarget.targetPos) {
      this.readoutEl.textContent = `Target: waiting for calibration • ${fps}`;
      return;
    }

    const [tx, ty, tz] = retarget.targetPos;
    const { right, forward, up } = retarget.deltaMeters;
    const fmtCm = (m: number): string =>
      `${m >= 0 ? '+' : ''}${(m * 100).toFixed(0)}`;
    const reachTag = retarget.inWorkspace ? 'IN' : 'OUT';
    const depthTag = retarget.rightDepthTracked ? '' : ' [R held]';
    this.readoutEl.textContent =
      `Tgt (${tx.toFixed(2)}, ${ty.toFixed(2)}, ${tz.toFixed(2)}) [${reachTag}] • ` +
      `R:${fmtCm(right)} F:${fmtCm(forward)} U:${fmtCm(up)} cm${depthTag} • ${fps}`;
  }

  public setStatus(text: string, tone: TeleopStatusTone = 'neutral'): void {
    this.statusEl.className = `teleop-status teleop-${tone}`;
    this.statusEl.textContent = text;
  }

  public setRetryVisible(visible: boolean): void {
    this.retryBtn.hidden = !visible;
  }
}