export type TeleopStatusTone = 'neutral' | 'active' | 'paused' | 'lost';

export interface TeleopPanelCallbacks {
  onRetryCamera: () => void;
}

export class TeleopPanel {
  private readonly statusEl: HTMLDivElement;
  private readonly videoEl: HTMLVideoElement;
  private readonly canvasEl: HTMLCanvasElement;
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

    this.retryBtn = document.createElement('button');
    this.retryBtn.type = 'button';
    this.retryBtn.className = 'btn-primary btn-full';
    this.retryBtn.textContent = 'Retry Camera';
    this.retryBtn.hidden = true;
    this.retryBtn.addEventListener('click', () => callbacks.onRetryCamera());
    container.appendChild(this.retryBtn);

    const hint = document.createElement('div');
    hint.className = 'teleop-hint';
    hint.textContent =
      'Local preview only (mirrored). Switching back to Task 1 turns off the camera.';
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
  }

  public setStatus(text: string, tone: TeleopStatusTone = 'neutral'): void {
    this.statusEl.className = `teleop-status teleop-${tone}`;
    this.statusEl.textContent = text;
  }

  public setRetryVisible(visible: boolean): void {
    this.retryBtn.hidden = !visible;
  }
}