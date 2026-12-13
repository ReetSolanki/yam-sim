export class WebcamManager {
  private stream: MediaStream | null = null;
  private videoEl: HTMLVideoElement | null = null;
  private sessionToken = 0;

  public async start(videoEl: HTMLVideoElement): Promise<void> {
    this.stop();
    const token = ++this.sessionToken;
    this.videoEl = videoEl;

    if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      throw new Error(
        'Webcam API unavailable (open via localhost/127.0.0.1 or HTTPS)'
      );
    }

    const stream = await navigator.mediaDevices.getUserMedia({
      video: {
        width: { ideal: 640 },
        height: { ideal: 480 },
        facingMode: 'user',
      },
      audio: false,
    });

    // If stop() was called while waiting for the permission prompt, release immediately
    if (token !== this.sessionToken) {
      stream.getTracks().forEach((track) => track.stop());
      return;
    }

    this.stream = stream;
    videoEl.srcObject = stream;

    await new Promise<void>((resolve, reject) => {
      if (videoEl.readyState >= 1) {
        resolve();
        return;
      }
      const onLoaded = (): void => {
        cleanup();
        resolve();
      };
      const onError = (): void => {
        cleanup();
        reject(new Error('Failed to load webcam video stream'));
      };
      const cleanup = (): void => {
        videoEl.removeEventListener('loadedmetadata', onLoaded);
        videoEl.removeEventListener('error', onError);
      };
      videoEl.addEventListener('loadedmetadata', onLoaded);
      videoEl.addEventListener('error', onError);
    });

    if (token !== this.sessionToken) {
      this.stop();
      return;
    }

    await videoEl.play();
  }

  public stop(): void {
    this.sessionToken += 1;

    if (this.stream) {
      this.stream.getTracks().forEach((track) => track.stop());
      this.stream = null;
    }

    if (this.videoEl) {
      this.videoEl.pause();
      this.videoEl.srcObject = null;
      this.videoEl = null;
    }
  }

  public isRunning(): boolean {
    return (
      this.stream !== null &&
      this.stream.getVideoTracks().some((t) => t.readyState === 'live')
    );
  }
}