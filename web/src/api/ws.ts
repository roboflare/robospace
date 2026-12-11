// WebSocket client for `/api/stream`.
//
// Snapshots arrive at 30 Hz. The client reconnects with exponential backoff,
// except on a schema mismatch: retrying cannot fix a version skew, so that case
// stops and reports it instead of hammering the server.

import { authToken } from './client';
import { SCHEMA_VERSION, type Snapshot, type StreamMessage } from '../types';

export type StreamStatus = 'idle' | 'connecting' | 'live' | 'reconnecting' | 'offline' | 'mismatch';

interface Handlers {
  onSnapshot: (snapshot: Snapshot) => void;
  onStatus: (status: StreamStatus, detail?: string) => void;
}

const MAX_BACKOFF_MS = 10_000;

export class SnapshotStream {
  private socket: WebSocket | null = null;
  private attempt = 0;
  private timer: number | null = null;
  private stopped = false;

  constructor(private handlers: Handlers) {}

  start(): void {
    this.stopped = false;
    this.open();
  }

  stop(): void {
    this.stopped = true;
    if (this.timer !== null) {
      window.clearTimeout(this.timer);
      this.timer = null;
    }
    this.socket?.close();
    this.socket = null;
    this.handlers.onStatus('idle');
  }

  private url(): string {
    const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
    const token = authToken();
    const query = token ? `?token=${encodeURIComponent(token)}` : '';
    return `${scheme}://${window.location.host}/api/stream${query}`;
  }

  private open(): void {
    this.handlers.onStatus(this.attempt === 0 ? 'connecting' : 'reconnecting');
    const socket = new WebSocket(this.url());
    this.socket = socket;

    socket.addEventListener('open', () => {
      this.attempt = 0;
      this.handlers.onStatus('live');
    });

    socket.addEventListener('message', (event) => {
      let message: StreamMessage;
      try {
        message = JSON.parse(String(event.data)) as StreamMessage;
      } catch {
        return;
      }
      if (message.schema !== SCHEMA_VERSION) {
        this.handlers.onStatus(
          'mismatch',
          `server speaks schema ${message.schema}, this client speaks ${SCHEMA_VERSION}; rebuild the web UI`,
        );
        this.stopped = true;
        socket.close();
        return;
      }
      this.handlers.onSnapshot(message.data);
    });

    socket.addEventListener('close', () => {
      this.socket = null;
      if (this.stopped) {
        return;
      }
      this.scheduleRetry();
    });

    socket.addEventListener('error', () => {
      // `close` always follows; the retry is scheduled there.
      socket.close();
    });
  }

  private scheduleRetry(): void {
    const delay = Math.min(500 * 2 ** this.attempt, MAX_BACKOFF_MS);
    this.attempt += 1;
    this.handlers.onStatus('reconnecting', `retrying in ${(delay / 1000).toFixed(1)} s`);
    this.timer = window.setTimeout(() => {
      this.timer = null;
      if (!this.stopped) {
        this.open();
      }
    }, delay);
  }
}
