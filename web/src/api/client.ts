// REST client for the robospace API.
//
// The token can arrive as `?token=` (the URL `serve` prints) or from a previous
// visit; either way it is kept in localStorage and sent as a bearer header.
// WebSocket handshakes cannot carry headers, which is why `api/ws.ts` appends
// the token to the query string instead.

import type { AppConfig, Command, Health, SceneGraph, Snapshot, TerrainScene } from '../types';

const STORAGE_KEY = 'robospace.token';

function readToken(): string {
  const fromUrl = new URLSearchParams(window.location.search).get('token');
  if (fromUrl) {
    localStorage.setItem(STORAGE_KEY, fromUrl);
    // Keep the token out of the address bar and out of any copied link.
    const url = new URL(window.location.href);
    url.searchParams.delete('token');
    window.history.replaceState({}, '', url.toString());
    return fromUrl;
  }
  return localStorage.getItem(STORAGE_KEY) ?? '';
}

// Read lazily: importing this module must not touch `window` or localStorage,
// because the store is also loaded by the unit tests.
let token: string | null = null;

function currentToken(): string {
  if (token === null) {
    token = readToken();
  }
  return token;
}

export function authToken(): string {
  return currentToken();
}

export function clearToken(): void {
  token = '';
  localStorage.removeItem(STORAGE_KEY);
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const headers = new Headers(init?.headers);
  const bearer = currentToken();
  if (bearer) {
    headers.set('authorization', `Bearer ${bearer}`);
  }
  if (init?.body) {
    headers.set('content-type', 'application/json');
  }

  const response = await fetch(path, { ...init, headers });
  if (!response.ok) {
    let message = `${response.status} ${response.statusText}`;
    try {
      const body = (await response.json()) as { error?: string };
      if (body.error) {
        message = body.error;
      }
    } catch {
      // A non-JSON error body is already summarised by the status line.
    }
    throw new Error(message);
  }
  return (await response.json()) as T;
}

/// Fetch a pinned asset with the same credentials as the API.
///
/// `THREE.STLLoader` and `TextureLoader` cannot set headers, and the asset
/// route deliberately refuses a query token, so the bytes are fetched here and
/// handed to the loader instead of letting it fetch the URL itself.
export async function fetchAsset(url: string): Promise<ArrayBuffer> {
  const headers = new Headers();
  const bearer = currentToken();
  if (bearer) {
    headers.set('authorization', `Bearer ${bearer}`);
  }
  const response = await fetch(url, { headers });
  if (!response.ok) {
    throw new Error(`asset ${url}: ${response.status} ${response.statusText}`);
  }
  return response.arrayBuffer();
}

export const api = {
  health: () => request<Health>('/api/health'),
  scene: () => request<SceneGraph>('/api/scene'),
  terrain: () => request<TerrainScene>('/api/terrain'),
  config: () => request<AppConfig>('/api/config'),
  snapshot: () => request<Snapshot>('/api/snapshot'),
  command: (command: Command) =>
    request<{ ok: boolean }>('/api/command', {
      method: 'POST',
      body: JSON.stringify(command),
    }),
};
