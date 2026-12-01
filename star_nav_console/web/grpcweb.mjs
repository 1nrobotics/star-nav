// The calls of the console's service from a browser: gRPC-Web in binary,
// which scripts/console_web.py serves next to this page.
//
// A call is a POST to /<service>/<method>. The request and each message of
// the reply are frames: one byte of flags, four bytes of length, the bytes.
// The reply's last frame (flags 0x80) has the call's status as text.

import {decode, encode} from './pbcodec.mjs';

const CONTENT_TYPE = 'application/grpc-web+proto';

export class RpcError extends Error {
  constructor(code, message) {
    super(message || `gRPC status ${code}`);
    this.code = code;
  }
}

export function frame(payload) {
  const out = new Uint8Array(5 + payload.length);
  new DataView(out.buffer).setUint32(1, payload.length);
  out.set(payload, 5);
  return out;
}

// Cuts a reply into its frames as its bytes come.
export class Frames {
  constructor() {
    this.rest = new Uint8Array(0);
  }

  *push(chunk) {
    const all = new Uint8Array(this.rest.length + chunk.length);
    all.set(this.rest);
    all.set(chunk, this.rest.length);
    let at = 0;
    while (all.length - at >= 5) {
      const length = new DataView(all.buffer, at + 1, 4).getUint32(0);
      if (all.length - at - 5 < length) break;
      yield {status: (all[at] & 0x80) !== 0, bytes: all.subarray(at + 5, at + 5 + length)};
      at += 5 + length;
    }
    this.rest = all.slice(at);
  }
}

// Throws unless the status frame says the call went well.
export function checkStatus(bytes) {
  let code = -1, message = '';
  for (const line of new TextDecoder().decode(bytes).split('\r\n')) {
    const colon = line.indexOf(':');
    const name = line.slice(0, colon).trim().toLowerCase();
    const value = line.slice(colon + 1).trim();
    if (name === 'grpc-status') code = Number(value);
    if (name === 'grpc-message') message = decodeURIComponent(value);
  }
  if (code !== 0) throw new RpcError(code, message);
}

export class Client {
  constructor(schema, base = '') {
    this.schema = schema;
    this.base = base;
  }

  // One call. Without onMessage: the reply. With it: every message of the
  // reply's stream goes to it, and the call ends when the stream does (or
  // when `signal` aborts it).
  async call(method, request = {}, {onMessage = null, signal = undefined} = {}) {
    const types = this.schema.methods[method];
    const response = await fetch(`${this.base}/${this.schema.service}/${method}`, {
      method: 'POST',
      headers: {'Content-Type': CONTENT_TYPE, 'X-Grpc-Web': '1'},
      body: frame(encode(this.schema, types.request, request)),
      signal,
    });
    if (!response.ok) throw new RpcError(-1, `HTTP ${response.status}`);
    const frames = new Frames();
    const reader = response.body.getReader();
    let reply = null, ended = false;
    for (;;) {
      const {done, value} = await reader.read();
      if (done) break;
      for (const part of frames.push(value)) {
        if (part.status) {
          checkStatus(part.bytes);
          ended = true;
        } else {
          reply = decode(this.schema, types.reply, part.bytes);
          if (onMessage) onMessage(reply);
        }
      }
    }
    if (!ended) throw new RpcError(-1, 'the reply was cut short');
    return reply;
  }
}

export async function connect(base = '') {
  const response = await fetch(`${base}/schema.json`);
  if (!response.ok) throw new RpcError(-1, `HTTP ${response.status}`);
  return new Client(await response.json(), base);
}
