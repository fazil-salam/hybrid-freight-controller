#!/usr/bin/env node
'use strict';

const http = require('http');
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');
const { spawn } = require('child_process');

const HOST = process.env.HOST || '127.0.0.1';
const PORT = Number(process.env.PORT || 8080);
const MAX_CLIENTS = 12;

const ROOT_DIR = path.resolve(__dirname, '..');
const WEB_DIR = path.join(ROOT_DIR, 'web');
const SIM_BIN = path.join(ROOT_DIR, 'firmware', 'build', 'hybrid_freight_sim');

const STATIC_ALLOWLIST = new Map([
  ['/', { file: 'index.html', mime: 'text/html; charset=utf-8' }],
  ['/index.html', { file: 'index.html', mime: 'text/html; charset=utf-8' }],
  ['/styles.css', { file: 'styles.css', mime: 'text/css; charset=utf-8' }],
  ['/app.js', { file: 'app.js', mime: 'application/javascript; charset=utf-8' }]
]);

const activeClients = new Set();

function encodeWsFrame(opcode, payloadBuf) {
  const len = payloadBuf.length;
  let header;
  if (len < 126) {
    header = Buffer.alloc(2);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = len;
  } else if (len < 65536) {
    header = Buffer.alloc(4);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 126;
    header.writeUInt16BE(len, 2);
  } else {
    header = Buffer.alloc(10);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 127;
    header.writeBigUInt64BE(BigInt(len), 2);
  }
  return Buffer.concat([header, payloadBuf]);
}

function sendWsText(socket, text) {
  if (socket.destroyed || !socket.writable) return;
  socket.write(encodeWsFrame(0x01, Buffer.from(text, 'utf8')));
}

function sendWsPong(socket, payload) {
  if (socket.destroyed || !socket.writable) return;
  socket.write(encodeWsFrame(0x0a, payload));
}

function sendWsClose(socket, code = 1000) {
  if (socket.destroyed || !socket.writable) return;
  const payload = Buffer.alloc(2);
  payload.writeUInt16BE(code, 0);
  socket.end(encodeWsFrame(0x08, payload));
}

function decodeWsFrames(state, chunk, onMessage, onClose) {
  state.buffer = Buffer.concat([state.buffer, chunk]);
  while (state.buffer.length >= 2) {
    const b0 = state.buffer[0];
    const b1 = state.buffer[1];
    const fin = (b0 & 0x80) !== 0;
    const opcode = b0 & 0x0f;
    const masked = (b1 & 0x80) !== 0;
    let payloadLen = b1 & 0x7f;
    let offset = 2;

    if (payloadLen === 126) {
      if (state.buffer.length < offset + 2) return;
      payloadLen = state.buffer.readUInt16BE(offset);
      offset += 2;
    } else if (payloadLen === 127) {
      if (state.buffer.length < offset + 8) return;
      const bigLen = state.buffer.readBigUInt64BE(offset);
      if (bigLen > 1048576n) {
        onClose(1009);
        return;
      }
      payloadLen = Number(bigLen);
      offset += 8;
    }

    if (payloadLen > 65536) {
      onClose(1009);
      return;
    }

    const maskLen = masked ? 4 : 0;
    if (state.buffer.length < offset + maskLen + payloadLen) return;

    let maskKey = null;
    if (masked) {
      maskKey = state.buffer.subarray(offset, offset + 4);
      offset += 4;
    }

    const payload = Buffer.from(state.buffer.subarray(offset, offset + payloadLen));
    state.buffer = state.buffer.subarray(offset + payloadLen);

    if (masked && maskKey) {
      for (let i = 0; i < payload.length; i += 1) {
        payload[i] ^= maskKey[i & 3];
      }
    }

    if (opcode === 0x08) {
      onClose(1000);
      return;
    }
    if (opcode === 0x09) {
      sendWsPong(state.socket, payload);
      continue;
    }
    if (opcode === 0x0a) {
      continue;
    }
    if (opcode === 0x01 || opcode === 0x00) {
      state.fragments.push(payload);
      if (fin) {
        const msg = Buffer.concat(state.fragments).toString('utf8');
        state.fragments = [];
        onMessage(msg);
      }
    }
  }
}

const server = http.createServer((req, res) => {
  const reqUrl = (req.url || '/').split('?')[0];

  if (reqUrl === '/healthz' || reqUrl === '/api/health') {
    const simExists = fs.existsSync(SIM_BIN);
    const body = JSON.stringify({
      ok: simExists,
      service: 'hybrid-freight-controller',
      active_clients: activeClients.size,
      max_clients: MAX_CLIENTS,
      sim_binary: simExists
    });
    res.writeHead(simExists ? 200 : 503, {
      'Content-Type': 'application/json; charset=utf-8',
      'Cache-Control': 'no-store'
    });
    res.end(body);
    return;
  }

  const entry = STATIC_ALLOWLIST.get(reqUrl);
  if (!entry) {
    res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Not Found');
    return;
  }

  const filePath = path.join(WEB_DIR, entry.file);
  fs.readFile(filePath, (err, content) => {
    if (err) {
      res.writeHead(500, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end('Internal Server Error');
      return;
    }
    res.writeHead(200, {
      'Content-Type': entry.mime,
      'Cache-Control': 'no-store, no-cache, must-revalidate'
    });
    res.end(content);
  });
});

server.on('upgrade', (req, socket) => {
  const reqPath = (req.url || '/').split('?')[0];
  if (reqPath !== '/ws' && reqPath !== '/') {
    socket.write('HTTP/1.1 404 Not Found\r\n\r\n');
    socket.destroy();
    return;
  }

  const key = req.headers['sec-websocket-key'];
  if (!key || activeClients.size >= MAX_CLIENTS || !fs.existsSync(SIM_BIN)) {
    socket.write('HTTP/1.1 503 Service Unavailable\r\n\r\n');
    socket.destroy();
    return;
  }

  const accept = crypto
    .createHash('sha1')
    .update(key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11')
    .digest('base64');

  socket.write(
    'HTTP/1.1 101 Switching Protocols\r\n' +
      'Upgrade: websocket\r\n' +
      'Connection: Upgrade\r\n' +
      `Sec-WebSocket-Accept: ${accept}\r\n\r\n`
  );
  socket.setNoDelay(true);

  const sim = spawn(SIM_BIN, [], { stdio: ['pipe', 'pipe', 'pipe'] });
  const client = { socket, sim, closed: false };
  activeClients.add(client);

  let stdoutBuf = '';
  sim.stdout.on('data', (chunk) => {
    stdoutBuf += chunk.toString('utf8');
    let idx;
    while ((idx = stdoutBuf.indexOf('\n')) !== -1) {
      const line = stdoutBuf.slice(0, idx).trim();
      stdoutBuf = stdoutBuf.slice(idx + 1);
      if (line.length > 0) {
        sendWsText(socket, line);
      }
    }
  });

  const cleanup = () => {
    if (client.closed) return;
    client.closed = true;
    activeClients.delete(client);
    if (!sim.killed) {
      sim.kill('SIGTERM');
    }
    if (!socket.destroyed) {
      socket.destroy();
    }
  };

  const wsState = { socket, buffer: Buffer.alloc(0), fragments: [] };
  socket.on('data', (chunk) => {
    decodeWsFrames(
      wsState,
      chunk,
      (msg) => {
        if (!sim.killed && sim.stdin.writable) {
          const clean = msg.replace(/[\r\n]+/g, '');
          if (clean.length > 0 && clean.length <= 2048) {
            sim.stdin.write(clean + '\n');
          }
        }
      },
      (closeCode) => {
        sendWsClose(socket, closeCode);
        cleanup();
      }
    );
  });

  socket.on('close', cleanup);
  socket.on('error', cleanup);
  sim.on('exit', cleanup);
  sim.on('error', cleanup);
});

server.listen(PORT, HOST, () => {
  console.log(`High Efficiency Hybrid Electric Controller listening on http://${HOST}:${PORT} (sim: ${SIM_BIN})`);
});

process.on('SIGINT', () => {
  for (const client of activeClients) {
    if (!client.sim.killed) client.sim.kill('SIGTERM');
  }
  process.exit(0);
});

process.on('SIGTERM', () => {
  for (const client of activeClients) {
    if (!client.sim.killed) client.sim.kill('SIGTERM');
  }
  process.exit(0);
});
