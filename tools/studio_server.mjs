#!/usr/bin/env node
// Zero-dependency Node.js local HTTP bridge for V24_步态调试上位机.html
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { exec } from 'node:child_process';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const HOST = '127.0.0.1';
const args = process.argv.slice(2);
const NO_OPEN = args.includes('--no-open');
const portArg = args.find(a => /^\d+$/.test(a));
const PORT = portArg ? parseInt(portArg, 10) : 8765;
const DEFAULT_PAGE = 'V24_步态调试上位机.html';

const LOG_CANDIDATES = [
  path.join(ROOT, 'dog_debug.log'),
  path.join(ROOT, 'CoursePS2_TrotV24', 'DogPS2', 'CoursePS2', 'USER', 'dog_debug.log'),
  path.join(ROOT, 'CoursePS2_TrotV24', 'DogPS2', 'CoursePS2', 'dog_debug.log'),
  path.join(ROOT, 'CoursePS2_TrotV24', 'DogPS2', 'dog_debug.log'),
];

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.css':  'text/css; charset=utf-8',
  '.js':   'application/javascript; charset=utf-8',
  '.mjs':  'application/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.py':   'text/x-python; charset=utf-8',
  '.txt':  'text/plain; charset=utf-8',
  '.md':   'text/markdown; charset=utf-8',
  '.log':  'text/plain; charset=utf-8',
  '.svg':  'image/svg+xml',
  '.png':  'image/png',
};

function isInsideRoot(target) {
  const rel = path.relative(ROOT, target);
  return rel === '' || (!rel.startsWith('..') && !path.isAbsolute(rel));
}

function findKeilLog(custom) {
  if (custom) {
    const candidate = path.resolve(ROOT, custom);
    if (!isInsideRoot(candidate)) return null;
    try { return fs.statSync(candidate).isFile() ? candidate : null; } catch { return null; }
  }
  const existing = [];
  for (const p of LOG_CANDIDATES) {
    try {
      const st = fs.statSync(p);
      if (st.isFile()) existing.push({ p, mtime: st.mtimeMs, size: st.size });
    } catch {}
  }
  existing.sort((a, b) => b.mtime - a.mtime);
  return existing.length ? existing[0].p : null;
}

function sendJson(res, code, obj) {
  const body = Buffer.from(JSON.stringify(obj), 'utf8');
  res.writeHead(code, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
    'Content-Length': body.length,
  });
  res.end(body);
}

const server = http.createServer((req, res) => {
  const url = new URL(req.url || '/', `http://${HOST}:${PORT}`);
  const reqPath = decodeURIComponent(url.pathname);

  if (reqPath === '/api/project-status') {
    const logPath = findKeilLog(null);
    let size = 0;
    if (logPath) { try { size = fs.statSync(logPath).size; } catch {} }
    sendJson(res, 200, {
      ok: true,
      root: ROOT,
      defaultPage: DEFAULT_PAGE,
      keilLogExists: Boolean(logPath),
      keilLogPath: logPath ? path.relative(ROOT, logPath).replace(/\\/g, '/') : null,
      keilLogSize: size,
    });
    return;
  }

  if (reqPath === '/api/keil-log') {
    const custom = url.searchParams.get('path');
    let offset = Math.max(0, parseInt(url.searchParams.get('offset') || '0', 10) || 0);
    const logPath = findKeilLog(custom);
    if (!logPath) {
      sendJson(res, 200, { exists: false, path: null, offset: 0, reset: false, content: '' });
      return;
    }
    const size = fs.statSync(logPath).size;
    let reset = false;
    if (offset > size) { offset = 0; reset = true; }
    let content = '';
    if (size > offset) {
      const len = Math.min(size - offset, 256 * 1024);
      const fd = fs.openSync(logPath, 'r');
      const buf = Buffer.alloc(len);
      try {
        const bytesRead = fs.readSync(fd, buf, 0, len, offset);
        offset += bytesRead;
        content = buf.subarray(0, bytesRead).toString('utf8');
      } finally {
        fs.closeSync(fd);
      }
    }
    sendJson(res, 200, {
      exists: true,
      path: path.relative(ROOT, logPath).replace(/\\/g, '/'),
      size,
      offset,
      reset,
      content,
    });
    return;
  }

  const rel = reqPath === '/' ? DEFAULT_PAGE : reqPath.replace(/^\/+/, '');
  const target = path.resolve(ROOT, rel);
  if (!isInsideRoot(target)) {
    res.writeHead(403, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Forbidden');
    return;
  }
  fs.stat(target, (err, st) => {
    if (err || !st.isFile()) {
      res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end('Not Found');
      return;
    }
    const ext = path.extname(target).toLowerCase();
    res.writeHead(200, {
      'Content-Type': MIME[ext] || 'application/octet-stream',
      'Cache-Control': 'no-store',
      'Content-Length': st.size,
    });
    fs.createReadStream(target).pipe(res);
  });
});

server.on('error', (err) => {
  const url = `http://${HOST}:${PORT}/`;
  if (err && err.code === 'EADDRINUSE') {
    http.get(`${url}api/project-status`, { timeout: 1500 }, (res) => {
      res.resume();
      if (res.statusCode === 200) {
        console.log(`[V24 Studio] 本地服务已在运行: ${url}`);
        if (!NO_OPEN && process.platform === 'win32') {
          exec(`start "" "${url}"`);
        }
        process.exit(0);
      } else {
        console.error(`[V24 Studio] 端口 ${PORT} 已被其他程序占用。`);
        process.exit(1);
      }
    }).on('error', () => {
      console.error(`[V24 Studio] 端口 ${PORT} 已被占用: ${err.message}`);
      process.exit(1);
    });
    return;
  }
  console.error(`[V24 Studio] 服务启动失败: ${err.message}`);
  process.exit(1);
});

server.listen(PORT, HOST, () => {
  const url = `http://${HOST}:${PORT}/`;
  console.log(`[V24 Studio] 本地服务已启动: ${url}`);
  console.log(`[V24 Studio] 工作区根目录: ${ROOT}`);
  console.log('[V24 Studio] 按 Ctrl+C 退出服务。');
  if (!NO_OPEN && process.platform === 'win32') {
    exec(`start "" "${url}"`);
  }
});
