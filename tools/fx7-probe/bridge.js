'use strict';
// Мост между страницей-стендом и командной строкой.
// Страница шлёт сюда каждую строку лога, а отсюда получает команды через SSE.
//   POST /send  {"action":"send","cmd":"0300","payload":"","label":"..."}
//   GET  /log?since=N   — накопленный лог
//   GET  /status        — подключена ли страница
const http = require('http');
const fs = require('fs');
const path = require('path');

const PORT = 8788;
const ROOT = __dirname;
const LOG_FILE = path.join(ROOT, 'session.jsonl');

let clients = [];
let logEntries = [];
let nextId = 1;

function reply(res, code, type, body) {
  res.writeHead(code, { 'Content-Type': type, 'Cache-Control': 'no-store' });
  res.end(body);
}

function readBody(req) {
  return new Promise(function (resolve) {
    let data = '';
    req.on('data', function (c) { data += c; if (data.length > 1e6) { req.destroy(); } });
    req.on('end', function () { resolve(data); });
  });
}

const server = http.createServer(function (req, res) {
  const url = new URL(req.url, 'http://localhost');
  const p = url.pathname;

  if (p === '/' || p === '/index.html') {
    fs.readFile(path.join(ROOT, 'index.html'), function (err, buf) {
      if (err) { return reply(res, 500, 'text/plain; charset=utf-8', String(err)); }
      // Страница написана без каркаса документа, как требует публикация в Artifact.
      const page = '<!doctype html><html lang="ru"><head><meta charset="utf-8">' +
        '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">' +
        '<style>:root{color-scheme:light;padding-top:env(safe-area-inset-top,0px);padding-bottom:env(safe-area-inset-bottom,0px)}' +
        'body{margin:0;font:14px system-ui,-apple-system,sans-serif}img{max-width:100%}[hidden]{display:none!important}</style>' +
        '</head><body>' + buf + '</body></html>';
      reply(res, 200, 'text/html; charset=utf-8', page);
    });
    return;
  }

  if (p === '/events') {
    res.writeHead(200, {
      'Content-Type': 'text/event-stream; charset=utf-8',
      'Cache-Control': 'no-cache',
      Connection: 'keep-alive'
    });
    res.write(': connected\n\n');
    clients.push(res);
    const ping = setInterval(function () { try { res.write(': ping\n\n'); } catch (e) {} }, 20000);
    req.on('close', function () {
      clearInterval(ping);
      clients = clients.filter(function (c) { return c !== res; });
    });
    return;
  }

  if (p === '/send' && req.method === 'POST') {
    readBody(req).then(function (body) {
      let cmd;
      try { cmd = JSON.parse(body); } catch (e) {
        return reply(res, 400, 'application/json', '{"error":"bad json"}');
      }
      cmd.id = nextId++;
      const frame = 'data: ' + JSON.stringify(cmd) + '\n\n';
      clients.forEach(function (c) { try { c.write(frame); } catch (e) {} });
      reply(res, 200, 'application/json',
        JSON.stringify({ ok: true, id: cmd.id, listeners: clients.length }));
    });
    return;
  }

  if (p === '/log' && req.method === 'POST') {
    readBody(req).then(function (body) {
      try {
        const entry = JSON.parse(body);
        entry.n = logEntries.length;
        logEntries.push(entry);
        if (logEntries.length > 20000) { logEntries.shift(); }
        fs.appendFile(LOG_FILE, JSON.stringify(entry) + '\n', function () {});
      } catch (e) {}
      reply(res, 200, 'application/json', '{"ok":true}');
    });
    return;
  }

  if (p === '/log') {
    const since = Number(url.searchParams.get('since') || 0);
    reply(res, 200, 'application/json', JSON.stringify(logEntries.slice(since)));
    return;
  }

  if (p === '/clear' && req.method === 'POST') {
    logEntries = [];
    reply(res, 200, 'application/json', '{"ok":true}');
    return;
  }

  if (p === '/status') {
    reply(res, 200, 'application/json',
      JSON.stringify({ page_connected: clients.length > 0, entries: logEntries.length }));
    return;
  }

  reply(res, 404, 'text/plain; charset=utf-8', 'not found');
});

server.listen(PORT, '127.0.0.1', function () {
  console.log('мост слушает http://localhost:' + PORT);
});
