const net = require('node:net');
const { spawn } = require('node:child_process');
const { existsSync } = require('node:fs');
const { homedir } = require('node:os');
const path = require('node:path');
const { setTimeout: delay } = require('node:timers/promises');

function listening(host, port) {
  return new Promise((resolve, reject) => {
    const socket = net.createConnection({ host, port });
    socket.once('connect', () => { socket.destroy(); resolve(true); });
    socket.once('error', error => error.code === 'ECONNREFUSED' ? resolve(false) : reject(error));
    socket.setTimeout(1500, () => socket.destroy(new Error('Timed out checking Rerun port')));
  });
}

function localServer(log) {
  let owned;
  let disposed = false;
  function dispose() {
    disposed = true;
    owned?.kill();
  }
  async function ensure(endpoint, origin) {
    const url = new URL(endpoint.replace(/^rerun\+/, ''));
    if (url.protocol !== 'http:' || !['127.0.0.1', 'localhost', '[::1]'].includes(url.hostname)) return;
    const host = url.hostname === 'localhost' ? '127.0.0.1' : url.hostname.replace(/^\[|\]$/g, '');
    const port = Number(url.port || 80);
    if (await listening(host, port)) {
      log('Using existing listener at ' + url.host);
      return;
    }
    if (disposed) return;
    const cargo = path.join(homedir(), '.cargo', 'bin', process.platform === 'win32' ? 'rerun.exe' : 'rerun');
    const command = existsSync(cargo) ? cargo : 'rerun';
    const child = spawn(command, ['--serve-grpc', '--bind', host, '--port', String(port), '--cors-allow-origin', origin],
      { stdio: ['ignore', 'pipe', 'pipe'], windowsHide: true });
    owned = child;
    let failure;
    child.once('error', error => { failure = error; });
    child.once('exit', (code, signal) => { failure = new Error('Rerun exited: ' + (signal || code)); });
    for (const stream of [child.stdout, child.stderr]) stream.on('data', data => log(data.toString().trimEnd()));
    try {
      for (let attempt = 0; attempt < 100 && !disposed; attempt++) {
        await delay(100);
        if (failure) throw failure;
        if (await listening(host, port)) return;
      }
      throw new Error('Rerun service did not become ready.');
    } catch (error) {
      child.kill();
      throw error;
    }
  }
  return { ensure, dispose };
}
module.exports = { localServer };
