import { WebViewer } from '@rerun-io/web-viewer';

const host = acquireVsCodeApi();
const viewer = new WebViewer();
function loadBlueprint(buffer) {
  if (!(buffer instanceof ArrayBuffer) || !buffer.byteLength) throw new Error('Empty or invalid blueprint payload');
  const channel = viewer.open_channel('Local blueprint');
  try { channel.send_rrd(new Uint8Array(buffer)); }
  finally { channel.close(); }
}

window.addEventListener('message', async ({ data }) => {
  try {
    if (data.type === 'start') {
      await viewer.start(null, document.querySelector('main'), { width: '100%', height: '100%' });
      if (data.bytes) loadBlueprint(data.bytes);
      viewer.open(data.endpoint);
      host.postMessage({ type: 'ready' });
    } else if (data.type === 'blueprint') {
      loadBlueprint(data.bytes);
    }
  } catch (error) {
    host.postMessage({ type: 'error', detail: String(error) });
  }
});
window.addEventListener('pagehide', () => viewer.stop(), { once: true });
host.postMessage({ type: 'init', origin: window.location.origin });
