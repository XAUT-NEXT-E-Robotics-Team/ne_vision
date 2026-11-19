const { localServer } = require('./localServer');
const vscode = require('vscode');
const { randomBytes } = require('node:crypto');

async function resolveEndpoint(value) {
  const parsed = new URL(value.replace(/^rerun\+/, ''));
  if (!['http:', 'https:'].includes(parsed.protocol) || parsed.pathname !== '/proxy') {
    throw new Error('Expected a Rerun URL ending in /proxy.');
  }
  let address = vscode.Uri.parse(parsed.href);
  if (vscode.env.remoteName && ['localhost', '127.0.0.1', '[::1]'].includes(parsed.hostname)) {
    const forwarded = await vscode.env.asExternalUri(address.with({ path: '/', query: '', fragment: '' }));
    address = forwarded.with({ path: forwarded.path.replace(/\/$/, '') + '/proxy' });
  }
  return address.with({ scheme: 'rerun+' + address.scheme }).toString(true);
}

function activate(context) {
  const output = vscode.window.createOutputChannel('Rerun Live');
  context.subscriptions.push(output);
  let panel;
  let ready = false;
  context.subscriptions.push(vscode.window.registerTreeDataProvider('rerunLive.controls', {
    getChildren: () => [],
    getTreeItem: item => item
  }));
  const settings = () => vscode.commands.executeCommand('workbench.action.openSettings', '@ext:local-tools.rerun-live-panel');
  const assets = vscode.Uri.joinPath(context.extensionUri, 'dist');
  const folder = () => vscode.workspace.getWorkspaceFolder(vscode.window.activeTextEditor?.document.uri ?? context.extensionUri)
    ?? vscode.workspace.workspaceFolders?.[0];

  async function readBlueprint(uri) {
    const bytes = await vscode.workspace.fs.readFile(uri);
    output.appendLine(`Loading blueprint: ${uri.fsPath} (${bytes.byteLength} bytes)`);
    return new Uint8Array(bytes).buffer;
  }

  async function blueprintBytes() {
    const saved = context.workspaceState.get('blueprintUri');
    const path = vscode.workspace.getConfiguration('rerunLive', folder()?.uri).get('blueprint');
    const uri = saved ? vscode.Uri.parse(saved) : path && folder() ? vscode.Uri.joinPath(folder().uri, path) : undefined;
    return uri ? await readBlueprint(uri) : undefined;
  }

  async function open() {
    if (panel) {
      panel.reveal(vscode.ViewColumn.Beside);
      return;
    }
    const configured = vscode.workspace.getConfiguration('rerunLive', folder()?.uri).get('endpoint');
    const endpoint = await resolveEndpoint(configured);
    if (panel) return panel.reveal(vscode.ViewColumn.Beside);
    const current = vscode.window.createWebviewPanel('rerunLive', 'Rerun Live', vscode.ViewColumn.Beside,
      { enableScripts: true, retainContextWhenHidden: true, localResourceRoots: [assets] });
    const service = localServer(line => output.appendLine(line));
    panel = current;
    current.onDidDispose(() => { service.dispose(); panel = undefined; ready = false; });
    const web = current.webview;
    web.onDidReceiveMessage(async message => {
      try {
        if (message.type === 'init') {
          await service.ensure(configured, message.origin);
          if (panel === current) await web.postMessage({ type: 'start', endpoint, bytes: await blueprintBytes() });
        }
        if (message.type === 'ready') {
          ready = true;
        }
        if (message.type === 'error') vscode.window.showErrorMessage('Rerun Live: ' + message.detail);
      } catch (error) {
        if (panel !== current) return;
        current.dispose();
        vscode.window.showErrorMessage('Rerun Live: ' + error.message);
      }
    });
    const script = web.asWebviewUri(vscode.Uri.joinPath(assets, 'viewer.js'));
    const nonce = randomBytes(16).toString('hex');
    const origin = new URL(endpoint.replace(/^rerun\+/, '')).origin;
    web.html = `<!doctype html><html><head><meta charset="utf-8">
      <meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'nonce-${nonce}' 'wasm-unsafe-eval'; connect-src ${web.cspSource} ${origin}; style-src 'unsafe-inline'; img-src data: blob: ${web.cspSource}; worker-src blob:;">
      <style>html,body,main{margin:0;padding:0;width:100%;height:100%;overflow:hidden}</style>
      </head><body><main></main><script type="module" nonce="${nonce}" src="${script}"></script></body></html>`;
  }

  async function choose() {
    const files = await vscode.window.showOpenDialog({ canSelectMany: false, filters: { 'Rerun blueprint': ['rbl'] } });
    if (!files?.length) return;
    const bytes = await readBlueprint(files[0]);
    await context.workspaceState.update('blueprintUri', files[0].toString());
    if (panel && ready) await panel.webview.postMessage({ type: 'blueprint', bytes });
    else await open();
  }

  for (const [name, action] of [['open', open], ['blueprint', choose], ['settings', settings]]) {
    context.subscriptions.push(vscode.commands.registerCommand('rerunLive.' + name, async () => {
      try { await action(); }
      catch (error) { vscode.window.showErrorMessage('Rerun Live: ' + error.message); }
    }));
  }
  context.subscriptions.push({ dispose: () => panel?.dispose() });
}
module.exports = { activate };
