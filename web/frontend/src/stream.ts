export type Data = Record<string, any>;
export type Point = { t: bigint; w: bigint; v: Data };
export type BufferSet = Record<number, Point[]>;
export type Sample = Record<number, Point>;
export const fmt = (n?: number, d = 2) =>
  Number.isFinite(n) ? n!.toFixed(d) : "—";
export const sec = (ns: bigint) => Number(ns) / 1e9;
export const time = (s: number) =>
  [Math.floor(s / 60), Math.floor(s % 60)]
    .map((x) => String(x).padStart(2, "0"))
    .join(":");
export const token = () => sessionStorage.getItem("nvToken") || "";
export async function request(url: string, method = "GET", body?: Data) {
  const r = await fetch("/api/" + url, {
    method,
    headers: { "X-NV-Token": token(), "Content-Type": "application/json" },
    body: body && JSON.stringify(body),
  });
  if (!r.ok) throw Error((await r.json()).detail || r.statusText);
  return r;
}
export async function api(url: string, method = "GET", body?: Data) {
  return (await request(url, method, body)).json();
}
export async function download(path: string, name: string) {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(await (await request(path)).blob());
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
const decoder = new TextDecoder();
export function parse(b: ArrayBuffer, store: BufferSet) {
  const view = new DataView(b);
  for (let i = 0; i < b.byteLength;) {
    if (view.getUint32(i) !== 0x4e564442 || view.getUint16(i + 4, true) !== 1)
      throw Error("NVDB 版本错误");
    const k = view.getUint16(i + 6, true),
      t = view.getBigUint64(i + 8, true),
      w = view.getBigUint64(i + 16, true),
      n = view.getUint32(i + 24, true);
    const body = new Uint8Array(b, i + 28, n);
    i += 28 + n;
    if (k === 10) continue;
    const v =
      k === 2
        ? { blob: new Blob([body], { type: "image/jpeg" }) }
        : JSON.parse(decoder.decode(body));
    if (k === 1 && store[1]?.at(-1)?.v.session_id !== v.session_id)
      for (const key of Object.keys(store)) delete store[+key];
    const list = (store[k] ??= []);
    let j = list.length;
    while (j && list[j - 1].t > t) j--;
    if (j && list[j - 1].t === t) continue;
    list.splice(j, 0, { t, w, v });
    const limit = k === 2 ? 100 : [5, 6, 7].includes(k) ? 6000 : 350;
    if (list.length > limit) list.shift();
  }
}
export function sample(store: BufferSet, t: bigint, tol: number): Sample {
  const result: Sample = {};
  for (const key in store) {
    const k = +key,
      rows = store[k];
    let lo = 0,
      hi = rows.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (rows[mid].t <= t) lo = mid + 1;
      else hi = mid;
    }
    const p = rows[lo - 1] || (k === 1 ? rows[0] : null);
    if (p && ([1, 2, 8, 9].includes(k) || Number(t - p.t) <= tol * 1e6))
      result[k] = p;
  }
  return result;
}
export const delta = (data: Sample) =>
  [3, 4, 5, 6, 7]
    .filter((k) => data[k] && data[2])
    .map((k) => Number(data[2].t - data[k].t) / 1e6);
