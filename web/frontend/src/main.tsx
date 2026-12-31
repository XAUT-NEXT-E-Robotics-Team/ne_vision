import { Splitter } from "./Splitter";
import { useEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import {
  Cpu,
  Settings,
  Terminal,
  Power,
  RefreshCw,
  Circle,
  Pause,
  Play,
  StepBack,
  StepForward,
  Lock,
  Unlock,
  Download,
  Trash2,
  Aperture,
} from "lucide-react";
import {
  api,
  request,
  download,
  parse,
  sample,
  token,
  time,
  fmt,
  delta,
  sec,
  type BufferSet,
  type Data,
  type Sample,
} from "./stream";
import { View } from "./views";
import { Curves } from "./curves";
import { Logs, SettingsPanel } from "./panels";
import "./style.css";

const color = (c: string) => (c === "B" ? "蓝方" : c === "R" ? "红方" : "—");
const gb = (v: number) => fmt(v / 1e9, 1) + " GB";
function Detail({ s, h }: { s: Sample; h: Data }) {
  const m = h.metrics || {},
    i = s[7]?.v || {},
    a = s[5]?.v || {};
  const colors = new Set<string>(
    s[3]?.v.armors
      .filter((x: Data) => x.armor_id === a.armor_id)
      .map((x: Data) => x.armor_color),
  );
  const [pin, set] = useState(false),
    [dismiss, hide] = useState(false);
  return (
    <div
      className={"status " + (pin ? "pin" : dismiss ? "dismiss" : "")}
      onMouseLeave={() => hide(false)}
    >
      <button
        onClick={() => {
          hide(pin);
          set(!pin);
        }}
        title="系统与任务详情"
      >
        <Cpu />
        <span>
          CPU {fmt(m.cpu, 0)}%<br />
          MEM {fmt(m.mem, 0)}%
        </span>
        {m.gpu != null && <span>GPU {m.gpu}%</span>}
        {m.temp != null && <span>{fmt(m.temp, 0)}°</span>}
      </button>
      <aside>
        <b>计算机</b>
        <p>
          内存 {gb(m.used)} / {gb(m.total)}　磁盘可用 {gb(m.free)} /{" "}
          {gb(m.disk)}
        </p>
        <p>
          核心占用　{m.cores?.map((x: number) => fmt(x, 0) + "%").join(" · ")}
        </p>
        <p>
          GPU {fmt(m.gpu, 0)}%　温度 {fmt(m.temp, 1)} °C
        </p>
        <b>
          目标 {a.has_target ? a.armor_id : "—"}　
          {colors.size === 1 ? color([...colors][0]) : "—"}
        </b>
        <p>
          Yaw {fmt(i.yaw, 3)} rad　{fmt(i.yaw_rate, 3)} rad/s
          <br />
          Pitch {fmt(i.pitch, 3)} rad　{fmt(i.pitch_rate, 3)} rad/s
        </p>
        <table>
          <thead>
            <tr>
              {["任务", "Last ms", "Avg ms", "Last Hz", "Avg Hz"].map((k) => (
                <th key={k}>{k}</th>
              ))}
            </tr>
          </thead>
          <tbody>
            {s[9]?.v.entries.map((v: Data) => (
              <tr key={v.name}>
                <td>{v.name}</td>
                {["last_ms", "avg_ms", "last_hz", "avg_hz"].map((k) => (
                  <td key={k}>{fmt(v[k])}</td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </aside>
    </div>
  );
}
function Login({ done }: { done: () => void }) {
  const [msg, set] = useState("");
  return (
    <form
      className="login"
      onSubmit={async (e) => {
        e.preventDefault();
        sessionStorage.nvToken = String(
          new FormData(e.currentTarget).get("token"),
        ).trim();
        try {
          await request("recordings");
          done();
        } catch (e) {
          sessionStorage.removeItem("nvToken");
          set(String(e));
        }
      }}
    >
      <Aperture size={34} />
      <h2>NE Vision</h2>
      <p>输入守护进程访问令牌</p>
      <input name="token" type="password" required autoFocus />
      <button className="on">连接工作台</button>
      <p>{msg}</p>
      <small>令牌文件　~/.config/ne-vision/token</small>
    </form>
  );
}
function App() {
  const [theme, setTheme] = useState(
    () => localStorage.getItem("nvTheme") || "mocha",
  );
  useEffect(() => {
    document.documentElement.dataset.theme = theme;
    localStorage.setItem("nvTheme", theme);
  }, [theme]);
  const [auth, login] = useState(!!token()),
    [checking, setChecking] = useState(!token()),
    [ws, setWs] = useState(false),
    [h, status] = useState<Data>({}),
    [lines, log] = useState<Data[]>([]),
    [panel, open] = useState(""),
    [tab, select] = useState("综合"),
    [err, error] = useState("");
  const live = useRef<BufferSet>({}),
    [rev, tick] = useState(0),
    [list, items] = useState<Data[]>([]),
    [key, choose] = useState(""),
    [frames, load] = useState<bigint[]>([]),
    [index, seek] = useState(0),
    [play, run] = useState(true),
    [speed, rate] = useState(1),
    [windowSec, setWindow] = useState(15),
    [tol, tolerance] = useState(80),
    [cursor, hover] = useState(0n);
  const [replay, show] = useState<BufferSet>({}),
    [history, curves] = useState<BufferSet>({});
  const [paused, freeze] = useState(0n);
  const [held, hold] = useState<BufferSet>();
  const refresh = () =>
    api("recordings")
      .then((v: Data[]) => items(v.filter((m) => m.finalized)))
      .catch((e) => error(String(e)));
  useEffect(() => {
    if (auth) return;
    request("recordings")
      .then(() => login(true))
      .catch(() => {})
      .finally(() => setChecking(false));
  }, []);
  useEffect(() => {
    if (!auth) return;
    let active = true,
      socket: WebSocket,
      retry = 0,
      dirty = false;
    function connect() {
      socket = new WebSocket(
        (location.protocol === "https:" ? "wss://" : "ws://") +
          location.host +
          "/ws",
      );
      socket.binaryType = "arraybuffer";
      socket.onopen = () => {
        if (token()) socket.send(token());
        live.current = {};
        log([]);
      };
      socket.onmessage = (e) => {
        if (typeof e.data === "string") {
          const data = JSON.parse(e.data);
          setWs(true);
          status(data);
          if (data.logs.length)
            log((old) => old.concat(data.logs).slice(-3000));
          if (!data.online) live.current = {};
        } else {
          parse(e.data, live.current);
          dirty = true;
        }
      };
      socket.onclose = (e) => {
        setWs(false);
        if (e.code === 1008) {
          login(false);
          return;
        }
        if (active) retry = window.setTimeout(connect, 1200);
      };
    }
    connect();
    refresh();
    let raf = 0;
    const frame = () => {
      if (dirty) {
        tick((x) => x + 1);
        dirty = false;
      }
      if (active) raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    const report = (e: PromiseRejectionEvent) => error(String(e.reason));
    window.addEventListener("unhandledrejection", report);
    return () => {
      active = false;
      socket.close();
      cancelAnimationFrame(raf);
      clearTimeout(retry);
      window.removeEventListener("unhandledrejection", report);
    };
  }, [auth]);
  useEffect(() => {
    if (auth) refresh();
  }, [h.recording]);
  const url = "recordings/" + key;
  useEffect(() => {
    let ok = true;
    run(!key);
    freeze(0n);
    seek(0);
    load([]);
    show({});
    curves({});
    hover(0n);
    if (key)
      api(url + "/summary").then((j) => {
        if (ok) load(j.frames.map(BigInt));
      });
    return () => {
      ok = false;
    };
  }, [key]);
  const selected = frames[index] || 0n;
  const playbackClock = useRef({ wall: 0, stamp: 0n });
  useEffect(() => {
    playbackClock.current = { wall: performance.now(), stamp: selected };
  }, [key, play, speed, frames]);
  useEffect(() => {
    if (!key || !selected) return;
    let ok = true;
    request(url + "/seek?mono_ns=" + selected + "&tolerance_ms=" + tol)
      .then((r) => r.arrayBuffer())
      .then((b) => {
        if (!ok) return;
        const d: BufferSet = {};
        parse(b, d);
        show(d);
      });
    return () => {
      ok = false;
    };
  }, [selected, tol, key]);
  const bucket = selected / 2000000000n;
  useEffect(() => {
    if (!key || !frames.length) return;
    let ok = true;
    const from = windowSec
      ? bucket * 2000000000n - BigInt(windowSec) * 1000000000n
      : frames[0] - 1000000000n;
    const end = windowSec ? (bucket + 1n) * 2000000000n : frames.at(-1)!;
    request(url + "/curves?start=" + from + "&end=" + end)
      .then((r) => r.arrayBuffer())
      .then((b) => {
        if (ok) {
          const d = {};
          parse(b, d);
          curves(d);
        }
      });
    return () => {
      ok = false;
    };
  }, [windowSec, windowSec ? bucket : 0n, frames, key]);
  useEffect(() => {
    if (!key || !play || !frames.length) return;
    if (index >= frames.length - 1) {
      run(false);
      return;
    }
    if (replay[2]?.[0]?.t !== selected) return;
    const clock = playbackClock.current;
    const due =
      clock.wall + (sec(frames[index + 1] - clock.stamp) * 1000) / speed;
    const timer = setTimeout(
      () => seek(index + 1),
      Math.max(0, due - performance.now()),
    );
    return () => clearTimeout(timer);
  }, [key, index, play, speed, frames, replay]);
  if (checking) return null;
  if (!auth) return <Login done={() => login(true)} />;
  const data = key ? replay : !play && held ? held : ws ? live.current : {};
  const stamps = key ? frames : (data[2] || []).map((p) => p.t);
  const base = stamps[0] || 0n,
    end = stamps.at(-1) || 0n;
  const t = key
    ? data[2]?.[0]?.t || selected
    : play
      ? end || data[7]?.at(-1)?.t || 0n
      : paused;
  const s = sample(data, t, tol);
  const aim = s[5]?.v,
    our = s[8]?.v.our_color || s[3]?.v.our_color;
  const current = list.find((m) => m.id === key);
  const dt = delta(s);
  const pos = key
    ? index
    : play
      ? stamps.length - 1
      : stamps.findIndex((v) => v >= paused);
  function capture() {
    hold(
      Object.fromEntries(
        Object.entries(live.current).map(([k, v]) => [k, v.slice()]),
      ),
    );
  }
  function jump(i: number) {
    if (!key && play) capture();
    i = Math.max(0, Math.min(stamps.length - 1, i));
    run(false);
    if (key) seek(i);
    else freeze(stamps[i] || 0n);
  }
  function jumpTo(t: bigint) {
    const i = stamps.findIndex((v) => v >= t);
    jump(i < 0 ? stamps.length - 1 : i);
  }
  function toggle() {
    if (!key) {
      if (play) capture();
      freeze(t);
    } else if (index === frames.length - 1) seek(0);
    run(!play);
  }
  const control = (a: string) => api("process/" + a, "POST");
  const start = key ? base : data[1]?.[0]?.t || base;
  return (
    <main data-tab={tab}>
      <div className="bar">
        <div className="actions">
          <div className="brand">
            <Aperture />
            <div>
              NE <strong>VISION</strong>
              <small>
                <i className={ws && h.online ? "lit" : ""} />
                {h.adapter || "离线"}
              </small>
            </div>
          </div>
          {Array.isArray(h.artifacts) && h.artifacts.length > 1 && (
            <select
              className="artifact-select"
              aria-label="编译产物"
              title="选择要启动的编译产物"
              disabled={!ws || h.running || h.external}
              value={h.selected_artifact || ""}
              onChange={(e) =>
                api("adapter", "POST", { id: e.target.value }).catch((err) =>
                  error(String(err)),
                )
              }
            >
              {h.artifacts.map((a: Data) => (
                <option key={a.id} value={a.id}>
                  {a.label}
                </option>
              ))}
            </select>
          )}
          <button
            title={h.control_reason || (h.running ? "停止" : "启动")}
            disabled={!ws || (h.running ? !h.can_stop : !h.can_start)}
            onClick={() => control(h.running ? "stop" : "start")}
          >
            <Power />
            {h.running ? "停止" : "启动"}
          </button>
          <button
            title={h.control_reason || "重启"}
            disabled={!ws || !h.can_restart}
            onClick={() => control("restart")}
          >
            <RefreshCw />
            <span>重启</span>
          </button>
          {h.nav_serial_running && !h.can_start && !h.running && (
            <small className="serial-tag" title={h.control_reason || ""}>
              导航串口运行中 · 含串口程序禁用
            </small>
          )}
          <button
            className={h.recording ? "rec" : ""}
            disabled={!ws}
            onClick={() =>
              api("record/" + (h.recording ? "stop" : "start"), "POST")
            }
          >
            <Circle fill="currentColor" />
            {h.recording
              ? "停止 " +
                time(h.record.duration) +
                " " +
                fmt(h.record.size / 1e6, 1) +
                "M"
              : "录制"}
          </button>
          <button title="日志" onClick={() => open("log")}>
            <Terminal />
            <span>日志</span>
          </button>
          <button title="设置" onClick={() => open("config")}>
            <Settings />
            <span>设置</span>
          </button>
        </div>
        <div className="pills">
          <span>
            我方颜色 <b className={our}>{color(our)}</b>
          </span>
          <span>
            目标距离 <b>{fmt(aim?.has_target ? aim.model_dis : null)}</b> m
          </span>
          <span>
            目标角速度 <b>{fmt(aim?.has_target ? aim.model_omega : null)}</b>{" "}
            rad/s
          </span>
        </div>
        <div className="right-tools">
          <select
            className="theme-select"
            aria-label="Catppuccin 主题"
            value={theme}
            onChange={(e) => setTheme(e.target.value)}
          >
            <option value="mocha">Mocha</option>
            <option value="macchiato">Macchiato</option>
            <option value="frappe">Frappé</option>
            <option value="latte">Latte</option>
          </select>
          <Detail s={s} h={h} />
        </div>
      </div>
      <nav className="tabs">
        {["综合", "图像", "观测", "曲线"].map((n) => (
          <button
            key={n}
            className={tab === n ? "on" : ""}
            onClick={() => select(n)}
          >
            {n}
          </button>
        ))}
      </nav>
      <div className="workspace">
        <View s={s} theme={theme} />
        <Splitter name="columns" />
        <View image s={s} theme={theme} />
        <Splitter name="rows" />
        <Curves
          rows={key ? history : data}
          t={t}
          origin={start}
          windowSec={windowSec}
          setWindow={setWindow}
          hover={hover}
          onSeek={jumpTo}
          rev={key ? 0 : Math.floor(rev / 3)}
          theme={theme}
        />
      </div>
      <div className="timeline">
        <div className="tools">
          <button
            className={!key ? "on" : ""}
            onClick={() => {
              choose("");
              run(true);
            }}
          >
            LIVE
          </button>
          <select
            value={key}
            onFocus={refresh}
            onChange={(e) => choose(e.target.value)}
          >
            <option value="">回放 · 选择录制</option>
            {list.map((m) => (
              <option key={m.id} value={m.id}>
                {m.id} · {time(m.duration)}
              </option>
            ))}
          </select>
          <button title="上一帧" onClick={() => jump(pos - 1)}>
            <StepBack />
          </button>
          <button title="播放 / 暂停" onClick={toggle}>
            {play ? <Pause /> : <Play />}
          </button>
          <button title="下一帧" onClick={() => jump(pos + 1)}>
            <StepForward />
          </button>
          {key && (
            <>
              <select value={speed} onChange={(e) => rate(+e.target.value)}>
                {[0.25, 0.5, 1, 1.5, 2].map((v) => (
                  <option value={v} key={v}>
                    {v}×
                  </option>
                ))}
              </select>
              <button
                title="锁定 / 解锁"
                onClick={() =>
                  api(url + "/lock?locked=" + !current?.locked, "POST").then(
                    refresh,
                  )
                }
              >
                {current?.locked ? <Lock /> : <Unlock />}
              </button>
              <button
                title="下载数据"
                onClick={() => download(url + "/download", key + ".nvrec")}
              >
                <Download />
              </button>
              <button
                title="配置快照"
                onClick={() => download(url + "/snapshot", key + ".json")}
              >
                快照
              </button>
              <button
                title="删除录制"
                disabled={current?.locked}
                onClick={async () => {
                  if (confirm("永久删除 " + key + "？")) {
                    await api(url, "DELETE");
                    choose("");
                    refresh();
                  }
                }}
              >
                <Trash2 />
              </button>
            </>
          )}
          <div className="scrub">
            <input
              type="range"
              min={0}
              max={Math.max(0, stamps.length - 1)}
              value={Math.max(0, pos)}
              onChange={(e) => jump(+e.target.value)}
            />
            {cursor >= base && cursor <= end && end > base && (
              <i
                style={{
                  left: (100 * sec(cursor - base)) / sec(end - base) + "%",
                }}
              />
            )}
          </div>
          <code>
            {time(Math.max(0, sec((cursor || t) - base)))} /{" "}
            {time(sec(end - base))}
          </code>
        </div>
        <div className="strip">
          <i className={ws ? "lit" : ""} />
          {ws ? "WS 已连接" : "正在重连"} ·{" "}
          {h.external ? "外部进程" : h.running ? "进程运行中" : "进程已停止"}
          <span className="spacer" />
          {h.fps || 0} FPS　Δ {dt.length ? fmt(Math.max(...dt), 1) : "—"}{" "}
          ms　容差
          <select value={tol} onChange={(e) => tolerance(+e.target.value)}>
            {[0, 5, 10, 20, 40, 80, 150, 300].map((n) => (
              <option key={n} value={n}>
                {n} ms
              </option>
            ))}
          </select>
          可用 {gb(h.metrics?.free)}
        </div>
      </div>
      {panel === "log" && <Logs lines={lines} close={() => open("")} />}
      {panel === "config" && (
        <SettingsPanel
          sim={h.adapter?.includes("_gd")}
          ros2={String(h.selected_artifact || h.adapter || "").includes("ros2")}
          files={h.config_files}
          canRestart={!!h.can_restart}
          close={() => open("")}
        />
      )}
      {err && (
        <button className="error" onClick={() => error("")}>
          {err}　×
        </button>
      )}
    </main>
  );
}
createRoot(document.getElementById("root")!).render(<App />);
