import { Splitter } from "./Splitter";
import { useEffect, useRef, useState } from "react";
import { X, Terminal, Settings, Download } from "lucide-react";
import { api, download, type Data } from "./stream";
export function Logs({ lines, close }: { lines: Data[]; close: () => void }) {
  const [query, setQuery] = useState(""),
    [level, setLevel] = useState("全部"),
    [scroll, toggle] = useState(true),
    [since, clear] = useState(0);
  const list = useRef<HTMLDivElement>(null);
  useEffect(() => {
    if (scroll) list.current!.scrollTop = list.current!.scrollHeight;
  }, [lines, scroll, level, query]);
  return (
    <div className="shade">
      <section className="drawer">
        <Splitter name="logs" />
        <header>
          <Terminal />
          进程日志 <span className="spacer" />
          <button onClick={close}>
            <X />
          </button>
        </header>
        <div className="tools">
          <select value={level} onChange={(e) => setLevel(e.target.value)}>
            {["全部", "TRACE", "DEBUG", "INFO", "WARN", "ERROR"].map((x) => (
              <option key={x}>{x}</option>
            ))}
          </select>
          <input
            type="search"
            placeholder="搜索关键字"
            value={query}
            onChange={(e) => setQuery(e.target.value)}
          />
          <label>
            <input
              type="checkbox"
              checked={scroll}
              onChange={() => toggle(!scroll)}
            />
            自动滚动
          </label>
          <button onClick={() => clear(lines.at(-1)?.id || 0)}>清屏</button>
          <button onClick={() => download("logs", "vision.log")}>
            <Download />
            下载
          </button>
        </div>
        <div ref={list} className="lines">
          {lines
            .filter(
              (l) =>
                l.id > since &&
                (level === "全部" || level === l.level) &&
                l.text.toLowerCase().includes(query.toLowerCase()),
            )
            .map((l) => (
              <div key={l.id}>
                <small>{l.time}</small> <b className={l.level}>{l.level}</b>{" "}
                {l.text}
              </div>
            ))}
        </div>
      </section>
    </div>
  );
}
function Group({
  spec,
  data,
  change,
}: {
  spec: Data;
  data: Data;
  change: (d: Data) => void;
}) {
  return (
    <>
      {Object.keys(spec).map((k) => {
        const f = spec[k],
          v = data[k],
          update = (x: any) => change({ ...data, [k]: x }),
          num = ["float", "int"].includes(f.type);
        if (f.children)
          return (
            <details className="group" key={k}>
              <summary>
                {f.label} <small>{k}</small>
              </summary>
              <Group spec={f.children} data={v} change={update} />
            </details>
          );
        return (
          <label className="field" key={k}>
            <span>
              {f.label} <small>{k}</small>
              {f.hint !== f.label && <em>{f.hint}</em>}
            </span>
            {f.options ? (
              <select
                value={v}
                onChange={(e) => update(num ? +e.target.value : e.target.value)}
              >
                {f.options.map((x: string) => (
                  <option key={x}>{x}</option>
                ))}
              </select>
            ) : f.type === "bool" ? (
              <input type="checkbox" checked={v} onChange={() => update(!v)} />
            ) : f.type === "list" ? (
              <textarea
                value={v.join("\n")}
                placeholder="每行一个参数"
                onChange={(e) =>
                  update(e.target.value ? e.target.value.split("\n") : [])
                }
              />
            ) : (
              <input
                type={num ? "number" : "text"}
                step={f.type === "int" ? 1 : "any"}
                min={f.min ?? undefined}
                max={f.max ?? undefined}
                value={v}
                onChange={(e) =>
                  update(
                    num && e.target.value !== ""
                      ? Number(e.target.value)
                      : e.target.value,
                  )
                }
              />
            )}
          </label>
        );
      })}
    </>
  );
}
const categories: Data = {
  vision_ros2: "ROS 2 自瞄",
  config: "视觉参数",
  hardware: "硬件驱动",
  config_sim: "仿真参数",
  daemon: "守护进程与网站设置",
};
function diff(a: any, b: any): number {
  return a && typeof a === "object"
    ? Object.keys({ ...a, ...b }).reduce((n, k) => n + diff(a[k], b[k]), 0)
    : +(a !== b);
}
export function SettingsPanel({
  close,
  sim,
  ros2 = false,
  files,
  canRestart = true,
}: {
  close: () => void;
  sim: boolean;
  ros2?: boolean;
  files?: string[];
  canRestart?: boolean;
}) {
  const visibleKeys = Object.keys(categories).filter(
    (k) => !files || files.includes(k),
  );
  const initial =
    ros2 && visibleKeys.includes("vision_ros2")
      ? "vision_ros2"
      : sim && visibleKeys.includes("config_sim")
        ? "config_sim"
        : visibleKeys[0] || "config";
  const [name, setName] = useState(initial),
    [doc, setDoc] = useState<Data>(),
    [value, setValue] = useState<Data>({}),
    [raw, setRaw] = useState(""),
    [edit, mode] = useState(true),
    [boot, setBoot] = useState<Data>(),
    [msg, setMsg] = useState("");
  const count = doc ? (edit ? +(raw !== doc.raw) : diff(doc.data, value)) : 0;
  const discard = () => !count || confirm("放弃当前未保存的修改？");
  function reset(d: Data) {
    setDoc(d);
    setRaw(d.raw);
    setValue(d.data);
  }
  useEffect(() => {
    let current = true;
    setDoc(undefined);
    setMsg("");
    mode(true);
    api("config/" + name)
      .then((d) => {
        if (current) reset(d);
      })
      .catch((e) => {
        if (current) setMsg(String(e));
      });
    if (name === "daemon") api("boot").then(setBoot);
    return () => {
      current = false;
    };
  }, [name]);
  async function save(restart: boolean) {
    try {
      await api("config/" + name, "PUT", {
        revision: doc!.revision,
        ...(edit ? { raw } : { data: value }),
      });
      reset(await api("config/" + name));
      if (restart) await api("process/restart", "POST");
      setMsg(name === "daemon" ? "已保存，重启网站后生效" : "已保存并备份");
    } catch (e) {
      setMsg(String(e));
    }
  }
  return (
    <div className="shade">
      <section className="modal">
        <header>
          <Settings />
          参数配置 <small>{count} 项未保存</small>
          <span className="spacer" />
          <button
            onClick={() => {
              if (discard()) close();
            }}
          >
            <X />
          </button>
        </header>
        <div className="settings">
          <nav>
            {visibleKeys.map((k) => (
              <button
                key={k}
                className={k === name ? "on" : ""}
                onClick={() => {
                  if (discard()) setName(k);
                }}
              >
                {categories[k]}
              </button>
            ))}
          </nav>
          <Splitter name="categories" />
          <article>
            {doc && (
              <>
                <div className="tools">
                  <b>{name}.yaml</b>
                  <span className="spacer" />
                  <button
                    onClick={() => {
                      if (discard()) {
                        reset(doc);
                        mode(!edit);
                      }
                    }}
                  >
                    {edit ? "表单模式" : "配置文件"}
                  </button>
                </div>
                {name === "daemon" && boot && (
                  <label className="field">
                    开机自启动{" "}
                    {boot.supported ? (
                      <input
                        type="checkbox"
                        checked={boot.enabled}
                        onChange={() => {
                          if (confirm("更改 Linux 用户服务的自启动状态？"))
                            api("boot/" + !boot.enabled, "POST")
                              .then(setBoot)
                              .catch((e) => setMsg(String(e)));
                        }}
                      />
                    ) : (
                      <small>仅支持 Linux systemd</small>
                    )}
                  </label>
                )}
                {edit ? (
                  <textarea
                    className="raw"
                    spellCheck={false}
                    value={raw}
                    onChange={(e) => setRaw(e.target.value)}
                  />
                ) : (
                  <Group spec={doc.schema} data={value} change={setValue} />
                )}
              </>
            )}
          </article>
        </div>
        <footer>
          {msg}
          <span className="spacer" />
          <button disabled={!count} onClick={() => reset(doc!)}>
            撤销
          </button>
          <button className="on" disabled={!count} onClick={() => save(false)}>
            保存
          </button>
          {name !== "daemon" && (
            <button
              disabled={!count || !canRestart}
              title={canRestart ? "" : "当前不允许重启视觉"}
              onClick={() => save(true)}
            >
              保存并重启视觉
            </button>
          )}
        </footer>
      </section>
    </div>
  );
}
