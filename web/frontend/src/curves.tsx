import { useCallback, useEffect, useRef, useState } from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";
import {
  Activity,
  Crosshair,
  Hand,
  HelpCircle,
  RotateCcw,
  SlidersHorizontal,
  ZoomIn,
} from "lucide-react";
import { type BufferSet, type Data, sec } from "./stream";

const groups = [
  ["IMU", "yaw", "pitch", "big_to_small_yaw"],
  [
    "Tracker 3D",
    "model_yaw",
    "model_dis",
    "model_omega",
    // === [AI实现] 开始 ===
    "imm_phase",
    "imm_mu0",
    "imm_mu1",
    "imm_mu2",
    "model_nis",
    "motion_cov_std",
    // === [AI实现] 结束 ===
    "r1",
    "r2",
    "z1",
    "z2",
    "z3",
  ],
  [
    "Planner",
    "yaw_des",
    "pitch_des",
    "yaw_ref",
    "pitch_ref",
    "yaw_v_ref",
    "pitch_v_ref",
  ],
  ["火控边界", "yaw_min", "yaw_max", "pitch_min", "pitch_max"],
];
const fields = groups.flatMap((g) => g.slice(1));
const trackerFields = new Set(groups[1].slice(1));
const fieldIndex = new Map(fields.map((f, i) => [f, i]));
const palette = [
  "#89dceb",
  "#94e2d5",
  "#cba6f7",
  "#fab387",
  "#f38ba8",
  "#a6e3a1",
  "#f9e2af",
  "#89b4fa",
  "#f5c2e7",
  "#b4befe",
];
const color = (i: number) => palette[(i * 3 + Math.floor(i / 10)) % 10];
const presetWindows = [2, 5, 10, 15, 30, 60, 0];

function values(k: number, v: Data) {
  if (k !== 6) return v;
  const a = { ...v };
  for (const [key, offset, sign] of [
    ["yaw_min", "yaw_right", -1],
    ["yaw_max", "yaw_left", 1],
    ["pitch_min", "pitch_down", -1],
    ["pitch_max", "pitch_up", 1],
  ] as const) {
    const x = v[offset + "_offset"],
      r = v[key.split("_")[0] + "_ref"];
    a[key] =
      v.valid && Number.isFinite(x) && Number.isFinite(r) ? r + sign * x : null;
  }
  return a;
}

const round3 = (v: number) => Math.round(v * 1000) / 1000;
const fmtVal = (v: number | null | undefined) =>
  typeof v === "number" && Number.isFinite(v) ? v.toFixed(3) : "—";

// 通道时间戳可能交错，在当前索引附近寻找最近的有效值，保证十字准星读数连续。
function nearestVal(
  arr: ArrayLike<number | null | undefined> | undefined,
  idx: number,
  radius = 6,
): number | null {
  if (!arr || idx < 0 || idx >= arr.length) return null;
  const direct = arr[idx];
  if (typeof direct === "number" && Number.isFinite(direct)) return direct;
  for (let d = 1; d <= radius; d++) {
    const l = idx - d >= 0 ? arr[idx - d] : undefined;
    if (typeof l === "number" && Number.isFinite(l)) return l;
    const r = idx + d < arr.length ? arr[idx + d] : undefined;
    if (typeof r === "number" && Number.isFinite(r)) return r;
  }
  return null;
}

// 获取当前内存缓冲的起止时间（秒，相对 origin），用于底部 VOFA 范围滑条。
function bufferBounds(rows: BufferSet, origin: bigint, liveT: bigint): [number, number] {
  let lo = Infinity;
  let hi = -Infinity;
  for (const k of [5, 6, 7]) {
    const arr = rows[k];
    if (!arr || !arr.length) continue;
    const first = sec(arr[0].t - origin);
    const last = sec(arr[arr.length - 1].t - origin);
    if (first < lo) lo = first;
    if (last > hi) hi = last;
  }
  const liveSec = liveT ? sec(liveT - origin) : 0;
  if (!Number.isFinite(lo)) lo = Math.max(0, liveSec - 15);
  if (!Number.isFinite(hi)) hi = liveSec;
  if (liveSec > hi) hi = liveSec;
  if (hi - lo < 0.2) lo = hi - 0.2;
  return [lo, hi];
}

export function Curves({
  rows,
  t,
  origin,
  windowSec,
  setWindow,
  hover,
  onSeek,
  rev,
  theme = "mocha",
}: {
  rows: BufferSet;
  t: bigint;
  origin: bigint;
  windowSec: number;
  setWindow: (n: number) => void;
  hover: (t: bigint) => void;
  onSeek: (t: bigint) => void;
  rev: number;
  theme?: string;
}) {
  const root = useRef<HTMLDivElement>(null);
  const plot = useRef<uPlot | null>(null);
  const tipRef = useRef<HTMLDivElement>(null);
  const boxRef = useRef<HTMLDivElement>(null);
  const trackRef = useRef<HTMLDivElement>(null);
  const fillRef = useRef<HTMLDivElement>(null);
  const leftDotRef = useRef<HTMLDivElement>(null);
  const midDotRef = useRef<HTMLDivElement>(null);
  const rightDotRef = useRef<HTMLDivElement>(null);
  const spanLabelRef = useRef<HTMLSpanElement>(null);
  const valEls = useRef<Record<string, HTMLSpanElement | null>>({});
  const latestVals = useRef<Record<string, number | null>>({});

  const [selected, setSelected] = useState<string[]>(() =>
    JSON.parse(
      localStorage.getItem("nvLines") ||
        '["yaw","pitch","model_omega","yaw_ref"]',
    ),
  );
  const [muted, setMuted] = useState<string[]>([]);
  const [auto, setAuto] = useState(true);
  const [min, setMin] = useState(-2);
  const [max, setMax] = useState(2);
  const [follow, setFollow] = useState(true);
  // Y 轴左键工具手模式：pan（上下平移）或 zoom（上下缩放），彻底分开避免误操作。
  const [yTool, setYTool] = useState<"pan" | "zoom">("pan");
  const [customSpan, setCustomSpan] = useState<number | null>(null);

  const view = useRef({
    follow: true,
    xSpan: windowSec,
    xEnd: 0,
    xMin: 0,
    xMax: 15,
    bufMin: 0,
    bufMax: 15,
    autoY: true,
    yMin: -2,
    yMax: 2,
    yTool: "pan" as "pan" | "zoom",
    hovering: false,
    dragging: false,
  });
  const latestProps = useRef({
    rows,
    t,
    origin,
    selected,
    muted,
    hover,
    onSeek,
    setWindow,
  });
  latestProps.current = {
    rows,
    t,
    origin,
    selected,
    muted,
    hover,
    onSeek,
    setWindow,
  };

  // 将最新值直接刷入图例 DOM，避免 60fps 触发 React 重渲染。
  const paintLegendLatest = useCallback(() => {
    for (const f of latestProps.current.selected) {
      const el = valEls.current[f];
      if (el) el.textContent = fmtVal(latestVals.current[f]);
    }
  }, []);

  // 将底部 VOFA 风格三手柄水平滑条位置直接同步到 DOM。
  const paintVofaSlider = useCallback(() => {
    const v = view.current;
    const total = Math.max(0.2, v.bufMax - v.bufMin);
    const lPct = Math.max(
      0,
      Math.min(100, ((v.xMin - v.bufMin) / total) * 100),
    );
    const rPct = Math.max(
      lPct,
      Math.min(100, ((v.xMax - v.bufMin) / total) * 100),
    );
    const mPct = (lPct + rPct) / 2;
    if (fillRef.current) {
      fillRef.current.style.left = `${lPct}%`;
      fillRef.current.style.width = `${Math.max(0.8, rPct - lPct)}%`;
    }
    if (leftDotRef.current) leftDotRef.current.style.left = `${lPct}%`;
    if (midDotRef.current) midDotRef.current.style.left = `${mPct}%`;
    if (rightDotRef.current) rightDotRef.current.style.left = `${rPct}%`;
    if (spanLabelRef.current) {
      const sp = v.xMax - v.xMin;
      spanLabelRef.current.textContent =
        sp >= 1 ? `${sp.toFixed(1)}s` : `${Math.round(sp * 1000)}ms`;
    }
  }, []);

  // 按当前视口 [xMin, xMax] 从缓冲中提取数据并刷新 uPlot。
  const syncPlotData = useCallback(() => {
    const chart = plot.current;
    const { rows: curRows, t: curT, origin: curOrigin } = latestProps.current;
    if (!chart || !curT) return;

    const v = view.current;
    const [bufMin, bufMax] = bufferBounds(curRows, curOrigin, curT);
    v.bufMin = bufMin;
    v.bufMax = bufMax;

    const liveEndSec = sec(curT - curOrigin);
    const rightSec = v.follow ? liveEndSec : v.xEnd;
    const span = v.xSpan;
    const leftSec = span > 0 ? rightSec - span : bufMin;

    const padNs =
      span > 0 ? BigInt(Math.round(Math.min(span * 0.15, 2) * 1e9)) : 0n;
    const minT =
      span > 0
        ? curOrigin + BigInt(Math.round(leftSec * 1e9)) - padNs
        : 0n;
    const maxT = v.follow
      ? curT
      : curOrigin + BigInt(Math.round(rightSec * 1e9)) + padNs;

    const data = new Map<bigint, Data>();
    for (const k of [5, 6, 7]) {
      const arr = curRows[k];
      if (!arr || !arr.length) continue;
      for (let i = arr.length - 1; i >= 0; i--) {
        const item = arr[i];
        if (item.t > maxT) continue;
        if (span > 0 && item.t < minT) break;
        data.set(item.t, { ...data.get(item.t), ...values(k, item.v) });
      }
    }

    const keys = [...data.keys()].sort((a, b) => Number(a - b));
    const xs = keys.map((x) => sec(x - curOrigin));
    const nextLatest: Record<string, number | null> = {};
    const series = fields.map((f) => {
      let last: number | null = null;
      const col = keys.map((x) => {
        const row = data.get(x)!;
        if (f in row) {
          const val = row[f] ?? null;
          if (typeof val === "number" && Number.isFinite(val)) last = val;
          return val;
        }
        if (trackerFields.has(f) && "has_target" in row) return null;
        return undefined;
      });
      nextLatest[f] = last;
      return col;
    });
    latestVals.current = nextLatest;

    chart.setData([xs, ...series] as uPlot.AlignedData, false);

    const xMin =
      span > 0 ? rightSec - span : Math.min(xs[0] ?? bufMin, rightSec - 0.01);
    const xMax = Math.max(rightSec, xMin + 0.01);
    v.xMin = xMin;
    v.xMax = xMax;
    chart.setScale("x", { min: xMin, max: xMax });

    if (!v.autoY && v.yMin < v.yMax) {
      chart.setScale("y", { min: v.yMin, max: v.yMax });
    } else {
      let dMin = Infinity;
      let dMax = -Infinity;
      const activeSet = new Set(
        latestProps.current.selected.filter(
          (f) => !latestProps.current.muted.includes(f),
        ),
      );
      for (let sIdx = 0; sIdx < fields.length; sIdx++) {
        if (!activeSet.has(fields[sIdx])) continue;
        const col = series[sIdx];
        for (let j = 0; j < col.length; j++) {
          const xVal = xs[j];
          if (xVal < xMin || xVal > xMax) continue;
          const yVal = col[j];
          if (typeof yVal === "number" && Number.isFinite(yVal)) {
            if (yVal < dMin) dMin = yVal;
            if (yVal > dMax) dMax = yVal;
          }
        }
      }
      if (Number.isFinite(dMin) && Number.isFinite(dMax)) {
        if (dMin === dMax) {
          chart.setScale("y", { min: dMin - 0.5, max: dMax + 0.5 });
        } else {
          const pad = (dMax - dMin) * 0.1;
          chart.setScale("y", { min: dMin - pad, max: dMax + pad });
        }
      } else {
        chart.setScale("y", { min: -1, max: 1 });
      }
    }

    paintVofaSlider();
    if (!v.hovering) paintLegendLatest();
  }, [paintLegendLatest, paintVofaSlider]);

  // 仅在主题变更时重建 uPlot 实例，切换通道零销毁重建。
  useEffect(() => {
    const el = root.current!;
    const cs = getComputedStyle(document.documentElement);
    const subtext = cs.getPropertyValue("--ctp-subtext0").trim() || "#a6adc8";
    const gridStroke = cs.getPropertyValue("--ctp-surface0").trim() || "#313244";
    const zeroStroke = cs.getPropertyValue("--ctp-overlay0").trim() || "#6c7086";

    const axes: uPlot.Axis[] = [
      {
        size: 24,
        stroke: subtext,
        font: "11px monospace",
        grid: { stroke: gridStroke, width: 1 },
        ticks: { stroke: gridStroke, size: 4 },
        values: (_u, vals) => vals.map((v) => v.toFixed(v % 1 === 0 ? 0 : 1) + "s"),
      },
      {
        size: 56,
        stroke: subtext,
        font: "11px monospace",
        grid: { stroke: gridStroke, width: 1 },
        ticks: { stroke: gridStroke, size: 4 },
      },
    ];

    const chart = (plot.current = new uPlot(
      {
        width: el.clientWidth || 400,
        height: Math.max(80, (el.clientHeight || 150) - 26),
        padding: [10, 14, 0, 0],
        axes,
        legend: { show: false },
        cursor: {
          drag: { x: false, y: false },
          x: true,
          y: true,
          points: {
            size: 6,
            width: 1.5,
          },
        },
        scales: {
          x: { time: false },
          y: {
            auto: false,
            range: [-1, 1],
          },
        },
        hooks: {
          draw: [
            (u) => {
              const yMin = u.scales.y.min;
              const yMax = u.scales.y.max;
              if (
                typeof yMin !== "number" ||
                typeof yMax !== "number" ||
                yMin >= 0 ||
                yMax <= 0
              )
                return;
              const y0 = u.valToPos(0, "y", true);
              if (y0 < u.bbox.top || y0 > u.bbox.top + u.bbox.height) return;
              const ctx = u.ctx;
              ctx.save();
              ctx.strokeStyle = zeroStroke;
              ctx.lineWidth = 1;
              ctx.setLineDash([4, 4]);
              ctx.beginPath();
              ctx.moveTo(u.bbox.left, Math.round(y0) + 0.5);
              ctx.lineTo(u.bbox.left + u.bbox.width, Math.round(y0) + 0.5);
              ctx.stroke();
              ctx.restore();
            },
          ],
          setCursor: [
            (u) => {
              const tip = tipRef.current;
              const idx = u.cursor.idx;
              const left = u.cursor.left ?? -1;
              const top = u.cursor.top ?? -1;
              if (
                idx == null ||
                left < 0 ||
                top < 0 ||
                view.current.dragging ||
                !u.data[0]?.length
              ) {
                view.current.hovering = false;
                if (tip) tip.style.display = "none";
                paintLegendLatest();
                return;
              }
              view.current.hovering = true;
              const xVal = u.data[0][idx];
              const visible = latestProps.current.selected.filter(
                (f) => !latestProps.current.muted.includes(f),
              );

              for (const f of latestProps.current.selected) {
                const sIdx = (fieldIndex.get(f) ?? -1) + 1;
                const val = sIdx > 0 ? nearestVal(u.data[sIdx], idx) : null;
                const valEl = valEls.current[f];
                if (valEl) valEl.textContent = fmtVal(val);
              }

              if (!tip || !visible.length) return;
              let html = `<div class="tip-t">t = ${
                typeof xVal === "number" ? xVal.toFixed(3) : "—"
              } s</div>`;
              for (const f of visible) {
                const fIdx = fieldIndex.get(f) ?? 0;
                const val = nearestVal(u.data[fIdx + 1], idx);
                html += `<div class="tip-row"><i style="background:${color(
                  fIdx,
                )}"></i><span>${f}</span><b>${fmtVal(val)}</b></div>`;
              }
              tip.innerHTML = html;
              tip.style.display = "block";

              const overRect = u.over.getBoundingClientRect();
              const rootRect = el.getBoundingClientRect();
              const cx = overRect.left - rootRect.left + left;
              const cy = overRect.top - rootRect.top + top;
              const tw = tip.offsetWidth || 148;
              const th = tip.offsetHeight || 90;
              const tx =
                cx + 14 + tw > rootRect.width - 6
                  ? Math.max(6, cx - tw - 14)
                  : cx + 14;
              const ty =
                cy + 12 + th > rootRect.height - 6
                  ? Math.max(6, cy - th - 12)
                  : cy + 12;
              tip.style.transform = `translate(${Math.round(tx)}px, ${Math.round(
                ty,
              )}px)`;
            },
          ],
        },
        series: [
          {},
          ...fields.map((f, i) => ({
            label: f,
            stroke: color(i),
            width: 1.75,
            show:
              latestProps.current.selected.includes(f) &&
              !latestProps.current.muted.includes(f),
            spanGaps: true,
            points: { show: false },
          })),
        ],
      },
      undefined,
      el,
    ));

    function position() {
      const x = chart.posToVal(chart.cursor.left ?? 0, "x");
      return Number.isFinite(x)
        ? latestProps.current.origin + BigInt(Math.round(1e9 * x))
        : 0n;
    }

    const applyY = (lo: number, hi: number) => {
      if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi - lo < 1e-4) return;
      const a = round3(lo);
      const b = round3(hi);
      view.current.autoY = false;
      view.current.yMin = a;
      view.current.yMax = b;
      setAuto(false);
      setMin(a);
      setMax(b);
      chart.setScale("y", { min: a, max: b });
    };

    const applyX = (lo: number, hi: number, pauseFollow: boolean) => {
      if (!Number.isFinite(lo) || !Number.isFinite(hi)) return;
      const span = Math.max(0.2, Math.min(300, hi - lo));
      const newEnd = lo + span;
      view.current.xSpan = round3(span);
      if (pauseFollow) {
        view.current.follow = false;
        view.current.xEnd = newEnd;
        setFollow(false);
      }
      setCustomSpan(
        presetWindows.includes(Math.round(span)) &&
          Math.abs(span - Math.round(span)) < 0.05
          ? null
          : round3(span),
      );
      syncPlotData();
    };

    const over = chart.over;

    // 滚轮职责分离：绘图区和 Y 轴区默认仅缩放 Y 轴；底部 X 轴刻度区或 Shift+滚轮仅缩放时间窗。
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const overRect = over.getBoundingClientRect();
      const inXAxis = e.clientY > overRect.bottom;
      const zoomX = inXAxis || e.shiftKey;

      const mag = Math.min(Math.abs(e.deltaY), 120);
      const factor = Math.exp(Math.sign(e.deltaY) * mag * 0.0022);

      if (!zoomX) {
        const yMin = chart.scales.y.min;
        const yMax = chart.scales.y.max;
        if (
          typeof yMin === "number" &&
          typeof yMax === "number" &&
          Number.isFinite(yMin) &&
          Number.isFinite(yMax) &&
          yMax > yMin
        ) {
          const anchor = chart.posToVal(
            Math.max(0, Math.min(overRect.height, e.clientY - overRect.top)),
            "y",
          );
          const mid = Number.isFinite(anchor) ? anchor : (yMin + yMax) / 2;
          applyY(mid - (mid - yMin) * factor, mid + (yMax - mid) * factor);
        }
      } else {
        const xMin = chart.scales.x.min;
        const xMax = chart.scales.x.max;
        if (
          typeof xMin === "number" &&
          typeof xMax === "number" &&
          Number.isFinite(xMin) &&
          Number.isFinite(xMax) &&
          xMax > xMin
        ) {
          const curSpan = xMax - xMin;
          const nextSpan = Math.max(0.2, Math.min(300, curSpan * factor));
          if (view.current.follow) {
            applyX(xMax - nextSpan, xMax, false);
          } else {
            const anchor = chart.posToVal(
              Math.max(0, Math.min(overRect.width, e.clientX - overRect.left)),
              "x",
            );
            const mid = Number.isFinite(anchor) ? anchor : (xMin + xMax) / 2;
            const ratio = (mid - xMin) / curSpan;
            const nMin = mid - nextSpan * ratio;
            applyX(nMin, nMin + nextSpan, true);
          }
        }
      }
    };

    type YDrag = {
      mode: "ypan" | "yzoom";
      y: number;
      anchorVal: number;
      yMin: number;
      yMax: number;
      moved: boolean;
    };
    type BoxDrag = {
      mode: "box";
      x0: number;
      y0: number;
      x1: number;
      y1: number;
    };
    let drag: YDrag | BoxDrag | null = null;

    const onDown = (e: PointerEvent) => {
      const xMin = chart.scales.x.min;
      const xMax = chart.scales.x.max;
      const yMin = chart.scales.y.min;
      const yMax = chart.scales.y.max;
      if (
        typeof xMin !== "number" ||
        typeof xMax !== "number" ||
        typeof yMin !== "number" ||
        typeof yMax !== "number" ||
        xMax <= xMin ||
        yMax <= yMin
      )
        return;

      if (e.button === 0) {
        const overRect = over.getBoundingClientRect();
        const anchor = chart.posToVal(
          Math.max(0, Math.min(overRect.height, e.clientY - overRect.top)),
          "y",
        );
        over.setPointerCapture(e.pointerId);
        // 根据当前工具手严格分离 Y 轴平移与 Y 轴缩放，不干扰水平时间轴。
        drag = {
          mode: view.current.yTool === "zoom" ? "yzoom" : "ypan",
          y: e.clientY,
          anchorVal: Number.isFinite(anchor) ? anchor : (yMin + yMax) / 2,
          yMin,
          yMax,
          moved: false,
        };
      } else if (e.button === 2) {
        e.preventDefault();
        const overRect = over.getBoundingClientRect();
        over.setPointerCapture(e.pointerId);
        view.current.dragging = true;
        if (tipRef.current) tipRef.current.style.display = "none";
        drag = {
          mode: "box",
          x0: e.clientX - overRect.left,
          y0: e.clientY - overRect.top,
          x1: e.clientX - overRect.left,
          y1: e.clientY - overRect.top,
        };
      }
    };

    const onMove = (e: PointerEvent) => {
      if (!drag) return;
      if (drag.mode === "ypan" || drag.mode === "yzoom") {
        const dy = e.clientY - drag.y;
        if (Math.abs(dy) > 4) {
          drag.moved = true;
          view.current.dragging = true;
          if (tipRef.current) tipRef.current.style.display = "none";
        }
        if (!drag.moved) return;

        const h = over.clientHeight || 1;
        if (drag.mode === "ypan") {
          const shiftY = (dy / h) * (drag.yMax - drag.yMin);
          applyY(drag.yMin + shiftY, drag.yMax + shiftY);
        } else {
          // Y 缩放工具手：向上拖放大（缩小量程），向下拖缩小（扩大量程），围绕按下的锚点缩放。
          const factor = Math.exp((dy / Math.max(80, h)) * 3.0);
          const mid = drag.anchorVal;
          applyY(
            mid - (mid - drag.yMin) * factor,
            mid + (drag.yMax - mid) * factor,
          );
        }
      } else if (drag.mode === "box") {
        const overRect = over.getBoundingClientRect();
        const rootRect = el.getBoundingClientRect();
        drag.x1 = Math.max(
          0,
          Math.min(overRect.width, e.clientX - overRect.left),
        );
        drag.y1 = Math.max(
          0,
          Math.min(overRect.height, e.clientY - overRect.top),
        );
        const box = boxRef.current;
        if (box) {
          const left =
            overRect.left - rootRect.left + Math.min(drag.x0, drag.x1);
          const top = overRect.top - rootRect.top + Math.min(drag.y0, drag.y1);
          const width = Math.abs(drag.x1 - drag.x0);
          const height = Math.abs(drag.y1 - drag.y0);
          box.style.display = width > 4 || height > 4 ? "block" : "none";
          box.style.left = `${left}px`;
          box.style.top = `${top}px`;
          box.style.width = `${width}px`;
          box.style.height = `${height}px`;
        }
      }
    };

    const onUp = (e: PointerEvent) => {
      if (!drag) return;
      const cur = drag;
      drag = null;
      view.current.dragging = false;
      if (over.hasPointerCapture(e.pointerId))
        over.releasePointerCapture(e.pointerId);

      if (cur.mode === "ypan" || cur.mode === "yzoom") {
        if (!cur.moved) latestProps.current.onSeek(position());
      } else if (cur.mode === "box") {
        if (boxRef.current) boxRef.current.style.display = "none";
        if (Math.abs(cur.x1 - cur.x0) >= 12 && Math.abs(cur.y1 - cur.y0) >= 12) {
          const bx0 = chart.posToVal(Math.min(cur.x0, cur.x1), "x");
          const bx1 = chart.posToVal(Math.max(cur.x0, cur.x1), "x");
          const byTop = chart.posToVal(Math.min(cur.y0, cur.y1), "y");
          const byBot = chart.posToVal(Math.max(cur.y0, cur.y1), "y");
          if (
            Number.isFinite(bx0) &&
            Number.isFinite(bx1) &&
            bx1 > bx0 &&
            Number.isFinite(byTop) &&
            Number.isFinite(byBot) &&
            byTop > byBot
          ) {
            applyY(byBot, byTop);
            applyX(bx0, bx1, true);
          }
        }
      }
    };

    const onContext = (e: MouseEvent) => e.preventDefault();
    const onDblClick = () => {
      view.current.autoY = true;
      setAuto(true);
      syncPlotData();
    };

    chart.root.addEventListener("wheel", onWheel, { passive: false });
    over.addEventListener("pointerdown", onDown);
    over.addEventListener("pointermove", onMove);
    over.addEventListener("pointerup", onUp);
    over.addEventListener("pointercancel", onUp);
    over.addEventListener("contextmenu", onContext);
    over.addEventListener("dblclick", onDblClick);
    over.onmousemove = () => {
      if (!view.current.dragging) latestProps.current.hover(position());
    };
    over.onmouseleave = () => {
      view.current.hovering = false;
      if (tipRef.current) tipRef.current.style.display = "none";
      paintLegendLatest();
      latestProps.current.hover(0n);
    };

    const obs = new ResizeObserver(() => {
      if (el.clientWidth && el.clientHeight)
        chart.setSize({
          width: el.clientWidth,
          height: Math.max(80, el.clientHeight - 26),
        });
    });
    obs.observe(el);

    return () => {
      chart.root.removeEventListener("wheel", onWheel);
      over.removeEventListener("pointerdown", onDown);
      over.removeEventListener("pointermove", onMove);
      over.removeEventListener("pointerup", onUp);
      over.removeEventListener("pointercancel", onUp);
      over.removeEventListener("contextmenu", onContext);
      over.removeEventListener("dblclick", onDblClick);
      obs.disconnect();
      chart.destroy();
      plot.current = null;
    };
  }, [theme, paintLegendLatest, syncPlotData]);

  // 通道显示/隐藏切换：直接 setSeries，不重建图表。
  useEffect(() => {
    const chart = plot.current;
    if (!chart) return;
    fields.forEach((f, i) => {
      chart.setSeries(i + 1, {
        show: selected.includes(f) && !muted.includes(f),
      });
    });
    syncPlotData();
  }, [selected, muted, syncPlotData]);

  useEffect(() => {
    view.current.yTool = yTool;
  }, [yTool]);

  useEffect(() => {
    view.current.follow = true;
    setFollow(true);
  }, [origin]);

  useEffect(() => {
    view.current.xSpan = windowSec;
    setCustomSpan(null);
    syncPlotData();
  }, [windowSec, syncPlotData]);

  useEffect(() => {
    view.current.autoY = auto;
    view.current.yMin = min;
    view.current.yMax = max;
    view.current.follow = follow;
    if (!follow && !view.current.xEnd && t) {
      view.current.xEnd = sec(t - origin);
    }
    syncPlotData();
  }, [auto, min, max, follow, t, origin, syncPlotData]);

  useEffect(() => {
    syncPlotData();
  }, [rows, rev, origin, t, syncPlotData]);

  // VOFA+ 风格三手柄水平时间轴拖动逻辑（左红点调左边界，中青点/滑条平移，右紫点调右边界并吸附 Auto）。
  const startSliderDrag = (
    kind: "left" | "mid" | "right",
    e: React.PointerEvent,
  ) => {
    e.preventDefault();
    e.stopPropagation();
    const track = trackRef.current;
    if (!track) return;
    const rect = track.getBoundingClientRect();
    const startX = e.clientX;
    const initMin = view.current.xMin;
    const initMax = view.current.xMax;
    const initSpan = Math.max(0.2, initMax - initMin);
    const bufMin = view.current.bufMin;
    const bufMax = view.current.bufMax;
    const total = Math.max(0.2, bufMax - bufMin);
    const snapEps = total * 0.008;

    const onMove = (ev: PointerEvent) => {
      const dx = ev.clientX - startX;
      const dt = (dx / Math.max(1, rect.width)) * total;
      let nextMin = initMin;
      let nextMax = initMax;
      let nextFollow = view.current.follow;

      if (kind === "left") {
        // 拖左红点：右边界保持（若在 Auto 跟随则继续贴紧最新帧，仅改窗口宽度）。
        const anchorRight = view.current.follow ? view.current.bufMax : initMax;
        nextMin = Math.max(bufMin, Math.min(anchorRight - 0.2, initMin + dt));
        nextMax = anchorRight;
      } else if (kind === "right") {
        nextMax = Math.min(bufMax, Math.max(initMin + 0.2, initMax + dt));
        nextMin = initMin;
        nextFollow = bufMax - nextMax <= snapEps;
      } else {
        // 拖中间青点或滑条主体：整体平移时间窗口，拖到最右自动吸附 Auto。
        nextMin = Math.max(bufMin, Math.min(bufMax - initSpan, initMin + dt));
        nextMax = nextMin + initSpan;
        nextFollow = bufMax - nextMax <= snapEps;
      }

      const span = round3(Math.max(0.2, nextMax - nextMin));
      view.current.xSpan = span;
      view.current.follow = nextFollow;
      view.current.xEnd = nextMax;
      setFollow(nextFollow);
      setCustomSpan(
        presetWindows.includes(Math.round(span)) &&
          Math.abs(span - Math.round(span)) < 0.05
          ? null
          : span,
      );
      syncPlotData();
    };

    const onUp = () => {
      window.removeEventListener("pointermove", onMove);
      window.removeEventListener("pointerup", onUp);
      window.removeEventListener("pointercancel", onUp);
    };
    window.addEventListener("pointermove", onMove);
    window.addEventListener("pointerup", onUp);
    window.addEventListener("pointercancel", onUp);
  };

  const toggleField = (k: string) => {
    const next = selected.includes(k)
      ? selected.filter((f) => f !== k)
      : [...selected, k];
    setSelected(next);
    setMuted((m) => m.filter((x) => next.includes(x)));
    localStorage.nvLines = JSON.stringify(next);
  };

  const toggleGroup = (keys: string[]) => {
    const allOn = keys.every((k) => selected.includes(k));
    const next = allOn
      ? selected.filter((k) => !keys.includes(k))
      : [...new Set([...selected, ...keys])];
    setSelected(next);
    localStorage.nvLines = JSON.stringify(next);
  };

  const toggleMute = (k: string) => {
    setMuted((m) => (m.includes(k) ? m.filter((x) => x !== k) : [...m, k]));
  };

  const soloField = (k: string) => {
    const others = selected.filter((x) => x !== k);
    const alreadySolo =
      !muted.includes(k) && others.every((x) => muted.includes(x));
    setMuted(alreadySolo ? [] : others);
  };

  const resetView = () => {
    view.current.follow = true;
    view.current.autoY = true;
    view.current.xSpan = 15;
    setFollow(true);
    setAuto(true);
    setCustomSpan(null);
    setWindow(15);
    syncPlotData();
  };

  return (
    <section className="curves">
      <header>
        <Activity />
        遥测曲线
        <details className="menu">
          <summary>
            <SlidersHorizontal />
            {selected.length}/{fields.length}
          </summary>
          <aside className="series">
            {groups.map(([title, ...keys]) => (
              <div key={title}>
                <b
                  className="group-toggle"
                  title="点击全选/取消本组"
                  onClick={() => toggleGroup(keys)}
                >
                  {title}
                </b>
                {keys.map((k) => (
                  <label key={k} style={{ color: color(fields.indexOf(k)) }}>
                    <input
                      type="checkbox"
                      checked={selected.includes(k)}
                      onChange={() => toggleField(k)}
                    />
                    {k}
                  </label>
                ))}
              </div>
            ))}
          </aside>
        </details>
        <span className="spacer" />
        <div className="y-tools" title="切换上下方向（Y 轴）左键拖动工具">
          <button
            className={yTool === "pan" ? "on" : ""}
            title="Y 轴平移工具：画布左键上下拖动仅平移 Y 轴"
            onClick={() => setYTool("pan")}
          >
            <Hand />
            Y 平移
          </button>
          <button
            className={yTool === "zoom" ? "on" : ""}
            title="Y 轴缩放工具：画布左键上下拖动仅缩放 Y 轴"
            onClick={() => setYTool("zoom")}
          >
            <ZoomIn />
            Y 缩放
          </button>
        </div>
        <button
          className={auto ? "on" : ""}
          title="自动适配 Y 轴范围（双击画布也可触发）"
          onClick={() => setAuto(!auto)}
        >
          <Crosshair />
          自动 Y
        </button>
        {!auto && (
          <>
            <input
              type="number"
              step="0.1"
              className="y-bound"
              title="Y 轴下限"
              value={min}
              onChange={(e) => setMin(+e.target.value)}
            />
            <input
              type="number"
              step="0.1"
              className="y-bound"
              title="Y 轴上限"
              value={max}
              onChange={(e) => setMax(+e.target.value)}
            />
          </>
        )}
        <select
          title="X 轴预设时间窗"
          value={customSpan ?? windowSec}
          onChange={(e) => {
            setCustomSpan(null);
            setWindow(+e.target.value);
          }}
        >
          {customSpan !== null && (
            <option value={customSpan}>{customSpan.toFixed(1)} s</option>
          )}
          {presetWindows.map((n) => (
            <option key={n} value={n}>
              {n ? n + " s" : "全部"}
            </option>
          ))}
        </select>
        <button
          title="复位曲线视图（自动 Y + 15s + Auto 跟随）"
          onClick={resetView}
        >
          <RotateCcw />
        </button>
        <span
          className="curve-help"
          title={
            "操作说明：\n" +
            "• 底部三点滑条：红点调左边界 / 青点平移 / 紫点调右边界（贴右自动 Auto）\n" +
            "• 上方工具手：切换「Y 平移」与「Y 缩放」，左键上下拖动互不干扰\n" +
            "• 绘图区滚轮：缩放 Y 轴；底部 X 轴刻度区或 Shift+滚轮：缩放时间窗\n" +
            "• 右键拖动：框选局部放大；双击画布：自动适配 Y 轴"
          }
        >
          <HelpCircle />
        </span>
      </header>
      <div className="legend">
        {fields.map((f, i) => {
          if (!selected.includes(f)) return null;
          const isMuted = muted.includes(f);
          return (
            <button
              type="button"
              key={f}
              className={"chip" + (isMuted ? " muted" : "")}
              title="单击隐藏/显示，双击独显此通道"
              onClick={() => toggleMute(f)}
              onDoubleClick={(e) => {
                e.stopPropagation();
                soloField(f);
              }}
            >
              <i style={{ background: color(i) }} />
              <span className="name" style={{ color: color(i) }}>
                {f}
              </span>
              <span
                className="val"
                ref={(el) => {
                  valEls.current[f] = el;
                }}
              >
                {fmtVal(latestVals.current[f])}
              </span>
            </button>
          );
        })}
      </div>
      <div className={"plot tool-" + yTool} ref={root}>
        <div className="curve-box" ref={boxRef} />
        <div className="curve-tip" ref={tipRef} />
      </div>
      <div className="vofa-bar">
        <span className="vofa-span" ref={spanLabelRef} title="当前 X 轴时间窗宽度">
          {windowSec ? `${windowSec.toFixed(1)}s` : "ALL"}
        </span>
        <div className="vofa-track" ref={trackRef}>
          <div
            className="vofa-fill"
            ref={fillRef}
            title="左右拖动平移时间窗口"
            onPointerDown={(e) => startSliderDrag("mid", e)}
          />
          <div
            className="vofa-dot mid"
            ref={midDotRef}
            title="拖动平移时间窗口"
            onPointerDown={(e) => startSliderDrag("mid", e)}
          />
          <div
            className="vofa-dot left"
            ref={leftDotRef}
            title="拖动调整左边界（缩放时间窗口）"
            onPointerDown={(e) => startSliderDrag("left", e)}
          />
          <div
            className="vofa-dot right"
            ref={rightDotRef}
            title="拖动调整右边界（拖到最右自动吸附 Auto）"
            onPointerDown={(e) => startSliderDrag("right", e)}
          />
        </div>
        <button
          type="button"
          className={"vofa-auto" + (follow ? " on" : "")}
          title={follow ? "实时贴右跟随（点击暂停）" : "已暂停跟随（点击恢复 Auto）"}
          onClick={() => {
            if (follow) {
              view.current.xEnd = sec(t - origin);
              view.current.follow = false;
              setFollow(false);
            } else {
              view.current.follow = true;
              setFollow(true);
            }
          }}
        >
          Auto
        </button>
      </div>
    </section>
  );
}
