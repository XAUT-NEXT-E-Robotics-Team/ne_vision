import { useEffect, useRef, useState } from "react";
import { RotateCcw, Scan, Orbit, Layers, Plus, Minus } from "lucide-react";
import { type Sample, type Data, delta, fmt } from "./stream";
type V = number[];
type C = CanvasRenderingContext2D;
const cssVar = (name: string, fallback: string) =>
  getComputedStyle(document.documentElement).getPropertyValue(name).trim() ||
  fallback;
const getPalette = () => ({
  green: cssVar("--ctp-green", "#a6e3a1"),
  purple: cssVar("--ctp-mauve", "#cba6f7"),
  red: cssVar("--ctp-red", "#f38ba8"),
  gold: cssVar("--ctp-yellow", "#f9e2af"),
  blue: cssVar("--ctp-blue", "#89b4fa"),
  sky: cssVar("--ctp-sky", "#89dceb"),
  grid: cssVar("--ctp-surface0", "#313244"),
  axis: cssVar("--ctp-surface2", "#585b70"),
  ring: cssVar("--ctp-surface1", "#45475a"),
  text: cssVar("--ctp-subtext0", "#a6adc8"),
  bright: cssVar("--ctp-text", "#cdd6f4"),
});
let green = "#a6e3a1",
  purple = "#cba6f7",
  red = "#f38ba8",
  gold = "#f9e2af",
  blue = "#89b4fa";
function rotate([w, x, y, z]: V, [a, b, c]: V, inv = false) {
  if (inv) w = -w;
  const i = 2 * (y * c - z * b),
    j = 2 * (z * a - x * c),
    k = 2 * (x * b - y * a);
  return [
    a + w * i + y * k - z * j,
    b + w * j + z * i - x * k,
    c + w * k + x * j - y * i,
  ];
}
// === [AI实现] 开始 ===
// 普通曲线允许取最近历史样本，落点必须和已解码的 JPEG 完全同帧。
const finite = (v: unknown, n: number): v is V =>
  Array.isArray(v) && v.length === n && v.every(Number.isFinite);
function impactFrame(s: Sample) {
  const a = s[5]?.v;
  if (s[2] && s[5]?.t === s[2].t && finite(a.impact_point, 3) &&
      finite(a.imu_quat, 4) && finite(a.small_yaw_offset, 3))
    return a;
}
// === [AI实现] 结束 ===
const plus = (a: V, b: V) => a.map((v, i) => v + b[i]);
const minus = (a: V, b: V) => a.map((v, i) => v - b[i]);
function path(c: C, p: V[], color: string, width = 1, closed = false) {
  if (!p.length || p.some((x) => x.length < 2 || !x.every(Number.isFinite)))
    return;
  c.beginPath();
  p.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y)));
  if (closed) c.closePath();
  c.strokeStyle = color;
  c.lineWidth = width;
  c.stroke();
}
function dot(c: C, [x, y]: V, r: number, color: string, fill = false) {
  c.beginPath();
  c.arc(x, y, r, 0, 2 * Math.PI);
  c.lineWidth = 1;
  c.fillStyle = c.strokeStyle = color;
  fill ? c.fill() : c.stroke();
}
function label(c: C, [x, y]: V, text: string, color = "#8a9dad") {
  c.fillStyle = color;
  c.font = "11px ui-monospace,monospace";
  c.fillText(text, x, y);
}
function top(
  c: C,
  w: number,
  h: number,
  s: Sample,
  z: number,
  dx: number,
  dy: number,
  side: boolean,
) {
  const a = s[5]?.v,
    p = s[6]?.v,
    obs = s[4]?.v.armors || [],
    model: V[] = a?.all_armors || [];
  const pal = getPalette();
  ({ green, purple, red, gold, blue } = pal);
  const scale = Math.min((w - 76) / 10, h / 8) * z;
  const origin = [
    (w - 70) * (side ? 0.25 : 0.5) + dx,
    h * (side ? 0.5 : 0.82) + dy,
  ];
  const xy = ([x, y]: V) =>
    plus(origin, side ? [x * scale, -y * scale] : [-y * scale, -x * scale]);
  const grid = pal.grid;
  c.save();
  c.beginPath();
  c.rect(0, 0, w - 70, h);
  c.clip();
  for (let i = -35; i <= 35; i++) {
    const color = i ? grid : pal.axis;
    path(c, [xy([i, -35]), xy([i, 35])], color);
    path(c, [xy([-35, i]), xy([35, i])], color);
    if (i > 0 && i % 2 === 0) {
      dot(c, origin, i * scale, pal.ring);
      label(c, plus(xy([i, 0]), [5, -3]), i + " m", pal.text);
    }
  }
  const imu = s[7]?.v;
  const off =
    Array.isArray(imu?.small_yaw_offset) &&
    imu.small_yaw_offset.length >= 2 &&
    Number.isFinite(imu.small_yaw_offset[0]) &&
    Number.isFinite(imu.small_yaw_offset[1])
      ? [imu.small_yaw_offset[0], imu.small_yaw_offset[1]]
      : [0, 0];
  const smallOrigin = xy(off);
  const hasOffset = Math.hypot(off[0], off[1]) > 1e-4;
  // 经过大小 YAW 变换后的大 YAW（车体）中心指向：从大 YAW 原点 [0, 0] 沿 big_yaw 射出。
  const bigYaw = Number.isFinite(imu?.big_yaw)
    ? imu.big_yaw
    : Number.isFinite(imu?.yaw) && Number.isFinite(imu?.big_to_small_yaw)
      ? imu.yaw - imu.big_to_small_yaw
      : null;
  if (Number.isFinite(bigYaw)) {
    c.save();
    c.setLineDash([6, 4]);
    path(
      c,
      [origin, xy([30 * Math.cos(bigYaw), 30 * Math.sin(bigYaw)])],
      pal.sky,
      1.3,
    );
    c.restore();
  }
  if (hasOffset) {
    path(c, [origin, smallOrigin], pal.sky, 1.5);
    dot(c, origin, 4, pal.sky, false);
  }
  // 小 YAW（IMU/云台）及规划器指向线：均从经过大小 YAW 变换后的小 YAW 中心出发。
  for (const [angle, color] of [
    [imu?.yaw, blue],
    [p?.valid ? p.yaw_ref : null, gold],
    [p?.valid ? p.yaw_des : null, red],
  ] as const)
    if (Number.isFinite(angle))
      path(
        c,
        [
          smallOrigin,
          xy([off[0] + 30 * Math.cos(angle), off[1] + 30 * Math.sin(angle)]),
        ],
        color,
        1.3,
      );
  dot(c, smallOrigin, 5, blue, true);
  dot(c, smallOrigin, 9, blue);
  label(c, [12, 20], side ? "↑ +Y    → +X" : "↑ +X    ← +Y");
  if (model.length) {
    const center = [0, 1].map(
      (k) => model.reduce((v, x) => v + x[k], 0) / model.length,
    );
    dot(c, xy(center), 3, red, true);
    for (const r of [a.r1, a.r2]) if (r > 0) dot(c, xy(center), r * scale, red);
  }
  function plate(t: V, yaw: number, color: string) {
    const point = xy(t),
      dir = minus(xy([Math.cos(yaw), Math.sin(yaw)]), origin).map(
        (x) => (x / scale) * 9,
      );
    const normal = [dir[1] * 0.62, -dir[0] * 0.62];
    path(c, [minus(point, normal), plus(point, normal)], color, 4);
    path(c, [point, plus(point, dir)], color, 1.6);
  }
  model.forEach((v) => plate(v, v[3], purple));
  obs.forEach((v: Data) => plate(v.t, v.yaw, green));
  // === [AI实现] 开始 ===
  const impact = impactFrame(s);
  if (impact) dot(c, xy(impact.impact_point), 3.5, pal.sky, true);
  // === [AI实现] 结束 ===
  c.restore();
  const x = w - 57;
  const heights = [a?.z1, a?.z2, a?.z3, ...obs.map((o: Data) => o.t[2])];
  const range =
    Math.max(1, ...heights.filter(Number.isFinite).map(Math.abs)) * 1.15;
  const y = (v: number) => h / 2 - ((v / range) * (h - 48)) / 2;
  label(c, [x, 17], "Z · m");
  path(
    c,
    [
      [x, 26],
      [x, h - 20],
    ],
    pal.axis,
  );
  for (let i = -4; i <= 4; i++)
    path(
      c,
      [
        [x - 4, y((i * range) / 4)],
        [x + 4, y((i * range) / 4)],
      ],
      pal.ring,
    );
  label(c, [x + 6, y(0) + 4], "0", pal.text);
  const used = [y(0)];
  heights.forEach((v, i) => {
    if (!Number.isFinite(v)) return;
    const color = i < 3 ? purple : green;
    let pos = y(v);
    while (used.some((n) => Math.abs(n - pos) < 12)) pos -= 12;
    used.push(pos);
    path(
      c,
      [
        [x - 4, y(v)],
        [x + 4, y(v)],
        [x + 9, pos],
      ],
      color,
      2,
    );
    label(
      c,
      [x + 10, pos + 3],
      (i < 3 ? "z" + (i + 1) : "D") + " " + fmt(v),
      color,
    );
  });
}
function camera(
  c: C,
  w: number,
  h: number,
  s: Sample,
  img: ImageBitmap | null,
  z: number,
  dx: number,
  dy: number,
  l: boolean[],
) {
  ({ green, purple, red, gold, blue } = getPalette());
  const m = s[1]?.v,
    o = s[4]?.v,
    a = s[5]?.v,
    p = s[6]?.v,
    d = s[3]?.v;
  if (!img || !m) {
    label(c, [w / 2 - 50, h / 2], "等待相机图像 …");
    return;
  }
  // 保持逻辑画布在原始相机像素坐标系下，缩放后的预览图拉伸铺满，确保 2D/3D 叠加完全对齐。
  const imgScale =
    Number.isFinite(m.image_scale) && m.image_scale > 0 ? m.image_scale : 1;
  const rawW =
    d?.frame_w || d?.frame_width || Math.round(img.width / imgScale);
  const rawH =
    d?.frame_h || d?.frame_height || Math.round(img.height / imgScale);
  const scale = Math.min(w / rawW, h / rawH) * z;
  c.save();
  c.translate(w / 2 + dx, h / 2 + dy);
  c.scale(scale, scale);
  c.translate(-rawW / 2, -rawH / 2);
  c.beginPath();
  c.rect(0, 0, rawW, rawH);
  c.clip();
  if (l[0]) c.drawImage(img, 0, 0, rawW, rawH);
  if (l[1])
    for (const v of d?.armors || []) {
      const color =
        v.armor_color === "R" ? red : v.armor_color === "B" ? blue : "#ddd";
      path(c, [v.LT, v.RT, v.RB, v.LB], color, 2 / scale, true);
      dot(c, v.center, 2 / scale, color, true);
      c.save();
      c.translate(...([v.LT[0], v.LT[1] - 6] as [number, number]));
      c.scale(1 / scale, 1 / scale);
      label(c, [0, 0], v.armor_id + " · " + v.armor_color, color);
      c.restore();
    }
  // === [AI实现] 开始 ===
  const impact = impactFrame(s);
  const q = impact?.imu_quat || o?.imu_quat || s[7]?.v.quat,
    origin = impact?.small_yaw_offset || o?.small_yaw_offset || [0, 0, 0],
    tf = (s[4]?.t === s[2]?.t && o?.gimbal_to_camera) || m.gimbal_to_camera;
  // === [AI实现] 结束 ===
  const [fx, fy, cx, cy] = m.camera_matrix;
  function project(v: V, ray = false) {
    if (!q || !tf || !v.every(Number.isFinite)) return [];
    // [AI实现] 世界点从大 Yaw 平移回小 Yaw，方向射线不做平移。
    const g = rotate(q, ray ? v : minus(v, origin), true);
    const [X, Y, Z] = rotate(tf.q, ray ? g : minus(g, tf.t), true);
    if (Z <= 1e-5) return [];
    const x = X / Z,
      y = Y / Z,
      r = x * x + y * y,
      [k1, k2, p1, p2, k3] = m.dist_coeffs;
    const k = 1 + r * (k1 + r * (k2 + r * k3));
    return [
      cx + fx * (x * k + 2 * p1 * x * y + p2 * (r + 2 * x * x)),
      cy + fy * (y * k + p1 * (r + 2 * y * y) + 2 * p2 * x * y),
    ];
  }
  function box(t: V, id: string, rot: (v: V) => V, color: string) {
    const [b, h] = m.dims[
      id === "1" || id === "base" || id === "large"
        ? "large"
        : id === "outpost"
          ? id
          : "small"
    ] || [0.135, 0.055];
    path(
      c,
      [
        [1, 1],
        [-1, 1],
        [-1, -1],
        [1, -1],
      ].map(([i, j]) =>
        project(plus(t.slice(0, 3), rot([0, (i * b) / 2, (j * h) / 2]))),
      ),
      color,
      1.6 / scale,
      true,
    );
  }
  if (l[2])
    for (const v of o?.armors || [])
      box(v.t, o.aim_id, (x) => rotate(v.q, x), green);
  if (l[3])
    for (const v of a?.all_armors || []) {
      const half = ((a.armor_id === "outpost" ? 1 : -1) * Math.PI) / 24;
      box(
        v,
        a.armor_id,
        (x) =>
          rotate(
            [Math.cos(v[3] / 2), 0, 0, Math.sin(v[3] / 2)],
            rotate([Math.cos(half), 0, Math.sin(half), 0], x),
          ),
        purple,
      );
    }
  if (l[4]) {
    const cross = ([x, y]: V, color: string) => {
      if (!Number.isFinite(x + y)) return;
      const b = 8 / scale;
      path(
        c,
        [
          [x - b, y],
          [x + b, y],
        ],
        color,
        1.5 / scale,
      );
      path(
        c,
        [
          [x, y - b],
          [x, y + b],
        ],
        color,
        1.5 / scale,
      );
    };
    cross([cx, cy], getPalette().bright);
    // === [AI实现] 开始 ===
    const offsets = p?.valid
      ? [
          p.yaw_left_offset,
          p.yaw_right_offset,
          p.pitch_up_offset,
          p.pitch_down_offset,
        ]
      : [];
    const hasOffsets = offsets.length === 4 && offsets.every(Number.isFinite);
    // === [AI实现] 结束 ===
    if (p?.valid) {
      const ray = (y: number, b: number) =>
        project(
          [Math.cos(y) * Math.cos(b), Math.sin(y) * Math.cos(b), -Math.sin(b)],
          true,
        );
      cross(ray(p.yaw_ref, p.pitch_ref), gold);
      cross(ray(p.yaw_des, p.pitch_des), red);
      // 仅在旧录像缺少预测落点时，回退到沿参考射线绘制范围框。
      if (!impact && hasOffsets) {
        const [left, right, up, down] = offsets;
        path(
          c,
          [
            [left, up],
            [-right, up],
            [-right, -down],
            [left, -down],
          ].map(([x, y]) => ray(p.yaw_ref + x, p.pitch_ref + y)),
          gold,
          1.3 / scale,
          true,
        );
      }
    }
    // === [AI实现] 开始 ===
    // 预测落点不绘制文字；当控制参考有效时，将可达范围框直接围绕预测落点按 3D 角度展开。
    if (impact) {
      const sky = getPalette().sky;
      if (hasOffsets) {
        const [left, right, up, down] = offsets;
        const rel = minus(impact.impact_point, origin);
        const r = Math.hypot(rel[0], rel[1], rel[2]);
        if (r > 1e-5) {
          const y0 = Math.atan2(rel[1], rel[0]);
          const e0 = Math.atan2(rel[2], Math.hypot(rel[0], rel[1]));
          const corners = [
            [left, up],
            [-right, up],
            [-right, -down],
            [left, -down],
          ].map(([dy, de]) =>
            project(
              plus(origin, [
                r * Math.cos(y0 + dy) * Math.cos(e0 + de),
                r * Math.sin(y0 + dy) * Math.cos(e0 + de),
                r * Math.sin(e0 + de),
              ]),
              false,
            ),
          );
          if (corners.every((pt) => finite(pt, 2)))
            path(c, corners, sky, 1.4 / scale, true);
        }
      }
      const point = project(impact.impact_point, false);
      if (finite(point, 2)) {
        c.save();
        c.translate(point[0], point[1]);
        c.scale(1 / scale, 1 / scale);
        c.shadowColor = "#101020";
        c.shadowBlur = 3;
        for (const [x, y] of [[1, 0], [-1, 0], [0, 1], [0, -1]])
          path(c, [[4 * x, 4 * y], [11 * x, 11 * y]], sky, 2);
        dot(c, [0, 0], 2, sky, true);
        c.restore();
      }
    }
    // === [AI实现] 结束 ===
  }
  c.restore();
  if (l[5] && s[2]) {
    const dt = delta(s);
    const wall = Number(s[1].w) + Number(s[2].t - s[1].t) / 1e6;
    label(
      c,
      [13, h - 13],
      new Date(wall).toISOString().slice(11, 23) +
        " UTC  ·  " +
        s[2].t +
        " ns   Δ " +
        (dt.length ? fmt(Math.max(...dt), 1) : "—") +
        " ms",
      getPalette().bright,
    );
  }
}
const names = [
  "原图",
  "2D 检测",
  "3D 重投影",
  "跟踪模型",
  "准星与范围",
  "时间戳",
];
export function View({
  image = false,
  s,
  theme = "mocha",
}: {
  image?: boolean;
  s: Sample;
  theme?: string;
}) {
  const canvas = useRef<HTMLCanvasElement>(null),
    // === [AI实现] 开始 ===
    bitmap = useRef<{ img: ImageBitmap; sample: Sample } | null>(null),
    decoding = useRef(false),
    pending = useRef<Sample | null>(null),
    // === [AI实现] 结束 ===
    mounted = useRef(true);
  const [layers, setLayers] = useState(names.map(() => true)),
    [side, setSide] = useState(false);
  const [move, setMove] = useState([1, 0, 0]),
    [tick, redraw] = useState(0);
  const zoom = (v: number) =>
    setMove(([z, x, y]) => [Math.min(8, Math.max(0.3, z * v)), x, y]);
  const blob = image ? s[2]?.v.blob : null;
  useEffect(() => {
    mounted.current = true;
    return () => {
      mounted.current = false;
    };
  }, []);
  useEffect(() => {
    if (!blob) {
      pending.current = null;
      bitmap.current?.img.close(); // [AI实现]
      bitmap.current = null;
      return;
    }
    // 单槽队列解码：不取消正在解码的帧，新帧覆盖等待槽，避免高频到帧时丢帧卡顿。
    pending.current = s; // [AI实现] 解码任务保留同帧样本
    if (decoding.current) return;
    // === [AI实现] 开始 ===
    const drain = () => {
      const next = pending.current;
      if (!next || !mounted.current) {
        decoding.current = false;
        return;
      }
      pending.current = null;
      decoding.current = true;
      createImageBitmap(next[2].v.blob)
        .then((img) => {
          if (!mounted.current) {
            img.close();
            return;
          }
          bitmap.current?.img.close();
          bitmap.current = { img, sample: next };
          redraw((t) => t + 1);
        })
        .catch(() => {})
        .finally(drain);
    };
    drain();
    // === [AI实现] 结束 ===
  }, [blob]);
  useEffect(() => {
    const observer = new ResizeObserver(() => redraw((t) => t + 1));
    observer.observe(canvas.current!);
    return () => {
      observer.disconnect();
      bitmap.current?.img.close(); // [AI实现]
    };
  }, []);
  useEffect(() => {
    const el = canvas.current!,
      w = el.clientWidth,
      h = el.clientHeight,
      d = devicePixelRatio;
    if (!w || !h) return;
    if (el.width !== Math.round(w * d) || el.height !== Math.round(h * d)) {
      el.width = w * d;
      el.height = h * d;
    }
    const c = el.getContext("2d")!;
    c.setTransform(d, 0, 0, d, 0, 0);
    c.clearRect(0, 0, w, h);
    const [z, x, y] = move;
    // === [AI实现] 开始 ===
    if (image) {
      const frame = blob && bitmap.current;
      // JPEG 异步解码期间沿用原图自己的叠加数据。同一张图可接收迟到的落点。
      const sample = frame && frame.sample[2] !== s[2] ? frame.sample : s;
      camera(c, w, h, sample, frame?.img ?? null, z, x, y, layers);
    } else top(c, w, h, s, z, x, y, side);
    // === [AI实现] 结束 ===
  }, [s, tick, layers, move, side, image, theme]);
  return (
    <section className={image ? "camera" : "map"}>
      <header>
        {image ? <Scan /> : <Orbit />}
        {image ? "相机图像" : "空间观测"}
        <span className="spacer" />
        {image ? (
          <details className="menu">
            <summary>
              <Layers /> 图层
            </summary>
            <aside>
              {names.map((n, i) => (
                <label key={n}>
                  <input
                    type="checkbox"
                    checked={layers[i]}
                    onChange={() =>
                      setLayers(layers.map((l, j) => (i === j ? !l : l)))
                    }
                  />
                  {n}
                </label>
              ))}
            </aside>
          </details>
        ) : (
          <>
            <small style={{ color: "var(--ctp-green)" }}>● 检测</small>
            <small style={{ color: "var(--ctp-mauve)" }}>● 跟踪</small>
            <button onClick={() => setSide(!side)}>
              +X {side ? "→" : "↑"}
            </button>
          </>
        )}
        <button title="缩小" onClick={() => zoom(0.8)}>
          <Minus />
        </button>
        <button title="放大" onClick={() => zoom(1.25)}>
          <Plus />
        </button>
        <button title="复位" onClick={() => setMove([1, 0, 0])}>
          <RotateCcw />
        </button>
      </header>
      <canvas
        ref={canvas}
        onWheel={(e) => zoom(e.deltaY > 0 ? 0.9 : 1.1)}
        onPointerDown={(e) => e.currentTarget.setPointerCapture(e.pointerId)}
        onPointerMove={(e) => {
          if (e.currentTarget.hasPointerCapture(e.pointerId))
            setMove(([z, x, y]) => [z, x + e.movementX, y + e.movementY]);
        }}
      />
    </section>
  );
}
