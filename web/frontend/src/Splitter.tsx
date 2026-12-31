import { useLayoutEffect, useRef, useState } from "react";

const splits = {
  columns: { label: "空间观测宽度", initial: 46, min: 22, max: 78 },
  rows: {
    label: "观测与图像高度",
    initial: (100 * 1.75) / 2.75,
    min: 28,
    max: 82,
  },
  logs: { label: "日志高度", initial: 60, min: 20, max: 88 },
  categories: { label: "设置分类宽度", initial: 190, min: 140, max: 360 },
};

export function Splitter({ name }: { name: keyof typeof splits }) {
  const { label, initial, min, max } = splits[name];
  const key = "nvLayout." + name;
  const vertical = name === "columns" || name === "categories";
  const handle = useRef<HTMLDivElement>(null);
  const drag = useRef<{
    id: number;
    start: number;
    value: number;
    scale: number;
  } | null>(null);
  const [value, setValue] = useState(() => {
    try {
      const n = Number(localStorage.getItem(key));
      if (Number.isFinite(n) && n >= min && n <= max) return n;
    } catch {}
    return initial;
  });

  useLayoutEffect(() => {
    const parent = handle.current!.parentElement!;
    const size =
      name === "logs"
        ? value + "dvh"
        : name === "categories"
          ? value + "px"
          : `minmax(0, ${value}fr) 10px minmax(${vertical ? 0 : 148}px, ${100 - value}fr)`;
    parent.style.setProperty("--" + name, size);
  }, [name, value, vertical]);

  function update(next: number, save = true) {
    const n = Math.min(max, Math.max(min, next));
    setValue(n);
    if (save) {
      try {
        localStorage.setItem(key, String(n));
      } catch {}
    }
  }

  // 小窗口中曲线和日志有最小高度，拖动起点取实际渲染尺寸。
  function measure(el: HTMLDivElement) {
    const parent = el.parentElement!;
    if (name === "logs") {
      const scale = -100 / parent.parentElement!.clientHeight;
      return { value: -parent.getBoundingClientRect().height * scale, scale };
    }
    const axis = vertical ? "width" : "height";
    const first = el.previousElementSibling!.getBoundingClientRect()[axis];
    if (name === "categories") return { value: first, scale: 1 };
    const last = el.nextElementSibling!.getBoundingClientRect()[axis];
    const scale = 100 / (first + last);
    return { value: first * scale, scale };
  }

  return (
    <div
      ref={handle}
      role="separator"
      tabIndex={0}
      className={"split split-" + name}
      aria-label={label}
      aria-orientation={vertical ? "vertical" : "horizontal"}
      aria-valuenow={Math.round(value)}
      aria-valuemin={min}
      aria-valuemax={max}
      aria-valuetext={
        Math.round(value) + (name === "categories" ? " 像素" : "%")
      }
      title={label + " · 拖动或使用方向键调整，双击复位"}
      onDoubleClick={() => update(initial)}
      onKeyDown={(e) => {
        const keys = vertical
          ? ["ArrowLeft", "ArrowRight"]
          : ["ArrowUp", "ArrowDown"];
        if (!keys.includes(e.key)) return;
        e.preventDefault();
        update(
          measure(e.currentTarget).value +
            (keys[0] === e.key ? -1 : 1) *
              (name === "logs" ? -2 : name === "categories" ? 10 : 2),
        );
      }}
      onPointerDown={(e) => {
        if (e.button !== 0 || drag.current) return;
        const el = e.currentTarget;
        drag.current = {
          id: e.pointerId,
          start: vertical ? e.clientX : e.clientY,
          ...measure(el),
        };
        el.setPointerCapture(e.pointerId);
        el.classList.add("dragging");
      }}
      onPointerMove={(e) => {
        const d = drag.current;
        if (d?.id === e.pointerId)
          update(
            d.value + ((vertical ? e.clientX : e.clientY) - d.start) * d.scale,
            false,
          );
      }}
      onLostPointerCapture={(e) => {
        if (drag.current?.id !== e.pointerId) return;
        drag.current = null;
        e.currentTarget.classList.remove("dragging");
        update(value);
      }}
    />
  );
}
