"use client";

import { useEffect, useRef } from "react";

const SMOOTH = 40; // 1/s. Higher follows faster, lower is smoother (lag = 2 / SMOOTH seconds).

// Critically damped spring: no velocity jumps on new samples, same feel at any refresh rate.
function follow(s, error, dt) {
  const a = (s.v - SMOOTH * error) * dt;
  const e = Math.exp(-SMOOTH * dt);
  s.x += error + (a - error) * e;
  s.v = (s.v - SMOOTH * a) * e;
}

// Shortest way round, so crossing ±180° doesn't spin the cube.
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

export default function Page() {
  const cube = useRef(null);
  const out = useRef(null);

  useEffect(() => {
    const R = { x: 0, v: 0 };
    const P = { x: 0, v: 0 };
    let now = null; // latest sample: seq, roll, pitch, rates (rad/s), period (s), at (ms)
    let last = performance.now();
    let raf = 0;
    let retry = 0;
    let es;

    const onSample = (e) => {
      const s = JSON.parse(e.data);
      s.at = performance.now();
      // The Arduino's own counter (10 ms per frame), so USB jitter doesn't skew the rates
      s.period = now ? ((s.seq - now.seq) & 0xffff) * 0.01 : 0;
      const steady = s.period > 0 && s.period < 0.25; // not after a gap or a reset
      s.rollRate = steady ? wrap(s.roll - now.roll) / s.period : 0;
      s.pitchRate = steady ? (s.pitch - now.pitch) / s.period : 0;
      now = s;
    };
    const connect = () => {
      es = new EventSource("http://127.0.0.1:8765/stream"); // viz.py
      es.onmessage = onSample;
      es.onerror = () => {
        es.close();
        clearTimeout(retry);
        retry = setTimeout(connect, 1000);
      };
    };
    connect();

    const frame = (t) => {
      const dt = Math.max(0, t - last) / 1000;
      last = t;
      const age = now ? Math.max(0, t - now.at) / 1000 : Infinity;
      const ok = age < 1;
      if (ok) {
        // Between samples keep turning at the last rate, for one sample period at most
        const ahead = Math.min(age, now.period);
        follow(R, wrap(now.roll + now.rollRate * ahead - R.x), dt);
        follow(P, now.pitch + now.pitchRate * ahead - P.x, dt);
      }
      const rd = (R.x * 180) / Math.PI;
      const pd = (P.x * 180) / Math.PI;
      if (cube.current) {
        // Sensor X is right, Y is forward. CSS X matches; forward is into the screen.
        cube.current.style.transform = `rotateX(${-pd}deg) rotateZ(${-rd}deg)`;
        cube.current.style.opacity = ok ? "1" : "0.35";
      }
      if (out.current) {
        out.current.className = ok ? "readout" : "readout wait";
        out.current.textContent = ok
          ? `ROLL ${((now.roll * 180) / Math.PI).toFixed(1)}°    PITCH ${((now.pitch * 180) / Math.PI).toFixed(1)}°`
          : "NO LOCK";
      }
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => {
      es.close();
      clearTimeout(retry);
      cancelAnimationFrame(raf);
    };
  }, []);

  return (
    <main className="stage">
      <div className="scene">
        <div className="rig">
          <div className="cube" ref={cube}>
            <div className="face solar front">
              <span className="lens" />
            </div>
            <div className="face solar back" />
            <div className="face solar right" />
            <div className="face solar left" />
            <div className="face top">
              <span className="antenna" />
            </div>
            <div className="face bottom" />
          </div>
        </div>
      </div>
      <p className="tag">ADCS</p>
      <div className="readout" ref={out}>
        NO LOCK
      </div>
    </main>
  );
}
