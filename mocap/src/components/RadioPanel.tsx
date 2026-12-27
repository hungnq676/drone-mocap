import { DroneLinkApi } from '../hooks/useDroneLink';

// stick position from two channels (1000-2000 us); EdgeTX default order AETR: 1 roll, 2 pitch, 3 throttle, 4 yaw
function Stick({ x, y, label }: { x: number, y: number, label: string }) {
  const px = ((x - 1000) / 1000) * 100, py = 100 - ((y - 1000) / 1000) * 100
  return (
    <div className="stick">
      <div className="stick-box"><i style={{ left: `${px}%`, top: `${py}%` }} /></div>
      <span className="muted">{label}</span>
    </div>
  )
}

const CH_NAMES = ["1 roll", "2 pitch", "3 ga", "4 yaw", "5", "6", "7", "8"]

export default function RadioPanel({ link }: { link: DroneLinkApi }) {
  const s = link.status
  const ch = s?.joystick.channels ?? Array(8).fill(1500)
  const fc = s?.fc
  return (
    <section className="panel wide radio-panel">
      <div className="panel-head">
        <h3>Tay cầm &amp; drone</h3>
        <span className="muted">điều khiển:</span>
        {(s?.drones ?? [1, 2]).map(n => (
          <button key={n} className={`btn btn-sm ${s?.drone === n ? "btn-info" : "btn-ghost"}`} disabled={!s || (fc?.armed && link.fcAlive)}
            title={fc?.armed ? "đang ARMED: disarm rồi mới đổi con" : `tay cầm, lệnh và vị trí mocap đi vào con ${n}`}
            onClick={() => link.cmd("drone", { sysid: n })}>Con {n}</button>
        ))}
        <span className={`pill ${s?.joystick.connected ? "ok" : "bad"}`}>Tay cầm {s?.joystick.connected ? (s.joystick.name ?? "") : "chưa cắm"}</span>
        <span className={`pill ${link.fcAlive ? "ok" : "bad"}`}>
          Drone {link.fcAlive ? `${s?.link.ip} (sysid ${fc?.sysid})` : s?.link.ip ? `không trả lời (${s.link.ip})` : "đang tìm…"}</span>
        {link.fcAlive && <span className={`pill ${fc?.armed ? "bad blink" : "off"}`}>{fc?.armed ? "ARMED" : "disarmed"}</span>}
        {link.fcAlive && <span className="pill ok">{fc?.mode}</span>}
        {fc?.battery && <span className="pill">{fc.battery.toFixed(2)} V</span>}
        <span className="spacer" />
        <button className="btn btn-danger kill-big" onClick={link.kill}>KILL <small>(phím Space)</small></button>
      </div>

      <div className="radio-grid">
        <div className="sticks">
          <Stick x={ch[3]} y={ch[2]} label="trái: yaw / ga" />
          <Stick x={ch[0]} y={ch[1]} label="phải: roll / pitch" />
        </div>
        <div className="channels">
          <div className="ch-row head"><span /><span>tay cầm</span><span>FC nhận</span></div>
          {CH_NAMES.map((n, i) => (
            <div className="ch-row" key={i}>
              <span>{n}</span>
              <div className="bar"><div style={{ width: `${Math.max(0, Math.min(100, (ch[i] - 1000) / 10))}%` }} /><b>{ch[i]}</b></div>
              <div className="bar fc"><div style={{ width: `${fc?.rc?.[i] ? Math.max(0, Math.min(100, (fc.rc[i] - 1000) / 10)) : 0}%` }} /><b>{fc?.rc?.[i] || "—"}</b></div>
            </div>
          ))}
        </div>
        <div className="radio-controls">
          <label className="check big">
            <input type="checkbox" checked={!!s?.override} disabled={!link.fcAlive || !s?.joystick.connected}
              onChange={e => link.cmd("override", { on: e.target.checked })} />
            Dùng tay cầm điều khiển drone
          </label>
          <p className="hint">Bật lên thì cột “FC nhận” phải chạy theo cần. Rút tay cầm là tự ngắt, FC sẽ vào failsafe sau ~3 s.</p>
          <div className="btn-row">
            {["STABILIZE", "ALT_HOLD", "LOITER", "LAND"].map(m => (
              <button key={m} className={`btn btn-sm ${fc?.mode === m ? "btn-info" : "btn-outline-info"}`} disabled={!link.fcAlive}
                onClick={() => link.cmd("mode", { mode: m })}>{m}</button>
            ))}
          </div>
          <div className="btn-row">
            <button className="btn btn-sm btn-outline-warning" disabled={!link.fcAlive || fc?.armed}
              onClick={() => { if (confirm("ARM động cơ? Chỉ khi đã tháo cánh quạt (thử trên bàn) hoặc sẵn sàng bay, ga ở thấp nhất.")) link.cmd("arm") }}>Arm</button>
            <button className="btn btn-sm btn-outline-light" disabled={!link.fcAlive} onClick={() => link.cmd("disarm")}>Disarm</button>
            <label className="kill-ch">Công tắc KILL trên tay cầm:
              <select className="form-select form-select-sm" value={s?.kill_channel ?? 0} onChange={e => link.cmd("kill_channel", { channel: +e.target.value })}>
                <option value={0}>không dùng</option>
                {[5, 6, 7, 8].map(c => <option key={c} value={c}>kênh {c} (gạt lên &gt; 1800)</option>)}
              </select>
            </label>
          </div>
          <div className="vision-box">
            <label className="check">
              <input type="checkbox" checked={!!s?.vision?.on} onChange={e => link.cmd("vision", { on: e.target.checked })} />
              Gửi vị trí mocap vào FC
            </label>
            <span className={`pill ${s?.vision?.age !== null && (s?.vision?.age ?? 99) < 0.5 ? "ok" : "off"}`}>
              {s?.vision?.age !== null && (s?.vision?.age ?? 99) < 0.5 ? `${s?.vision.hz.toFixed(0)} Hz` : "chưa gửi (cần Nhận dạng drone)"}</span>
            <div className="muted">FC tự tính: {fc?.local ? fc.local.map(v => v.toFixed(2)).join(", ") : "—"} (x, y, z m, so với vị trí mocap)</div>
            <div className="muted">Kênh 8 chọn nguồn định vị của FC: thấp = optical flow, giữa = toàn bộ mocap, cao = mocap + độ cao từ cảm biến khoảng cách.</div>
          </div>
          <div className="log small">{(s?.log ?? []).map((l, i) => <div key={i}>{l}</div>)}</div>
        </div>
      </div>
    </section>
  )
}
