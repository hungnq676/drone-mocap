import { Mocap } from '../hooks/useMocap';

// newest triangulated LED: the point with the smallest reprojection error in the last frame
export function latestPoint(mocap: Mocap) {
  const pts = mocap.objectPoints.current
  const errs = mocap.objectPointErrors.current
  if (!pts.length || Date.now() - mocap.lastPointTime.current > 600) return null
  const frame = pts[pts.length - 1], e = errs[errs.length - 1] || []
  if (!frame || !frame.length) return null
  let k = 0
  e.forEach((v, i) => { if (v < e[k]) k = i })
  // the server sends the mean squared pixel error
  return { pos: frame[k], errPx: Math.sqrt(e[k] ?? 0), count: frame.length }
}

export default function LiveReadout({ mocap, big = false }: { mocap: Mocap, big?: boolean }) {
  const p = latestPoint(mocap)
  return (
    <div className={`readout ${big ? "big" : ""}`}>
      {["X", "Y", "Z"].map((axis, i) => (
        <div className="axis" key={axis}>
          <span className="label">{axis}</span>
          <span className="value">{p ? p.pos[i].toFixed(3) : "—"}</span>
          <span className="unit">m</span>
        </div>
      ))}
      <div className="meta">
        {p
          ? <>sai số chiếu lại <b className={p.errPx < 3 ? "ok" : p.errPx < 8 ? "warn" : "bad"}>{p.errPx.toFixed(1)} px</b> · {p.count} điểm</>
          : mocap.triangulating ? "không thấy đèn (cần ≥ 2 cam nhìn thấy)" : "chưa bật Live triangulation"}
      </div>
    </div>
  )
}
