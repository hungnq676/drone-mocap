import { useEffect, useRef, useState } from 'react';
import Scene3D from '../components/Scene3D';
import LiveReadout, { latestPoint } from '../components/LiveReadout';
import { CalibStatus, Mocap } from '../hooks/useMocap';

type StepStatus = "done" | "warn" | "todo" | "info"
type Step = { key: string, title: string, status: StepStatus, summary: string }

const PY = "~/miniconda3/envs/mocap/bin/python"
const API_DIR = "~/RL/mocap/Low-Cost-Mocap/computer_code/api"

export function calibSteps(s: CalibStatus | null): Step[] {
  const intr = s ? Object.values(s.intrinsics) : []
  const rms = intr.map(v => v.rms)
  const pose = s?.pose?.stats
  return [
    { key: "prep", title: "Chuẩn bị", status: "info", summary: "trước mỗi lần cali" },
    {
      key: "intrinsics", title: "Nội tại từng cam",
      status: !intr.length ? "todo" : rms.every(r => r < 0.5) ? "done" : "warn",
      summary: intr.length ? `RMS ${Math.min(...rms).toFixed(2)}–${Math.max(...rms).toFixed(2)} px` : "chưa có",
    },
    {
      key: "pose", title: "Vị trí & hướng cam",
      status: !pose ? "todo" : pose.median_px < 2.5 ? "done" : "warn",
      summary: pose ? `sai số ${pose.median_px.toFixed(2)} px` : "chưa có",
    },
    {
      key: "corners", title: "Sàn, gốc toạ độ, tỉ lệ",
      status: s?.world && s?.scale ? "done" : "todo",
      summary: s?.world && s?.scale ? "đã đặt" : s?.pose ? "cần làm (sau khi tính vị trí cam)" : "chưa có",
    },
    { key: "sync", title: "Đồng bộ thời gian", status: "info", summary: s?.sync?.applied ? "có bù lệch" : "nội suy, không bù" },
    {
      key: "drone", title: "Hình LED drone", status: s?.drone ? "done" : "todo",
      summary: s?.drone ? `đã học ${s.drone.date ?? ""}` : "chưa học",
    },
    { key: "check", title: "Kiểm tra", status: "info", summary: "đo thử bằng đèn" },
  ]
}

function Cmd({ children }: { children: string }) {
  const [copied, setCopied] = useState(false)
  return (
    <div className="cmd">
      <code>{children}</code>
      <button className="btn btn-sm btn-ghost" onClick={() => {
        navigator.clipboard?.writeText(children).then(() => { setCopied(true); setTimeout(() => setCopied(false), 1500) }).catch(() => { })
      }}>{copied ? "Đã chép" : "Chép"}</button>
    </div>
  )
}

function Prep() {
  const items = [
    "Giá cam đã siết chặt. Cam xê dịch ~1° là sai số tăng > 10 px (cam C từng bị vậy).",
    "4 cam cắm đúng cổng USB cũ (tên A–D theo cổng), chế độ 1080p@100, không zoom.",
    "Tắt bớt đèn phòng, che vật phản chiếu, không để nắng chiếu vào vùng bay.",
    "Vòng LED ESP32 sáng đỏ liên tục (mã đèn cali, nạp sẵn).",
    "Ở trang Camera: phơi sáng 1, gain 1. Hình gần như đen, mỗi cam chỉ thấy chấm đèn, không có chấm lạ.",
    "Người cầm đèn không đứng chắn giữa đèn và cam.",
  ]
  const [checked, setChecked] = useState<boolean[]>(items.map(() => false))
  return (
    <>
      <p>Làm theo thứ tự bước 2 → 6. Bước nào đã xanh và cam không bị đụng thì không cần làm lại.</p>
      <ul className="checklist">
        {items.map((t, i) => (
          <li key={i} className={checked[i] ? "checked" : ""} onClick={() => setChecked(c => c.map((v, k) => k === i ? !v : v))}>
            <span className="box">{checked[i] ? "✓" : ""}</span>{t}
          </li>
        ))}
      </ul>
      <div className="callout">
        <b>Khi nào phải cali lại?</b>
        <ul>
          <li>Đổi độ phân giải / FOV / zoom, thay cam → làm lại từ bước 2 cho cam đó, rồi bước 3, 4.</li>
          <li>Dời hoặc đụng cam → bước 3 (vị trí cam) rồi bước 4.</li>
          <li>Chỉ muốn đổi gốc toạ độ / mặt sàn → bước 4.</li>
        </ul>
      </div>
    </>
  )
}

function Intrinsics({ mocap }: { mocap: Mocap }) {
  const intr = mocap.calibStatus?.intrinsics || {}
  return (
    <>
      <p>Đo độ méo ống kính và tiêu cự riêng của từng cam bằng bảng cờ in. Chỉ cần làm một lần cho mỗi cam, trừ khi đổi
        độ phân giải, FOV hoặc zoom.</p>
      <table className="table table-sm table-dark gcs-table">
        <thead><tr><th>Cam</th><th>RMS</th><th>Số ảnh</th><th>Ngày</th></tr></thead>
        <tbody>{Object.entries(intr).map(([n, v]) => (
          <tr key={n}><td><b>{n}</b></td><td className={v.rms < 0.5 ? "ok" : "warn"}>{v.rms?.toFixed(3)} px</td><td>{v.images ?? "—"}</td><td>{v.date ?? "—"}</td></tr>
        ))}</tbody>
      </table>
      <p className="hint">RMS &lt; 0,5 px là tốt. Công cụ này dùng chung camera với server nên phải dừng server trước.</p>
      <ol className="steps">
        <li>Dừng server: ở terminal chạy <code>index.py</code> bấm <b>Ctrl+C</b> (không dùng Ctrl+Z).</li>
        <li>Chạy công cụ cali nội tại:<Cmd>{`${PY} ~/RL/mocap/calib_uvc.py`}</Cmd></li>
        <li>Mở <b>http://{window.location.hostname}:8080</b>, chọn cam cần cali.</li>
        <li>Cầm bảng cờ (6×4 góc trong, ô 37 mm) trước cam, chụp ~30 ảnh: khắp khung hình, cả 4 góc ảnh, nghiêng nhiều hướng, gần và xa.</li>
        <li>Bấm tính, xem RMS. Lặp lại cho cam khác.</li>
        <li>Ctrl+C công cụ, chạy lại server:<Cmd>{`cd ${API_DIR} && ${PY} index.py`}</Cmd></li>
        <li>Sau khi đổi nội tại của cam nào thì làm lại bước 3 và 4.</li>
      </ol>
    </>
  )
}

function Pose({ mocap }: { mocap: Mocap }) {
  const stats = mocap.calibStatus?.pose?.stats
  const total = mocap.posePoints.current.length
  const names = Object.keys(mocap.calibStatus?.intrinsics || {})
  const logRef = useRef<HTMLDivElement>(null)
  useEffect(() => { logRef.current?.scrollTo(0, 1e9) }, [mocap.calibLog])
  const hasWorld = !!(mocap.calibStatus?.world || mocap.calibStatus?.scale)
  return (
    <>
      <p>Tìm vị trí và hướng của 4 cam bằng cách cầm <b>một</b> đèn đi khắp vùng bay. Kết quả có đơn vị tuỳ ý, nên sau bước này
        phải làm bước 4 để có mét, mặt sàn và gốc toạ độ.</p>
      {stats && (
        <div className="stat-row">
          <div className="stat"><span>Hiện tại</span><b>{stats.median_px.toFixed(2)} px</b><small>trung vị</small></div>
          <div className="stat"><span>90% dưới</span><b>{stats.p90_px.toFixed(2)} px</b></div>
          <div className="stat"><span>Từng cam</span><b className="mono small">{stats.per_camera_median_px.map(v => v.toFixed(1)).join(" / ")}</b></div>
        </div>
      )}
      <ol className="steps">
        <li>Bật camera. Kiểm tra mỗi cam chỉ thấy đúng chấm đèn.</li>
        <li>Bấm <b>Bắt đầu thu điểm</b> (định vị 3D sẽ tự tắt).</li>
        <li>Cầm đèn đi chậm khắp vùng bay ~2 phút: cao, thấp (0,2–2 m), các góc phòng, xoay đèn về phía các cam. Mục tiêu
          &gt; 3000 khung và mỗi cam thấy &gt; 1500.</li>
        <li>Bấm <b>Dừng</b>, rồi <b>Tính vị trí cam</b> (~1 phút). Sai số trung vị &lt; 2 px là tốt.</li>
      </ol>
      <div className="action-bar">
        {!mocap.capturingPose
          ? <button className="btn btn-primary" disabled={!mocap.streamRunning || mocap.poseComputing} onClick={mocap.startPoseCapture}>Bắt đầu thu điểm</button>
          : <button className="btn btn-danger" onClick={mocap.stopPoseCapture}>Dừng thu</button>}
        <button className="btn btn-success" disabled={mocap.capturingPose || total < 200 || mocap.poseComputing}
          onClick={() => {
            if (hasWorld && !confirm("Tính lại vị trí cam sẽ xoá mặt sàn, gốc toạ độ và tỉ lệ hiện tại (phải làm lại bước 4). Tiếp tục?")) return
            mocap.computePose()
          }}>
          {mocap.poseComputing ? "Đang tính…" : `Tính vị trí cam (${total} khung)`}
        </button>
        {!mocap.streamRunning && <span className="hint">Bật camera trước.</span>}
      </div>
      {(mocap.capturingPose || total > 0) && (
        <div className="cam-bars">
          {mocap.poseSeen.map((n, i) => (
            <div className="cam-bar" key={i}>
              <span>{names[i] ?? i}</span>
              <div className="bar"><div style={{ width: `${Math.min(100, n / 15)}%` }} className={n > 1500 ? "ok" : ""} /></div>
              <span className="mono">{n}</span>
            </div>
          ))}
        </div>
      )}
      {mocap.calibLog.length > 0 && <div className="log" ref={logRef}>{mocap.calibLog.map((l, i) => <div key={i}>{l}</div>)}</div>}
      {mocap.poseResult && (mocap.poseResult.ok
        ? <div className="callout ok">Xong: sai số trung vị {mocap.poseResult.stats.median_px.toFixed(2)} px. Giờ làm bước 4 (sàn, gốc, tỉ lệ) — bắt buộc bật “sửa tỉ lệ”.</div>
        : <div className="callout bad">Lỗi: {mocap.poseResult.error}. Thu lại, đi rộng hơn để các cam cùng thấy đèn nhiều hơn.</div>)}
    </>
  )
}

function Corners({ mocap }: { mocap: Mocap }) {
  const s = mocap.calibStatus
  const scaleMissing = !s?.scale
  const [side, setSide] = useState("1.2")
  const [keepOrigin, setKeepOrigin] = useState(!!s?.world)
  const [rescale, setRescale] = useState(scaleMissing)
  const opts = { side: parseFloat(side) || 1.2, keepOrigin, rescale: rescale || scaleMissing }
  const c = mocap.corner

  // live feedback while recording: is the LED still, and which corners were taken (same rule as the server)
  const hist = useRef<[number, number[]][]>([])
  const [spots, setSpots] = useState<number[][]>([])
  const [still, setStill] = useState(false)
  const [live, setLive] = useState<number[] | null>(null)
  useEffect(() => {
    if (c.status !== "recording") return
    hist.current = []
    setSpots([])
    let stillSince = 0
    const iv = setInterval(() => {
      mocap.cornerAction("progress")
      const p = latestPoint(mocap)
      const now = Date.now()
      if (p) hist.current.push([now, p.pos])
      hist.current = hist.current.filter(([t]) => now - t < 800)
      const h = hist.current.map(x => x[1])
      setLive(p ? p.pos : null)
      let isStill = false
      if (h.length >= 4) {
        const m = [0, 1, 2].map(k => h.map(v => v[k]).sort((a, b) => a - b)[Math.floor(h.length / 2)])
        isStill = h.every(v => Math.hypot(v[0] - m[0], v[1] - m[1], v[2] - m[2]) < 0.01)
        if (isStill) {
          if (!stillSince) stillSince = now
          if (now - stillSince > 1000) setSpots(sp => sp.some(q => Math.hypot(q[0] - m[0], q[1] - m[1], q[2] - m[2]) < 0.05) ? sp : [...sp, m])
        }
      }
      if (!isStill) stillSince = 0
      setStill(isStill)
    }, 150)
    return () => clearInterval(iv)
  }, [c.status])

  useEffect(() => {
    if (c.status === "result" || (c.status === "error" && c.file)) mocap.cornerAction("analyze", opts)
  }, [side, keepOrigin, rescale])

  const r = c.result
  return (
    <>
      <p>Đặt đèn lên <b>4 góc một hình vuông biết trước kích thước</b> trên sàn (2×2 viên gạch = 1,2 m). Từ 4 điểm này tính ra
        mặt sàn (z = 0), gốc toạ độ, hướng trục x, và kiểm tra tỉ lệ mét.</p>
      <div className="options">
        <label>Cạnh hình vuông <input className="form-control form-control-sm" value={side} onChange={e => setSide(e.target.value)} /> m</label>
        <label className="check"><input type="checkbox" checked={keepOrigin} disabled={!s?.world} onChange={e => setKeepOrigin(e.target.checked)} />
          Giữ gốc &amp; trục x cũ (chỉ sửa mặt sàn)</label>
        <label className="check"><input type="checkbox" checked={rescale || scaleMissing} disabled={scaleMissing} onChange={e => setRescale(e.target.checked)} />
          Sửa tỉ lệ mét theo hình vuông {scaleMissing && <span className="warn">(bắt buộc: chưa có tỉ lệ)</span>}</label>
      </div>
      <ol className="steps">
        <li>Bấm <b>Bắt đầu ghi</b> (định vị 3D tự bật).</li>
        <li>Đặt đèn nằm phẳng ở <b>góc 1</b>, rút tay ra, chờ ô “đứng yên” xanh ~2 s.{!keepOrigin && " Góc 1 → góc 2 sẽ là hướng trục x, tâm hình vuông là gốc."}</li>
        <li>Cầm đèn đi liên tục (không dừng giữa đường) tới góc 2, 3, 4 theo vòng quanh hình vuông.</li>
        <li>Đủ 4 góc thì bấm <b>Dừng &amp; tính</b>, xem kết quả, rồi <b>Lưu</b>.</li>
      </ol>
      <div className="action-bar">
        {c.status !== "recording"
          ? <button className="btn btn-primary" disabled={!mocap.streamRunning || !mocap.cameraPoses.length} onClick={() => {
            mocap.startTriangulation()
            mocap.setCorner({ status: "recording", points: 0 })
            setTimeout(() => mocap.cornerAction("start"), 300)
          }}>Bắt đầu ghi</button>
          : <button className="btn btn-danger" onClick={() => mocap.cornerAction("stop", opts)}>Dừng &amp; tính</button>}
        {c.status === "result" && <button className="btn btn-success" onClick={() => mocap.cornerAction("save")}>Lưu kết quả</button>}
        {!mocap.streamRunning && <span className="hint">Bật camera trước.</span>}
      </div>
      {c.status === "recording" && (
        <div className="rec-live">
          <div className={`still ${still ? "ok" : ""}`}>{still ? "ĐỨNG YÊN" : "đang di chuyển / không thấy đèn"}</div>
          <div className="corner-list">
            {[0, 1, 2, 3].map(i => (
              <div key={i} className={`corner ${spots[i] ? "got" : ""}`}>
                <b>Góc {i + 1}</b>
                <span className="mono">{spots[i] ? spots[i].map(v => v.toFixed(2)).join(", ") : "—"}</span>
              </div>
            ))}
          </div>
          <span className="muted">đèn lúc này: {live ? live.map(v => v.toFixed(2)).join(", ") : "không thấy (cần ≥ 2 cam)"} · </span>
          <span className="muted">{c.points ?? 0} điểm đã ghi {spots.length > 4 && <b className="warn"> · thấy hơn 4 chỗ dừng, sẽ phải ghi lại</b>}</span>
        </div>
      )}
      {c.status === "error" && <div className="callout bad">{c.error}</div>}
      {c.status === "saved" && <div className="callout ok">Đã lưu (bản cũ sao lưu: {c.backup}). Sang bước 6 để kiểm tra.</div>}
      {c.status === "result" && r && (
        <div className="result">
          <div className="stat-row">
            <div className="stat"><span>Nghiêng so với sàn cũ</span><b>{r.tilt_deg.toFixed(2)}°</b></div>
            <div className="stat"><span>Gốc dời</span><b>{r.origin_moved_mm.toFixed(0)} mm</b></div>
            <div className={`stat ${Math.abs(r.scale_error_pct) > Math.max(0.3, r.scale_spread_pct) ? "warn" : ""}`}>
              <span>Sai tỉ lệ {r.rescale ? "(trước khi sửa)" : ""}</span><b>{r.scale_error_pct > 0 ? "+" : ""}{r.scale_error_pct.toFixed(2)}%</b>
              <small>lệch giữa các cạnh {r.scale_spread_pct.toFixed(2)}%</small></div>
          </div>
          <table className="table table-sm table-dark gcs-table">
            <thead><tr><th>Cạnh</th>{r.lengths_mm.map((l: any) => <th key={l.pair}>{l.pair}</th>)}</tr></thead>
            <tbody>
              <tr><td>Đo (mm)</td>{r.lengths_mm.map((l: any) => <td key={l.pair}>{l.mm.toFixed(1)}</td>)}</tr>
              <tr><td>Thật (mm)</td>{r.lengths_mm.map((l: any) => <td key={l.pair}>{l.true_mm.toFixed(0)}</td>)}</tr>
            </tbody>
          </table>
          <div className="two-col">
            <table className="table table-sm table-dark gcs-table">
              <thead><tr><th>Góc</th><th>x</th><th>y</th><th>z (mm)</th></tr></thead>
              <tbody>{r.corners.map((p: number[], i: number) => (
                <tr key={i}><td>{i + 1}</td><td>{p[0].toFixed(3)}</td><td>{p[1].toFixed(3)}</td><td>{(p[2] * 1000).toFixed(1)}</td></tr>))}</tbody>
            </table>
            <table className="table table-sm table-dark gcs-table">
              <thead><tr><th>Cam</th><th>x</th><th>y</th><th>cao</th></tr></thead>
              <tbody>{Object.entries(r.cameras).map(([n, p]: [string, any]) => (
                <tr key={n}><td>{n}</td><td>{p[0].toFixed(2)}</td><td>{p[1].toFixed(2)}</td><td>{p[2].toFixed(2)}</td></tr>))}</tbody>
            </table>
          </div>
          <div className="callout">
            <b>Đọc kết quả:</b> 4 góc lệch khỏi mặt phẳng (cột z) vài mm là tốt. Sai tỉ lệ nhỏ hơn độ lệch giữa các cạnh
            (do đặt đèn lệch vài mm) thì <b>không cần</b> sửa tỉ lệ. Độ cao các cam phải khớp thực tế (~2,85 m). Nếu toạ độ
            cam lạ (xoay 90°, lệch 0,6 m) là do bắt đầu ở góc khác / hình vuông khác: bật “giữ gốc &amp; trục x cũ”.
          </div>
        </div>
      )}
    </>
  )
}

function Sync({ mocap }: { mocap: Mocap }) {
  const sync = mocap.calibStatus?.sync
  return (
    <>
      <p>4 cam chạy tự do (không có chân kích chụp), lệch nhau tới ~10 ms. Server đưa chấm đèn của mọi cam về cùng một thời
        điểm bằng <b>nội suy theo mốc thời gian</b> của từng khung — luôn bật, không cần cali.</p>
      <div className="callout">
        Trạng thái: {sync?.applied
          ? <>có bù lệch: {Object.entries(sync.offset_s || {}).map(([k, v]) => `${k} ${(v * 1000).toFixed(2)} ms`).join(", ")}, rolling shutter {((sync.readout_s || 0) * 1000).toFixed(1)} ms</>
          : <>chỉ nội suy, không bù thêm. Đo ngày 25/12: bù lệch + rolling shutter chỉ giảm 1,73 → 1,70 px nên không dùng.</>}
      </div>
      <p className="hint">Chỉ cần đo lại nếu đổi loại cam, đổi fps, hoặc thấy điểm 3D bị kéo dài khi đèn chạy nhanh. Phải dừng server trước:</p>
      <ol className="steps">
        <li>Ctrl+C server <code>index.py</code>.</li>
        <li>Ghi 40 s, vẫy đèn nhanh 1–2 m/s, cả 4 cam cùng thấy:<Cmd>{`cd ${API_DIR} && ${PY} sync_calib.py record 40`}</Cmd></li>
        <li>Giải (vài phút):<Cmd>{`${PY} sync_calib.py solve sync_rec/rec_<ngày>.json`}</Cmd></li>
        <li>Chạy lại server. Kết quả chỉ đáng dùng nếu giảm rõ sai số và thời gian đọc khung &lt; 10 ms.</li>
      </ol>
    </>
  )
}

// live fit of every learned drone: matched dots, fit error, heading, position
export function DroneStatus({ mocap }: { mocap: Mocap }) {
  const drones = mocap.calibStatus?.drones ?? []
  if (!mocap.locatingObjects) return <div className="muted">Nhận dạng drone đang tắt.</div>
  if (!drones.length) return <div className="callout bad">Chưa học hình LED con nào (Hiệu chỉnh → Hình LED drone).</div>
  return (
    <table className="table table-sm table-dark gcs-table drone-status">
      <thead><tr><th>Drone</th><th>Chấm khớp</th><th>Sai số</th><th>Hướng mũi</th><th>Vị trí x, y, z (m)</th></tr></thead>
      <tbody>{drones.map((d, i) => {
        const o = mocap.lastObjects.current[i]
        const fresh = o && Date.now() - o.t < 500
        if (!fresh) return <tr key={d.id}><td>{d.name}</td><td colSpan={4} className="text-bad">MẤT DẤU: không đủ chấm khớp hình</td></tr>
        return (
          <tr key={d.id}>
            <td>{d.name}</td>
            <td className={o.markers < d.n_markers ? "text-warn" : ""}>{o.markers}/{d.n_markers}
              <small className="muted"> (cam: {o.seen?.join("/")})</small></td>
            <td className={o.rms > 2.5 ? "text-warn" : ""}>{o.rms?.toFixed(2)} px</td>
            <td>{(-o.heading * 180 / Math.PI).toFixed(1)}°</td>
            <td>{o.pos?.map((v: number) => v.toFixed(2)).join(", ")}</td>
          </tr>
        )
      })}</tbody>
    </table>
  )
}

function ShapeTables({ info }: { info: any }) {
  return (
    <div className="two-col">
      <table className="table table-sm table-dark gcs-table">
        <thead><tr><th>Chấm</th><th>x</th><th>y</th><th>z (mm)</th><th>cam</th><th>px</th></tr></thead>
        <tbody>{info.markers_body_mm.map((p: number[], i: number) => (
          <tr key={i}><td>{i + 1}</td><td>{p[0].toFixed(0)}</td><td>{p[1].toFixed(0)}</td><td>{p[2].toFixed(0)}</td>
            <td>{info.cams?.[i]}</td><td>{info.err_px?.[i]}</td></tr>))}</tbody>
      </table>
      <table className="table table-sm table-dark gcs-table">
        <thead><tr><th>Cặp</th><th>Khoảng cách (mm)</th></tr></thead>
        <tbody>{info.distances_mm.map((d: any) => <tr key={d.pair}><td>{d.pair}</td><td>{d.mm.toFixed(0)}</td></tr>)}</tbody>
      </table>
    </div>
  )
}

const NEW = 0   // "slot" value for a drone not in the list yet

function DroneShape({ mocap }: { mocap: Mocap }) {
  const drones = mocap.calibStatus?.drones ?? []
  const l = mocap.learn
  const LEARN_S = 5
  const [left, setLeft] = useState(0)
  const [slot, setSlot] = useState<number>(NEW)     // default "new": relearning a saved drone is a deliberate choice
  const [name, setName] = useState("")
  const [markers, setMarkers] = useState(4)
  const [shown, setShown] = useState<number | null>(null)    // drone whose saved shape is shown
  const target = drones.find(d => d.id === slot)
  const nextId = Math.max(0, ...drones.map(d => d.id)) + 1
  useEffect(() => {
    if (l.status !== "recording") return
    const t0 = Date.now()
    const iv = setInterval(() => {
      const remain = LEARN_S - (Date.now() - t0) / 1000
      setLeft(Math.max(0, Math.ceil(remain)))
      if (remain <= 0) { clearInterval(iv); mocap.learnAction("stop") } else mocap.learnAction("progress")
    }, 300)
    return () => clearInterval(iv)
  }, [l.status])
  // picking a drone fills in its name and marker count
  useEffect(() => {
    setName(target?.name ?? `Con ${nextId}`)
    if (target) setMarkers(target.n_markers)
  }, [slot, drones.length])
  const start = () => {
    if (target && !confirm(`Học lại sẽ THAY hình đang lưu của ${target.name} (chỉ khi bấm Lưu). Các con khác giữ nguyên. Tiếp tục?`)) return
    mocap.setLearn({ status: "recording", frames: 0 })
    mocap.learnAction("start", { id: target ? target.id : null, name: name.trim() || undefined, markers })
  }
  const savedInfo = drones.find(d => d.id === shown)?.info
  return (
    <>
      <p>Cho mocap biết LED gắn trên từng drone thế nào. Mỗi con một hình riêng, lưu thành danh sách (Con 1, Con 2…).
        Mocap tự đo vị trí các chấm, không cần thước. Chỉ học lại con nào dời hoặc đổi đèn; học con này không đụng tới con khác.</p>

      <h4>Danh sách drone</h4>
      {drones.length === 0 && <div className="muted">Chưa có con nào.</div>}
      {drones.length > 0 && (
        <table className="table table-sm table-dark gcs-table drone-list">
          <thead><tr><th>#</th><th>Tên</th><th>Số chấm</th><th>Học lúc</th><th>Khoảng cách các cặp (mm)</th><th /></tr></thead>
          <tbody>{drones.map((d, i) => (
            <tr key={d.id} className={slot === d.id ? "selected" : ""}>
              <td>{i + 1}</td>
              <td>{d.name}</td>
              <td>{d.n_markers}</td>
              <td>{d.date ?? "—"}</td>
              <td className="small">{d.info?.distances_mm?.map((p: any) => `${p.pair}: ${p.mm.toFixed(0)}`).join(" · ") ?? "—"}</td>
              <td className="nowrap">
                <button className="btn btn-sm btn-ghost" onClick={() => setShown(shown === d.id ? null : d.id)}>{shown === d.id ? "Ẩn" : "Xem"}</button>
                <button className="btn btn-sm btn-ghost" onClick={() => {
                  const n = prompt("Tên mới:", d.name)
                  if (n && n.trim()) mocap.learnAction("rename", { id: d.id, name: n.trim() })
                }}>Đổi tên</button>
                <button className="btn btn-sm btn-ghost text-bad" onClick={() => {
                  if (confirm(`Xoá hình của ${d.name}? Không lấy lại được (trừ file backup mocap-state). Thứ tự các con sau sẽ dồn lên.`))
                    mocap.learnAction("delete", { id: d.id })
                }}>Xoá</button>
              </td>
            </tr>))}</tbody>
        </table>
      )}
      {savedInfo && <ShapeTables info={savedInfo} />}
      <p className="hint">Thứ tự trong danh sách là số của drone trong đường bay 3D và khi gửi vị trí vào FC (dòng 1 = Con 1 đang nối ESP32
        192.168.88.216).</p>

      <h4>Học hình</h4>
      <ol className="steps">
        <li>Chọn con cần học bên dưới (hoặc “Con mới”), đặt tên và số chấm LED của nó.</li>
        <li>Bật camera. Chỉ bật đèn <b>con đang học</b>; con khác tắt đèn hoặc mang ra ngoài vùng nhìn.</li>
        <li>Đặt drone <b>lên hộp hoặc ghế cao ≥ 30 cm</b>, mặt không bóng, ở giữa vùng bay (trên sàn gạch, ảnh phản chiếu làm học sai).</li>
        <li>Drone nằm phẳng, <b>mũi hướng theo trục +x</b> (trục đỏ trong khung 3D). Lệch vài độ không sao.</li>
        <li>Không ai đứng che. Bấm <b>Học hình</b>, giữ yên {LEARN_S} giây.</li>
        <li>Xem kết quả (đủ số chấm, chữ đỏ là cảnh báo), rồi <b>Lưu</b>. Chưa bấm Lưu thì hình cũ vẫn giữ nguyên.</li>
        <li>Thử: Tổng quan → Bật định vị 3D → Nhận dạng drone, cầm drone di chuyển, xem bảng “chấm khớp / sai số” của đúng con đó.</li>
      </ol>
      <div className="action-bar">
        <label>Học cho:
          <select className="form-select form-select-sm" value={slot} disabled={l.status === "recording"} onChange={e => setSlot(+e.target.value)}>
            {drones.map(d => <option key={d.id} value={d.id}>{d.name} (học lại)</option>)}
            <option value={NEW}>Con mới (thêm vào cuối)</option>
          </select>
        </label>
        <label>Tên:
          <input className="form-control form-control-sm" value={name} maxLength={40} disabled={l.status === "recording"}
            onChange={e => setName(e.target.value)} style={{ width: 120 }} />
        </label>
        <label>Số chấm:
          <select className="form-select form-select-sm" value={markers} disabled={l.status === "recording"} onChange={e => setMarkers(+e.target.value)}>
            {[3, 4, 5, 6].map(n => <option key={n} value={n}>{n}</option>)}
          </select>
        </label>
        <button className="btn btn-primary" disabled={!mocap.streamRunning || l.status === "recording"} onClick={start}>
          {l.status === "recording" ? `Đang học… ${left}s (${l.frames ?? 0} khung)` : "Học hình"}</button>
        {l.status === "result" && <button className="btn btn-success" onClick={() => mocap.learnAction("save")}>
          Lưu vào {target ? target.name : `${name.trim() || `Con ${nextId}`} (mới)`}</button>}
        {!mocap.streamRunning && <span className="hint">Bật camera trước.</span>}
      </div>
      {l.status === "error" && <div className="callout bad">{l.error}</div>}
      {l.status === "saved" && <div className="callout ok">Đã lưu. Bật Nhận dạng drone ở trang Tổng quan để dùng.</div>}
      {l.status === "result" && l.info && (
        <div className="result">
          {l.info.warnings?.map((w: string, i: number) => <div key={i} className="callout bad">{w}</div>)}
          <ShapeTables info={l.info} />
          <p className="hint">Toạ độ theo thân drone: x về mũi (= trục +x lúc học), y sang trái, z lên, gốc ở tâm các chấm.
            Từ {l.info.frames} khung. Kiểm tra: chấm ở mũi phải có x lớn nhất, hai bên trái/phải có y trái dấu.</p>
        </div>
      )}
    </>
  )
}

function Check({ mocap }: { mocap: Mocap }) {
  return (
    <>
      <p>Đo thử để chắc mọi thứ đúng. Bật định vị 3D rồi đặt đèn ở các chỗ dưới đây và so với số hiện lên.</p>
      <div className="action-bar">
        <button className={`btn ${mocap.triangulating ? "btn-outline-danger" : "btn-primary"}`} disabled={!mocap.streamRunning}
          onClick={() => mocap.triangulating ? mocap.stopTriangulation() : mocap.startTriangulation()}>
          {mocap.triangulating ? "Dừng định vị 3D" : "Bật định vị 3D"}</button>
      </div>
      <LiveReadout mocap={mocap} big />
      <ul className="checklist static">
        <li><span className="box">1</span>Đèn nằm ở tâm hình vuông gạch → X, Y ≈ 0 (± 1 cm), Z ≈ 0.</li>
        <li><span className="box">2</span>Đèn nằm trên sàn ở nhiều chỗ, cả gần mép phòng → Z ≈ 0 (± vài mm).</li>
        <li><span className="box">3</span>Đặt đèn cách nhau một khoảng đo bằng thước (vd. 2 viên gạch = 1,2 m) → hiệu toạ độ khớp.</li>
        <li><span className="box">4</span>Nâng đèn lên cao 1 m bằng thước → Z ≈ 1,00.</li>
        <li><span className="box">5</span>Sai số chiếu lại thường &lt; 3 px. Lớn hơn nhiều ở mọi chỗ → có cam bị xê dịch: làm lại bước 3.</li>
      </ul>
    </>
  )
}

export default function Calibration({ mocap }: { mocap: Mocap }) {
  const steps = calibSteps(mocap.calibStatus)
  const [active, setActive] = useState("prep")
  const idx = steps.findIndex(s => s.key === active)
  const withScene = active === "corners" || active === "check" || active === "pose" || active === "drone"
  return (
    <div className="page-grid calib">
      <nav className="panel stepper">
        <div className="panel-head"><h3>Các bước hiệu chỉnh</h3>
          <span className="spacer" /><button className="btn btn-sm btn-ghost" onClick={mocap.refreshStatus}>Làm mới</button></div>
        {steps.map((s, i) => (
          <button key={s.key} className={`step ${s.key === active ? "active" : ""} ${s.status}`} onClick={() => setActive(s.key)}>
            <span className="num">{s.status === "done" ? "✓" : i + 1}</span>
            <span className="txt"><b>{s.title}</b><small>{s.summary}</small></span>
          </button>
        ))}
      </nav>
      <section className="panel step-body">
        <div className="panel-head">
          <h3>Bước {idx + 1}. {steps[idx].title}</h3>
          <span className="spacer" />
          <button className="btn btn-sm btn-ghost" disabled={idx === 0} onClick={() => setActive(steps[idx - 1].key)}>‹ Trước</button>
          <button className="btn btn-sm btn-ghost" disabled={idx === steps.length - 1} onClick={() => setActive(steps[idx + 1].key)}>Tiếp ›</button>
        </div>
        <div className="step-content">
          {active === "prep" && <Prep />}
          {active === "intrinsics" && <Intrinsics mocap={mocap} />}
          {active === "pose" && <Pose mocap={mocap} />}
          {active === "corners" && <Corners mocap={mocap} />}
          {active === "sync" && <Sync mocap={mocap} />}
          {active === "drone" && <DroneShape mocap={mocap} />}
          {active === "check" && <Check mocap={mocap} />}
        </div>
      </section>
      {withScene && (
        <section className="panel calib-scene">
          <div className="panel-head"><h3>3D</h3><span className="spacer" /><button className="btn btn-sm btn-ghost" onClick={mocap.clearPoints}>Xoá vết</button></div>
          <Scene3D mocap={mocap} height={420} />
        </section>
      )}
    </div>
  )
}
