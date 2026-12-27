import { RefObject, useEffect, useRef } from 'react';
import { Mocap } from '../hooks/useMocap';

// the stream is the 4 camera previews side by side; cut it into a 2 x 2 grid of large tiles
function Tiles({ imgRef, n }: { imgRef: RefObject<HTMLImageElement>, n: number }) {
  const canvases = useRef<(HTMLCanvasElement | null)[]>([])
  useEffect(() => {
    let raf = 0
    const draw = () => {
      const img = imgRef.current
      if (img && img.naturalWidth) {
        const w = img.naturalWidth / n, h = img.naturalHeight
        canvases.current.forEach((c, i) => {
          if (!c) return
          if (c.width !== w) { c.width = w; c.height = h }
          c.getContext("2d")!.drawImage(img, i * w, 0, w, h, 0, 0, w, h)
        })
      }
      raf = requestAnimationFrame(draw)
    }
    draw()
    return () => cancelAnimationFrame(raf)
  }, [n])
  return (
    <div className="tiles">
      {Array.from(Array(n).keys()).map(i => <canvas key={i} ref={el => canvases.current[i] = el} />)}
    </div>
  )
}

export default function Cameras({ mocap, imgRef }: { mocap: Mocap, imgRef: RefObject<HTMLImageElement> }) {
  const intr = mocap.calibStatus?.intrinsics || {}
  const names = Object.keys(intr)
  const pose = mocap.calibStatus?.pose?.stats
  return (
    <div className="page-grid cameras">
      <section className="panel">
        <div className="panel-head"><h3>Hình 4 camera</h3><span className="muted">vòng xanh = chấm sáng phát hiện được, số = toạ độ đã khử méo</span></div>
        {mocap.streamRunning ? <Tiles imgRef={imgRef} n={Math.max(names.length, 4)} /> : <div className="empty">Bật camera ở thanh trên.</div>}
      </section>
      <aside className="side-col">
        <section className="panel">
          <div className="panel-head"><h3>Thông số chụp</h3></div>
          <label className="slider">
            <span>Phơi sáng <b>{mocap.exposure}</b> ({(mocap.exposure / 10).toFixed(1)} ms)</span>
            <input type="range" className="form-range" min={1} max={20} value={mocap.exposure} onChange={e => mocap.setExposure(+e.target.value)} />
          </label>
          <label className="slider">
            <span>Gain <b>{mocap.gain}</b></span>
            <input type="range" className="form-range" min={1} max={16} value={mocap.gain} onChange={e => mocap.setGain(+e.target.value)} />
          </label>
          <label className="slider">
            <span>Ngưỡng sáng <b>{mocap.threshold}</b> / 255</span>
            <input type="range" className="form-range" min={10} max={200} value={mocap.threshold} onChange={e => mocap.setThreshold(+e.target.value)} />
          </label>
          <p className="hint">Để mocap chỉ thấy đèn: phơi sáng 1–5, gain 1–4, hình gần như đen, chỉ còn chấm đèn. Lớn hơn
            (phơi sáng ~10, gain ~6) thì cam tự xử lý ảnh nên độ sáng không còn tăng đều. Có chấm lạ (đèn phòng, phản
            chiếu) thì tăng ngưỡng hoặc che nó đi.</p>
        </section>
        <section className="panel">
          <div className="panel-head"><h3>Camera</h3></div>
          <table className="table table-sm table-dark gcs-table">
            <thead><tr><th>Cam</th><th>Cổng USB</th><th>Nội tại RMS</th><th>Sai số vị trí</th></tr></thead>
            <tbody>
              {names.map((n, i) => (
                <tr key={n}>
                  <td><b>{n}</b></td>
                  <td className="mono">{intr[n].port ?? "—"}</td>
                  <td className={intr[n].rms < 0.5 ? "ok" : "warn"}>{intr[n].rms?.toFixed(2)} px</td>
                  <td>{pose?.per_camera_median_px ? `${pose.per_camera_median_px[i]?.toFixed(2)} px` : "—"}</td>
                </tr>
              ))}
            </tbody>
          </table>
          <p className="hint">Cam đặt tên theo cổng USB: cắm lại đúng cổng cũ. Chế độ cố định 1080p@100, không zoom, AI tự
            khung hình được server tắt mỗi 2 s.</p>
        </section>
      </aside>
    </div>
  )
}
