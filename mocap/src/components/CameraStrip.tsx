import { RefObject, useState } from 'react';
import { API, Mocap } from '../hooks/useMocap';

// The one and only <img> pulling /api/camera-stream. The server processes frames (dots, triangulation)
// only while a client pulls the stream, and every extra <img> would run that loop again, so this strip
// stays mounted on every page; the camera page draws its large tiles from this same image.
export default function CameraStrip({ mocap, imgRef }: { mocap: Mocap, imgRef: RefObject<HTMLImageElement> }) {
  const [large, setLarge] = useState(false)
  return (
    <div className={`camera-strip ${large ? "large" : ""}`}>
      <div className="strip-head">
        <span className="title">CAMERA</span>
        <span className={`pill ${mocap.streamRunning ? (mocap.fps > 80 ? "ok" : "warn") : "off"}`}>
          {mocap.streamRunning ? `${mocap.fps} fps` : "tắt"}
        </span>
        <span className="spacer" />
        {mocap.streamRunning && (
          <button className="btn btn-sm btn-ghost" onClick={() => setLarge(!large)}>{large ? "Thu nhỏ" : "Phóng to"}</button>
        )}
        <button className={`btn btn-sm ${mocap.streamRunning ? "btn-outline-danger" : "btn-primary"}`}
          onClick={() => {
            if (mocap.streamRunning && mocap.triangulating) mocap.stopTriangulation()
            mocap.setStreamRunning(!mocap.streamRunning)
          }}>
          {mocap.streamRunning ? "Dừng camera" : "Bật camera"}
        </button>
      </div>
      <div className="strip-body">
        {mocap.streamRunning
          ? <img ref={imgRef} src={`${API}/api/camera-stream`} alt="camera stream" />
          : <div className="strip-empty">Camera đang tắt. Bấm <b>Bật camera</b> (server index.py phải đang chạy).</div>}
      </div>
    </div>
  )
}
