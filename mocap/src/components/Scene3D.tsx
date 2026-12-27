import { useEffect, useState } from 'react';
import { Canvas } from '@react-three/fiber'
import { OrbitControls } from '@react-three/drei'
import CameraWireframe from './CameraWireframe';
import Points from './Points';
import DronePath from './DronePath';
import Coverage, { COVERAGE_COLORS } from './Coverage';
import TrajectoryPlanningSetpoints from './TrajectoryPlanningSetpoints';
import { API, Mocap } from '../hooks/useMocap';
import { NUM_DRONES } from '../hooks/useDrone';

const COVERAGE_MODES = [{ min: 0, label: "Tắt" }, { min: 2, label: "≥2 cam" }, { min: 3, label: "≥3 cam" }, { min: 4, label: "4 cam" }, { min: 1, label: "Tất cả" }]

// three.js has y up: world (x, y, z) is drawn at (x, z, y)
export default function Scene3D({ mocap, setpoints = [], height = 560 }: { mocap: Mocap, setpoints?: any[], height?: number | string }) {
  const [coverageMin, setCoverageMin] = useState(0)
  const [coverage, setCoverage] = useState<{ points: number[][], step: number, summary?: { [k: string]: number } } | null>(null)
  useEffect(() => {
    // the room coverage changes only with the calibration: fetch when first shown and when the poses change
    if (coverageMin === 0) return
    fetch(`${API}/api/coverage?step=0.2`).then(r => r.json()).then(setCoverage).catch(() => setCoverage(null))
  }, [coverageMin > 0, mocap.cameraPoses])
  const total = coverage?.summary ? Object.values(coverage.summary).reduce((a, b) => a + b, 0) : 0
  return (
    <div className="scene3d" style={{ height }}>
      <Canvas orthographic camera={{ zoom: 85, position: [6, 6.2, 8] }}>
        <color attach="background" args={["#0b1220"]} />
        <ambientLight intensity={0.8} />
        <directionalLight position={[3, 6, 4]} />
        {mocap.cameraPoses.map(({ R, t }, i) => (
          <CameraWireframe R={R} t={t} toWorldCoordsMatrix={mocap.toWorldCoordsMatrix} key={i} />
        ))}
        {coverageMin > 0 && coverage && <Coverage points={coverage.points} step={coverage.step} min={coverageMin} />}
        <Points objectPointsRef={mocap.objectPoints} objectPointErrorsRef={mocap.objectPointErrors} count={mocap.objectPointCount} />
        <DronePath filteredObjectsRef={mocap.filteredObjects} count={mocap.objectPointCount} />
        <TrajectoryPlanningSetpoints trajectoryPlanningSetpoints={setpoints} NUM_DRONES={NUM_DRONES} />
        <OrbitControls target={[0, 1.2, 0]} />
        <axesHelper args={[0.5]} />
        <gridHelper args={[5, 50, "#475569", "#1e293b"]} />
      </Canvas>
      <div className="scene-tools">
        <span className="muted">Vùng nhìn thấy:</span>
        {COVERAGE_MODES.map(m => (
          <button key={m.min} className={`btn btn-sm ${coverageMin === m.min ? "btn-info" : "btn-ghost"}`} onClick={() => setCoverageMin(m.min)}>{m.label}</button>
        ))}
      </div>
      {coverageMin > 0 && coverage?.summary && (
        <div className="coverage-legend">
          {[4, 3, 2, 1, 0].map(n => (
            <span key={n}><i style={{ background: COVERAGE_COLORS[n] ?? "#334155" }} />{n} cam: {Math.round(100 * (coverage.summary![String(n)] ?? 0) / Math.max(total, 1))}%</span>
          ))}
          <span className="muted">lưới 20 cm, từ sàn tới dưới cam 20 cm</span>
        </div>
      )}
      <div className="scene-legend">
        <span><i style={{ background: "#ef4444" }} />x</span>
        <span><i style={{ background: "#3b82f6" }} />y</span>
        <span><i style={{ background: "#22c55e" }} />z lên</span>
        <span className="muted">ô lưới 10 cm · kéo để xoay · cuộn để zoom</span>
      </div>
    </div>
  )
}
