import Scene3D from '../components/Scene3D';
import LiveReadout from '../components/LiveReadout';
import { Mocap } from '../hooks/useMocap';
import { Drone, NUM_DRONES } from '../hooks/useDrone';
import { calibSteps, DroneStatus } from './Calibration';

export default function Overview({ mocap, drone, goCalib }: { mocap: Mocap, drone: Drone, goCalib: () => void }) {
  const last = mocap.filteredObjects.current[mocap.filteredObjects.current.length - 1] || []
  const steps = calibSteps(mocap.calibStatus)
  return (
    <div className="page-grid overview">
      <section className="panel scene-panel">
        <div className="panel-head">
          <h3>Không gian bay</h3>
          <span className="spacer" />
          <button className="btn btn-sm btn-ghost" onClick={mocap.clearPoints}>Xoá vết</button>
        </div>
        <Scene3D mocap={mocap} setpoints={drone.trajectoryPlanningSetpoints} height="calc(100vh - 330px)" />
      </section>

      <aside className="side-col">
        <section className="panel">
          <div className="panel-head"><h3>Điều khiển nhanh</h3></div>
          <div className="quick-actions">
            <button className={`btn ${mocap.triangulating ? "btn-outline-danger" : "btn-primary"}`}
              disabled={!mocap.streamRunning}
              onClick={() => mocap.triangulating ? mocap.stopTriangulation() : mocap.startTriangulation()}>
              {mocap.triangulating ? "Dừng định vị 3D" : "Bật định vị 3D"}
            </button>
            <button className={`btn ${mocap.locatingObjects ? "btn-outline-danger" : "btn-outline-info"}`}
              disabled={!mocap.triangulating} onClick={mocap.toggleLocateObjects}>
              {mocap.locatingObjects ? "Dừng nhận drone" : "Nhận dạng drone"}
            </button>
          </div>
          {!mocap.streamRunning && <p className="hint">Bật camera ở thanh trên trước.</p>}
        </section>

        <section className="panel">
          <div className="panel-head"><h3>Vị trí đèn / điểm</h3></div>
          <LiveReadout mocap={mocap} />
        </section>

        <section className="panel">
          <div className="panel-head"><h3>Drone</h3></div>
          <DroneStatus mocap={mocap} />
          {Array.from(Array(NUM_DRONES).keys()).map(i => {
            const o = last.find((x: any) => x.droneIndex === i)
            return (
              <div className="drone-row" key={i}>
                <span className={`dot ${drone.droneArmed[i] ? "armed" : ""}`} />
                <b>Drone {i}</b>
                <span className="mono">{o ? o.pos.map((v: number) => v.toFixed(2)).join(", ") : "không thấy"}</span>
                <span className={`pill ${drone.droneArmed[i] ? "bad" : "off"}`}>{drone.droneArmed[i] ? "ARMED" : "disarmed"}</span>
              </div>
            )
          })}
        </section>

        <section className="panel">
          <div className="panel-head">
            <h3>Hiệu chỉnh</h3>
            <span className="spacer" />
            <button className="btn btn-sm btn-ghost" onClick={goCalib}>Mở</button>
          </div>
          <ul className="calib-mini">
            {steps.filter(s => s.status !== "info").map(s => (
              <li key={s.key}><span className={`badge-dot ${s.status}`} />{s.title}<span className="muted">{s.summary}</span></li>
            ))}
          </ul>
        </section>
      </aside>
    </div>
  )
}
